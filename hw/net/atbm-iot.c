/*
 * AltoBeam ATBM6x41 Wi-Fi: the IoT firmware's dialect
 *
 * The Hera parts run firmware of their own from flash, and the drivers
 * that know that (the atbm6041_wifi_sdio and atbm6441_wifi_sdio modules)
 * download nothing. The firmware keeps the supplicant: the host hands it
 * an SSID and a key in a join request and hears the outcome in an event;
 * scans, the keep-alive and the sleep settings are requests of the IoT
 * firmware's too. Its request ids overlap the ones of the firmware the
 * other chips download (a join is 0x0003, a scan 0x000a), so it is a
 * dialect apart. Data frames still cross as WSM transmit and receive
 * messages, handled with the others' in atbm-wifi.c.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/timer.h"
#include "net/eth.h"
#include "net/checksum.h"
#include "wifi-frame.h"
#include "atbm-wifi.h"
#include "trace.h"

#define IOT_CONFIG_REQ          0x0002
#define IOT_JOIN_REQ            0x0003
#define IOT_HOST_CONFIG_REQ     0x0005
#define IOT_PSMODE_REQ          0x0008
#define IOT_AT_CMD_REQ          0x0023
#define IOT_SCAN_REQ            0x000a
#define IOT_SCAN_INFO_REQ       0x000b
#define IOT_GET_VER_REQ         0x001e
#define IOT_GET_SDK_VER_REQ     0x001f
#define IOT_FW_SLEEP_REQ        0x0026
#define IOT_IPC_DATA_REQ        0x0028
#define IOT_SCAN_STATE_REQ      0x0029
#define IOT_RSSI_REQ            0x002a
#define IOT_SDK_VERSION         "0.3.8.4"
#define IOT_WAKEUP_EVENT_REQ    0x0037
#define IOT_CUSTOMER_REQ        0x0038
#define IOT_CHECK_ALIVE_REQ     0x003a
#define IOT_NETWORK_OK_REQ      0x003d

#define WSM_EVENT_IND           0x0805
/* what the host reads of an event: its id, then this many bytes */
#define EVENT_BODY              504
#define EVENT_BSS_CONNECT       1
#define EVENT_INPUT_CHAN        3
#define EVENT_HOST_WAKEUP       12
#define EVENT_HOST_CONN_ERR     14

/* struct HI_SDIO_SETCONFIG_S: a status, then four words of flags */
#define HOST_CONFIG_FLAGS0      4
#define HOST_CONFIG_NO_TXCNF    BIT(0)

/*
 * The firmware tells the host of the input buffers it posted each time
 * that count has grown by a third of them (SYS_HOST_TX_LIMIT_SDIO / 3)
 */
#define INPUT_CHAN_STEP         (ATBM_IOT_INPUT_BUFS / 3)

/* powersave_mode: no sleep, modem sleep, light sleep, deep sleep */
#define PS_LIGHT_SLEEP          2

#define KEY_MGMT_NONE           0
#define CONNECT_NOT_FOUND_SSID  0
#define CONNECT_JOIN_FAIL       1
#define CIPHER_CCMP             4
#define MODE_11BG               3

/* the host's check on the firmware, and the firmware's answer to it */
#define ALIVE_FROM_FW           2121

#define SCAN_MS                 100
#define JOIN_MS                 50
#define XMITED_ADDR             0x09000100

/*
 * struct wsm_scan_result_info: SSID, BSSID and length, the channel, the
 * flag bits (HT, WPA, RSN, WPS, P2P, 40 MHz, encrypted), the RSSI
 */
#define SCAN_INFO_SIZE          47
#define SCAN_INFO_HDR           8
#define SCAN_INFO_MAX           30
#define SCAN_FLAG_RSN           BIT(2)
#define SCAN_FLAG_ENCRYPT       BIT(6)

/* the struct wsm_sdio_getconfig_cnf and the connect event inside it */
#define CFG_CONNECT_EVENT       32
#define CONN_EVENT_SIZE         64
#define CFG_BSS                 (CFG_CONNECT_EVENT + CONN_EVENT_SIZE)

#define CONN_EVENT_IP           44
#define CONN_EVENT_MASK         48
#define CONN_EVENT_GW           52
#define CONN_EVENT_DNS          56

#define IP_HDR                  20
#define UDP_HDR                 8
#define DHCP_CLIENT_PORT        68
#define DHCP_SERVER_PORT        67
/* a BOOTP message as lwIP sends it: 240 bytes and 68 of options */
#define BOOTP_LEN               308
#define BOOTP_XID               4
#define BOOTP_YIADDR            16
#define BOOTP_CHADDR            28
#define BOOTP_COOKIE            236
#define BOOTP_OPTIONS           240
#define BOOTP_REQUEST           1
#define BOOTP_REPLY             2
#define DHCP_COOKIE             0x63825363
#define DHCP_XID_BASE           0xabcd0000
#define DHCP_OPT_PAD            0
#define DHCP_OPT_MASK           1
#define DHCP_OPT_ROUTER         3
#define DHCP_OPT_DNS            6
#define DHCP_OPT_REQUESTED_IP   50
#define DHCP_OPT_TYPE           53
#define DHCP_OPT_SERVER_ID      54
#define DHCP_OPT_PARAMS         55
#define DHCP_OPT_END            255
#define DHCP_DISCOVER           1
#define DHCP_OFFER              2
#define DHCP_REQUEST            3
#define DHCP_ACK                5
#define DHCP_NAK                6

enum {
    DHCP_OFF,
    DHCP_SELECTING,
    DHCP_REQUESTING,
    DHCP_BOUND,
};

/* struct wsm_join, which has no status: flags, BSSID, SSID, then the key */
#define JOIN_SSID_LEN           7
#define JOIN_SSID               8
#define JOIN_KEYMGMT            40
#define JOIN_KEY_LEN            41
#define JOIN_KEY                44
#define JOIN_SIZE               108

static void atbm_iot_event(AtbmCore *c, uint32_t id, const void *data,
                           size_t len)
{
    uint8_t ev[4 + EVENT_BODY] = {};

    stl_le_p(ev, id);
    memcpy(ev + 4, data, MIN(len, EVENT_BODY));
    atbm_core_send(c, WSM_EVENT_IND, ev, sizeof(ev));
}

/*
 * An input buffer is posted again: one the host's message needed no answer
 * to, or one whose answer the host has read. The drivers that count their
 * free buffers by it (thingino's atbm6441_wifi_sdio) wait for this event
 * once they have used all there were; a driver that reads the count from
 * the chip's memory instead says so in its host config.
 * HiSdio_InpChan_Check() in the SDK's sdio_demo_main.c.
 */
void atbm_iot_input_posted(AtbmCore *c)
{
    AtbmIot *iot = &c->iot_state;
    uint8_t prog[4];

    iot->in_prog++;
    if (iot->no_txcnf || iot->in_told + INPUT_CHAN_STEP > iot->in_prog) {
        return;
    }
    iot->in_told = iot->in_prog;
    stl_le_p(prog, iot->in_prog);
    atbm_iot_event(c, EVENT_INPUT_CHAN, prog, sizeof(prog));
}

/*
 * The firmware's view of the connection, as events and the config show
 * it: struct HostConnectEvent, which ends in the lease its DHCP client
 * took (address, mask, gateway, two name servers)
 */
static void atbm_iot_conn_event(AtbmCore *c, uint8_t *e)
{
    AtbmIot *iot = &c->iot_state;

    memcpy(e, iot->ssid, iot->ssid_len);
    e[32] = iot->ssid_len;
    memcpy(e + 33, c->ap.bssid.a, 6);
    if (iot->keymgmt != KEY_MGMT_NONE) {
        e[39] = CIPHER_CCMP;
        e[40] = CIPHER_CCMP;
    }
    e[41] = iot->keymgmt;
    e[42] = MODE_11BG;
    memcpy(e + CONN_EVENT_IP, iot->ip, 4);
    memcpy(e + CONN_EVENT_MASK, iot->mask, 4);
    memcpy(e + CONN_EVENT_GW, iot->gw, 4);
    memcpy(e + CONN_EVENT_DNS, iot->dns, 8);
}

/*
 * The firmware's own network stack (lwIP) takes a lease as soon as the
 * link is up, and only then tells the host it is connected, with the
 * lease in the event (WIFI_CONNECT_GOT_IP in atbmwifi_event_indicate(),
 * the SDK's wifi.c): a camera copies it onto its interface and runs no
 * DHCP client of its own. The messages are lwIP's, a 308-byte BOOTP body
 * from the station's own address, and it tries again as lwIP does, after
 * 1 s doubling to 60 s.
 */
static void atbm_iot_dhcp_send(AtbmCore *c, uint8_t type)
{
    AtbmIot *iot = &c->iot_state;
    uint8_t f[WIFI_HDR_LEN + 8 + IP_HDR + UDP_HDR + BOOTP_LEN] = {};
    uint8_t *ip = f + WIFI_HDR_LEN + 8;
    uint8_t *udp = ip + IP_HDR;
    uint8_t *b = udp + UDP_HDR;
    uint8_t *o = b + BOOTP_OPTIONS;

    stw_le_p(f, WIFI_FC_DATA | WIFI_FC_TODS);
    memcpy(f + 4, c->ap.bssid.a, 6);
    memcpy(f + 10, c->conf.macaddr.a, 6);
    memset(f + 16, 0xff, 6);
    memcpy(f + WIFI_HDR_LEN, WIFI_RFC1042, 6);
    stw_be_p(f + WIFI_HDR_LEN + 6, ETH_P_IP);

    ip[0] = 0x45;
    stw_be_p(ip + 2, IP_HDR + UDP_HDR + BOOTP_LEN);
    ip[8] = 255;
    ip[9] = IP_PROTO_UDP;
    memset(ip + 16, 0xff, 4);
    stw_be_p(ip + 10, net_raw_checksum(ip, IP_HDR));
    stw_be_p(udp, DHCP_CLIENT_PORT);
    stw_be_p(udp + 2, DHCP_SERVER_PORT);
    stw_be_p(udp + 4, UDP_HDR + BOOTP_LEN);

    b[0] = BOOTP_REQUEST;
    b[1] = 1;
    b[2] = 6;
    stl_be_p(b + BOOTP_XID, iot->dhcp_xid);
    memcpy(b + BOOTP_CHADDR, c->conf.macaddr.a, 6);
    stl_be_p(b + BOOTP_COOKIE, DHCP_COOKIE);
    *o++ = DHCP_OPT_TYPE;
    *o++ = 1;
    *o++ = type;
    if (type == DHCP_REQUEST) {
        *o++ = DHCP_OPT_REQUESTED_IP;
        *o++ = 4;
        memcpy(o, iot->ip, 4);
        o += 4;
        *o++ = DHCP_OPT_SERVER_ID;
        *o++ = 4;
        memcpy(o, iot->dhcp_server, 4);
        o += 4;
    }
    *o++ = DHCP_OPT_PARAMS;
    *o++ = 3;
    *o++ = DHCP_OPT_MASK;
    *o++ = DHCP_OPT_ROUTER;
    *o++ = DHCP_OPT_DNS;
    *o++ = DHCP_OPT_END;

    trace_atbm_iot_dhcp_send(type, iot->dhcp_xid);
    timer_mod(iot->dhcp, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                         1000 * MIN(1 << MIN(iot->dhcp_tries, 6), 60));
    iot->dhcp_tries++;
    wifi_ap_receive(&c->ap, f, sizeof(f));
}

static void atbm_iot_dhcp_start(AtbmCore *c)
{
    AtbmIot *iot = &c->iot_state;

    /* lwIP draws a number for each transaction; any will do */
    iot->dhcp_xid = DHCP_XID_BASE + iot->dhcp_xid % 0x10000 + 1;
    iot->dhcp_state = DHCP_SELECTING;
    iot->dhcp_tries = 0;
    memset(iot->ip, 0, sizeof(iot->ip));
    atbm_iot_dhcp_send(c, DHCP_DISCOVER);
}

static void atbm_iot_dhcp_stop(AtbmIot *iot)
{
    timer_del(iot->dhcp);
    iot->dhcp_state = DHCP_OFF;
    memset(iot->ip, 0, sizeof(iot->ip));
    memset(iot->mask, 0, sizeof(iot->mask));
    memset(iot->gw, 0, sizeof(iot->gw));
    memset(iot->dns, 0, sizeof(iot->dns));
}

/* No answer in time: the same message again */
static void atbm_iot_dhcp_timeout(void *opaque)
{
    AtbmCore *c = opaque;
    AtbmIot *iot = &c->iot_state;

    if (c->ap.state != WIFI_AP_CONNECTED) {
        atbm_iot_dhcp_stop(iot);
        return;
    }
    atbm_iot_dhcp_send(c, iot->dhcp_state == DHCP_REQUESTING ? DHCP_REQUEST
                                                             : DHCP_DISCOVER);
}

/*
 * A frame from the network while the client waits: true if it was the
 * server's answer, which is the firmware's and not the host's
 */
static bool atbm_iot_dhcp_rx(AtbmCore *c, const uint8_t *p, size_t len)
{
    AtbmIot *iot = &c->iot_state;
    uint8_t e[CONN_EVENT_SIZE] = {};
    const uint8_t *b, *o, *end;
    uint8_t type = 0;
    size_t ihl;

    if (iot->dhcp_state != DHCP_SELECTING &&
        iot->dhcp_state != DHCP_REQUESTING) {
        return false;
    }
    if (len < 8 + IP_HDR || memcmp(p, WIFI_RFC1042, 6) ||
        lduw_be_p(p + 6) != ETH_P_IP) {
        return false;
    }
    p += 8;
    len -= 8;
    ihl = (p[0] & 0xf) * 4;
    if (p[0] >> 4 != 4 || ihl < IP_HDR || p[9] != IP_PROTO_UDP ||
        (lduw_be_p(p + 6) & 0x3fff) ||
        len < ihl + UDP_HDR + BOOTP_OPTIONS ||
        lduw_be_p(p + ihl + 2) != DHCP_CLIENT_PORT) {
        return false;
    }
    b = p + ihl + UDP_HDR;
    end = p + len;
    if (b[0] != BOOTP_REPLY || ldl_be_p(b + BOOTP_XID) != iot->dhcp_xid ||
        memcmp(b + BOOTP_CHADDR, c->conf.macaddr.a, 6) ||
        ldl_be_p(b + BOOTP_COOKIE) != DHCP_COOKIE) {
        return false;
    }
    for (o = b + BOOTP_OPTIONS; o < end && *o != DHCP_OPT_END; ) {
        const uint8_t *v = o + 2;
        size_t n;

        if (*o == DHCP_OPT_PAD) {
            o++;
            continue;
        }
        if (v > end || v + o[1] > end) {
            break;
        }
        n = o[1];
        switch (*o) {
        case DHCP_OPT_TYPE:
            type = n ? v[0] : 0;
            break;
        case DHCP_OPT_MASK:
            memcpy(iot->mask, v, MIN(n, 4));
            break;
        case DHCP_OPT_ROUTER:
            memcpy(iot->gw, v, MIN(n, 4));
            break;
        case DHCP_OPT_DNS:
            memset(iot->dns, 0, sizeof(iot->dns));
            memcpy(iot->dns, v, MIN(n, 8) & ~3);
            break;
        case DHCP_OPT_SERVER_ID:
            memcpy(iot->dhcp_server, v, MIN(n, 4));
            break;
        }
        o = v + n;
    }
    trace_atbm_iot_dhcp_recv(type, ldl_be_p(b + BOOTP_YIADDR));
    if (type == DHCP_OFFER && iot->dhcp_state == DHCP_SELECTING) {
        memcpy(iot->ip, b + BOOTP_YIADDR, 4);
        iot->dhcp_state = DHCP_REQUESTING;
        iot->dhcp_tries = 0;
        atbm_iot_dhcp_send(c, DHCP_REQUEST);
    } else if (type == DHCP_ACK && iot->dhcp_state == DHCP_REQUESTING) {
        memcpy(iot->ip, b + BOOTP_YIADDR, 4);
        iot->dhcp_state = DHCP_BOUND;
        timer_del(iot->dhcp);
        atbm_iot_conn_event(c, e);
        atbm_iot_event(c, EVENT_BSS_CONNECT, e, sizeof(e));
    } else if (type == DHCP_NAK && iot->dhcp_state == DHCP_REQUESTING) {
        atbm_iot_dhcp_start(c);
    }
    return true;
}

/*
 * A host asleep is told why the chip woke it, over the event and the wake
 * line, if it asked to hear of that reason
 */
void atbm_iot_wake(AtbmCore *c, unsigned reason)
{
    AtbmIot *iot = &c->iot_state;
    uint8_t why = reason;

    if (!c->iot || !iot->asleep || !(iot->wake_mask & BIT(reason))) {
        return;
    }
    trace_atbm_iot_wake(reason);
    iot->asleep = false;
    atbm_iot_event(c, EVENT_HOST_WAKEUP, &why, 1);
    if (c->mcu) {
        qemu_set_irq(c->wake, 1);
    }
}

/*
 * The keep-alive: a null frame to the access point each period, and a
 * sleeping host woken when the link has gone unanswered as often as it
 * allowed
 */
static void atbm_iot_alive(void *opaque)
{
    AtbmCore *c = opaque;
    AtbmIot *iot = &c->iot_state;
    uint8_t f[WIFI_HDR_LEN] = {};

    if (iot->connected && c->ap.state == WIFI_AP_CONNECTED) {
        stw_le_p(f, WIFI_FC_DATA | WIFI_FC_TODS |
                    (WIFI_STYPE_NODATA << 4));
        memcpy(f + 4, c->ap.bssid.a, 6);
        memcpy(f + 10, c->conf.macaddr.a, 6);
        memcpy(f + 16, c->ap.bssid.a, 6);
        wifi_ap_receive(&c->ap, f, sizeof(f));
        iot->alive_missed = 0;
    } else {
        iot->alive_missed++;
    }
    trace_atbm_iot_keepalive(iot->alive_missed);
    if (iot->alive_missed >= iot->alive_tmo) {
        atbm_iot_wake(c, ATBM_WAKEUP_KEEPALIVE);
    }
    timer_mod(iot->alive, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                          iot->alive_period * 1000);
}

/*
 * The heartbeat to the cloud server that keeps the host's wake up: the
 * period it sends at, and the key that the server's answer carries when the
 * host is wanted. The rest of an AT command is the firmware's own business.
 */
static void atbm_iot_at(AtbmCore *c, const char *cmd)
{
    AtbmIot *iot = &c->iot_state;
    const char *p;

    if (!g_str_has_prefix(cmd, "AT+WIFI_HEART_PKT")) {
        return;
    }
    p = strstr(cmd, "WAKEUPKEY \"");
    if (p) {
        const char *e = strchr(p + 11, '"');

        g_strlcpy(iot->wake_key, p + 11,
                  MIN(sizeof(iot->wake_key), e ? e - (p + 11) + 1 : 1));
    }
    p = strstr(cmd, "PERIOD ");
    if (p && !iot->alive_period) {
        iot->alive_period = g_ascii_strtoull(p + 7, NULL, 10);
        iot->alive_tmo = 3;
        if (iot->alive_period) {
            timer_mod(iot->alive, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                                  iot->alive_period * 1000);
        }
    }
}

/* memmem() is not in mingw's C library */
static bool atbm_iot_has_key(const uint8_t *p, size_t n, const char *key)
{
    size_t k = strlen(key);

    for (size_t i = 0; i + k <= n; i++) {
        if (!memcmp(p + i, key, k)) {
            return true;
        }
    }
    return false;
}

bool atbm_iot_net_rx(AtbmCore *c, const uint8_t *frame, size_t len)
{
    const char *key = c->iot_state.wake_key;
    size_t hdr = WIFI_HDR_LEN;

    if (len < hdr || WIFI_FC_TYPE(lduw_le_p(frame)) != WIFI_TYPE_DATA ||
        (WIFI_FC_STYPE(lduw_le_p(frame)) & WIFI_STYPE_NODATA)) {
        return false;
    }
    if (WIFI_FC_STYPE(lduw_le_p(frame)) & WIFI_STYPE_QOS) {
        hdr += 2;
    }
    if (c->iot && atbm_iot_dhcp_rx(c, frame + hdr, len - hdr)) {
        return true;
    }
    if (!*key ||
        (len > hdr && atbm_iot_has_key(frame + hdr, len - hdr, key))) {
        atbm_iot_wake(c, ATBM_WAKEUP_NETWORK);
    }
    return false;
}

static bool atbm_iot_key_ok(AtbmCore *c)
{
    AtbmIot *iot = &c->iot_state;

    if (!c->ap.psk) {
        return iot->keymgmt == KEY_MGMT_NONE;
    }
    return iot->keymgmt != KEY_MGMT_NONE &&
           iot->key_len == strlen(c->ap.psk) &&
           !memcmp(iot->key, c->ap.psk, iot->key_len);
}

/*
 * The join runs in the firmware: the SSID must be the access point's and
 * the key its passphrase. The handshake itself stays inside, with the
 * keys: from here on the chip encrypts what the host sends and decrypts
 * what arrives. What the host sees is an event: of the failure at once,
 * of the connection when the firmware has its lease.
 */
static void atbm_iot_joined(void *opaque)
{
    AtbmCore *c = opaque;
    AtbmIot *iot = &c->iot_state;
    bool ssid_ok = c->ap.ssid && iot->ssid_len == strlen(c->ap.ssid) &&
                   !memcmp(iot->ssid, c->ap.ssid, iot->ssid_len);
    uint8_t why = CONNECT_NOT_FOUND_SSID;

    if (ssid_ok && atbm_iot_key_ok(c)) {
        wifi_ap_admit(&c->ap, c->conf.macaddr.a);
        c->ptk_set = true;
        c->gtk_set = true;
        c->ptk_pn = 0;
        c->gtk_pn = 0;
        c->join_if = 0;
        iot->connected = true;
        atbm_iot_dhcp_start(c);
        return;
    }
    if (ssid_ok) {
        why = CONNECT_JOIN_FAIL;
    }
    atbm_iot_event(c, EVENT_HOST_CONN_ERR, &why, 1);
}

void atbm_iot_connect(AtbmCore *c, const uint8_t *ssid, size_t ssid_len,
                      uint8_t keymgmt, const uint8_t *key, size_t key_len)
{
    AtbmIot *iot = &c->iot_state;

    wifi_ap_reset(&c->ap);
    iot->connected = false;
    atbm_iot_dhcp_stop(iot);
    iot->ssid_len = MIN(ssid_len, sizeof(iot->ssid));
    memcpy(iot->ssid, ssid, iot->ssid_len);
    iot->keymgmt = keymgmt;
    iot->key_len = MIN(key_len, sizeof(iot->key));
    memcpy(iot->key, key, iot->key_len);
    timer_mod(iot->join, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + JOIN_MS);
}

static void atbm_iot_join(AtbmCore *c, const uint8_t *b, size_t len)
{
    if (len < JOIN_SIZE) {
        return;
    }
    atbm_iot_connect(c, b + JOIN_SSID, b[JOIN_SSID_LEN], b[JOIN_KEYMGMT],
                     b + JOIN_KEY, b[JOIN_KEY_LEN]);
}

static void atbm_iot_scan_done(void *opaque)
{
    AtbmCore *c = opaque;

    c->iot_state.scanning = false;
}

/* struct wsm_scan_result_req: status, count, remaining, offset, entries */
static void atbm_iot_scan_info(AtbmCore *c, uint8_t *r)
{
    uint8_t *i = r + SCAN_INFO_HDR;

    if (c->iot_state.scanning || !c->ap.ssid) {
        stl_le_p(r, c->iot_state.scanning ? 1 : 0);
        return;
    }
    stw_le_p(r + 4, 1);
    pstrcpy((char *)i, 33, c->ap.ssid);
    memcpy(i + 33, c->ap.bssid.a, 6);
    i[39] = strlen(c->ap.ssid);
    i[40] = c->ap.channel;
    i[41] = c->ap.psk ? SCAN_FLAG_RSN | SCAN_FLAG_ENCRYPT : 0;
    i[42] = -40;
}

/* struct wsm_sdio_getconfig_cnf: the MAC, the mode, and the link if up */
static void atbm_iot_config(AtbmCore *c, uint8_t *r)
{
    memcpy(r + 4, c->conf.macaddr.a, 6);
    r[10] = c->iot_state.connected;
    r[16] = c->rtos ? 16 : ATBM_IOT_INPUT_BUFS;
    stl_le_p(r + 20, XMITED_ADDR);
    stl_le_p(r + 24, IOT_FW_VERSION);
    if (c->iot_state.connected) {
        atbm_iot_conn_event(c, r + CFG_CONNECT_EVENT);
        memcpy(r + CFG_BSS + 3, c->ap.bssid.a, 6);
        stw_le_p(r + CFG_BSS, c->ap.channel);
    }
}

bool atbm_iot_wsm(AtbmCore *c, uint16_t id, const uint8_t *body, size_t len)
{
    AtbmIot *iot = &c->iot_state;
    uint16_t cnf = (id & 0x03ff) | 0x0400;
    /*
     * The host sized its buffer for the answer: a get request is only that
     * size, a set request carries a struct of it
     */
    size_t n = MAX(len == 2 ? lduw_le_p(body) : len, 4);
    g_autofree uint8_t *r = g_malloc0(n);

    /* a host that talks is awake */
    iot->asleep = false;
    if (c->mcu) {
        qemu_set_irq(c->wake, 0);
    }
    switch (id & 0x3f) {
    case IOT_IPC_DATA_REQ:
    case IOT_NETWORK_OK_REQ:
        /*
         * The firmware frees these two where it answers the rest
         * (HI_SDIO_Send_IPC_Data and HI_SDIO_Host_Network_Ok in the SDK's
         * sdio_demo_main.c), and the drivers send them expecting nothing
         */
        return false;
    case IOT_JOIN_REQ:
        atbm_iot_join(c, body, len);
        break;
    case IOT_SCAN_REQ:
        iot->scanning = true;
        timer_mod(iot->scan, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + SCAN_MS);
        break;
    case IOT_SCAN_STATE_REQ:
        r[4] = iot->scanning;
        break;
    case IOT_SCAN_INFO_REQ:
        if (n >= SCAN_INFO_HDR + SCAN_INFO_SIZE * SCAN_INFO_MAX) {
            atbm_iot_scan_info(c, r);
        }
        break;
    case IOT_CONFIG_REQ:
        if (n >= CFG_BSS) {
            atbm_iot_config(c, r);
        }
        break;
    case IOT_HOST_CONFIG_REQ:
        if (len >= HOST_CONFIG_FLAGS0 + 4 &&
            (ldl_le_p(body + HOST_CONFIG_FLAGS0) & HOST_CONFIG_NO_TXCNF)) {
            iot->no_txcnf = true;
        }
        break;
    case IOT_PSMODE_REQ:
        iot->ps_mode = len > 8 ? body[8] : 0;
        iot->asleep = iot->ps_mode >= PS_LIGHT_SLEEP;
        break;
    case IOT_AT_CMD_REQ:
        if (len > 4) {
            g_autofree char *cmd = g_strndup((char *)body + 4,
                                             MIN(len - 4, 255));

            atbm_iot_at(c, cmd);
        }
        break;
    case IOT_FW_SLEEP_REQ:
        iot->asleep = true;
        break;
    case IOT_WAKEUP_EVENT_REQ:
        iot->wake_mask = len >= 8 ? ldl_le_p(body + 4) : 0;
        break;
    case IOT_GET_VER_REQ:
        pstrcpy((char *)r + 4, 64, "ATBM6x41");
        break;
    case IOT_GET_SDK_VER_REQ:
        pstrcpy((char *)r + 4 + 64, 64, IOT_SDK_VERSION);
        break;
    case IOT_RSSI_REQ:
        stl_le_p(r + 4, -40);
        break;
    case IOT_CUSTOMER_REQ:
        if (c->rtos) {
            atbm_rtos_cmd(c, body, len, r, n);
        }
        break;
    case IOT_CHECK_ALIVE_REQ:
        if (n >= 8) {
            stl_le_p(r + 4, ALIVE_FROM_FW);
        }
        if (len >= 16) {
            iot->alive_period = ldl_le_p(body + 8);
            iot->alive_tmo = ldl_le_p(body + 12);
            iot->alive_missed = 0;
            if (iot->alive_period) {
                timer_mod(iot->alive, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                                      iot->alive_period * 1000);
            } else {
                timer_del(iot->alive);
            }
        }
        break;
    }
    atbm_core_send(c, cnf, r, n);
    return true;
}

void atbm_iot_reset(AtbmCore *c)
{
    AtbmIot *iot = &c->iot_state;

    timer_del(iot->scan);
    timer_del(iot->join);
    timer_del(iot->alive);
    atbm_iot_dhcp_stop(iot);
    iot->dhcp_xid = 0;
    iot->scanning = false;
    iot->connected = false;
    iot->ps_mode = 0;
    iot->asleep = false;
    iot->wake_mask = ~0u;
    iot->alive_period = 0;
    iot->in_prog = ATBM_IOT_INPUT_BUFS;
    iot->in_told = ATBM_IOT_INPUT_BUFS;
    iot->no_txcnf = false;
}

void atbm_iot_init(AtbmCore *c)
{
    c->iot_state.scan = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                     atbm_iot_scan_done, c);
    c->iot_state.join = timer_new_ms(QEMU_CLOCK_VIRTUAL, atbm_iot_joined, c);
    c->iot_state.alive = timer_new_ms(QEMU_CLOCK_VIRTUAL, atbm_iot_alive, c);
    c->iot_state.dhcp = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                     atbm_iot_dhcp_timeout, c);
}

void atbm_iot_finalize(AtbmCore *c)
{
    timer_free(c->iot_state.scan);
    timer_free(c->iot_state.join);
    timer_free(c->iot_state.alive);
    timer_free(c->iot_state.dhcp);
}

static int atbm_iot_post_load(void *opaque, int version_id)
{
    AtbmIot *iot = opaque;

    if (iot->ssid_len > sizeof(iot->ssid) || iot->key_len > sizeof(iot->key)) {
        return -EINVAL;
    }
    iot->wake_key[sizeof(iot->wake_key) - 1] = 0;
    return 0;
}

/*
 * The join and scan timers and the keep-alive carry their deadlines. A
 * host that was asleep stays so, and the wake mask it set holds.
 */
const VMStateDescription vmstate_atbm_iot = {
    .name = "atbm-iot",
    .version_id = 3,
    .minimum_version_id = 3,
    .post_load = atbm_iot_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(scan, AtbmIot),
        VMSTATE_TIMER_PTR(join, AtbmIot),
        VMSTATE_TIMER_PTR(alive, AtbmIot),
        VMSTATE_BOOL(scanning, AtbmIot),
        VMSTATE_BOOL(connected, AtbmIot),
        VMSTATE_UINT8_ARRAY(ssid, AtbmIot, 32),
        VMSTATE_UINT8(ssid_len, AtbmIot),
        VMSTATE_UINT8(keymgmt, AtbmIot),
        VMSTATE_UINT8(key_len, AtbmIot),
        VMSTATE_UINT8_ARRAY(key, AtbmIot, 64),
        VMSTATE_UINT8(ps_mode, AtbmIot),
        VMSTATE_BOOL(asleep, AtbmIot),
        VMSTATE_UINT32(wake_mask, AtbmIot),
        VMSTATE_UINT32(alive_period, AtbmIot),
        VMSTATE_UINT32(alive_tmo, AtbmIot),
        VMSTATE_UINT32(alive_missed, AtbmIot),
        VMSTATE_BUFFER_UNSAFE(wake_key, AtbmIot, 0, 64),
        VMSTATE_UINT32(in_prog, AtbmIot),
        VMSTATE_UINT32(in_told, AtbmIot),
        VMSTATE_BOOL(no_txcnf, AtbmIot),
        VMSTATE_TIMER_PTR(dhcp, AtbmIot),
        VMSTATE_UINT8(dhcp_state, AtbmIot),
        VMSTATE_UINT8(dhcp_tries, AtbmIot),
        VMSTATE_UINT32(dhcp_xid, AtbmIot),
        VMSTATE_UINT8_ARRAY(dhcp_server, AtbmIot, 4),
        VMSTATE_UINT8_ARRAY(ip, AtbmIot, 4),
        VMSTATE_UINT8_ARRAY(mask, AtbmIot, 4),
        VMSTATE_UINT8_ARRAY(gw, AtbmIot, 4),
        VMSTATE_UINT8_2DARRAY(dns, AtbmIot, 2, 4),
        VMSTATE_END_OF_LIST()
    },
};
