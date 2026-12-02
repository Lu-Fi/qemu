/*
 * Byte input for chardevs from JavaScript on Emscripten hosts.
 *
 * poll() does not work on the QEMU main thread under Emscripten, so a
 * chardev cannot wait on an input fd. The embedder instead writes the
 * id of any chardev (for example one made with
 * "-chardev file,id=uart0,path=/dev/uartout") into
 * qemu_wasm_chr_idbuf(), the bytes into qemu_wasm_chr_inbuf(), and calls
 * qemu_wasm_chr_input(). The bytes reach the chardev's front end as if
 * the backend had read them, from a bottom half of the main loop.
 *
 * The caller must not take the BQL: it runs on the runtime's main thread,
 * which the vCPU thread needs for its proxied file writes (the console)
 * while it holds the BQL. Waiting for the BQL there is a deadlock that
 * only ends when the runtime's own wait gives up after seconds, long
 * enough for the guest to report a soft lockup.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "qemu/thread.h"
#include "qemu/cutils.h"
#include "chardev/char.h"
#include <emscripten.h>

static uint8_t input_buf[4096];
static char id_buf[64];

typedef struct WasmChrInput {
    char id[64];
    uint8_t *data;
    int len;
    int done;
    QSIMPLEQ_ENTRY(WasmChrInput) next;
} WasmChrInput;

/* @lock is never held across anything that takes the BQL */
static QemuMutex lock;
static QSIMPLEQ_HEAD(, WasmChrInput) queue = QSIMPLEQ_HEAD_INITIALIZER(queue);
static int queued;
static QEMUBH *drain_bh;
static QEMUTimer *retry_timer;
static pthread_once_t once = PTHREAD_ONCE_INIT;

#define QUEUE_MAX 65536
#define RETRY_MS 5

/* The chardev id is passed through a static buffer, like the data. */
EMSCRIPTEN_KEEPALIVE char *qemu_wasm_chr_idbuf(void)
{
    return id_buf;
}

EMSCRIPTEN_KEEPALIVE uint8_t *qemu_wasm_chr_inbuf(void)
{
    return input_buf;
}

/* Main loop thread, BQL held: hand queued bytes to the front ends */
static void drain(void *opaque)
{
    bool left = false;

    for (;;) {
        WasmChrInput *in;
        Chardev *chr;

        qemu_mutex_lock(&lock);
        in = QSIMPLEQ_FIRST(&queue);
        qemu_mutex_unlock(&lock);
        if (!in) {
            break;
        }
        chr = qemu_chr_find(in->id);
        while (chr && in->done < in->len) {
            int room = MIN(qemu_chr_be_can_write(chr), in->len - in->done);

            if (room <= 0) {
                break;
            }
            qemu_chr_be_write(chr, in->data + in->done, room);
            in->done += room;
        }
        if (chr && in->done < in->len) {
            left = true;
            break;
        }
        qemu_mutex_lock(&lock);
        QSIMPLEQ_REMOVE_HEAD(&queue, next);
        queued -= in->len;
        qemu_mutex_unlock(&lock);
        g_free(in->data);
        g_free(in);
    }
    if (left) {
        timer_mod(retry_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) +
                  RETRY_MS);
    }
}

static void retry_cb(void *opaque)
{
    drain(opaque);
}

static void chr_wasm_init_once(void)
{
    qemu_mutex_init(&lock);
    drain_bh = qemu_bh_new(drain, NULL);
    retry_timer = timer_new_ms(QEMU_CLOCK_REALTIME, retry_cb, NULL);
}

/* Queue up to @len bytes of the input buffer; returns the number taken. */
EMSCRIPTEN_KEEPALIVE int qemu_wasm_chr_input(int len)
{
    WasmChrInput *in;

    pthread_once(&once, chr_wasm_init_once);
    len = MIN(len, (int)sizeof(input_buf));
    qemu_mutex_lock(&lock);
    len = MIN(len, QUEUE_MAX - queued);
    if (len <= 0) {
        qemu_mutex_unlock(&lock);
        return 0;
    }
    in = g_new0(WasmChrInput, 1);
    pstrcpy(in->id, sizeof(in->id), id_buf);
    in->data = g_memdup2(input_buf, len);
    in->len = len;
    QSIMPLEQ_INSERT_TAIL(&queue, in, next);
    queued += len;
    qemu_mutex_unlock(&lock);
    qemu_bh_schedule(drain_bh);
    return len;
}
