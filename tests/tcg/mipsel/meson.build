tests = []

# Multi arch tests
tests += tcg_tests['multiarch-linux-user']['tests']

tests_dsp = [
  'test_dsp_acc.c',
  'test_dsp_arith.c',
  'test_dsp_cmp.c',
  'test_dsp_ctrl.c',
  'test_dsp_dot.c',
  'test_dsp_mul.c',
  'test_dsp_pack.c',
  'test_dsp_shift.c',
]

foreach src: tests_dsp
  tests += {
    src: {
      'cflags': ['-EL', '-mabi=32', '-march=mips32r2', '-mgp32', '-mdsp', '-mdspr2',
                 '-Wno-unused-but-set-variable', '-Wno-unused-variable'],
      'qemu_args': ['-cpu', '74Kf'],
      'protocol': 'tap',
    }
  }
endforeach

# One binary checks the FPU NaN and FS handling of both Ingenic XBurst cores
tests += {
  'test_xburst_fpu.c': {
    'test_name': 'test_xburst2_fpu',
    'cflags': ['-EL', '-mabi=32', '-march=mips32r2', '-mfp32'],
    'qemu_args': ['-cpu', 'XBurst2'],
  }
}
tests += {
  'test_xburst_fpu.c': {
    'test_name': 'test_xburst1_fpu',
    'qemu_args': ['-cpu', 'XBurstR2'],
  }
}

tests += {
  'test_xburst_fcsr.c': {
    'test_name': 'test_xburst1_fcsr',
    'cflags': ['-EL', '-mabi=32', '-march=mips32r2', '-mfp32'],
    'qemu_args': ['-cpu', 'XBurstR2'],
  }
}

tests += {
  'test_xburst_fcsrmodes.c': {
    'test_name': 'test_xburst1_fcsrmodes',
    'cflags': ['-EL', '-mabi=32', '-march=mips32r2', '-mfp32'],
    'qemu_args': ['-cpu', 'XBurstR2'],
  }
}

# COP1X multiply-add is fused on XBurst1 only
tests += {
  'test_xburst_madd.c': {
    'exe_name': 'test_xburst1_madd',
    'cflags': ['-EL', '-mabi=32', '-march=mips32r2', '-mfp32', '-DFUSED=1'],
    'qemu_args': ['-cpu', 'XBurstR2'],
  }
}
tests += {
  'test_xburst_madd.c': {
    'exe_name': 'test_74kf_madd',
    'cflags': ['-EL', '-mabi=32', '-march=mips32r2', '-mfp32', '-DNO_PS'],
    'qemu_args': ['-cpu', '74Kf'],
  }
}

if 'qemu-mipsel' in emulators
  tcg_tests += {
    'mipsel-linux-user': {
      'cc': 'mipsel-linux-gnu-gcc',
      'cc_dockerfile': 'debian-all-test-cross',
      'folder': 'mipsel',
      'gdb_arch': 'mipsel',
      'qemu': emulators['qemu-mipsel'],
      'tests': tests,
    }
  }
endif

tests = []

foreach src: tests_mips_msa_groups
  tests += {
    src: {
      'cflags': ['-mabi=32', '-march=mips32r5', '-mmsa', '-mno-odd-spreg',
                 '-mfp64', '-mnan=2008'],
      'qemu_args': ['-cpu', 'P5600'],
      'protocol': 'tap',
    }
  }
endforeach

if 'qemu-mipsel' in emulators
  tcg_tests += {
    'mips32r5el-linux-user': {
      'cc': 'mips32r5el-buildroot-linux-gnu-gcc',
      'cc_dockerfile': 'debian-all-test-cross',
      'folder': 'mipsel',
      'gdb_arch': 'mipsel',
      'qemu': emulators['qemu-mipsel'],
      'tests': tests,
    }
  }
endif

tests = []

tests_mips32r6 = [
  'test_mips32r6_bitops.c',
  'test_mips32r6_branch.c',
  'test_mips32r6_logic.c',
  'test_mips32r6_multiply.c',
  'test_mips32r6_pcrel.c',
  'test_mips32r6_shift.c',
]

foreach src: tests_mips32r6
  tests += {
    src: {
      'cflags': ['-mabi=32', '-march=mips32r6'],
      'qemu_args': ['-cpu', 'mips32r6-generic'],
      'protocol': 'tap',
    }
  }
endforeach

if 'qemu-mipsel' in emulators
  tcg_tests += {
    'mips32r6el-linux-user': {
      'cc': 'mipsisa32r6el-linux-gnu-gcc',
      'cc_dockerfile': 'debian-all-test-cross',
      'folder': 'mipsel',
      'gdb_arch': 'mipsel',
      'qemu': emulators['qemu-mipsel'],
      'tests': tests,
    }
  }
endif
