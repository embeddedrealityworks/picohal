project('picohal', 'cpp',
  version: '0.1.0',
  default_options: [
    'cpp_std=c++23',
    'cpp_eh=none',
    'cpp_rtti=false',
    'optimization=s',
  ],
  meson_version: '>=1.12',
)

hal_dep = subproject('hal').get_variable('hal_dep')
groov_dep = subproject('generic-register-operation-optimizer').get_variable('groov_dep')
python3 = find_program('python3')

# Settings come from [properties] in a cross file, all named pico_* (README.md).
chip = meson.get_external_property('pico_mcu', 'none').to_lower()
chips = {
  'rp2040': {'ram_kb': 264, 'sys_hz': 125000000, 'boot2_size': 256},
  'rp2350': {'ram_kb': 520, 'sys_hz': 150000000, 'boot2_size': 0},
}
if chip not in chips
  error('Set pico_mcu in a cross file\'s [properties] to \'RP2040\' or \'RP2350\', not \'' + chip + '\'')
endif
flash_kb = meson.get_external_property('pico_flash_kb')

config = {
  'CHIP': chip,
  # The 80-pin RP2350B has 48.
  'PINS': meson.get_external_property('pico_gpios', 30),
  'XOSC_HZ': meson.get_external_property('pico_xosc_hz', 12000000),
  'SYS_HZ': meson.get_external_property('pico_sys_hz', chips[chip]['sys_hz']),
  'FLASH_KB': flash_kb,
}
subdir('include/pico')

ld_script = configure_file(
  input: 'linker/pico.ld.in',
  output: 'pico.ld',
  configuration: {
    'flash_kb': flash_kb,
    'ram_kb': chips[chip]['ram_kb'],
    'stack_size': meson.get_external_property('pico_stack_size', 2048),
    'boot2_size': chips[chip]['boot2_size'],
  },
)

inc = include_directories('include', 'chips' / chip / 'include')
picohal_uf2 = files('scripts/uf2.py')

args = [
  # conc/atomic.hpp includes this header at its end: Armv6-M's atomic policy.
  '-DATOMIC_CFG="pico/common/atomic.hpp"',
  # fmt (cib logging): its assert prints to stderr, which bare metal lacks;
  # startup.cpp defines a trapping fmt::assert_fail instead.
  '-DFMT_CUSTOM_ASSERT_FAIL', '-DFMT_OPTIMIZE_SIZE=2', '-DFMT_BUILTIN_TYPES=0',
  '-DFMT_THROW(x)=(static_cast<void>(sizeof((x))), __builtin_trap())',
]
headers_dep = declare_dependency(
  include_directories: inc,
  dependencies: [hal_dep, groov_dep],
  compile_args: args,
)

if meson.is_cross_build()
  src = files('src/flash_ram.cpp', 'src/startup.cpp', 'src/time.cpp')
  if chip == 'rp2040'
    cpp = meson.get_compiler('cpp')
    src += custom_target('boot2',
      input: ['scripts/boot2.py', 'src/boot2.S'],
      output: 'boot2.cpp',
      command: [python3, '@INPUT0@', '@INPUT1@', '@OUTPUT@', find_program('objcopy'),
        cpp.cmd_array(), get_option('cpp_args')],
    )
  else
    src += files('src/image_def.cpp')
  endif

  picohal_dep = declare_dependency(
    dependencies: headers_dep,
    # No PIC: flash_ram.cpp must not look addresses up in flash.
    link_with: static_library('picohal', src, dependencies: headers_dep, pic: false),
    # -n: no page alignment, so the ELF headers are not mapped into flash.
    link_args: ['-T' + ld_script.full_path(), '-Wl,-n'],
  )
endif

if not meson.is_subproject()
  test('svd2groov', python3, args: files('tests/svd2groov_test.py'))
  test('images', python3, args: files('tests/images_test.py'))
  if meson.is_cross_build()
    subdir('examples')
  endif
  subdir('docs')
  subdir('tests/host')
endif
