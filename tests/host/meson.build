# The drivers of the configured chip on mock registers (mock.hpp, force-included
# before every groov header), built with the native compiler.
if add_languages('cpp', native: true, required: false)
  ut_dep = subproject('ut').get_variable('boostut_dep')
  names = [
    'analog', 'buses', 'capture', 'clocks', 'dma', 'gpio', 'multicore', 'pio', 'rtc', 'usb',
    'usb_host',
  ]
  if chip == 'rp2350'
    names += 'hstx'
  endif
  foreach name : names
    test(name, executable(name + '_test', name + '_test.cpp',
      dependencies: [headers_dep, ut_dep],
      cpp_args: [
        '-include', meson.current_source_dir() / 'mock.hpp',
        '-USIMULATE_FREESTANDING',
        '-Wno-missing-braces',
        '-U_GLIBCXX_ASSERTIONS',
      ] + meson.get_compiler('cpp', native: true).get_supported_arguments(
        '-Wno-subobject-linkage', '-Wno-unused-template',
      ),
      override_options: ['b_lto=false', 'cpp_std=c++23'],
      native: true,
    ))
  endforeach
endif
