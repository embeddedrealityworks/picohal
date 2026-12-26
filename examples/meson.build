# Target programs, also a check that every driver builds and links.
examples = {
  'empty': 'empty.cpp',
  'blinky': 'blinky.cpp',
  'probe': 'probe.cpp',
}

foreach name, source : examples
  exe = executable(name, source, dependencies: picohal_dep, name_suffix: 'elf')
  bin = custom_target(name + '.bin',
    input: exe,
    output: name + '.bin',
    command: [find_program('objcopy'), '-O', 'binary', '@INPUT@', '@OUTPUT@'],
    build_by_default: true,
  )
  custom_target(name + '.uf2',
    input: bin,
    output: name + '.uf2',
    command: [python3, picohal_uf2, '@INPUT@', '@OUTPUT@'],
    build_by_default: true,
  )
endforeach
