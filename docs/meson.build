# API reference from the headers' comments: ninja docs/reference.
# 1.18: the page layout and C++20 concept fixes need a recent one.
doxygen = find_program('doxygen', version: '>=1.18', required: false)
if doxygen.found()
    doxyfile = configure_file(
        input: 'doxygen/Doxyfile.in',
        output: 'Doxyfile',
        configuration: {
            'PROJECT_NAME': meson.project_name(),
            'PROJECT_VERSION': meson.project_version(),
            'SOURCE_ROOT': meson.project_source_root(),
            'BUILD_ROOT': meson.project_build_root(),
            'HAL_DOXYGEN_DIR': meson.project_source_root() / 'subprojects/hal/docs/doxygen',
            'OUTPUT_DIR': meson.current_build_dir(),
        },
    )

    api_target = custom_target(
        'reference',
        command: [doxygen, '@INPUT@'],
        input: doxyfile,
        output: 'reference',
        # It finds the headers itself, so ninja cannot tell when they change.
        build_always_stale: true,
    )
else
    message('doxygen 1.18 or newer not found, skipping api documentation build')
endif

run_target('docs', command: ['echo', 'Built docs'], depends: doxygen.found() ? [api_target] : [])
