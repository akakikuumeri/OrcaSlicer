get_filename_component(_TEST_NAME ${CMAKE_CURRENT_LIST_DIR} NAME)

add_executable(extrusion_preview_render
    extrusion_preview_render.cpp
)
target_link_libraries(extrusion_preview_render PRIVATE
    libslic3r_gui libvgcode glad glfw OpenGL::GL PNG::PNG
)
if (WIN32)
    target_link_libraries(extrusion_preview_render PRIVATE
        ${CMAKE_PREFIX_PATH}/lib/libgmp-10.lib
        ${CMAKE_PREFIX_PATH}/lib/libmpfr-4.lib
    )
endif()
target_include_directories(extrusion_preview_render PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_compile_definitions(extrusion_preview_render PRIVATE
    VGCODE_BENCHY_GCODE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/3DBenchy_PETG_52m30s_orca.gcode"
)
set_property(TARGET extrusion_preview_render PROPERTY FOLDER "tests")

# Real sliced geometry, representative app settings, and layer-slider states.
# The executable throws on GL/render/PNG failure; the generated images stay in
# the build tree for visual inspection instead of dirtying the source checkout.
add_test(NAME extrusion_preview_benchy_scenes
    COMMAND $<TARGET_FILE:extrusion_preview_render> --benchy-scenes "${CMAKE_CURRENT_BINARY_DIR}/benchy-scenes"
)
set_tests_properties(extrusion_preview_benchy_scenes PROPERTIES
    LABELS "libvgcode;render"
    TIMEOUT 180
)

add_test(NAME extrusion_preview_tight_proxy_equivalence
    COMMAND $<TARGET_FILE:extrusion_preview_render> --tight-proxy-equivalence
)
set_tests_properties(extrusion_preview_tight_proxy_equivalence PROPERTIES
    LABELS "libvgcode;render"
    TIMEOUT 60
)

add_test(NAME extrusion_preview_chunk_debug_inspector
    COMMAND $<TARGET_FILE:extrusion_preview_render> --chunk-debug-inspector
)
set_tests_properties(extrusion_preview_chunk_debug_inspector PROPERTIES
    LABELS "libvgcode;render"
    TIMEOUT 60
)

add_test(NAME extrusion_preview_collinear_render_coalescing
    COMMAND $<TARGET_FILE:extrusion_preview_render> --collinear-render-coalescing
)
set_tests_properties(extrusion_preview_collinear_render_coalescing PROPERTIES
    LABELS "libvgcode;render"
    TIMEOUT 60
)

add_test(NAME extrusion_preview_inner_core_depth_equivalence
    COMMAND $<TARGET_FILE:extrusion_preview_render> --inner-core-depth-equivalence
)
set_tests_properties(extrusion_preview_inner_core_depth_equivalence PROPERTIES
    LABELS "libvgcode;render"
    TIMEOUT 60
)

add_test(NAME extrusion_preview_progressive_equivalence
    COMMAND $<TARGET_FILE:extrusion_preview_render> --progressive-equivalence
)
set_tests_properties(extrusion_preview_progressive_equivalence PROPERTIES
    LABELS "libvgcode;render"
    TIMEOUT 60
)

add_test(NAME extrusion_preview_retract_marker_scene
    COMMAND $<TARGET_FILE:extrusion_preview_render> --retract-marker-scene "${CMAKE_CURRENT_BINARY_DIR}/retract-marker-scene.png"
)
set_tests_properties(extrusion_preview_retract_marker_scene PROPERTIES
    LABELS "libvgcode;render"
    TIMEOUT 60
)

add_executable(${_TEST_NAME}_tests
    ${_TEST_NAME}_tests.cpp
)
target_link_libraries(${_TEST_NAME}_tests PRIVATE libvgcode glad glfw OpenGL::GL PNG::PNG Catch2::Catch2WithMain test_common)
target_include_directories(${_TEST_NAME}_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET ${_TEST_NAME}_tests PROPERTY FOLDER "tests")

if (MSVC)
    target_compile_definitions(${_TEST_NAME}_tests PRIVATE DO_NOT_USE_WMAIN)
endif()

orcaslicer_copy_test_dlls()
orcaslicer_discover_tests(${_TEST_NAME}_tests)
