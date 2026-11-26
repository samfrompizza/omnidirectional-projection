find_package(GTest REQUIRED)

function(omni_add_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE omni_core GTest::gtest GTest::gtest_main)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

omni_add_test(test_log)
omni_add_test(test_frame_pool)
omni_add_test(test_ring_buffer)
omni_add_test(test_stage_timer)
omni_add_test(test_stitched_frame)

foreach(geom_test test_equidistant_model test_fisheye_camera
                   test_equirectangular_camera test_erp_convention
                   test_lens_params test_fisheye_model)
  add_executable(${geom_test} ${geom_test}.cpp)
  target_link_libraries(${geom_test} PRIVATE omni_geometry GTest::gtest GTest::gtest_main)
  add_test(NAME ${geom_test} COMMAND ${geom_test})
endforeach()

omni_add_test(test_stabilization)
target_link_libraries(test_stabilization PRIVATE omni_app)
omni_add_test(test_dynamic_erp)
target_link_libraries(test_dynamic_erp PRIVATE omni_app)

add_executable(test_file_source test_file_source.cpp)
target_link_libraries(test_file_source PRIVATE omni_source GTest::gtest GTest::gtest_main)
add_test(NAME test_file_source COMMAND test_file_source)

add_executable(test_ffmpeg_decoder test_ffmpeg_decoder.cpp)
target_link_libraries(test_ffmpeg_decoder PRIVATE omni_decode omni_source GTest::gtest GTest::gtest_main)
add_test(NAME test_ffmpeg_decoder COMMAND test_ffmpeg_decoder)

add_executable(test_map_builder test_map_builder.cpp)
target_link_libraries(test_map_builder PRIVATE omni_project GTest::gtest GTest::gtest_main)
add_test(NAME test_map_builder COMMAND test_map_builder)

add_executable(test_distortion_map test_distortion_map.cpp)
target_link_libraries(test_distortion_map PRIVATE omni_project GTest::gtest GTest::gtest_main)
add_test(NAME test_distortion_map COMMAND test_distortion_map)

add_executable(test_erp_projector test_erp_projector.cpp)
target_link_libraries(test_erp_projector PRIVATE omni_project omni_core GTest::gtest GTest::gtest_main)
add_test(NAME test_erp_projector COMMAND test_erp_projector)

add_executable(test_config test_config.cpp)
target_link_libraries(test_config PRIVATE omni_app GTest::gtest GTest::gtest_main)
add_test(NAME test_config COMMAND test_config)

add_executable(test_pipeline test_pipeline.cpp)
target_link_libraries(test_pipeline PRIVATE omni_app omni_decode omni_source omni_project GTest::gtest GTest::gtest_main)
add_test(NAME test_pipeline COMMAND test_pipeline)

omni_add_test(test_view_panel)
target_link_libraries(test_view_panel PRIVATE omni_ui)

omni_add_test(test_app_controls)
target_link_libraries(test_app_controls PRIVATE omni_ui)

omni_add_test(test_stats_panel)
target_link_libraries(test_stats_panel PRIVATE omni_ui)

foreach(name test_optical_geometry test_research_tools test_inspection_views)
 add_executable(${name} ${name}.cpp)
 target_link_libraries(${name} PRIVATE omni_app GTest::gtest GTest::gtest_main)
 add_test(NAME ${name} COMMAND ${name})
endforeach()
