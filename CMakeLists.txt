cmake_minimum_required(VERSION 3.22)
project(omnidirectional_projection LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(AVCODEC REQUIRED libavcodec)
pkg_check_modules(AVFORMAT REQUIRED libavformat)
pkg_check_modules(AVUTIL REQUIRED libavutil)
pkg_check_modules(SWSCALE REQUIRED libswscale)
pkg_check_modules(LIBVA REQUIRED libva)

add_library(omni_core STATIC
  src/core/log.cpp
  src/core/frame_pool.cpp
  src/core/stage_timer.cpp
)
target_include_directories(omni_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

add_library(omni_geometry STATIC
  src/geometry/equidistant_model.cpp
  src/geometry/fisheye_camera.cpp
  src/geometry/equirectangular_camera.cpp
)
target_include_directories(omni_geometry PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_geometry PUBLIC Eigen3::Eigen ${OpenCV_LIBS})

add_library(omni_project STATIC
  src/project/map_builder.cpp
  src/project/distortion_map.cpp
  src/project/erp_projector.cpp
)
target_include_directories(omni_project PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_project PUBLIC Eigen3::Eigen omni_geometry ${OpenCV_LIBS} omni_core)

add_library(omni_source STATIC
  src/source/file_source.cpp
  src/source/camera_source.cpp
)
target_include_directories(omni_source PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_source PUBLIC omni_core
  ${AVFORMAT_LIBRARIES} ${AVCODEC_LIBRARIES} ${AVUTIL_LIBRARIES})
target_include_directories(omni_source PUBLIC ${AVFORMAT_INCLUDE_DIRS} ${AVCODEC_INCLUDE_DIRS} ${AVUTIL_INCLUDE_DIRS})
target_include_directories(omni_source PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/insta360_sdk/include)
target_link_directories(omni_source PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/insta360_sdk/lib)
target_link_libraries(omni_source PUBLIC CameraSDK)

add_library(omni_decode STATIC
  src/decode/ffmpeg_decoder.cpp
)
target_include_directories(omni_decode PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_decode PUBLIC omni_core
  ${AVCODEC_LIBRARIES} ${AVUTIL_LIBRARIES} ${SWSCALE_LIBRARIES} ${LIBVA_LIBRARIES})
target_include_directories(omni_decode PUBLIC ${AVCODEC_INCLUDE_DIRS} ${AVUTIL_INCLUDE_DIRS} ${SWSCALE_INCLUDE_DIRS} ${LIBVA_INCLUDE_DIRS})

add_library(omni_app STATIC
  src/app/config.cpp
  src/app/pipeline.cpp
)
target_include_directories(omni_app PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_app PUBLIC omni_project omni_source omni_decode yaml-cpp)

find_package(glfw3 3.3 REQUIRED)
find_package(OpenGL REQUIRED)

set(IMGUI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/imgui)
add_library(imgui STATIC
  ${IMGUI_DIR}/imgui.cpp
  ${IMGUI_DIR}/imgui_draw.cpp
  ${IMGUI_DIR}/imgui_tables.cpp
  ${IMGUI_DIR}/imgui_widgets.cpp
  ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
  ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(imgui PUBLIC ${IMGUI_DIR} ${IMGUI_DIR}/backends)
target_link_libraries(imgui PUBLIC glfw OpenGL::GL)

add_library(omni_ui STATIC
  src/ui/app.cpp
  src/ui/stats_panel.cpp
  src/ui/view_panel.cpp
)
target_link_libraries(omni_ui PUBLIC omni_app imgui glfw OpenGL::GL)

add_executable(omnidirectional_projection src/app/main.cpp)
target_link_libraries(omnidirectional_projection PRIVATE omni_ui)

enable_testing()
add_subdirectory(tests)
