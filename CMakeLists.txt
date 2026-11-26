cmake_minimum_required(VERSION 3.22)
project(omnidirectional_projection LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)
set(OMNI_SANITIZER "" CACHE STRING "Optional address or thread sanitizer")
if(OMNI_SANITIZER STREQUAL "address")
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
elseif(OMNI_SANITIZER STREQUAL "thread")
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
  add_link_options(-fsanitize=thread)
elseif(NOT OMNI_SANITIZER STREQUAL "")
  message(FATAL_ERROR "OMNI_SANITIZER must be address or thread")
endif()

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d aruco)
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
target_link_libraries(omni_core PUBLIC Eigen3::Eigen)

add_library(omni_geometry STATIC
  src/geometry/polynomial_model.cpp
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
  src/project/perspective_view.cpp
)
target_include_directories(omni_project PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_project PUBLIC Eigen3::Eigen omni_geometry ${OpenCV_LIBS} omni_core)

option(OMNI_WITH_CAMERA "Build the proprietary live camera backend" ON)
if(OMNI_WITH_CAMERA)
  set(OMNI_CAMERA_SOURCE src/source/camera_source.cpp)
else()
  set(OMNI_CAMERA_SOURCE src/source/camera_source_stub.cpp)
endif()
add_library(omni_source STATIC src/source/file_source.cpp src/source/media_stitcher_loader.cpp ${OMNI_CAMERA_SOURCE})
target_include_directories(omni_source PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_source PUBLIC omni_core
  ${AVFORMAT_LIBRARIES} ${AVCODEC_LIBRARIES} ${AVUTIL_LIBRARIES} ${OpenCV_LIBS} ${CMAKE_DL_LIBS})
target_include_directories(omni_source PUBLIC ${AVFORMAT_INCLUDE_DIRS} ${AVCODEC_INCLUDE_DIRS} ${AVUTIL_INCLUDE_DIRS})
if(OMNI_WITH_CAMERA)
target_include_directories(omni_source PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/insta360_sdk/include)
target_link_directories(omni_source PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/insta360_sdk/lib)
target_link_libraries(omni_source PUBLIC CameraSDK)
endif()

# Supply an unpacked MediaSDK root; proprietary libraries stay outside git.
# Load its bridge only on demand, avoiding vendor GPU dependencies in file mode.
set(OMNI_MEDIA_SDK_ROOT "" CACHE PATH "MediaSDK root containing include/ and lib/")
if(OMNI_WITH_CAMERA AND OMNI_MEDIA_SDK_ROOT)
  find_path(OMNI_MEDIA_INCLUDE ins_realtime_stitcher.h
    PATHS "${OMNI_MEDIA_SDK_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
  find_library(OMNI_MEDIA_LIBRARY MediaSDK
    PATHS "${OMNI_MEDIA_SDK_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)
  get_filename_component(OMNI_MEDIA_LIB_DIR "${OMNI_MEDIA_LIBRARY}" DIRECTORY)
  add_library(omni_media_stitcher MODULE src/source/media_stitcher.cpp)
  target_include_directories(omni_media_stitcher PRIVATE src "${OMNI_MEDIA_INCLUDE}"
    ${AVUTIL_INCLUDE_DIRS})
  target_link_libraries(omni_media_stitcher PRIVATE "${OMNI_MEDIA_LIBRARY}")
  set_target_properties(omni_media_stitcher PROPERTIES BUILD_RPATH "${OMNI_MEDIA_LIB_DIR}")
  target_compile_definitions(omni_source PRIVATE OMNI_MEDIA_MODULE="$<TARGET_FILE:omni_media_stitcher>")
  add_dependencies(omni_source omni_media_stitcher)
endif()

add_library(omni_decode STATIC
  src/decode/ffmpeg_decoder.cpp
)
target_include_directories(omni_decode PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_decode PUBLIC omni_core
  ${AVCODEC_LIBRARIES} ${AVUTIL_LIBRARIES} ${SWSCALE_LIBRARIES} ${LIBVA_LIBRARIES})
target_include_directories(omni_decode PUBLIC ${AVCODEC_INCLUDE_DIRS} ${AVUTIL_INCLUDE_DIRS} ${SWSCALE_INCLUDE_DIRS} ${LIBVA_INCLUDE_DIRS})

add_library(omni_fusion STATIC
  3rdparty/Fusion/FusionAhrs.c
  3rdparty/Fusion/FusionBias.c
  3rdparty/Fusion/FusionConvention.c
)
set_target_properties(omni_fusion PROPERTIES C_STANDARD 99)
target_include_directories(omni_fusion SYSTEM PUBLIC 3rdparty/Fusion)
# Shared opencv_video brings DNN/Protobuf into the process on Ubuntu 22.04,
# colliding with CameraSDK's exported private Protobuf. Pull only LK objects
# from the static archive; no DNN or vendor objects cross this boundary.
find_library(OMNI_OPENCV_VIDEO_ARCHIVE NAMES libopencv_video.a REQUIRED)
add_library(omni_opencv_lk STATIC IMPORTED)
set_target_properties(omni_opencv_lk PROPERTIES
  IMPORTED_LOCATION "${OMNI_OPENCV_VIDEO_ARCHIVE}"
  INTERFACE_LINK_LIBRARIES "opencv_calib3d;opencv_imgproc;opencv_core")
add_library(omni_stabilization STATIC
  src/stabilization/visual_rotation.cpp
  src/stabilization/stabilizer.cpp
)
target_include_directories(omni_stabilization PUBLIC src)
target_link_libraries(omni_stabilization PUBLIC omni_geometry omni_fusion omni_opencv_lk ${OpenCV_LIBS})

execute_process(COMMAND git rev-parse HEAD WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} OUTPUT_VARIABLE OMNI_GIT_REV OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
add_library(omni_app STATIC
  src/detect/aruco.cpp
  src/detect/dynamic_erp.cpp
  src/app/experiment.cpp
  src/app/video_file.cpp
  src/calibration/calibration.cpp
  src/app/config.cpp
  src/app/pipeline.cpp
)
file(GLOB_RECURSE OMNI_SOURCE_FILES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/src/*.hpp")
set(OMNI_SOURCE_DIGESTS "")
foreach(source IN LISTS OMNI_SOURCE_FILES)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source}")
  file(SHA256 "${source}" digest)
  file(RELATIVE_PATH relative "${CMAKE_CURRENT_SOURCE_DIR}" "${source}")
  string(APPEND OMNI_SOURCE_DIGESTS "${relative}:${digest}\n")
endforeach()
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt" OMNI_CMAKE_DIGEST)
string(SHA256 OMNI_SOURCE_SHA256 "${OMNI_SOURCE_DIGESTS}${OMNI_CMAKE_DIGEST}")
target_compile_definitions(omni_app PRIVATE OMNI_GIT_REVISION="${OMNI_GIT_REV}" OMNI_SOURCE_SHA256="${OMNI_SOURCE_SHA256}")
target_include_directories(omni_app PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_app PUBLIC omni_project omni_source omni_decode omni_stabilization yaml-cpp)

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
