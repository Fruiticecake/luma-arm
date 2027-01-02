cmake_minimum_required(VERSION 3.16)
project(luma VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(LUMA_BUILD_TESTS "Build unit tests" ON)
option(LUMA_BUILD_TOOLS "Build hardware probe tools" ON)
option(LUMA_BUILD_DAEMONS "Build V2 four-process daemon executables" ON)
option(LUMA_ENABLE_ASAN "Enable AddressSanitizer + UndefinedBehaviorSanitizer" OFF)
option(LUMA_ENABLE_TSAN "Enable ThreadSanitizer" OFF)
option(LUMA_ENABLE_RKNPU "Build RK3588 RKNPU C++ vision detector" OFF)
option(LUMA_ENABLE_ALSA "Build Linux ALSA audio backend and TTS probe" OFF)
option(LUMA_ENABLE_SHERPA_ONNX "Enable offline sherpa-onnx C API TTS/KWS" OFF)
option(LUMA_ENABLE_ZENOH "Enable optional Zenoh C++17 cross-machine transport bridge" OFF)
option(LUMA_ENABLE_AEC3 "Enable optional Sonora WebRTC AEC3 FFI engine" OFF)
set(LUMA_SONORA_FFI_DIR "" CACHE PATH "Root directory of sonora-ffi install (include/ and lib/)")
set(LUMA_RKNN_INCLUDE_DIR "" CACHE PATH "Directory containing rknn_api.h")
set(LUMA_SHERPA_ONNX_DIR "" CACHE PATH "Root directory of sherpa-onnx shared install (include/ and lib/)")

if(LUMA_ENABLE_ASAN AND LUMA_ENABLE_TSAN)
    message(FATAL_ERROR "LUMA_ENABLE_ASAN and LUMA_ENABLE_TSAN cannot be enabled simultaneously.")
endif()

find_package(Threads REQUIRED)

add_library(luma_compile_options INTERFACE)
target_compile_options(luma_compile_options INTERFACE
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wconversion
)

if(LUMA_ENABLE_ASAN)
    target_compile_options(luma_compile_options INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(luma_compile_options INTERFACE -fsanitize=address,undefined)
elseif(LUMA_ENABLE_TSAN)
    target_compile_options(luma_compile_options INTERFACE -fsanitize=thread -fno-omit-frame-pointer)
    target_link_options(luma_compile_options INTERFACE -fsanitize=thread)
endif()

if(LUMA_ENABLE_RKNPU)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)
    find_library(RKNNRT_LIB NAMES rknnrt PATHS /usr/lib /usr/lib/aarch64-linux-gnu REQUIRED)
    if(NOT LUMA_RKNN_INCLUDE_DIR)
        find_path(LUMA_RKNN_INCLUDE_DIR rknn_api.h PATHS /usr/include /usr/local/include)
    endif()
    if(NOT LUMA_RKNN_INCLUDE_DIR)
        message(FATAL_ERROR "LUMA_ENABLE_RKNPU=ON requires LUMA_RKNN_INCLUDE_DIR containing rknn_api.h")
    endif()
endif()

if(LUMA_ENABLE_ALSA)
    find_library(ASOUND_LIB NAMES asound REQUIRED)
    find_path(ALSA_INCLUDE_DIR alsa/asoundlib.h PATHS /usr/include /usr/local/include REQUIRED)
endif()

if(LUMA_ENABLE_SHERPA_ONNX)
    find_path(SHERPA_ONNX_INCLUDE_DIR sherpa-onnx/c-api/c-api.h
        PATHS ${LUMA_SHERPA_ONNX_DIR}/include /opt/luma/third_party/sherpa-onnx/include /usr/local/include
        REQUIRED
    )
    find_library(SHERPA_ONNX_C_API_LIB NAMES sherpa-onnx-c-api
        PATHS ${LUMA_SHERPA_ONNX_DIR}/lib /opt/luma/third_party/sherpa-onnx/lib /usr/local/lib
        REQUIRED
    )
    get_filename_component(SHERPA_ONNX_LIB_DIR "${SHERPA_ONNX_C_API_LIB}" DIRECTORY)
    set(CMAKE_BUILD_RPATH "${SHERPA_ONNX_LIB_DIR}")
endif()

if(LUMA_ENABLE_ZENOH)
    find_package(zenohc REQUIRED)
    find_package(zenohcxx REQUIRED)
endif()

if(LUMA_ENABLE_AEC3)
    find_path(SONORA_FFI_INCLUDE_DIR wap_audio_processing.h
        PATHS ${LUMA_SONORA_FFI_DIR}/include /opt/luma/third_party/sonora-ffi/include /usr/local/include
        REQUIRED
    )
    find_library(SONORA_FFI_LIB NAMES sonora_ffi
        PATHS ${LUMA_SONORA_FFI_DIR}/lib /opt/luma/third_party/sonora-ffi/lib /usr/local/lib
        REQUIRED
    )
endif()

# 严格无环 DAG：core -> safety / hal / algo / perception -> sim / execution / cognition -> skills -> app
add_subdirectory(src/core)
add_subdirectory(src/safety)
add_subdirectory(src/hal)
add_subdirectory(src/algo)
add_subdirectory(src/perception)
add_subdirectory(src/sim)
add_subdirectory(src/execution)
add_subdirectory(src/cognition)
add_subdirectory(src/skills)
add_subdirectory(src/app)

if(LUMA_BUILD_TOOLS)
    add_executable(luma_probe tools/luma_probe.cpp)
    target_link_libraries(luma_probe PRIVATE luma::execution luma_compile_options)

    add_executable(luma_move_demo tools/luma_move_demo.cpp)
    target_link_libraries(luma_move_demo PRIVATE luma::execution luma_compile_options)

    add_executable(luma_doa_demo tools/luma_doa_demo.cpp)
    target_link_libraries(luma_doa_demo PRIVATE
        luma::perception
        luma::algo
        luma::execution
        luma_compile_options
    )

    add_executable(luma_v4_bridge tools/luma_v4_bridge.cpp)
    target_link_libraries(luma_v4_bridge PRIVATE
        luma::app
        luma::sim
        luma::execution
        luma_compile_options
    )
    if(LUMA_ENABLE_RKNPU)
        target_link_libraries(luma_v4_bridge PRIVATE luma::perception_rknn)
        target_include_directories(luma_v4_bridge SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
        target_compile_definitions(luma_v4_bridge PRIVATE LUMA_ENABLE_RKNPU=1)
    endif()

    if(LUMA_ENABLE_ALSA)
        add_executable(luma_tts_probe tools/luma_tts_probe.cpp)
        target_link_libraries(luma_tts_probe PRIVATE luma::execution luma_compile_options)

        add_executable(luma_kws_probe tools/luma_kws_probe.cpp)
        target_link_libraries(luma_kws_probe PRIVATE luma::perception luma::execution luma_compile_options)
    endif()

    if(LUMA_ENABLE_RKNPU)
        add_executable(luma_vision_probe tools/luma_vision_probe.cpp)
        target_link_libraries(luma_vision_probe PRIVATE luma::perception_rknn luma_compile_options)

        add_executable(luma_servo_demo tools/luma_servo_demo.cpp)
        target_link_libraries(luma_servo_demo PRIVATE
            luma::perception_rknn
            luma::algo
            luma::execution
            luma_compile_options
        )

        add_executable(luma_brain_demo tools/luma_brain_demo.cpp)
        target_link_libraries(luma_brain_demo PRIVATE
            luma::app
            luma::perception_rknn
            luma::execution
            luma_compile_options
        )

        add_executable(luma_pick_demo tools/luma_pick_demo.cpp)
        target_link_libraries(luma_pick_demo PRIVATE
            luma::skills
            luma::perception_rknn
            luma::execution
            luma_compile_options
        )
    endif()
endif()

if(LUMA_BUILD_DAEMONS)
    add_executable(luma-motiond daemons/luma_motiond.cpp)
    target_link_libraries(luma-motiond PRIVATE luma::app luma_compile_options)

    add_executable(luma-braind daemons/luma_braind.cpp)
    target_link_libraries(luma-braind PRIVATE luma::app luma_compile_options)

    add_executable(luma-visiond daemons/luma_visiond.cpp)
    target_link_libraries(luma-visiond PRIVATE luma::app luma_compile_options)

    add_executable(luma-audiod daemons/luma_audiod.cpp)
    target_link_libraries(luma-audiod PRIVATE luma::app luma_compile_options)
endif()

if(LUMA_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
