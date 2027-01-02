add_library(luma_perception STATIC
    aec_engine.cpp
    scene_builder.cpp
    kws_engine.cpp
    linggou_doa_protocol.cpp
    linggou_doa_source.cpp
    sim_near_end_injector.cpp
)

if(LUMA_ENABLE_AEC3)
    target_compile_definitions(luma_perception PUBLIC LUMA_HAS_SONORA_AEC3=1)
    target_include_directories(luma_perception PRIVATE ${SONORA_FFI_INCLUDE_DIR})
    target_link_libraries(luma_perception PUBLIC ${SONORA_FFI_LIB})
endif()

if(LUMA_ENABLE_SHERPA_ONNX)
    target_sources(luma_perception PRIVATE sherpa_kws_engine.cpp)
    target_compile_definitions(luma_perception PUBLIC LUMA_HAS_SHERPA_ONNX=1)
    target_include_directories(luma_perception PRIVATE ${SHERPA_ONNX_INCLUDE_DIR})
    target_link_libraries(luma_perception PUBLIC ${SHERPA_ONNX_C_API_LIB})
endif()

add_library(luma::perception ALIAS luma_perception)

target_include_directories(luma_perception PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_perception
    PUBLIC
        luma::core
        luma::hal
    PRIVATE
        Threads::Threads
        luma_compile_options
)

if(LUMA_ENABLE_RKNPU)
    add_library(luma_perception_rknn STATIC
        rknn_yolov5_detector.cpp
        mjpeg_stream_server.cpp
        desk_bottle_detector.cpp
    )

    add_library(luma::perception_rknn ALIAS luma_perception_rknn)

    target_include_directories(luma_perception_rknn PUBLIC
        ${PROJECT_SOURCE_DIR}/include
    )
    target_include_directories(luma_perception_rknn SYSTEM PRIVATE
        ${OpenCV_INCLUDE_DIRS}
        ${LUMA_RKNN_INCLUDE_DIR}
    )

    target_link_libraries(luma_perception_rknn
        PUBLIC
            luma::perception
            luma::algo
            ${OpenCV_LIBS}
            ${RKNNRT_LIB}
        PRIVATE
            Threads::Threads
            luma_compile_options
    )
endif()
