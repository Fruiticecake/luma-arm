add_library(luma_perception STATIC
    scene_builder.cpp
)

add_library(luma::perception ALIAS luma_perception)

target_include_directories(luma_perception PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_perception
    PUBLIC
        luma::core
    PRIVATE
        luma_compile_options
)

if(LUMA_ENABLE_RKNPU)
    add_library(luma_perception_rknn STATIC
        rknn_yolov5_detector.cpp
        mjpeg_stream_server.cpp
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
            ${OpenCV_LIBS}
            ${RKNNRT_LIB}
        PRIVATE
            Threads::Threads
            luma_compile_options
    )
endif()
