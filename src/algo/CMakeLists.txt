add_library(luma_algo STATIC
    debouncer.cpp
    desk_obstacle_grid.cpp
    doa_yaw_mapper.cpp
    global_hand_eye.cpp
    homography_mapper.cpp
    visual_servo.cpp
)

add_library(luma::algo ALIAS luma_algo)

target_include_directories(luma_algo PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_algo
    PUBLIC
        luma::core
    PRIVATE
        luma_compile_options
)
