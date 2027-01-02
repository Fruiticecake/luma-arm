add_library(luma_sim STATIC
    sim_desk_world.cpp
)

add_library(luma::sim ALIAS luma_sim)

target_include_directories(luma_sim PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_sim
    PUBLIC
        luma::core
        luma::safety
        luma::algo
        luma::perception
    PRIVATE
        luma_compile_options
)

if(NOT OpenCV_FOUND)
    find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs)
endif()

if(OpenCV_FOUND)
    target_compile_definitions(luma_sim PUBLIC LUMA_SIM_HAS_OPENCV=1)
    target_include_directories(luma_sim SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(luma_sim PUBLIC ${OpenCV_LIBS})
endif()
