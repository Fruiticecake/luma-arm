add_library(luma_app STATIC
    inproc_app.cpp
)

add_library(luma::app ALIAS luma_app)

target_include_directories(luma_app PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_app
    PUBLIC
        luma::core
        luma::safety
        luma::algo
        luma::perception
        luma::cognition
        luma::skills
        Threads::Threads
    PRIVATE
        luma_compile_options
)
