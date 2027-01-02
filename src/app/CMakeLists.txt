add_library(luma_app STATIC
    daemon_nodes.cpp
    embodied_tool_router.cpp
    inproc_app.cpp
    motion_watchdog.cpp
    v4_bridge_skill_runtime.cpp
)

add_library(luma::app ALIAS luma_app)

target_include_directories(luma_app PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_app
    PUBLIC
        luma::core
        luma::safety
        luma::hal
        luma::algo
        luma::perception
        luma::sim
        luma::execution
        luma::cognition
        luma::skills
        Threads::Threads
    PRIVATE
        luma_compile_options
)
