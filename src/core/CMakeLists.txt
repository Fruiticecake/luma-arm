add_library(luma_core STATIC
    types.cpp
    inproc_event_bus.cpp
    uds_protocol.cpp
    uds_message_bus.cpp
    shm_frame_pool.cpp
    transport_bridge.cpp
    tcp_json_bridge.cpp
    board_discovery.cpp
)

add_library(luma::core ALIAS luma_core)

target_include_directories(luma_core PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_core
    PUBLIC
        Threads::Threads
    PRIVATE
        rt
        luma_compile_options
)

if(LUMA_ENABLE_ZENOH)
    target_sources(luma_core PRIVATE zenoh_transport_bridge.cpp)
    target_compile_definitions(luma_core PUBLIC LUMA_HAS_ZENOH=1)
    target_link_libraries(luma_core PUBLIC zenohcxx::zenohc)
endif()
