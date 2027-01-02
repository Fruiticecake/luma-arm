add_library(luma_hal STATIC
    audio_device.cpp
    i2c_bus_lock.cpp
    lcus_relay_light.cpp
    posix_serial_transport.cpp
    tcp_transport.cpp
)

if(LUMA_ENABLE_ALSA)
    target_sources(luma_hal PRIVATE alsa_audio_device.cpp)
    target_compile_definitions(luma_hal PUBLIC LUMA_HAS_ALSA=1)
    target_link_libraries(luma_hal PUBLIC ${ASOUND_LIB})
    if(ALSA_INCLUDE_DIR)
        target_include_directories(luma_hal PRIVATE ${ALSA_INCLUDE_DIR})
    endif()
endif()

add_library(luma::hal ALIAS luma_hal)

target_include_directories(luma_hal PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_hal
    PUBLIC
        luma::core
        luma::safety
    PRIVATE
        luma_compile_options
)
