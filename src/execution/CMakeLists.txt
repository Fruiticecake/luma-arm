add_library(luma_execution STATIC
    nexarm_protocol.cpp
    nexarm_driver.cpp
    tts_engine.cpp
)

if(LUMA_ENABLE_SHERPA_ONNX)
    target_sources(luma_execution PRIVATE sherpa_tts_engine.cpp)
    target_compile_definitions(luma_execution PUBLIC LUMA_HAS_SHERPA_ONNX=1)
    target_include_directories(luma_execution PRIVATE ${SHERPA_ONNX_INCLUDE_DIR})
    target_link_libraries(luma_execution PUBLIC ${SHERPA_ONNX_C_API_LIB})
endif()

add_library(luma::execution ALIAS luma_execution)

target_include_directories(luma_execution PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_execution
    PUBLIC
        luma::core
        luma::safety
        luma::hal
    PRIVATE
        luma_compile_options
)
