add_library(luma_cognition STATIC
    model_provider.cpp
    cloud_vlm_provider.cpp
    agent_harness.cpp
)

add_library(luma::cognition ALIAS luma_cognition)

target_include_directories(luma_cognition PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_cognition
    PUBLIC
        luma::core
        luma::safety
        Threads::Threads
    PRIVATE
        luma_compile_options
)
