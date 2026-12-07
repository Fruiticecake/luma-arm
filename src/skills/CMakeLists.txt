add_library(luma_skills STATIC
    pick_place_skill.cpp
    reading_assist_sm.cpp
    reading_assist_skill.cpp
    post_reading_curiosity_skill.cpp
    skill_registry.cpp
)

add_library(luma::skills ALIAS luma_skills)

target_include_directories(luma_skills PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(luma_skills
    PUBLIC
        luma::core
        luma::safety
        luma::algo
    PRIVATE
        luma_compile_options
)
