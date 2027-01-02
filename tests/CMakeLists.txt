function(luma_add_test target source)
    add_executable(${target} ${source})
    target_include_directories(${target} PRIVATE ${PROJECT_SOURCE_DIR}/tests)
    target_link_libraries(${target} PRIVATE ${ARGN} luma_compile_options)
    add_test(NAME ${target} COMMAND ${target})
endfunction()

luma_add_test(test_types core/test_types.cpp luma::core)
luma_add_test(test_lcus_relay_light hal/test_lcus_relay_light.cpp luma::hal)
luma_add_test(test_ring_buffer core/test_ring_buffer.cpp luma::core)
luma_add_test(test_inproc_event_bus core/test_inproc_event_bus.cpp luma::core)
luma_add_test(test_uds_message_bus core/test_uds_message_bus.cpp luma::core)
luma_add_test(test_shm_frame_pool core/test_shm_frame_pool.cpp luma::core)
luma_add_test(test_udp_audio_protocol core/test_udp_audio_protocol.cpp luma::core)
luma_add_test(test_transport_bridge core/test_transport_bridge.cpp luma::core luma::safety)
luma_add_test(test_tcp_json_bridge core/test_tcp_json_bridge.cpp luma::core luma::safety luma::app)
luma_add_test(test_safety_guard safety/test_safety_guard.cpp luma::safety)
luma_add_test(test_night_guard safety/test_night_guard.cpp luma::safety luma::hal luma::app)
if(LUMA_BUILD_TOOLS)
    target_compile_definitions(test_night_guard PRIVATE
        LUMA_V4_BRIDGE_BIN="$<TARGET_FILE:luma_v4_bridge>"
        LUMA_MOVE_DEMO_BIN="$<TARGET_FILE:luma_move_demo>"
    )
    add_dependencies(test_night_guard luma_v4_bridge luma_move_demo)
endif()
if(LUMA_BUILD_DAEMONS)
    target_compile_definitions(test_night_guard PRIVATE
        LUMA_MOTIOND_BIN="$<TARGET_FILE:luma-motiond>"
        LUMA_AUDIOD_BIN="$<TARGET_FILE:luma-audiod>"
    )
    add_dependencies(test_night_guard luma-motiond luma-audiod)
endif()
luma_add_test(test_nexarm_protocol execution/test_nexarm_protocol.cpp luma::execution)
luma_add_test(test_async_tts_speaker execution/test_async_tts_speaker.cpp luma::execution)
luma_add_test(test_algo algo/test_algo.cpp luma::algo)
luma_add_test(test_desk_obstacle_grid algo/test_desk_obstacle_grid.cpp luma::algo luma::safety luma::skills)
luma_add_test(test_doa_yaw_mapper algo/test_doa_yaw_mapper.cpp luma::algo luma::safety)
luma_add_test(test_homography_mapper algo/test_homography_mapper.cpp luma::algo)
luma_add_test(test_scene_builder perception/test_scene_builder.cpp luma::perception)
luma_add_test(test_audio_front_end perception/test_audio_front_end.cpp luma::perception luma::execution)
luma_add_test(test_aec_and_jitter_buffer perception/test_aec_and_jitter_buffer.cpp luma::perception)
luma_add_test(test_jitter_buffer_plc perception/test_jitter_buffer_plc.cpp luma::perception)
luma_add_test(test_aec_doubletalk_soak perception/test_aec_doubletalk_soak.cpp luma::perception)
luma_add_test(test_sim_near_end_injector perception/test_sim_near_end_injector.cpp luma::perception luma::safety)
luma_add_test(test_linggou_doa perception/test_linggou_doa.cpp luma::perception)
luma_add_test(test_sim_desk_world sim/test_sim_desk_world.cpp luma::sim luma::algo luma::safety luma::perception)
if(LUMA_ENABLE_RKNPU)
    target_link_libraries(test_sim_desk_world PRIVATE luma::perception_rknn)
    target_compile_definitions(test_sim_desk_world PRIVATE LUMA_ENABLE_RKNPU=1)
endif()
luma_add_test(test_reading_assist_sm skills/test_reading_assist_sm.cpp luma::skills)
luma_add_test(test_skill_registry skills/test_skill_registry.cpp luma::skills)
luma_add_test(test_post_reading_curiosity_skill skills/test_post_reading_curiosity_skill.cpp luma::skills)
luma_add_test(test_pick_place_skill skills/test_pick_place_skill.cpp luma::skills)
luma_add_test(test_pick_place_grasp_closed_loop skills/test_pick_place_grasp_closed_loop.cpp luma::skills)
luma_add_test(test_pick_place_verify_and_toppled skills/test_pick_place_verify_and_toppled.cpp luma::skills luma::sim luma::perception)
luma_add_test(test_agent_harness cognition/test_agent_harness.cpp luma::cognition)
luma_add_test(test_cloud_vlm_provider cognition/test_cloud_vlm_provider.cpp luma::cognition)
luma_add_test(test_inproc_app app/test_inproc_app.cpp luma::app)
luma_add_test(test_embodied_tool_router app/test_embodied_tool_router.cpp luma::app)
luma_add_test(test_v4_bridge_skill_registry app/test_v4_bridge_skill_registry.cpp luma::app luma::sim)
if(LUMA_BUILD_TOOLS)
    target_compile_definitions(test_v4_bridge_skill_registry PRIVATE
        LUMA_V4_BRIDGE_BIN="$<TARGET_FILE:luma_v4_bridge>"
    )
    add_dependencies(test_v4_bridge_skill_registry luma_v4_bridge)
endif()
luma_add_test(test_audio_daemon_doa app/test_audio_daemon_doa.cpp luma::app)
luma_add_test(test_motion_watchdog app/test_motion_watchdog.cpp luma::app)

if(LUMA_BUILD_DAEMONS)
    luma_add_test(test_multiprocess_watchdog app/test_multiprocess_watchdog.cpp luma::app)
    target_compile_definitions(test_multiprocess_watchdog PRIVATE
        LUMA_MOTIOND_BIN="$<TARGET_FILE:luma-motiond>"
        LUMA_BRAIND_BIN="$<TARGET_FILE:luma-braind>"
        LUMA_VISIOND_BIN="$<TARGET_FILE:luma-visiond>"
        LUMA_AUDIOD_BIN="$<TARGET_FILE:luma-audiod>"
    )
    add_dependencies(test_multiprocess_watchdog
        luma-motiond
        luma-braind
        luma-visiond
        luma-audiod
    )
endif()
