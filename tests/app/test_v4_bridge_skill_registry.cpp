#include "luma/app/v4_bridge_skill_runtime.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "luma/app/embodied_tool_router.hpp"
#include "luma/core/transport_bridge.hpp"
#include "luma/safety/night_guard.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/sim/sim_desk_world.hpp"
#include "luma/skills/post_reading_curiosity_skill.hpp"
#include "test_framework.hpp"

namespace {

using namespace luma::app;
using namespace luma::core;
using namespace luma::safety;
using namespace luma::sim;
using namespace luma::skills;

struct BridgeTestHarness {
    SafetyGuard guard{};
    std::shared_ptr<SimDeskWorld> world = std::make_shared<SimDeskWorld>();
    InProcTransportBridge bridge{};
    std::unique_ptr<V4BridgeSkillRuntime> runtime;
    std::unique_ptr<EmbodiedToolRouter> router;

    std::mutex tel_mu;
    std::vector<std::string> skill_events;
    std::vector<std::string> skill_states;

    BridgeTestHarness() {
        if (!bridge.open().ok()) {
            std::abort();
        }
        bridge.setActiveEpoch(1U);

        auto cfg = V4BridgeSkillRuntimeConfig::makeForSimWorld(*world);
        runtime = std::make_unique<V4BridgeSkillRuntime>(guard, std::move(cfg), world);
        runtime->bindTransportBridge(bridge);

        (void)bridge.subscribeTelemetry(
            "luma/v3/telemetry/skill_event", [this](const TelemetryEnvelope& env) {
                std::lock_guard<std::mutex> lock(tel_mu);
                skill_events.emplace_back(env.payload.begin(), env.payload.end());
            });
        (void)bridge.subscribeTelemetry(
            "luma/v3/telemetry/skill_state", [this](const TelemetryEnvelope& env) {
                std::lock_guard<std::mutex> lock(tel_mu);
                skill_states.emplace_back(env.payload.begin(), env.payload.end());
            });

        EmbodiedToolCallbacks cbs{};
        cbs.is_holding_object = [this]() { return runtime->isHoldingObject(); };
        cbs.on_express_state_ex = [this](const std::string& gesture, uint8_t light_pct,
                                         bool /*has_yaw*/, float /*yaw_deg*/) {
            if (gesture == "lamp_set" || gesture == "lamp_breathe") {
                world->setLightPercent(light_pct > 0U ? light_pct : 75U);
            } else if (gesture == "double_nod") {
                ArmPose p = world->armState().gripper_pose;
                p.pitch_deg -= 6.0f;
                (void)world->commandPose(p);
            } else if (gesture == "sleep_park") {
                world->clearSpotlight();
                (void)world->commandPose(ArmPose{135.0f, 0.0f, 180.0f, -35.0f, 0.0f, -50.0f});
            }
            return Status::Ok();
        };
        cbs.on_snap_camera = [this](const std::string& cam) {
            const auto jpg = (cam == "wrist") ? world->renderWristJpeg(0, false)
                                              : world->renderGlobalJpeg(0, false);
            return std::to_string(jpg.size());
        };
        cbs.on_spotlight_point = [this](float x_mm, float y_mm, float z_mm, uint8_t light_pct,
                                        uint32_t /*ttl_ms*/) {
            ArmPose p{x_mm, y_mm, z_mm, -45.0f, 0.0f, -45.0f};
            const auto st = world->commandPose(p);
            if (st.ok()) {
                world->setSpotlight(x_mm, y_mm, light_pct);
            }
            return st;
        };
        cbs.on_spotlight_release = [this]() {
            world->clearSpotlight();
            if (!runtime->isHoldingObject()) {
                (void)world->commandPose(ArmPose{135.0f, 0.0f, 180.0f, -35.0f, 0.0f, -50.0f});
            }
        };
        cbs.on_run_skill = [this](const std::string& skill) {
            return runtime->runSkill(skill, current_ms);
        };

        router = std::make_unique<EmbodiedToolRouter>(bridge, guard, std::move(cbs));
        if (!router->registerAll().ok()) {
            std::abort();
        }
    }

    ToolQueryResponse callTool(const char* key,
                               const char* name,
                               const std::string& args_json) {
        return bridge.queryTool(
            ToolQueryRequest{1U, next_seq++, key, name, args_json, current_ms});
    }

    bool hasSkillEventContaining(const std::string& substr) {
        std::lock_guard<std::mutex> lock(tel_mu);
        for (const auto& ev : skill_events) {
            if (ev.find(substr) != std::string::npos) {
                return true;
            }
        }
        return false;
    }

    bool hasSkillStateContaining(const std::string& substr) {
        std::lock_guard<std::mutex> lock(tel_mu);
        for (const auto& st : skill_states) {
            if (st.find(substr) != std::string::npos) {
                return true;
            }
        }
        return false;
    }

    uint32_t next_seq = 1U;
    SteadyMs current_ms = 1000;
};

#ifdef LUMA_V4_BRIDGE_BIN
bool parseJpegSof0Dimensions(const std::filesystem::path& path, int& out_w, int& out_h) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.good()) {
        return false;
    }
    std::vector<uint8_t> buf((std::istreambuf_iterator<char>(ifs)),
                             std::istreambuf_iterator<char>());
    if (buf.size() < 20U || buf[0] != 0xFFU || buf[1] != 0xD8U) {
        return false;
    }
    std::size_t pos = 2U;
    while (pos + 8U < buf.size()) {
        if (buf[pos] != 0xFFU) {
            ++pos;
            continue;
        }
        const uint8_t marker = buf[pos + 1U];
        if (marker == 0xD9U || marker == 0xDAU) {
            break;
        }
        if (marker == 0x00U || marker == 0xFFU) {
            ++pos;
            continue;
        }
        const uint16_t seg_len =
            static_cast<uint16_t>((static_cast<uint16_t>(buf[pos + 2U]) << 8U) | buf[pos + 3U]);
        if (seg_len < 2U || pos + 2U + seg_len > buf.size()) {
            break;
        }
        if (marker == 0xC0U && seg_len >= 7U) {
            out_h = (static_cast<int>(buf[pos + 5U]) << 8) | static_cast<int>(buf[pos + 6U]);
            out_w = (static_cast<int>(buf[pos + 7U]) << 8) | static_cast<int>(buf[pos + 8U]);
            return true;
        }
        pos += 2U + seg_len;
    }
    return false;
}

uint16_t pickFreeLoopbackTcpPort() {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return 0;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    uint16_t port = 0;
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0) {
        socklen_t len = sizeof(addr);
        if (::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) == 0) {
            port = ntohs(addr.sin_port);
        }
    }
    ::close(fd);
    return port;
}
#endif

}  // namespace

// 1. Extensible SkillRegistry registration + run_skill("reading_assist" & "tidy_desk") closed-loop progression + telemetry
LUMA_TEST(BSR01_SkillRegistryDispatchReadingAssistAndTidyDeskWithTelemetry) {
    BridgeTestHarness h;

    // Built-in skills: reading_assist + pick_place; verify extensible plugin registration works cleanly.
    LUMA_EXPECT_EQ(h.runtime->registeredSkillCount(), std::size_t{2});
    LUMA_EXPECT_TRUE(
        h.runtime->registerSkill(std::make_unique<PostReadingCuriositySkill>(h.guard)).ok());
    LUMA_EXPECT_EQ(h.runtime->registeredSkillCount(), std::size_t{3});

    // Part A: run_skill("reading_assist") drives ReadingAssistSkill to kIlluminatingTrack & turns lamp to 75%
    auto read_resp =
        h.callTool(EmbodiedToolKeys::kRunSkill, "run_skill", R"({"skill":"reading_assist"})");
    LUMA_EXPECT_TRUE(read_resp.ok());
    LUMA_EXPECT_EQ(h.runtime->activeSkillName(), std::string("reading_assist"));

    for (int i = 0; i < 12; ++i) {
        h.current_ms += 60;
        (void)h.runtime->step(h.current_ms);
        if (h.runtime->activeSkillStateName() == "kIlluminatingTrack" &&
            h.world->lightPercent() == 75U) {
            break;
        }
    }
    LUMA_EXPECT_EQ(h.runtime->activeSkillName(), std::string("reading_assist"));
    LUMA_EXPECT_EQ(h.runtime->activeSkillStateName(), std::string("kIlluminatingTrack"));
    LUMA_EXPECT_EQ(h.world->lightPercent(), uint8_t{75});
    LUMA_EXPECT_TRUE(h.hasSkillStateContaining("\"active_skill\":\"reading_assist\""));
    LUMA_EXPECT_TRUE(h.hasSkillStateContaining("\"skill_state\":\"kIlluminatingTrack\""));

    // Part B: run_skill("tidy_desk") soft-preempts reading_assist (turns off lamp) and drives full
    // 13-state PickPlaceSkill (including 0x0B -10 deg grasp & kVerifyingPlace) across both SimDeskWorld bottles!
    auto tidy_resp =
        h.callTool(EmbodiedToolKeys::kRunSkill, "run_skill", R"({"skill":"tidy_desk"})");
    LUMA_EXPECT_TRUE(tidy_resp.ok());
    LUMA_EXPECT_EQ(h.runtime->activeSkillName(), std::string("pick_place"));

    bool observed_holding_during_run = false;
    for (int step = 0; step < 120; ++step) {
        h.current_ms += 50;
        (void)h.runtime->step(h.current_ms);
        if (h.runtime->isHoldingObject()) {
            observed_holding_during_run = true;
        }
        if (!h.runtime->snapshot().has_active_skill &&
            h.runtime->snapshot().pick_stats.objects_tidied >= 2U) {
            break;
        }
    }

    const auto snap = h.runtime->snapshot();
    LUMA_EXPECT_TRUE(observed_holding_during_run);
    LUMA_EXPECT_FALSE(snap.has_active_skill);
    LUMA_EXPECT_FALSE(snap.is_holding_object);
    LUMA_EXPECT_EQ(snap.pick_stats.objects_tidied, uint32_t{2});
    LUMA_EXPECT_EQ(snap.pick_stats.place_verifications_passed, uint32_t{2});
    LUMA_EXPECT_EQ(snap.pick_stats.place_verifications_failed, uint32_t{0});
    LUMA_EXPECT_TRUE(h.hasSkillEventContaining("\"kind\":\"holding_object\",\"timestamp_ms\":"));
    LUMA_EXPECT_TRUE(
        h.hasSkillEventContaining("\"kind\":\"tidy_desk\"") &&
        h.hasSkillEventContaining("\"items_moved\":2,\"status\":\"completed\""));
}

// 2. Holding-object hard lock: express_state (double_nod, sleep_park) & spotlight_point rejected with kBusy
LUMA_TEST(BSR02_HoldingObjectHardLockRejectsExpressStateAndSpotlightPointWithBusy) {
    BridgeTestHarness h;

    // Use single bottle for fast deterministic stepping into holding state
    SimDeskObject orange{};
    orange.id = "orange_hold_test";
    orange.label = "bottle_orange";
    orange.color = SimBottleColor::kOrange;
    orange.x_mm = 245.0f;
    orange.y_mm = 15.0f;
    h.world->setObjects({orange});

    auto tidy_resp =
        h.callTool(EmbodiedToolKeys::kRunSkill, "run_skill", R"({"skill":"tidy_desk"})");
    LUMA_EXPECT_TRUE(tidy_resp.ok());

    for (int step = 0; step < 40 && !h.runtime->isHoldingObject(); ++step) {
        h.current_ms += 50;
        (void)h.runtime->step(h.current_ms);
    }
    LUMA_EXPECT_TRUE(h.runtime->isHoldingObject());
    LUMA_EXPECT_TRUE(h.world->isHoldingObject());

    // Any express_state (double_nod, sleep_park, look_at_speaker) MUST be rejected with kBusy!
    auto nod_busy = h.callTool(EmbodiedToolKeys::kExpressState, "express_state",
                               R"({"gesture":"double_nod"})");
    LUMA_EXPECT_EQ(nod_busy.code, ErrorCode::kBusy);

    auto sleep_busy = h.callTool(EmbodiedToolKeys::kExpressState, "express_state",
                                 R"({"gesture":"sleep_park"})");
    LUMA_EXPECT_EQ(sleep_busy.code, ErrorCode::kBusy);

    auto look_busy = h.callTool(EmbodiedToolKeys::kExpressState, "express_state",
                                R"({"gesture":"look_at_speaker","yaw_deg":12})");
    LUMA_EXPECT_EQ(look_busy.code, ErrorCode::kBusy);

    // spotlight_point MUST be rejected with kBusy!
    auto spot_busy = h.callTool(EmbodiedToolKeys::kSpotlightPoint, "spotlight_point",
                                R"({"x_mm":220,"y_mm":0,"z_mm":180,"light_pct":85})");
    LUMA_EXPECT_EQ(spot_busy.code, ErrorCode::kBusy);

    // Conflicting run_skill("home" / "reading_assist") while holding MUST also return kBusy!
    auto home_busy = h.callTool(EmbodiedToolKeys::kRunSkill, "run_skill", R"({"skill":"home"})");
    LUMA_EXPECT_EQ(home_busy.code, ErrorCode::kBusy);
    auto read_busy =
        h.callTool(EmbodiedToolKeys::kRunSkill, "run_skill", R"({"skill":"reading_assist"})");
    LUMA_EXPECT_EQ(read_busy.code, ErrorCode::kBusy);

    // Read-only snap_camera remains available while holding
    auto snap_ok =
        h.callTool(EmbodiedToolKeys::kSnapCamera, "snap_camera", R"({"camera":"wrist"})");
    LUMA_EXPECT_TRUE(snap_ok.ok());

    // Bottle is still safely held in gripper throughout all rejected preemption attempts
    LUMA_EXPECT_TRUE(h.world->isHoldingObject());

    // Finish placement & release -> express_state & spotlight_point work again!
    for (int step = 0; step < 40 && h.runtime->snapshot().has_active_skill; ++step) {
        h.current_ms += 50;
        (void)h.runtime->step(h.current_ms);
    }
    LUMA_EXPECT_FALSE(h.runtime->isHoldingObject());
    LUMA_EXPECT_FALSE(h.world->isHoldingObject());

    auto nod_after = h.callTool(EmbodiedToolKeys::kExpressState, "express_state",
                                R"({"gesture":"double_nod"})");
    LUMA_EXPECT_TRUE(nod_after.ok());
    auto spot_after = h.callTool(EmbodiedToolKeys::kSpotlightPoint, "spotlight_point",
                                 R"({"x_mm":210,"y_mm":10,"z_mm":180,"light_pct":80})");
    LUMA_EXPECT_TRUE(spot_after.ok());
}

// 3. Claw-preserving holding emergency stop: stops trajectory immediately and NEVER releases held object!
LUMA_TEST(BSR03_HoldingEmergencyStopHaltsTrajectoryAndPreservesClosedClaw) {
    BridgeTestHarness h;

    SimDeskObject blue{};
    blue.id = "blue_estop_test";
    blue.label = "bottle_blue";
    blue.color = SimBottleColor::kBlue;
    blue.x_mm = 260.0f;
    blue.y_mm = -40.0f;
    h.world->setObjects({blue});
    h.world->setLightPercent(60U);

    auto tidy_resp =
        h.callTool(EmbodiedToolKeys::kRunSkill, "run_skill", R"({"skill":"tidy_desk"})");
    LUMA_EXPECT_TRUE(tidy_resp.ok());

    // Advance until bottle is grasped AND lifted into mid-air transit (z_mm >= 240mm)
    for (int step = 0; step < 45; ++step) {
        h.current_ms += 50;
        (void)h.runtime->step(h.current_ms);
        if (h.runtime->isHoldingObject() && h.world->armState().gripper_pose.z_mm >= 240.0f) {
            break;
        }
    }

    LUMA_EXPECT_TRUE(h.runtime->isHoldingObject());
    LUMA_EXPECT_TRUE(h.world->isHoldingObject());
    const ArmPose pose_before_stop = h.world->armState().gripper_pose;
    LUMA_EXPECT_TRUE(pose_before_stop.z_mm >= 240.0f);
    // 0x0B closed-loop physical grasp angle (~ -10 deg, strictly > -20 deg release threshold!)
    LUMA_EXPECT_TRUE(std::fabs(pose_before_stop.claw_deg - (-10.0f)) < 0.5f);

    // Trigger emergency stop while holding in mid-air!
    h.current_ms += 20;
    auto stop_resp = h.callTool(EmbodiedToolKeys::kRunSkill, "run_skill", R"({"skill":"stop"})");
    LUMA_EXPECT_TRUE(stop_resp.ok());

    // Step additional ticks after stop to prove queued trajectory commands were completely purged!
    for (int extra = 0; extra < 8; ++extra) {
        h.current_ms += 50;
        (void)h.runtime->step(h.current_ms);
    }

    const ArmPose pose_after_stop = h.world->armState().gripper_pose;
    // Must hover at the EXACT pre-stop position without moving toward drop slot or park pose!
    LUMA_EXPECT_TRUE(std::fabs(pose_after_stop.x_mm - pose_before_stop.x_mm) < 0.05f);
    LUMA_EXPECT_TRUE(std::fabs(pose_after_stop.y_mm - pose_before_stop.y_mm) < 0.05f);
    LUMA_EXPECT_TRUE(std::fabs(pose_after_stop.z_mm - pose_before_stop.z_mm) < 0.05f);
    // CRITICAL: Claw angle MUST remain closed (~ -10 deg) and object MUST still be held!
    LUMA_EXPECT_TRUE(std::fabs(pose_after_stop.claw_deg - pose_before_stop.claw_deg) < 0.05f);
    LUMA_EXPECT_TRUE(h.world->isHoldingObject());
    LUMA_EXPECT_EQ(h.world->heldObjectId(), std::string("blue_estop_test"));
    LUMA_EXPECT_EQ(h.world->lightPercent(), uint8_t{0});

    // Holding latch MUST stay active even after PickPlaceSkill returned to kIdle so post-stop
    // gestures / blind home cannot accidentally open the claw and drop the bottle!
    LUMA_EXPECT_FALSE(h.runtime->snapshot().has_active_skill);
    LUMA_EXPECT_TRUE(h.runtime->isHoldingObject());
    auto post_stop_nod = h.callTool(EmbodiedToolKeys::kExpressState, "express_state",
                                    R"({"gesture":"double_nod"})");
    LUMA_EXPECT_EQ(post_stop_nod.code, ErrorCode::kBusy);
    auto post_stop_home =
        h.callTool(EmbodiedToolKeys::kRunSkill, "run_skill", R"({"skill":"home"})");
    LUMA_EXPECT_EQ(post_stop_home.code, ErrorCode::kBusy);
    LUMA_EXPECT_TRUE(h.world->isHoldingObject());

    LUMA_EXPECT_TRUE(h.hasSkillEventContaining("holding_claw_preserved"));

    // Explicit handover release opens claw safely once operator secures the bottle
    LUMA_EXPECT_TRUE(h.runtime->releaseHeldObjectAfterHandover(h.current_ms + 100).ok());
    LUMA_EXPECT_FALSE(h.runtime->isHoldingObject());
    LUMA_EXPECT_FALSE(h.world->isHoldingObject());
}

#ifdef LUMA_V4_BRIDGE_BIN
// 4. End-to-end luma_v4_bridge --sim-silent process test: real SimDeskWorld snap_camera + uniform 1280x720 HUD recording
LUMA_TEST(BSR04_BridgeProcessSimSilentSnapCameraAndUniform1280x720Recording) {
    const uint16_t tcp_port = pickFreeLoopbackTcpPort();
    LUMA_EXPECT_TRUE(tcp_port > 0U);

    const std::filesystem::path rec_dir =
        std::filesystem::temp_directory_path() /
        ("luma_v4_bridge_f05_rec_" + std::to_string(::getpid()));
    std::error_code ec;
    std::filesystem::remove_all(rec_dir, ec);

    const std::string port_str = std::to_string(tcp_port);
    const std::string rec_str = rec_dir.string();

    const pid_t pid = ::fork();
    LUMA_EXPECT_TRUE(pid >= 0);
    if (pid == 0) {
        ::setenv("LUMA_SILENT_NIGHT", "1", 1);
        ::execl(LUMA_V4_BRIDGE_BIN, LUMA_V4_BRIDGE_BIN, "--sim-silent", "--bind", "127.0.0.1",
                "--port", port_str.c_str(), "--udp-port", "0", "--discovery-port", "0",
                "--record-frames-dir", rec_str.c_str(), "--duration-sec", "4",
                static_cast<char*>(nullptr));
        ::_exit(127);
    }

    // Connect a minimal TCP JSON-line client and exercise snap_camera(wrist/global) + run_skill
    int client_fd = -1;
    sockaddr_in srv{};
    srv.sin_family = AF_INET;
    srv.sin_port = htons(tcp_port);
    (void)::inet_pton(AF_INET, "127.0.0.1", &srv.sin_addr);

    for (int retry = 0; retry < 40; ++retry) {
        client_fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (client_fd >= 0 &&
            ::connect(client_fd, reinterpret_cast<const sockaddr*>(&srv), sizeof(srv)) == 0) {
            break;
        }
        if (client_fd >= 0) {
            ::close(client_fd);
            client_fd = -1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    LUMA_EXPECT_TRUE(client_fd >= 0);

    if (client_fd >= 0) {
        std::string leftover;
        auto sendLineAndReadReply = [&](const std::string& json_line,
                                        const std::string& req_id) -> std::string {
            const std::string payload = json_line + "\n";
            (void)::send(client_fd, payload.data(), payload.size(), MSG_NOSIGNAL);
            const auto deadline =
                std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
            while (std::chrono::steady_clock::now() < deadline) {
                const std::size_t nl = leftover.find('\n');
                if (nl != std::string::npos) {
                    const std::string line = leftover.substr(0, nl);
                    leftover.erase(0, nl + 1U);
                    if (line.find("\"type\":\"reply\"") != std::string::npos &&
                        line.find("\"id\":\"" + req_id + "\"") != std::string::npos) {
                        return line;
                    }
                    continue;
                }
                pollfd pfd{client_fd, POLLIN, 0};
                if (::poll(&pfd, 1, 100) <= 0) {
                    continue;
                }
                char buf[2048];
                const ssize_t n = ::recv(client_fd, buf, sizeof(buf), 0);
                if (n <= 0) {
                    break;
                }
                leftover.append(buf, static_cast<std::size_t>(n));
            }
            return {};
        };

        // Trigger wrist & global snap_camera and reading_assist skill RPC over real TCP JSON bridge
        const std::string wrist_reply = sendLineAndReadReply(
            R"({"type":"query","id":"r1","epoch":1,"cmd_seq":1,"key":"luma/v3/agent/tool/snap_camera","tool":"snap_camera","args":{"camera":"wrist"},"issued_ms":100})",
            "r1");
        // Real 640x480 SimDeskWorld JPEG base64 is > 4000 chars (never the ~200-char 1x1 dummy!)
        LUMA_EXPECT_TRUE(wrist_reply.size() > 4000U);

        const std::string skill_reply = sendLineAndReadReply(
            R"({"type":"query","id":"r2","epoch":1,"cmd_seq":2,"key":"luma/v3/agent/tool/run_skill","tool":"run_skill","args":{"skill":"reading_assist"},"issued_ms":150})",
            "r2");
        LUMA_EXPECT_TRUE(skill_reply.find("\"code\":\"ok\"") != std::string::npos);

        std::this_thread::sleep_for(std::chrono::milliseconds(450));
        ::close(client_fd);
    }

    int wstatus = 0;
    (void)::waitpid(pid, &wstatus, 0);
    LUMA_EXPECT_TRUE(WIFEXITED(wstatus));
    LUMA_EXPECT_EQ(WEXITSTATUS(wstatus), 0);

    // Every recorded frame_%06llu.jpg MUST be uniform 1280x720 (uncontaminated by 640x480 wrist snap!)
    std::size_t frame_count = 0;
    if (std::filesystem::exists(rec_dir, ec)) {
        for (const auto& entry : std::filesystem::directory_iterator(rec_dir, ec)) {
            if (entry.is_regular_file() && entry.path().extension() == ".jpg") {
                int w = 0;
                int h = 0;
                LUMA_EXPECT_TRUE(parseJpegSof0Dimensions(entry.path(), w, h));
                LUMA_EXPECT_EQ(w, 1280);
                LUMA_EXPECT_EQ(h, 720);
                ++frame_count;
            }
        }
    }
    LUMA_EXPECT_TRUE(frame_count >= 2U);
    std::filesystem::remove_all(rec_dir, ec);
}
#endif

LUMA_TEST_MAIN()
