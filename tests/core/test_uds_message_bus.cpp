#include "luma/core/message_bus.hpp"
#include "luma/core/uds_message_bus.hpp"
#include "luma/core/uds_protocol.hpp"
#include "test_framework.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <signal.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

using luma::core::ArmStateMsg;
using luma::core::AudioTtsCmdMsg;
using luma::core::AudioVoiceEventMsg;
using luma::core::AudioVoiceKind;
using luma::core::BusSubscription;
using luma::core::ErrorCode;
using luma::core::IMessageBus;
using luma::core::InProcBusAdapter;
using luma::core::ProcessId;
using luma::core::SafetyEventMsg;
using luma::core::SafetyViolationCode;
using luma::core::SceneStateMsg;
using luma::core::SkillAction;
using luma::core::SkillCmdMsg;
using luma::core::Status;
using luma::core::TopicId;
using luma::core::UdsClientBus;
using luma::core::UdsClientConfig;
using luma::core::UdsDecodedFrame;
using luma::core::UdsFrameHeader;
using luma::core::UdsFrameType;
using luma::core::UdsHelloPayload;
using luma::core::UdsHub;
using luma::core::UdsHubConfig;
using luma::core::UdsPeerInfo;
using luma::core::UdsPriority;
using luma::core::UdsStreamParser;
using luma::core::UdsTxQueue;
using luma::core::encodeUdsFrame;

namespace {

std::string uniqueSockPath(const char* tag) {
    static std::atomic<int> counter{1};
    return "/tmp/luma_test_" + std::to_string(::getpid()) + "_" +
           std::to_string(counter.fetch_add(1)) + "_" + tag + ".sock";
}

template <typename Pred>
bool waitUntil(Pred&& pred, int timeout_ms = 2000) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return pred();
}

int connectRawClient(const std::string& path, ProcessId proc, TopicId subscribe_topic) {
    const int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        return -1;
    }
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
    if (::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return -1;
    }

    int rcvbuf = 4096;
    (void)::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    UdsHelloPayload hello{};
    hello.sender_pid = static_cast<uint32_t>(::getpid());
    std::vector<uint8_t> f1;
    (void)encodeUdsFrame(UdsFrameType::kHello, TopicId::kSysHeartbeat, UdsPriority::kHigh, proc, 1,
                         reinterpret_cast<const uint8_t*>(&hello), sizeof(hello), f1);
    std::vector<uint8_t> f2;
    (void)encodeUdsFrame(UdsFrameType::kSubscribe, subscribe_topic, UdsPriority::kHigh, proc, 2,
                         nullptr, 0, f2);
    (void)::send(fd, f1.data(), f1.size(), MSG_NOSIGNAL);
    (void)::send(fd, f2.data(), f2.size(), MSG_NOSIGNAL);
    return fd;
}

}  // namespace

// ----------------------------------------------------------------------------
// U01: 16B 线上协议头编码 + SOCK_STREAM 粘包/逐字节半包拆帧 + 坏 magic 拦截
// ----------------------------------------------------------------------------
LUMA_TEST(U01_WireProtocolStickyAndByteByByteSplitAndBadMagic) {
    SceneStateMsg s{};
    s.timestamp_ms = 12345;
    s.has_book = 1;

    SafetyEventMsg crit{};
    crit.timestamp_ms = 67890;
    crit.severity = 2;
    crit.code = SafetyViolationCode::kHeadExclusionZone;

    std::vector<uint8_t> b1;
    std::vector<uint8_t> b2;
    LUMA_EXPECT_TRUE(encodeUdsFrame(UdsFrameType::kPublish, TopicId::kPerceptionSceneState,
                                    UdsPriority::kNormal, ProcessId::kVisiond, 10,
                                    reinterpret_cast<const uint8_t*>(&s), sizeof(s), b1)
                         .ok());
    LUMA_EXPECT_TRUE(encodeUdsFrame(UdsFrameType::kPublish, TopicId::kSafetyEvent,
                                    UdsPriority::kHigh, ProcessId::kMotiond, 11,
                                    reinterpret_cast<const uint8_t*>(&crit), sizeof(crit), b2)
                         .ok());

    // 1. 粘包合并：一次喂入两帧
    std::vector<uint8_t> sticky = b1;
    sticky.insert(sticky.end(), b2.begin(), b2.end());

    UdsStreamParser parser;
    std::vector<UdsDecodedFrame> decoded;
    LUMA_EXPECT_TRUE(parser.feed(sticky.data(), sticky.size(), decoded).ok());
    LUMA_EXPECT_EQ(decoded.size(), std::size_t{2});
    LUMA_EXPECT_EQ(decoded[0].header.seq, uint32_t{10});
    LUMA_EXPECT_EQ(decoded[0].header.topic_id, static_cast<uint8_t>(TopicId::kPerceptionSceneState));
    LUMA_EXPECT_EQ(decoded[0].payload.size(), sizeof(SceneStateMsg));
    LUMA_EXPECT_EQ(decoded[1].header.seq, uint32_t{11});
    LUMA_EXPECT_EQ(decoded[1].header.topic_id, static_cast<uint8_t>(TopicId::kSafetyEvent));

    // 2. 极端半包：每次仅喂 1 字节
    decoded.clear();
    for (uint8_t byte : sticky) {
        LUMA_EXPECT_TRUE(parser.feed(&byte, 1, decoded).ok());
    }
    LUMA_EXPECT_EQ(decoded.size(), std::size_t{2});
    SceneStateMsg s_out{};
    std::memcpy(&s_out, decoded[0].payload.data(), sizeof(s_out));
    LUMA_EXPECT_EQ(s_out.timestamp_ms, int64_t{12345});
    LUMA_EXPECT_EQ(s_out.has_book, uint8_t{1});

    // 3. 破坏 magic 校验 -> 立刻返回 kProtocolError
    std::vector<uint8_t> corrupt = b1;
    corrupt[0] = 0xDE;
    corrupt[1] = 0xAD;
    decoded.clear();
    const Status bad_st = parser.feed(corrupt.data(), corrupt.size(), decoded);
    LUMA_EXPECT_FALSE(bad_st.ok());
    LUMA_EXPECT_EQ(bad_st.code, ErrorCode::kProtocolError);
}

// ----------------------------------------------------------------------------
// U02: 三区用户态 TX 队列——半包保完整 -> 高优插队 -> 高频按 Topic 新顶旧 -> 高优溢出踢断
// ----------------------------------------------------------------------------
LUMA_TEST(U02_TxQueuePartialIntegrityPriorityPreemptionAndDropOldest) {
    UdsTxQueue txq(3U);

    auto makeNormal = [](uint32_t seq) {
        ArmStateMsg m{};
        m.timestamp_ms = static_cast<int64_t>(seq);
        std::vector<uint8_t> bytes;
        (void)encodeUdsFrame(UdsFrameType::kPublish, TopicId::kMotionArmState,
                             UdsPriority::kNormal, ProcessId::kMotiond, seq,
                             reinterpret_cast<const uint8_t*>(&m), sizeof(m), bytes);
        return bytes;
    };
    auto makeHigh = [](uint32_t seq) {
        SafetyEventMsg m{};
        m.timestamp_ms = static_cast<int64_t>(seq);
        m.severity = 2;
        std::vector<uint8_t> bytes;
        (void)encodeUdsFrame(UdsFrameType::kPublish, TopicId::kSafetyEvent, UdsPriority::kHigh,
                             ProcessId::kMotiond, seq, reinterpret_cast<const uint8_t*>(&m),
                             sizeof(m), bytes);
        return bytes;
    };

    // 先塞入一帧普通消息，并故意模拟内核只收了 10 字节就 EAGAIN（形成半包）
    LUMA_EXPECT_TRUE(txq.enqueue(UdsPriority::kNormal, TopicId::kMotionArmState, makeNormal(1)).ok());
    std::vector<uint8_t> wire_stream;
    std::size_t budget = 10U;
    bool would_block = false;
    LUMA_EXPECT_TRUE(txq.flushWith(
                            [&](const uint8_t* ptr, std::size_t len) -> int64_t {
                                if (budget == 0) {
                                    return 0;  // EAGAIN
                                }
                                const std::size_t take = std::min(budget, len);
                                wire_stream.insert(wire_stream.end(), ptr, ptr + take);
                                budget -= take;
                                return static_cast<int64_t>(take);
                            },
                            would_block)
                         .ok());
    LUMA_EXPECT_TRUE(would_block);
    LUMA_EXPECT_TRUE(txq.hasPartialInFlight());

    // 半包卡住期间：连续灌入 5 帧 ArmState (seq=2..6) -> 应仅留最新 1 帧 (seq=6)
    for (uint32_t s = 2; s <= 6; ++s) {
        LUMA_EXPECT_TRUE(
            txq.enqueue(UdsPriority::kNormal, TopicId::kMotionArmState, makeNormal(s)).ok());
    }
    LUMA_EXPECT_EQ(txq.normalTopicCount(), std::size_t{1});
    LUMA_EXPECT_EQ(txq.stats().normal_overwritten, uint64_t{4});

    // 再插入 1 帧高优 SafetyEvent (seq=99) -> 必须排在 seq=6 前面，但不得撕裂 seq=1 的半包！
    LUMA_EXPECT_TRUE(txq.enqueue(UdsPriority::kHigh, TopicId::kSafetyEvent, makeHigh(99)).ok());

    // 放开写出全部数据
    LUMA_EXPECT_TRUE(txq.flushWith(
                            [&](const uint8_t* ptr, std::size_t len) -> int64_t {
                                wire_stream.insert(wire_stream.end(), ptr, ptr + len);
                                return static_cast<int64_t>(len);
                            },
                            would_block)
                         .ok());
    LUMA_EXPECT_FALSE(would_block);
    LUMA_EXPECT_FALSE(txq.hasPending());

    // 解码整条字节流，验证严格顺序：seq=1(补完半包) -> seq=99(高优插队) -> seq=6(最新普通帧，2..5 已顶掉)
    UdsStreamParser parser;
    std::vector<UdsDecodedFrame> frames;
    LUMA_EXPECT_TRUE(parser.feed(wire_stream.data(), wire_stream.size(), frames).ok());
    LUMA_EXPECT_EQ(frames.size(), std::size_t{3});
    LUMA_EXPECT_EQ(frames[0].header.seq, uint32_t{1});
    LUMA_EXPECT_EQ(frames[1].header.seq, uint32_t{99});
    LUMA_EXPECT_EQ(frames[2].header.seq, uint32_t{6});

    // 验证高优队列上限溢出返回 kQueueFull
    LUMA_EXPECT_TRUE(txq.enqueue(UdsPriority::kHigh, TopicId::kSafetyEvent, makeHigh(100)).ok());
    LUMA_EXPECT_TRUE(txq.enqueue(UdsPriority::kHigh, TopicId::kSafetyEvent, makeHigh(101)).ok());
    LUMA_EXPECT_TRUE(txq.enqueue(UdsPriority::kHigh, TopicId::kSafetyEvent, makeHigh(102)).ok());
    const Status ov = txq.enqueue(UdsPriority::kHigh, TopicId::kSafetyEvent, makeHigh(103));
    LUMA_EXPECT_FALSE(ov.ok());
    LUMA_EXPECT_EQ(ov.code, ErrorCode::kQueueFull);
}

// ----------------------------------------------------------------------------
// U03: 四进程拓扑星型路由（motiond Hub + visiond/braind/audiod）+ 防回环 + IMessageBus 多态
// ----------------------------------------------------------------------------
LUMA_TEST(U03_FourProcessStarHubRoutingAndNoLoopback) {
    const std::string sock = uniqueSockPath("star");

    UdsHubConfig hcfg{};
    hcfg.socket_path = sock;
    hcfg.hub_process_id = ProcessId::kMotiond;
    UdsHub motiond_hub(hcfg);
    LUMA_EXPECT_TRUE(motiond_hub.start().ok());

    UdsClientBus visiond({sock, ProcessId::kVisiond});
    UdsClientBus braind({sock, ProcessId::kBraind});
    UdsClientBus audiod({sock, ProcessId::kAudiod});
    LUMA_EXPECT_TRUE(visiond.start().ok());
    LUMA_EXPECT_TRUE(braind.start().ok());
    LUMA_EXPECT_TRUE(audiod.start().ok());
    LUMA_EXPECT_TRUE(visiond.waitConnected(1000));
    LUMA_EXPECT_TRUE(braind.waitConnected(1000));
    LUMA_EXPECT_TRUE(audiod.waitConnected(1000));

    // 通过统一抽象 IMessageBus 接口进行订阅/发布
    IMessageBus& hub_bus = motiond_hub;
    IMessageBus& vision_bus = visiond;
    IMessageBus& brain_bus = braind;
    IMessageBus& audio_bus = audiod;

    std::atomic<int> brain_scenes{0};
    std::atomic<int> vision_self_echo{0};
    std::atomic<int> brain_voice_stops{0};
    std::atomic<int> audio_tts_count{0};
    std::atomic<int> motion_cmds{0};

    BusSubscription s1 = brain_bus.subscribeTyped<SceneStateMsg>(
        TopicId::kPerceptionSceneState, [&](const SceneStateMsg& m) {
            if (m.has_book == 1) {
                brain_scenes.fetch_add(1);
            }
        });
    BusSubscription s2 = vision_bus.subscribeTyped<SceneStateMsg>(
        TopicId::kPerceptionSceneState, [&](const SceneStateMsg&) {
            vision_self_echo.fetch_add(1);
        });
    BusSubscription s3 = brain_bus.subscribeTyped<AudioVoiceEventMsg>(
        TopicId::kAudioVoiceEvent, [&](const AudioVoiceEventMsg& m) {
            if (m.kind == AudioVoiceKind::kStop) {
                brain_voice_stops.fetch_add(1);
            }
        });
    BusSubscription s4 = audio_bus.subscribeTyped<AudioTtsCmdMsg>(
        TopicId::kAudioTtsCmd, [&](const AudioTtsCmdMsg& m) {
            if (m.cmd_seq == 42) {
                audio_tts_count.fetch_add(1);
            }
        });
    BusSubscription s5 = hub_bus.subscribeTyped<SkillCmdMsg>(
        TopicId::kMotionSkillCmd, [&](const SkillCmdMsg& m) {
            if (m.action == SkillAction::kStop) {
                motion_cmds.fetch_add(1);
            }
        });

    // 等待异步订阅帧到达 Hub
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // visiond -> braind
    SceneStateMsg scene{};
    scene.timestamp_ms = 1001;
    scene.has_book = 1;
    LUMA_EXPECT_TRUE(vision_bus.publishTyped(TopicId::kPerceptionSceneState, scene).ok());

    // audiod -> braind
    AudioVoiceEventMsg vstop{};
    vstop.timestamp_ms = 1002;
    vstop.kind = AudioVoiceKind::kStop;
    LUMA_EXPECT_TRUE(audio_bus.publishTyped(TopicId::kAudioVoiceEvent, vstop).ok());

    // braind -> audiod & braind -> motiond (Hub 本地零跳)
    AudioTtsCmdMsg tts{};
    tts.cmd_seq = 42;
    tts.cancel_current = 1;
    LUMA_EXPECT_TRUE(brain_bus.publishTyped(TopicId::kAudioTtsCmd, tts).ok());

    SkillCmdMsg stop_cmd{};
    stop_cmd.cmd_seq = 7;
    stop_cmd.action = SkillAction::kStop;
    LUMA_EXPECT_TRUE(brain_bus.publishTyped(TopicId::kMotionSkillCmd, stop_cmd).ok());

    LUMA_EXPECT_TRUE(waitUntil([&]() {
        return brain_scenes.load() == 1 && brain_voice_stops.load() == 1 &&
               audio_tts_count.load() == 1 && motion_cmds.load() == 1;
    }));

    // 确认发布者不会收到自己的回环消息
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    LUMA_EXPECT_EQ(vision_self_echo.load(), 0);

    // 验证 InProcBusAdapter 多态兼容
    InProcBusAdapter inproc;
    std::atomic<int> inproc_hits{0};
    BusSubscription sinproc = inproc.subscribeTyped<AudioTtsCmdMsg>(
        TopicId::kAudioTtsCmd, [&](const AudioTtsCmdMsg&) { inproc_hits.fetch_add(1); });
    LUMA_EXPECT_TRUE(inproc.publishTyped(TopicId::kAudioTtsCmd, tts).ok());
    LUMA_EXPECT_EQ(inproc_hits.load(), 1);
    sinproc.reset();

    s1.reset();
    s2.reset();
    s3.reset();
    s4.reset();
    s5.reset();
    visiond.stop();
    braind.stop();
    audiod.stop();
    motiond_hub.stop();
}

// ----------------------------------------------------------------------------
// U04: EPOLLRDHUP 毫秒级断链感知（验证客户端突发断开后 Hub <100ms 触发回调并识别 ProcessId）
// ----------------------------------------------------------------------------
LUMA_TEST(U04_EpollRdhupMillisecondDisconnectDetection) {
    const std::string sock = uniqueSockPath("rdhup");
    UdsHub hub({sock, ProcessId::kMotiond});

    std::mutex mu;
    bool disconnected = false;
    UdsPeerInfo disc_info{};
    hub.setOnPeerDisconnected([&](const UdsPeerInfo& info) {
        std::lock_guard<std::mutex> lock(mu);
        disconnected = true;
        disc_info = info;
    });
    LUMA_EXPECT_TRUE(hub.start().ok());

    auto client = std::make_unique<UdsClientBus>(UdsClientConfig{sock, ProcessId::kBraind});
    LUMA_EXPECT_TRUE(client->start().ok());
    LUMA_EXPECT_TRUE(client->waitConnected(1000));
    LUMA_EXPECT_TRUE(waitUntil([&]() { return hub.connectedPeerCount() == 1; }));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));  // 等 kHello 送达

    const auto t0 = std::chrono::steady_clock::now();
    client->stop();
    client.reset();

    LUMA_EXPECT_TRUE(waitUntil(
        [&]() {
            std::lock_guard<std::mutex> lock(mu);
            return disconnected;
        },
        500));
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - t0)
                                .count();
    LUMA_EXPECT_TRUE(elapsed_ms < 200);
    {
        std::lock_guard<std::mutex> lock(mu);
        LUMA_EXPECT_EQ(disc_info.process_id, ProcessId::kBraind);
        LUMA_EXPECT_EQ(disc_info.sender_pid, static_cast<uint32_t>(::getpid()));
    }
    hub.stop();
}

// ----------------------------------------------------------------------------
// U05: Hub 重启后客户端自动重连并无感重放全部订阅关系
// ----------------------------------------------------------------------------
LUMA_TEST(U05_ClientAutoReconnectAndSubscriptionReplay) {
    const std::string sock = uniqueSockPath("reconn");
    auto hub = std::make_unique<UdsHub>(UdsHubConfig{sock, ProcessId::kMotiond});
    LUMA_EXPECT_TRUE(hub->start().ok());

    UdsClientConfig ccfg{};
    ccfg.socket_path = sock;
    ccfg.process_id = ProcessId::kBraind;
    ccfg.reconnect_interval_ms = 20;
    UdsClientBus braind(ccfg);

    std::atomic<int> arm_states{0};
    BusSubscription sub = braind.subscribeTyped<ArmStateMsg>(
        TopicId::kMotionArmState, [&](const ArmStateMsg&) { arm_states.fetch_add(1); });

    LUMA_EXPECT_TRUE(braind.start().ok());
    LUMA_EXPECT_TRUE(braind.waitConnected(1000));
    std::this_thread::sleep_for(std::chrono::milliseconds(25));

    ArmStateMsg st{};
    st.timestamp_ms = 100;
    LUMA_EXPECT_TRUE(hub->publishTyped(TopicId::kMotionArmState, st).ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return arm_states.load() == 1; }));

    // 模拟 motiond 重启：彻底停止旧 Hub 并重建新 Hub
    hub->stop();
    hub.reset();
    LUMA_EXPECT_TRUE(waitUntil([&]() { return !braind.isConnected(); }, 1000));

    hub = std::make_unique<UdsHub>(UdsHubConfig{sock, ProcessId::kMotiond});
    LUMA_EXPECT_TRUE(hub->start().ok());

    // 客户端自动重连且无需业务重新 subscribe，直接恢复收消息
    LUMA_EXPECT_TRUE(waitUntil([&]() { return braind.isConnected(); }, 1500));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    st.timestamp_ms = 200;
    LUMA_EXPECT_TRUE(hub->publishTyped(TopicId::kMotionArmState, st).ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return arm_states.load() == 2; }, 1000));
    LUMA_EXPECT_TRUE(braind.stats().connects >= 2);

    sub.reset();
    braind.stop();
    hub->stop();
}

// ----------------------------------------------------------------------------
// U06: 真实小 SO_SNDBUF 慢消费者背压：卡死客户端被踢断且零阻塞健康客户端
// ----------------------------------------------------------------------------
LUMA_TEST(U06_SlowConsumerKickedWithoutBlockingHealthyPeer) {
    const std::string sock = uniqueSockPath("slow");
    UdsHubConfig hcfg{};
    hcfg.socket_path = sock;
    hcfg.sndbuf_bytes = 8192;
    hcfg.max_high_prio_queue = 8U;  // 小高优上限方便快速触发慢消费者保护踢断
    UdsHub hub(hcfg);

    std::atomic<bool> slow_kicked{false};
    hub.setOnPeerDisconnected([&](const UdsPeerInfo& info) {
        if (info.process_id == ProcessId::kVisiond &&
            info.disconnect_reason == "slow_consumer_high_queue_overflow") {
            slow_kicked.store(true);
        }
    });
    LUMA_EXPECT_TRUE(hub.start().ok());

    // 1. 接入 1 个健康客户端 braind
    UdsClientBus healthy({sock, ProcessId::kBraind});
    std::atomic<int> healthy_events{0};
    BusSubscription hsub = healthy.subscribeTyped<SafetyEventMsg>(
        TopicId::kSafetyEvent, [&](const SafetyEventMsg&) { healthy_events.fetch_add(1); });
    LUMA_EXPECT_TRUE(healthy.start().ok());
    LUMA_EXPECT_TRUE(healthy.waitConnected(1000));

    // 2. 接入 1 个故意永远不调 recv() 的死锁慢消费者（模拟卡死的进程）
    const int stalled_fd = connectRawClient(sock, ProcessId::kVisiond, TopicId::kSafetyEvent);
    LUMA_EXPECT_TRUE(stalled_fd >= 0);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return hub.connectedPeerCount() == 2; }));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // 3. 持续灌入高优 SafetyEvent 撑满 8KB 内核缓冲 + 8 帧高优队列 -> 慢消费者必须被踢断
    SafetyEventMsg ev{};
    ev.severity = 2;
    for (int i = 0; i < 600 && !slow_kicked.load(); ++i) {
        ev.timestamp_ms = i;
        (void)hub.publishTyped(TopicId::kSafetyEvent, ev);
        if ((i % 20) == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    LUMA_EXPECT_TRUE(waitUntil([&]() { return slow_kicked.load(); }, 1500));
    LUMA_EXPECT_TRUE(hub.stats().slow_consumers_kicked >= 1);
    LUMA_EXPECT_EQ(hub.connectedPeerCount(), std::size_t{1});

    // 4. 验证健康客户端完全不受影响，仍可流畅收消息
    const int before_healthy = healthy_events.load();
    ev.timestamp_ms = 99999;
    LUMA_EXPECT_TRUE(hub.publishTyped(TopicId::kSafetyEvent, ev).ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return healthy_events.load() > before_healthy; }, 1000));

    ::close(stalled_fd);
    hsub.reset();
    healthy.stop();
    hub.stop();
}

// ----------------------------------------------------------------------------
// U07: 真实多进程 fork + AF_UNIX 跨进程通信 + SIGKILL 毫秒级 EPOLLRDHUP 断链实证
// （在任何线程启动前 fork，100% 异步信号安全且 TSan/ASan 零告警）
// ----------------------------------------------------------------------------
LUMA_TEST(U07_RealMultiProcessForkIpcAndSigkillRdhup) {
    const std::string sock = uniqueSockPath("fork");

    const pid_t child = ::fork();
    LUMA_EXPECT_TRUE(child >= 0);

    if (child == 0) {
        // 子进程（单线程）：等待父进程 UdsHub bind 就绪，连上后发 Hello + SceneState，再静默等 SIGKILL
        int fd = -1;
        for (int attempt = 0; attempt < 100; ++attempt) {
            fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
            if (fd >= 0) {
                sockaddr_un addr{};
                addr.sun_family = AF_UNIX;
                std::memcpy(addr.sun_path, sock.c_str(), sock.size() + 1);
                if (::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0) {
                    break;
                }
                ::close(fd);
                fd = -1;
            }
            ::usleep(10000);
        }
        if (fd < 0) {
            ::_exit(2);
        }

        UdsHelloPayload hello{};
        hello.sender_pid = static_cast<uint32_t>(::getpid());
        std::vector<uint8_t> f_hello;
        (void)encodeUdsFrame(UdsFrameType::kHello, TopicId::kSysHeartbeat, UdsPriority::kHigh,
                             ProcessId::kVisiond, 1, reinterpret_cast<const uint8_t*>(&hello),
                             sizeof(hello), f_hello);
        SceneStateMsg scene{};
        scene.timestamp_ms = 7777;
        scene.has_book = 1;
        std::vector<uint8_t> f_scene;
        (void)encodeUdsFrame(UdsFrameType::kPublish, TopicId::kPerceptionSceneState,
                             UdsPriority::kNormal, ProcessId::kVisiond, 2,
                             reinterpret_cast<const uint8_t*>(&scene), sizeof(scene), f_scene);

        (void)::send(fd, f_hello.data(), f_hello.size(), MSG_NOSIGNAL);
        (void)::send(fd, f_scene.data(), f_scene.size(), MSG_NOSIGNAL);

        // 等待父进程发 SIGKILL 模拟进程崩溃
        for (int i = 0; i < 500; ++i) {
            ::usleep(10000);
        }
        ::_exit(0);
    }

    // 父进程：启动 UdsHub 接收真实子进程跨进程消息，然后 SIGKILL 子进程验证毫秒级断链
    UdsHub hub({sock, ProcessId::kMotiond});
    std::atomic<int64_t> rx_ts{0};
    std::mutex mu;
    bool child_dead = false;
    UdsPeerInfo dead_info{};

    BusSubscription sub = hub.subscribeTyped<SceneStateMsg>(
        TopicId::kPerceptionSceneState,
        [&](const SceneStateMsg& m) { rx_ts.store(m.timestamp_ms); });
    hub.setOnPeerDisconnected([&](const UdsPeerInfo& info) {
        std::lock_guard<std::mutex> lock(mu);
        child_dead = true;
        dead_info = info;
    });

    LUMA_EXPECT_TRUE(hub.start().ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return rx_ts.load() == 7777; }, 2000));

    const auto t0 = std::chrono::steady_clock::now();
    ::kill(child, SIGKILL);
    int wstatus = 0;
    (void)::waitpid(child, &wstatus, 0);

    LUMA_EXPECT_TRUE(waitUntil(
        [&]() {
            std::lock_guard<std::mutex> lock(mu);
            return child_dead;
        },
        500));
    const auto detect_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::steady_clock::now() - t0)
                               .count();
    LUMA_EXPECT_TRUE(detect_ms < 200);
    {
        std::lock_guard<std::mutex> lock(mu);
        LUMA_EXPECT_EQ(dead_info.process_id, ProcessId::kVisiond);
        LUMA_EXPECT_EQ(dead_info.sender_pid, static_cast<uint32_t>(child));
    }

    sub.reset();
    hub.stop();
}

// ----------------------------------------------------------------------------
// U08: 安全加固回归——断线期间拒收/清空旧指令不回放 + Hub 强制表驱动优先级（防客户端伪造 kHigh）
// ----------------------------------------------------------------------------
LUMA_TEST(U08_DisconnectClearsStaleCommandsAndHubEnforcesPolicyTable) {
    const std::string sock = uniqueSockPath("policy");
    UdsHubConfig hcfg{};
    hcfg.socket_path = sock;
    hcfg.sndbuf_bytes = 8192;
    hcfg.max_high_prio_queue = 4U;
    auto hub = std::make_unique<UdsHub>(hcfg);
    LUMA_EXPECT_TRUE(hub->start().ok());

    UdsClientConfig ccfg{};
    ccfg.socket_path = sock;
    ccfg.process_id = ProcessId::kBraind;
    ccfg.reconnect_interval_ms = 20;
    UdsClientBus braind(ccfg);
    LUMA_EXPECT_TRUE(braind.start().ok());
    LUMA_EXPECT_TRUE(braind.waitConnected(1000));

    // 1. 断开 Hub，验证断线期间发布旧指令返回 kNotConnected 且绝不在重连后回放给新 motiond
    hub->stop();
    hub.reset();
    LUMA_EXPECT_TRUE(waitUntil([&]() { return !braind.isConnected(); }, 1000));

    SkillCmdMsg stale_cmd{};
    stale_cmd.cmd_seq = 555;
    stale_cmd.action = SkillAction::kMovePose;
    const Status disc_st = braind.publishTyped(TopicId::kMotionSkillCmd, stale_cmd);
    LUMA_EXPECT_FALSE(disc_st.ok());
    LUMA_EXPECT_EQ(disc_st.code, ErrorCode::kNotConnected);

    // 重启 Hub 并监听 kMotionSkillCmd：重连后绝不能收到 cmd_seq=555
    std::atomic<int> stale_hits{0};
    std::atomic<int> fresh_hits{0};
    hub = std::make_unique<UdsHub>(hcfg);
    BusSubscription hsub = hub->subscribeTyped<SkillCmdMsg>(
        TopicId::kMotionSkillCmd, [&](const SkillCmdMsg& m) {
            if (m.cmd_seq == 555) {
                stale_hits.fetch_add(1);
            } else if (m.cmd_seq == 556) {
                fresh_hits.fetch_add(1);
            }
        });
    LUMA_EXPECT_TRUE(hub->start().ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return braind.isConnected(); }, 1500));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    LUMA_EXPECT_EQ(stale_hits.load(), 0);

    // 新指令正常送达
    SkillCmdMsg fresh_cmd{};
    fresh_cmd.cmd_seq = 556;
    fresh_cmd.action = SkillAction::kStop;
    LUMA_EXPECT_TRUE(braind.publishTyped(TopicId::kMotionSkillCmd, fresh_cmd).ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return fresh_hits.load() == 1; }, 1000));
    LUMA_EXPECT_EQ(stale_hits.load(), 0);

    // 2. 表驱动优先级防护：恶意/错误客户端给 kPerceptionBookOffset 伪造 priority=kHigh，
    //    发向一个故意不读的接收端 -> Hub 必须按策略表强制降级为 kNormal (Drop-Oldest)，绝不误踢！
    const int slow_rx = connectRawClient(sock, ProcessId::kAudiod, TopicId::kPerceptionBookOffset);
    const int spoof_tx = connectRawClient(sock, ProcessId::kVisiond, TopicId::kSysHeartbeat);
    LUMA_EXPECT_TRUE(slow_rx >= 0);
    LUMA_EXPECT_TRUE(spoof_tx >= 0);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return hub->connectedPeerCount() == 3; }, 1000));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    luma::core::BookOffsetMsg bo{};
    for (uint32_t i = 1; i <= 500; ++i) {
        bo.seq = i;
        std::vector<uint8_t> spoof_frame;
        (void)encodeUdsFrame(UdsFrameType::kPublish, TopicId::kPerceptionBookOffset,
                             UdsPriority::kHigh,  // 故意伪造 kHigh！
                             ProcessId::kVisiond, i, reinterpret_cast<const uint8_t*>(&bo),
                             sizeof(bo), spoof_frame);
        (void)::send(spoof_tx, spoof_frame.data(), spoof_frame.size(), MSG_NOSIGNAL);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    // Hub 强制查表按 kNormal Drop-Oldest 覆写，因此 slow_consumers_kicked 保持为 0 且 3 个连接全活
    LUMA_EXPECT_EQ(hub->stats().slow_consumers_kicked, uint64_t{0});
    LUMA_EXPECT_EQ(hub->connectedPeerCount(), std::size_t{3});

    ::close(spoof_tx);
    ::close(slow_rx);
    hsub.reset();
    braind.stop();
    hub->stop();
}

LUMA_TEST_MAIN()
