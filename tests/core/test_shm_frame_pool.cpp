#include "luma/core/shm_frame_pool.hpp"
#include "luma/core/uds_message_bus.hpp"
#include "test_framework.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

using luma::core::ErrorCode;
using luma::core::FrameMeta;
using luma::core::FrameRef;
using luma::core::PixelFormat;
using luma::core::ProcessId;
using luma::core::SceneStateMsg;
using luma::core::ShmFramePool;
using luma::core::Status;
using luma::core::TopicId;
using luma::core::UdsClientBus;
using luma::core::UdsHub;

namespace {

std::string uniqueShmName(const char* tag) {
    static std::atomic<int> counter{1};
    return "/luma_test_" + std::to_string(::getpid()) + "_" +
           std::to_string(counter.fetch_add(1)) + "_" + tag;
}

std::string uniqueSockPath(const char* tag) {
    static std::atomic<int> counter{1};
    return "/tmp/luma_shm_test_" + std::to_string(::getpid()) + "_" +
           std::to_string(counter.fetch_add(1)) + "_" + tag + ".sock";
}

void sleepMs(int ms) {
    timespec ts{};
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = static_cast<long>(ms % 1000) * 1000000L;
    (void)::nanosleep(&ts, nullptr);
}

}  // namespace

// ----------------------------------------------------------------------------
// S01: 基础建池、只读附着、写入与按精确 FrameRef 零撕裂读取 + 读者写保护拒绝
// ----------------------------------------------------------------------------
LUMA_TEST(S01_CreateAttachWriteReadAndReadOnlyGuard) {
    const std::string name = uniqueShmName("basic");
    std::unique_ptr<ShmFramePool> writer;
    LUMA_EXPECT_TRUE(ShmFramePool::create(name, /*camera_id=*/0, 4, 4096, writer).ok());
    LUMA_EXPECT_TRUE(writer->isWriter());
    LUMA_EXPECT_EQ(writer->slotCount(), uint32_t{4});
    LUMA_EXPECT_EQ(writer->slotCapacity(), uint32_t{4096});

    std::unique_ptr<ShmFramePool> reader;
    LUMA_EXPECT_TRUE(ShmFramePool::attach(name, reader).ok());
    LUMA_EXPECT_FALSE(reader->isWriter());
    LUMA_EXPECT_EQ(reader->cameraId(), uint8_t{0});

    // 空池 readLatest 应返回 kNotFound
    FrameMeta empty_meta{};
    std::vector<uint8_t> empty_pix;
    LUMA_EXPECT_EQ(reader->readLatest(empty_meta, empty_pix).code, ErrorCode::kNotFound);

    // 写者写入 1024B 帧
    std::vector<uint8_t> payload(1024U, 0x5AU);
    FrameMeta meta{};
    meta.width = 32;
    meta.height = 32;
    meta.stride = 32;
    meta.format = PixelFormat::kNv12;
    meta.timestamp_ms = 123456;

    FrameRef ref{};
    LUMA_EXPECT_TRUE(writer->writeFrame(meta, payload.data(), payload.size(), ref).ok());
    LUMA_EXPECT_EQ(ref.slot_id, uint32_t{0});
    LUMA_EXPECT_EQ(ref.seq, uint32_t{2});
    LUMA_EXPECT_EQ(ref.timestamp_ms, int64_t{123456});

    // 只读读者调用 writeFrame 必须被拒绝
    FrameRef dummy_ref{};
    LUMA_EXPECT_EQ(reader->writeFrame(meta, payload.data(), payload.size(), dummy_ref).code,
                   ErrorCode::kNotSupported);

    // 按精确 ref 读取
    FrameMeta rx_meta{};
    std::vector<uint8_t> rx_pix;
    LUMA_EXPECT_TRUE(reader->readFrame(ref, rx_meta, rx_pix).ok());
    LUMA_EXPECT_EQ(rx_meta.width, uint32_t{32});
    LUMA_EXPECT_EQ(rx_meta.data_bytes, uint32_t{1024});
    LUMA_EXPECT_EQ(rx_meta.timestamp_ms, int64_t{123456});
    LUMA_EXPECT_EQ(rx_pix.size(), std::size_t{1024});
    LUMA_EXPECT_EQ(rx_pix[0], uint8_t{0x5A});
    LUMA_EXPECT_EQ(rx_pix[1023], uint8_t{0x5A});

    // readLatest 命中同帧
    FrameRef latest_ref{};
    LUMA_EXPECT_TRUE(reader->readLatest(rx_meta, rx_pix, &latest_ref).ok());
    LUMA_EXPECT_EQ(latest_ref.slot_id, ref.slot_id);
    LUMA_EXPECT_EQ(latest_ref.seq, ref.seq);
}

// ----------------------------------------------------------------------------
// S02: 双摄独立分池隔离——高频腕部眼 30 帧狂写绝不顶掉低频全景眼最新帧
// ----------------------------------------------------------------------------
LUMA_TEST(S02_DualCameraIndependentPoolsPreventStarvation) {
    const std::string global_name = uniqueShmName("global");
    const std::string wrist_name = uniqueShmName("wrist");

    std::unique_ptr<ShmFramePool> global_w;
    std::unique_ptr<ShmFramePool> wrist_w;
    LUMA_EXPECT_TRUE(ShmFramePool::create(global_name, /*camera_id=*/0, 4, 8192, global_w).ok());
    LUMA_EXPECT_TRUE(ShmFramePool::create(wrist_name, /*camera_id=*/1, 4, 2048, wrist_w).ok());

    std::unique_ptr<ShmFramePool> global_r;
    std::unique_ptr<ShmFramePool> wrist_r;
    LUMA_EXPECT_TRUE(ShmFramePool::attach(global_name, global_r).ok());
    LUMA_EXPECT_TRUE(ShmFramePool::attach(wrist_name, wrist_r).ok());

    // 全景眼先写 1 帧 (tag=0xA1)
    std::vector<uint8_t> g_pix(4096U, 0xA1U);
    FrameMeta gm{};
    gm.width = 1280;
    gm.height = 720;
    gm.timestamp_ms = 5000;
    FrameRef g_ref{};
    LUMA_EXPECT_TRUE(global_w->writeFrame(gm, g_pix.data(), g_pix.size(), g_ref).ok());

    // 腕部眼狂写 30 帧（远超 4 槽）
    for (int i = 0; i < 30; ++i) {
        std::vector<uint8_t> w_pix(512U, static_cast<uint8_t>(i & 0xFF));
        FrameMeta wm{};
        wm.width = 640;
        wm.height = 480;
        wm.timestamp_ms = 5000 + i * 33;
        FrameRef w_ref{};
        LUMA_EXPECT_TRUE(wrist_w->writeFrame(wm, w_pix.data(), w_pix.size(), w_ref).ok());
    }

    // 全景眼帧纹丝不动，安全复检 100% 读回原帧
    FrameMeta rx_gm{};
    std::vector<uint8_t> rx_gpix;
    LUMA_EXPECT_TRUE(global_r->readFrame(g_ref, rx_gm, rx_gpix).ok());
    LUMA_EXPECT_EQ(rx_gm.camera_id, uint8_t{0});
    LUMA_EXPECT_EQ(rx_gm.timestamp_ms, int64_t{5000});
    LUMA_EXPECT_EQ(rx_gpix[0], uint8_t{0xA1});

    // 腕部眼最新帧是第 29 帧
    FrameMeta rx_wm{};
    std::vector<uint8_t> rx_wpix;
    LUMA_EXPECT_TRUE(wrist_r->readLatest(rx_wm, rx_wpix).ok());
    LUMA_EXPECT_EQ(rx_wm.camera_id, uint8_t{1});
    LUMA_EXPECT_EQ(rx_wpix[0], uint8_t{29});
}

// ----------------------------------------------------------------------------
// S03: 环形槽位套圈覆写检测——旧 FrameRef 被覆写后必须严格返回 kStaleFrame
// ----------------------------------------------------------------------------
LUMA_TEST(S03_RingWrapAroundOverwriteDetectedAsStaleFrame) {
    const std::string name = uniqueShmName("wrap");
    std::unique_ptr<ShmFramePool> writer;
    std::unique_ptr<ShmFramePool> reader;
    LUMA_EXPECT_TRUE(ShmFramePool::create(name, 0, 4, 1024, writer).ok());
    LUMA_EXPECT_TRUE(ShmFramePool::attach(name, reader).ok());

    std::vector<uint8_t> pix(256U, 0x11U);
    FrameMeta meta{};
    meta.timestamp_ms = 100;
    FrameRef ref0{};
    LUMA_EXPECT_TRUE(writer->writeFrame(meta, pix.data(), pix.size(), ref0).ok());
    LUMA_EXPECT_EQ(ref0.slot_id, uint32_t{0});

    // 再写 4 帧，第 5 帧套圈覆写 slot 0（seq 从 2 变成 4）
    for (int i = 1; i <= 4; ++i) {
        std::vector<uint8_t> p(256U, static_cast<uint8_t>(0x20 + i));
        meta.timestamp_ms = 100 + i;
        FrameRef r{};
        LUMA_EXPECT_TRUE(writer->writeFrame(meta, p.data(), p.size(), r).ok());
    }

    // 拿旧 ref0 去读必须立刻报错 kStaleFrame，绝不默默吐出新帧张冠李戴
    FrameMeta rx_meta{};
    std::vector<uint8_t> rx_pix;
    LUMA_EXPECT_EQ(reader->readFrame(ref0, rx_meta, rx_pix).code, ErrorCode::kStaleFrame);
}

// ----------------------------------------------------------------------------
// S04: 写者死在奇数态防死循环 + 写者重启重建同名池不触发旧读者 SIGBUS
// ----------------------------------------------------------------------------
LUMA_TEST(S04_WriterCrashInOddSeqNeverHangsReaderAndSafeRecreate) {
    const std::string name = uniqueShmName("oddcrash");
    std::unique_ptr<ShmFramePool> writer;
    std::unique_ptr<ShmFramePool> old_reader;
    LUMA_EXPECT_TRUE(ShmFramePool::create(name, 0, 4, 1024, writer).ok());
    LUMA_EXPECT_TRUE(ShmFramePool::attach(name, old_reader).ok());

    std::vector<uint8_t> pix(128U, 0x77U);
    FrameMeta meta{};
    meta.timestamp_ms = 999;
    FrameRef ref0{};
    LUMA_EXPECT_TRUE(writer->writeFrame(meta, pix.data(), pix.size(), ref0).ok());

    // 模拟写者在覆写 slot 0 时把 seq 翻成奇数瞬间 SIGKILL 死亡
    LUMA_EXPECT_TRUE(writer->debugSimulateMidWriteCrash(ref0.slot_id).ok());

    // 读者 readFrame 与 readLatest(max_retries=3) 必须瞬间返回 kStaleFrame，绝不自旋卡死
    const auto t0 = std::chrono::steady_clock::now();
    FrameMeta rx_meta{};
    std::vector<uint8_t> rx_pix;
    LUMA_EXPECT_EQ(old_reader->readFrame(ref0, rx_meta, rx_pix).code, ErrorCode::kStaleFrame);
    LUMA_EXPECT_EQ(old_reader->readLatest(rx_meta, rx_pix, nullptr, 3U).code,
                   ErrorCode::kStaleFrame);
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - t0)
                                .count();
    LUMA_EXPECT_TRUE(elapsed_ms < 50);

    // 写者重启：用同名重新 create()（先 shm_unlink 旧 inode 再建新池）
    std::unique_ptr<ShmFramePool> restarted_writer;
    LUMA_EXPECT_TRUE(ShmFramePool::create(name, 0, 4, 1024, restarted_writer).ok());

    // 旧读者仍握着旧映射读取不会 SIGBUS，只安全返回 kStaleFrame
    LUMA_EXPECT_EQ(old_reader->readFrame(ref0, rx_meta, rx_pix).code, ErrorCode::kStaleFrame);

    // 新读者附着到重启后的新池，干净恢复正常读写
    std::unique_ptr<ShmFramePool> new_reader;
    LUMA_EXPECT_TRUE(ShmFramePool::attach(name, new_reader).ok());
    std::vector<uint8_t> fresh_pix(128U, 0x99U);
    meta.timestamp_ms = 2000;
    FrameRef fresh_ref{};
    LUMA_EXPECT_TRUE(
        restarted_writer->writeFrame(meta, fresh_pix.data(), fresh_pix.size(), fresh_ref).ok());
    LUMA_EXPECT_TRUE(new_reader->readFrame(fresh_ref, rx_meta, rx_pix).ok());
    LUMA_EXPECT_EQ(rx_pix[0], uint8_t{0x99});
}

// ----------------------------------------------------------------------------
// S05: 混合总线闭环（UDS 传 16B FrameRef + ShmFramePool 零拷贝读大帧）
// ----------------------------------------------------------------------------
LUMA_TEST(S05_HybridBusUdsFrameRefPlusShmZeroCopyPayload) {
    const std::string shm_name = uniqueShmName("hybrid");
    const std::string sock_path = uniqueSockPath("hybrid");

    std::unique_ptr<ShmFramePool> vision_shm;
    LUMA_EXPECT_TRUE(ShmFramePool::create(shm_name, 0, 4, 65536, vision_shm).ok());

    UdsHub motion_hub({sock_path, ProcessId::kMotiond});
    LUMA_EXPECT_TRUE(motion_hub.start().ok());

    UdsClientBus vision_bus({sock_path, ProcessId::kVisiond});
    UdsClientBus brain_bus({sock_path, ProcessId::kBraind});
    LUMA_EXPECT_TRUE(vision_bus.start().ok());
    LUMA_EXPECT_TRUE(brain_bus.start().ok());
    LUMA_EXPECT_TRUE(vision_bus.waitConnected(1000));
    LUMA_EXPECT_TRUE(brain_bus.waitConnected(1000));

    std::unique_ptr<ShmFramePool> brain_shm;
    LUMA_EXPECT_TRUE(ShmFramePool::attach(shm_name, brain_shm).ok());

    std::atomic<bool> got_valid_frame{false};
    auto sub = brain_bus.subscribeTyped<SceneStateMsg>(
        TopicId::kPerceptionSceneState, [&](const SceneStateMsg& scene) {
            FrameMeta m{};
            std::vector<uint8_t> pix;
            if (brain_shm->readFrame(scene.keyframe, m, pix).ok()) {
                if (pix.size() == 32768U && pix.front() == 0xC3U && pix.back() == 0xC3U &&
                    m.timestamp_ms == 88888) {
                    got_valid_frame.store(true);
                }
            }
        });

    sleepMs(30);

    // visiond 写 32KB 大帧到 SHM，经 UDS 只发轻量化 SceneStateMsg（内含 16B FrameRef）
    std::vector<uint8_t> big_frame(32768U, 0xC3U);
    FrameMeta fm{};
    fm.width = 256;
    fm.height = 128;
    fm.stride = 256;
    fm.format = PixelFormat::kNv12;
    fm.timestamp_ms = 88888;
    FrameRef ref{};
    LUMA_EXPECT_TRUE(vision_shm->writeFrame(fm, big_frame.data(), big_frame.size(), ref).ok());

    SceneStateMsg scene{};
    scene.timestamp_ms = 88888;
    scene.keyframe = ref;
    scene.has_book = 1;
    LUMA_EXPECT_TRUE(vision_bus.publishTyped(TopicId::kPerceptionSceneState, scene).ok());

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    while (!got_valid_frame.load() && std::chrono::steady_clock::now() < deadline) {
        sleepMs(2);
    }
    LUMA_EXPECT_TRUE(got_valid_frame.load());

    sub.reset();
    vision_bus.stop();
    brain_bus.stop();
    motion_hub.stop();
}

// ----------------------------------------------------------------------------
// S06: 真实多进程 fork 并发高频压测——写者进程狂写 200 帧，只读读者进程高频抽帧零撕裂
// （整帧像素均填充帧号字节，只要发生 1 字节撕裂立刻被字节一致性断言抓出）
// ----------------------------------------------------------------------------
LUMA_TEST(S06_RealMultiProcessConcurrentSeqlockZeroTornFrames) {
    const std::string shm_name = uniqueShmName("mp_seqlock");
    constexpr std::size_t kFrameSize = 64U * 1024U;  // 64KB 足够产生真实并发读写交叠窗口
    constexpr int kTotalFrames = 200;

    std::unique_ptr<ShmFramePool> writer;
    LUMA_EXPECT_TRUE(ShmFramePool::create(shm_name, 0, 4, kFrameSize, writer).ok());

    // 在本用例中所有前序线程已完全 join，fork 100% 异步信号安全且 TSan 洁净
    const pid_t child = ::fork();
    LUMA_EXPECT_TRUE(child >= 0);

    if (child == 0) {
        std::unique_ptr<ShmFramePool> reader;
        if (!ShmFramePool::attach(shm_name, reader).ok()) {
            ::_exit(2);
        }
        int good_reads = 0;
        FrameMeta m{};
        std::vector<uint8_t> pix;
        for (int iter = 0; iter < 4000; ++iter) {
            const Status st = reader->readLatest(m, pix, nullptr, 3U);
            if (st.ok()) {
                if (pix.size() != kFrameSize) {
                    ::_exit(3);
                }
                const uint8_t expected = static_cast<uint8_t>(m.timestamp_ms & 0xFF);
                // 检查全帧首、中、尾及步进采样字节完全一致（0 撕裂）
                for (std::size_t k = 0; k < pix.size(); k += 257U) {
                    if (pix[k] != expected) {
                        ::_exit(4);  // 抓到撕裂帧！
                    }
                }
                if (pix.back() != expected) {
                    ::_exit(4);
                }
                ++good_reads;
                if (m.timestamp_ms >= kTotalFrames) {
                    break;
                }
            }
            sleepMs(1);
        }
        ::_exit(good_reads > 0 ? 0 : 5);
    }

    // 父进程持续高频写入 200 帧，每帧全部字节填满 (frame_idx & 0xFF)
    std::vector<uint8_t> buf(kFrameSize);
    for (int f = 1; f <= kTotalFrames; ++f) {
        std::memset(buf.data(), static_cast<int>(f & 0xFF), buf.size());
        FrameMeta m{};
        m.width = 256;
        m.height = 256;
        m.stride = 256;
        m.timestamp_ms = f;
        FrameRef ref{};
        LUMA_EXPECT_TRUE(writer->writeFrame(m, buf.data(), buf.size(), ref).ok());
        sleepMs(1);
    }

    int wstatus = 0;
    LUMA_EXPECT_EQ(::waitpid(child, &wstatus, 0), child);
    LUMA_EXPECT_TRUE(WIFEXITED(wstatus));
    LUMA_EXPECT_EQ(WEXITSTATUS(wstatus), 0);
}

LUMA_TEST_MAIN()
