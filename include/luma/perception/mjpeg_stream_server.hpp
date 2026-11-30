#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

namespace luma::perception {

/**
 * @brief 轻量级零外部依赖 HTTP MJPEG 旁路图传调试服务器（对应 HLD 旁路图传输出）。
 *
 * 浏览器直接访问 http://<板卡IP>:<port>/ 即可实时观看带 YOLOv5 检测框、
 * 视觉伺服死区框与状态叠加的实时画面，支持多客户端并自动屏蔽 SIGPIPE。
 */
class MjpegStreamServer {
public:
    MjpegStreamServer() = default;
    ~MjpegStreamServer();

    MjpegStreamServer(const MjpegStreamServer&) = delete;
    MjpegStreamServer& operator=(const MjpegStreamServer&) = delete;

    /**
     * @brief 在指定 TCP 端口启动监听与后台接收线程。
     */
    bool start(uint16_t port = 8088);

    /**
     * @brief 停止服务、唤醒所有等待帧的客户端线程并释放套接字。
     */
    void stop() noexcept;

    /**
     * @brief 将最新带叠加层的 BGR 画面压缩为 JPEG 并广播给连接中的浏览器。
     *        JPEG 编码完全在互斥锁外完成，避免持锁分配堆内存（CS-001）。
     */
    void updateFrame(const cv::Mat& bgr_frame, int jpeg_quality = 75);

    uint16_t port() const noexcept { return port_; }
    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }

private:
    void acceptLoop();
    void serveClient(int client_fd);

    int listen_fd_ = -1;
    uint16_t port_ = 0;
    std::atomic<bool> running_{false};
    std::atomic<int> active_clients_{0};
    std::thread accept_thread_;

    std::mutex frame_mtx_;
    std::condition_variable frame_cv_;
    std::vector<uint8_t> latest_jpeg_;
    uint64_t frame_seq_ = 0;
};

}  // namespace luma::perception
