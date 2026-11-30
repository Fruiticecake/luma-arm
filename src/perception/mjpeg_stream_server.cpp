#include "luma/perception/mjpeg_stream_server.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <opencv2/imgcodecs.hpp>
#include <string>

namespace luma::perception {

namespace {

constexpr int kMaxClients = 4;

bool sendAll(int fd, const char* data, std::size_t len) noexcept {
    std::size_t sent = 0;
    while (sent < len) {
        const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) {
            return false;
        }
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

bool sendStr(int fd, const std::string& s) noexcept {
    return sendAll(fd, s.data(), s.size());
}

}  // namespace

MjpegStreamServer::~MjpegStreamServer() {
    stop();
}

bool MjpegStreamServer::start(uint16_t port) {
    stop();

    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return false;
    }

    int opt = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(port);

    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return false;
    }
    if (::listen(fd, 8) < 0) {
        ::close(fd);
        return false;
    }

    listen_fd_ = fd;
    port_ = port;
    running_.store(true, std::memory_order_release);
    accept_thread_ = std::thread(&MjpegStreamServer::acceptLoop, this);
    return true;
}

void MjpegStreamServer::stop() noexcept {
    running_.store(false, std::memory_order_release);
    if (listen_fd_ >= 0) {
        ::shutdown(listen_fd_, SHUT_RDWR);
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
    frame_cv_.notify_all();
    if (accept_thread_.joinable()) {
        accept_thread_.join();
    }
}

void MjpegStreamServer::updateFrame(const cv::Mat& bgr_frame, int jpeg_quality) {
    if (!running_.load(std::memory_order_acquire) || bgr_frame.empty()) {
        return;
    }

    std::vector<uint8_t> encoded;
    const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality};
    if (!cv::imencode(".jpg", bgr_frame, encoded, params)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lk(frame_mtx_);
        latest_jpeg_.swap(encoded);
        ++frame_seq_;
    }
    frame_cv_.notify_all();
}

void MjpegStreamServer::acceptLoop() {
    while (running_.load(std::memory_order_acquire)) {
        sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        const int client_fd =
            ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&client_addr), &client_len);
        if (client_fd < 0) {
            if (!running_.load(std::memory_order_acquire)) {
                break;
            }
            continue;
        }

        if (active_clients_.load(std::memory_order_acquire) >= kMaxClients) {
            const std::string busy =
                "HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\n\r\nBusy\n";
            sendStr(client_fd, busy);
            ::close(client_fd);
            continue;
        }

        active_clients_.fetch_add(1, std::memory_order_acq_rel);
        std::thread(&MjpegStreamServer::serveClient, this, client_fd).detach();
    }
}

void MjpegStreamServer::serveClient(int client_fd) {
    timeval tv{};
    tv.tv_sec = 2;
    tv.tv_usec = 0;
    ::setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    char req_buf[1024]{};
    const ssize_t req_len = ::recv(client_fd, req_buf, sizeof(req_buf) - 1, 0);
    if (req_len > 0) {
        const std::string req(req_buf, static_cast<std::size_t>(req_len));
        if (req.rfind("GET /stream", 0) == 0) {
            const std::string hdr =
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                "Cache-Control: no-cache, private\r\n"
                "Pragma: no-cache\r\n"
                "Connection: close\r\n\r\n";
            if (sendStr(client_fd, hdr)) {
                uint64_t last_seq = 0;
                std::vector<uint8_t> jpg_copy;
                while (running_.load(std::memory_order_acquire)) {
                    {
                        std::unique_lock<std::mutex> lk(frame_mtx_);
                        frame_cv_.wait_for(lk, std::chrono::milliseconds(500), [&] {
                            return !running_.load(std::memory_order_acquire) ||
                                   frame_seq_ != last_seq;
                        });
                        if (!running_.load(std::memory_order_acquire)) {
                            break;
                        }
                        if (frame_seq_ == last_seq || latest_jpeg_.empty()) {
                            continue;
                        }
                        last_seq = frame_seq_;
                        jpg_copy = latest_jpeg_;
                    }

                    const std::string part_hdr =
                        "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                        std::to_string(jpg_copy.size()) + "\r\n\r\n";
                    if (!sendStr(client_fd, part_hdr) ||
                        !sendAll(client_fd, reinterpret_cast<const char*>(jpg_copy.data()),
                                 jpg_copy.size()) ||
                        !sendAll(client_fd, "\r\n", 2)) {
                        break;
                    }
                }
            }
        } else {
            const std::string html =
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: text/html; charset=utf-8\r\n"
                "Cache-Control: no-cache\r\n"
                "Connection: close\r\n\r\n"
                "<!doctype html><html><head><meta charset=\"utf-8\">"
                "<title>Luma Vision Debug Stream</title></head>"
                "<body style=\"margin:0;background:#111;color:#eee;font-family:sans-serif;"
                "display:flex;flex-direction:column;align-items:center;padding:12px;\">"
                "<h3 style=\"margin:6px 0 10px;\">Luma Live Vision & Servo HUD</h3>"
                "<img src=\"/stream\" style=\"max-width:96vw;max-height:88vh;"
                "border:2px solid #2b6;background:#000;\" />"
                "</body></html>";
            sendStr(client_fd, html);
        }
    }

    ::close(client_fd);
    active_clients_.fetch_sub(1, std::memory_order_acq_rel);
}

}  // namespace luma::perception
