#include "luma/hal/audio_device.hpp"
#include "luma/hal/i2c_bus_lock.hpp"
#include "luma/safety/night_guard.hpp"

#include <alsa/asoundlib.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

namespace luma::hal {

namespace {

// Serialize /dev/i2c-7 access across full-duplex playback & capture AlsaAudioDevice instances.
std::mutex g_es8388_i2c_mu;

bool readEs8388Reg(int fd, uint8_t reg, uint8_t& out_val) noexcept {
    if (::write(fd, &reg, 1) != 1) {
        return false;
    }
    return ::read(fd, &out_val, 1) == 1;
}

bool writeEs8388RegVerified(int fd, uint8_t reg, uint8_t val, int max_attempts,
                            int& out_last_err, uint64_t* out_retries = nullptr) noexcept {
    // Fast path: if register already holds the target value, avoid unnecessary write traffic.
    uint8_t existing = 0;
    if (readEs8388Reg(fd, reg, existing) && existing == val) {
        return true;
    }
    for (int attempt = 0; attempt < max_attempts; ++attempt) {
        if (attempt > 0 && out_retries != nullptr) {
            ++(*out_retries);
        }
        const uint8_t payload[2] = {reg, val};
        const ssize_t n = ::write(fd, payload, sizeof(payload));
        if (n == 2) {
            uint8_t got = 0;
            if (readEs8388Reg(fd, reg, got) && got == val) {
                return true;
            }
            out_last_err = EIO;
        } else {
            out_last_err = (n < 0) ? errno : EIO;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
}

void setMixerBool(snd_ctl_t* ctl, const char* name, int val) noexcept {
    snd_ctl_elem_id_t* id = nullptr;
    snd_ctl_elem_value_t* ev = nullptr;
    snd_ctl_elem_id_alloca(&id);
    snd_ctl_elem_value_alloca(&ev);
    snd_ctl_elem_id_set_interface(id, SND_CTL_ELEM_IFACE_MIXER);
    snd_ctl_elem_id_set_name(id, name);
    snd_ctl_elem_value_set_id(ev, id);
    if (snd_ctl_elem_read(ctl, ev) >= 0) {
        snd_ctl_elem_value_set_boolean(ev, 0, val);
        (void)snd_ctl_elem_write(ctl, ev);
    }
}

void setMixerInt(snd_ctl_t* ctl, const char* name, long val) noexcept {
    snd_ctl_elem_id_t* id = nullptr;
    snd_ctl_elem_value_t* ev = nullptr;
    snd_ctl_elem_id_alloca(&id);
    snd_ctl_elem_value_alloca(&ev);
    snd_ctl_elem_id_set_interface(id, SND_CTL_ELEM_IFACE_MIXER);
    snd_ctl_elem_id_set_name(id, name);
    snd_ctl_elem_value_set_id(ev, id);
    if (snd_ctl_elem_read(ctl, ev) >= 0) {
        snd_ctl_elem_value_set_integer(ev, 0, val);
        (void)snd_ctl_elem_write(ctl, ev);
    }
}

void setMixerEnum(snd_ctl_t* ctl, const char* name, unsigned int item_idx) noexcept {
    snd_ctl_elem_id_t* id = nullptr;
    snd_ctl_elem_value_t* ev = nullptr;
    snd_ctl_elem_id_alloca(&id);
    snd_ctl_elem_value_alloca(&ev);
    snd_ctl_elem_id_set_interface(id, SND_CTL_ELEM_IFACE_MIXER);
    snd_ctl_elem_id_set_name(id, name);
    snd_ctl_elem_value_set_id(ev, id);
    if (snd_ctl_elem_read(ctl, ev) >= 0) {
        snd_ctl_elem_value_set_enumerated(ev, 0, item_idx);
        (void)snd_ctl_elem_write(ctl, ev);
    }
}

bool openEs8388I2c(const std::string& dev, uint8_t addr, int max_attempts, int& out_fd,
                   int& out_last_err) noexcept {
    out_fd = -1;
    if (!safety::NightGuard::validateDeviceOpen(dev).ok()) {
        out_last_err = EPERM;
        return false;
    }
    for (int attempt = 0; attempt < max_attempts; ++attempt) {
        const int fd = ::open(dev.c_str(), O_RDWR | O_CLOEXEC);
        if (fd >= 0) {
            if (::ioctl(fd, I2C_SLAVE_FORCE, static_cast<unsigned long>(addr)) >= 0) {
                out_fd = fd;
                return true;
            }
            out_last_err = errno;
            ::close(fd);
        } else {
            out_last_err = errno;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

// Fast hot-path lock: only verify/write DAC format (0x17=0x18) and DAC power (0x04=0x3c)
// without touching ALSA snd_ctl or capture registers (< 2ms when clean, prevents underrun loops).
bool applyFastPlaybackLock(const std::string& i2c_dev, uint8_t i2c_addr,
                           uint64_t* out_retries = nullptr) noexcept {
    std::lock_guard<std::mutex> i2c_lock(g_es8388_i2c_mu);
    I2cBusLock cross_proc_lock("/tmp/luma_i2c7.lock", 150);
    int fd = -1;
    int last_err = 0;
    if (!openEs8388I2c(i2c_dev, i2c_addr, 3, fd, last_err)) {
        return false;
    }
    bool ok = true;
    ok = ok && writeEs8388RegVerified(fd, 0x08, 0x00, 8, last_err, out_retries);
    ok = ok && writeEs8388RegVerified(fd, 0x17, 0x18, 8, last_err, out_retries);
    ok = ok && writeEs8388RegVerified(fd, 0x19, 0x02, 8, last_err, out_retries);
    ok = ok && writeEs8388RegVerified(fd, 0x04, 0x3c, 8, last_err, out_retries);
    ::close(fd);
    return ok;
}

bool cardNameContainsIgnoreCase(const char* haystack, const char* needle) noexcept {
    if (haystack == nullptr || needle == nullptr || *needle == '\0') {
        return false;
    }
    const std::size_t nlen = std::strlen(needle);
    for (const char* p = haystack; *p != '\0'; ++p) {
        std::size_t i = 0;
        while (i < nlen && p[i] != '\0') {
            unsigned char a = static_cast<unsigned char>(p[i]);
            unsigned char b = static_cast<unsigned char>(needle[i]);
            if (a >= 'A' && a <= 'Z') a = static_cast<unsigned char>(a - 'A' + 'a');
            if (b >= 'A' && b <= 'Z') b = static_cast<unsigned char>(b - 'A' + 'a');
            if (a != b) {
                break;
            }
            ++i;
        }
        if (i == nlen) {
            return true;
        }
    }
    return false;
}

}  // namespace

struct AlsaAudioDevice::Impl {
    snd_pcm_t* pcm = nullptr;
    uint8_t playback_lock_passes = 0;
    uint32_t consecutive_zero_chunks = 0;
    core::SteadyMs last_zero_heal_ms = 0;
    core::SteadyMs last_epipe_heal_ms = 0;
};

AlsaAudioDevice::~AlsaAudioDevice() {
    close();
}

core::Status AlsaAudioDevice::applyEs8388I2cFix() noexcept {
    if (safety::NightGuard::isActive()) {
        return core::Status::Error(
            core::ErrorCode::kSafetyViolation,
            "[NIGHT-GUARD] ES8388 ALSA/I2C access blocked in silent-night mode");
    }
    // 1. Re-assert ALSA mixer switches using exact low-level snd_ctl names ONLY for ES8388 cards.
    //    USB speakers/mics (e.g. C-Media 'Device', Linggou 'L6Microphone') must not have their
    //    mixer controls altered by ES8388 board workarounds.
    if (impl_ != nullptr && impl_->pcm != nullptr) {
        snd_pcm_info_t* pcm_info = nullptr;
        snd_pcm_info_alloca(&pcm_info);
        if (snd_pcm_info(impl_->pcm, pcm_info) >= 0) {
            const int card = snd_pcm_info_get_card(pcm_info);
            if (card >= 0) {
                char ctl_name[32] = {0};
                std::snprintf(ctl_name, sizeof(ctl_name), "hw:%d", card);
                snd_ctl_t* ctl = nullptr;
                if (snd_ctl_open(&ctl, ctl_name, 0) >= 0 && ctl != nullptr) {
                    snd_ctl_card_info_t* card_info = nullptr;
                    snd_ctl_card_info_alloca(&card_info);
                    bool is_es8388 = false;
                    if (snd_ctl_card_info(ctl, card_info) >= 0) {
                        is_es8388 =
                            cardNameContainsIgnoreCase(snd_ctl_card_info_get_id(card_info),
                                                       "es8388") ||
                            cardNameContainsIgnoreCase(snd_ctl_card_info_get_name(card_info),
                                                       "es8388") ||
                            cardNameContainsIgnoreCase(snd_ctl_card_info_get_longname(card_info),
                                                       "es8388");
                    }
                    if (is_es8388) {
                        if (cfg_.direction == AudioDirection::kPlayback) {
                            setMixerBool(ctl, "Headphone Switch", 0);
                            setMixerBool(ctl, "Speaker Switch", 1);
                            setMixerBool(ctl, "spk switch", 1);
                            // Disable ES8388 3D phase-shift filter (enum item 0 = 'No 3D  ').
                            setMixerEnum(ctl, "3D Mode", 0);
                        }
                        if (cfg_.capture_mic_source == CaptureMicSource::kHeadsetMicRight) {
                            setMixerBool(ctl, "Main Mic Switch", 0);
                            setMixerBool(ctl, "Headset Mic Switch", 1);
                            setMixerBool(ctl, "Capture Mute", 0);
                            setMixerInt(ctl, "Right Channel Capture Volume", 6);
                        } else {
                            setMixerBool(ctl, "Headset Mic Switch", 0);
                            setMixerBool(ctl, "Main Mic Switch", 1);
                            setMixerBool(ctl, "Capture Mute", 0);
                            setMixerInt(ctl, "Left Channel Capture Volume", 6);
                        }
                    }
                    snd_ctl_close(ctl);
                }
            }
        }
    }

    if (!cfg_.enable_es8388_i2c_fix || cfg_.bits_per_sample != 16 || cfg_.es8388_i2c_dev.empty()) {
        return core::Status::Ok();
    }
    if (const auto ng = safety::NightGuard::validateDeviceOpen(cfg_.es8388_i2c_dev); !ng.ok()) {
        return ng;
    }

    // 2. Self-heal ES8388 I2C registers with readback verification.
    //    ATK-DLRK3588 i2c-7 (shared by ES8388 0x11 and IMX415 0x1a) experiences intermittent
    //    -ENXIO NACKs, causing kernel ES8323 single-shot writes to drop (leaving 0x08=0x80
    //    Master Mode clock clash, 0x03=0x09 MICBIAS off, 0x04=0xc0 DAC off, 0x0c=0x06 ADC
    //    DSP mode corruption, or 0x17=0x1c/0x9c DAC I2S corruption).
    std::lock_guard<std::mutex> i2c_lock(g_es8388_i2c_mu);
    I2cBusLock cross_proc_lock("/tmp/luma_i2c7.lock", 150);

    int last_err = 0;
    int fd = -1;
    for (int attempt = 0; attempt < 10; ++attempt) {
        fd = ::open(cfg_.es8388_i2c_dev.c_str(), O_RDWR | O_CLOEXEC);
        if (fd >= 0) {
            if (::ioctl(fd, I2C_SLAVE_FORCE, static_cast<unsigned long>(cfg_.es8388_i2c_addr)) >=
                0) {
                break;
            }
            last_err = errno;
            ::close(fd);
            fd = -1;
        } else {
            last_err = errno;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (fd < 0) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   std::string("ES8388 I2C open failed: ") +
                                       std::strerror(last_err));
    }

    bool ok = true;
    uint64_t retries = 0;
    // Always enforce I2S Slave Mode (0x08=0x00) so ES8388 never fights RK3588 I2S0 clocks.
    ok = ok && writeEs8388RegVerified(fd, 0x08, 0x00, 25, last_err, &retries);

    if (cfg_.direction == AudioDirection::kPlayback) {
        // Playback critical registers (strictly verified with generous retries against shared
        // i2c-7 contention with IMX415 camera).
        ok = ok && writeEs8388RegVerified(fd, 0x17, 0x18, 25, last_err, &retries);  // DAC 16-bit I2S
        ok = ok && writeEs8388RegVerified(fd, 0x18, 0x02, 25, last_err, &retries);  // DAC 256fs
        ok = ok && writeEs8388RegVerified(fd, 0x19, 0x02, 25, last_err, &retries);  // DAC unmuted
        ok = ok && writeEs8388RegVerified(fd, 0x04, 0x3c, 25, last_err, &retries);  // DAC L/R + LOUT1/2 ON
        ok = ok && writeEs8388RegVerified(fd, 0x02, 0x00, 25, last_err, &retries);  // State machine ON

        // Best-effort heal of shared capture regs so playback open() never fails due to a
        // transient i2c-7 NACK on non-playback ADC registers while capture watchdog heals itself.
        int cap_err = 0;
        (void)writeEs8388RegVerified(fd, 0x03, 0x00, 8, cap_err, &retries);  // ADC + MICBIAS ON
        (void)writeEs8388RegVerified(fd, 0x09, 0x66, 8, cap_err, &retries);  // Mic PGA +18dB
        (void)writeEs8388RegVerified(fd, 0x0a, 0xf8, 8, cap_err, &retries);  // Diff input mux
        (void)writeEs8388RegVerified(fd, 0x0b, 0x82, 8, cap_err, &retries);  // Diff Line 2
        (void)writeEs8388RegVerified(fd, 0x0c, 0x0c, 8, cap_err, &retries);  // ADC 16-bit I2S
        (void)writeEs8388RegVerified(fd, 0x0d, 0x02, 8, cap_err, &retries);  // ADC 256fs
        (void)writeEs8388RegVerified(fd, 0x10, 0x00, 8, cap_err, &retries);  // LADC 0dB
        (void)writeEs8388RegVerified(fd, 0x11, 0x00, 8, cap_err, &retries);  // RADC 0dB
        (void)writeEs8388RegVerified(fd, 0x16, 0x00, 8, cap_err, &retries);  // Noise gate OFF
    } else {
        // Capture path self-heal: cycle 0x02 (0x55 -> 0x00) to lock ADC state machine onto
        // I2S0 clocks, power up ADC + MICBIAS (0x03=0x00), and lock 16-bit I2S (0x0c=0x0c).
        ok = ok && writeEs8388RegVerified(fd, 0x02, 0x55, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x03, 0x00, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x09, 0x66, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x0a, 0xf8, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x0b, 0x82, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x0c, 0x0c, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x0d, 0x02, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x0f, 0x20, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x10, 0x00, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x11, 0x00, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x12, 0x00, 15, last_err, &retries);
        ok = ok && writeEs8388RegVerified(fd, 0x16, 0x00, 15, last_err, &retries);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        ok = ok && writeEs8388RegVerified(fd, 0x02, 0x00, 15, last_err, &retries);
    }

    if (retries > 0) {
        i2c_retry_count_.fetch_add(retries, std::memory_order_release);
    }

    ::close(fd);
    if (!ok) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   std::string("ES8388 I2C self-heal failed: ") +
                                       std::strerror(last_err));
    }

    i2c_fix_count_.fetch_add(1, std::memory_order_release);
    return core::Status::Ok();
}

core::Status AlsaAudioDevice::open(const AudioConfig& cfg) {
    if (cfg.device_name.empty() || cfg.sample_rate_hz == 0 || cfg.channels == 0 ||
        cfg.bits_per_sample != 16) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "invalid AudioConfig");
    }

    if (const auto ng = safety::NightGuard::validateDeviceOpen(cfg.device_name); !ng.ok()) {
        return ng;
    }

    close();

    auto* impl = new Impl();
    const snd_pcm_stream_t stream = (cfg.direction == AudioDirection::kPlayback)
                                        ? SND_PCM_STREAM_PLAYBACK
                                        : SND_PCM_STREAM_CAPTURE;
    int err = snd_pcm_open(&impl->pcm, cfg.device_name.c_str(), stream, 0);
    if (err < 0) {
        delete impl;
        return core::Status::Error(core::ErrorCode::kIoError,
                                   std::string("snd_pcm_open failed: ") + snd_strerror(err));
    }

    snd_pcm_hw_params_t* hw = nullptr;
    snd_pcm_hw_params_alloca(&hw);
    if ((err = snd_pcm_hw_params_any(impl->pcm, hw)) < 0 ||
        (err = snd_pcm_hw_params_set_access(impl->pcm, hw, SND_PCM_ACCESS_RW_INTERLEAVED)) < 0 ||
        (err = snd_pcm_hw_params_set_format(impl->pcm, hw, SND_PCM_FORMAT_S16_LE)) < 0 ||
        (err = snd_pcm_hw_params_set_channels(impl->pcm, hw, cfg.channels)) < 0) {
        snd_pcm_close(impl->pcm);
        delete impl;
        return core::Status::Error(core::ErrorCode::kNotSupported,
                                   std::string("snd_pcm_hw_params format/ch failed: ") +
                                       snd_strerror(err));
    }

    unsigned int rate = cfg.sample_rate_hz;
    if ((err = snd_pcm_hw_params_set_rate_near(impl->pcm, hw, &rate, nullptr)) < 0) {
        snd_pcm_close(impl->pcm);
        delete impl;
        return core::Status::Error(core::ErrorCode::kNotSupported,
                                   std::string("snd_pcm_hw_params_set_rate_near failed: ") +
                                       snd_strerror(err));
    }

    snd_pcm_uframes_t period = cfg.period_frames > 0 ? cfg.period_frames : 960;
    const snd_pcm_uframes_t default_buf_mult = (cfg.direction == AudioDirection::kPlayback) ? 8U : 4U;
    snd_pcm_uframes_t buffer =
        cfg.buffer_frames > 0 ? cfg.buffer_frames : period * default_buf_mult;
    int dir = 0;
    (void)snd_pcm_hw_params_set_period_size_near(impl->pcm, hw, &period, &dir);
    (void)snd_pcm_hw_params_set_buffer_size_near(impl->pcm, hw, &buffer);

    if ((err = snd_pcm_hw_params(impl->pcm, hw)) < 0) {
        snd_pcm_close(impl->pcm);
        delete impl;
        return core::Status::Error(core::ErrorCode::kIoError,
                                   std::string("snd_pcm_hw_params apply failed: ") +
                                       snd_strerror(err));
    }

    if ((err = snd_pcm_prepare(impl->pcm)) < 0) {
        snd_pcm_close(impl->pcm);
        delete impl;
        return core::Status::Error(core::ErrorCode::kIoError,
                                   std::string("snd_pcm_prepare failed: ") + snd_strerror(err));
    }

    cfg_ = cfg;
    cfg_.sample_rate_hz = rate;
    cfg_.period_frames = static_cast<uint32_t>(period);
    cfg_.buffer_frames = static_cast<uint32_t>(buffer);
    impl_ = impl;
    active_mic_source_.store(static_cast<uint8_t>(cfg_.capture_mic_source),
                             std::memory_order_release);
    open_.store(true, std::memory_order_release);

    // 紧接 snd_pcm_prepare() 之后补写 ES8388 0x17=0x18，消除内核驱动 0x1c 导致的倍频失真噪音。
    const auto fix_st = applyEs8388I2cFix();
    if (!fix_st.ok()) {
        // I2C 校准失败不吞掉错误信息，关闭句柄并上报 kIoError 避免放音刺耳噪音。
        close();
        return fix_st;
    }

    return core::Status::Ok();
}

void AlsaAudioDevice::close() noexcept {
    open_.store(false, std::memory_order_release);
    if (impl_ != nullptr) {
        if (impl_->pcm != nullptr) {
            snd_pcm_close(impl_->pcm);
            impl_->pcm = nullptr;
        }
        delete impl_;
        impl_ = nullptr;
    }
}

bool AlsaAudioDevice::isOpen() const noexcept {
    return open_.load(std::memory_order_acquire) && impl_ != nullptr && impl_->pcm != nullptr;
}

core::Status AlsaAudioDevice::readFrames(int16_t* pcm_out,
                                         std::size_t max_frames,
                                         uint32_t timeout_ms,
                                         std::size_t& out_frames) {
    out_frames = 0;
    if (pcm_out == nullptr || max_frames == 0) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "invalid read buffer");
    }
    if (!isOpen()) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "ALSA capture not open");
    }

    if (snd_pcm_state(impl_->pcm) == SND_PCM_STATE_PREPARED) {
        const int start_rc = snd_pcm_start(impl_->pcm);
        if (start_rc < 0 && start_rc != -EBADFD) {
            return core::Status::Error(core::ErrorCode::kIoError,
                                       std::string("snd_pcm_start failed: ") +
                                           snd_strerror(start_rc));
        }
        // Let kernel DAPM finish its I2C sequence on start, then self-heal dropped -ENXIO writes.
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        (void)applyEs8388I2cFix();
    }

    if (timeout_ms > 0) {
        const int wait_rc = snd_pcm_wait(impl_->pcm, static_cast<int>(timeout_ms));
        if (wait_rc == 0) {
            return core::Status::Error(core::ErrorCode::kTimeout, "ALSA capture wait timeout");
        }
        if (wait_rc < 0) {
            if (wait_rc == -EPIPE) {
                (void)snd_pcm_prepare(impl_->pcm);
                return core::Status::Error(core::ErrorCode::kIoError, "ALSA capture XRUN");
            }
            return core::Status::Error(core::ErrorCode::kIoError,
                                       std::string("snd_pcm_wait failed: ") +
                                           snd_strerror(wait_rc));
        }
    }

    const snd_pcm_sframes_t rc =
        snd_pcm_readi(impl_->pcm, pcm_out, static_cast<snd_pcm_uframes_t>(max_frames));
    if (rc == -EPIPE) {
        (void)snd_pcm_prepare(impl_->pcm);
        return core::Status::Error(core::ErrorCode::kIoError, "ALSA capture overrun (-EPIPE)");
    }
    if (rc == -ESTRPIPE) {
        (void)snd_pcm_resume(impl_->pcm);
        (void)snd_pcm_prepare(impl_->pcm);
        return core::Status::Error(core::ErrorCode::kIoError, "ALSA capture suspended");
    }
    if (rc == -EAGAIN) {
        return core::Status::Error(core::ErrorCode::kTimeout, "ALSA capture EAGAIN");
    }
    if (rc < 0) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   std::string("snd_pcm_readi failed: ") +
                                       snd_strerror(static_cast<int>(rc)));
    }

    out_frames = static_cast<std::size_t>(rc);

    // Full-duplex self-healing watchdog: if concurrent playback hw_params or kernel i2c-7
    // -ENXIO NACK stalls ES8388 ADC or flips 0x0c to DSP mode (0x06), samples either collapse
    // to exact 0 or tiny unipolar values [0, 32] (no negative half-wave). A live bipolar mic
    // always spans both negative and positive thermal floor; >= 8 consecutive abnormal chunks
    // (160ms) triggers an automatic ES8388 capture register self-heal (rate-limited to 1s).
    if (cfg_.enable_es8388_i2c_fix && cfg_.direction == AudioDirection::kCapture && out_frames > 0) {
        const std::size_t ch = std::max<std::size_t>(1, cfg_.channels);
        const std::size_t active_ch =
            static_cast<std::size_t>(captureChannelIndex(cfg_.capture_mic_source)) % ch;
        int16_t min_s = 32767;
        int16_t max_s = -32768;
        for (std::size_t i = 0; i < out_frames; ++i) {
            const int16_t s = pcm_out[i * ch + active_ch];
            if (s < min_s) min_s = s;
            if (s > max_s) max_s = s;
        }
        const bool adc_abnormal = (min_s >= 0 && max_s <= 32);
        if (adc_abnormal) {
            ++impl_->consecutive_zero_chunks;
            const core::SteadyMs now_ms = core::steadyNowMs();
            if (impl_->consecutive_zero_chunks >= 8 &&
                (now_ms - impl_->last_zero_heal_ms) >= 1000) {
                impl_->consecutive_zero_chunks = 0;
                impl_->last_zero_heal_ms = now_ms;
                dead_adc_recovery_count_.fetch_add(1, std::memory_order_release);
                (void)applyEs8388I2cFix();
            }
        } else {
            impl_->consecutive_zero_chunks = 0;
        }
    }

    return core::Status::Ok();
}

core::Status AlsaAudioDevice::writeFrames(const int16_t* pcm_in,
                                          std::size_t num_frames,
                                          uint32_t timeout_ms,
                                          std::size_t& out_frames) {
    out_frames = 0;
    if (pcm_in == nullptr || num_frames == 0) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "invalid write buffer");
    }
    if (!isOpen()) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "ALSA playback not open");
    }

    // After drain() with close_when_idle=false, PCM rests in SETUP; re-prepare and re-apply fixes.
    const snd_pcm_state_t init_state = snd_pcm_state(impl_->pcm);
    if (init_state == SND_PCM_STATE_SETUP) {
        const int prep = snd_pcm_prepare(impl_->pcm);
        if (prep < 0) {
            return core::Status::Error(core::ErrorCode::kIoError,
                                       std::string("ALSA setup prepare failed: ") +
                                           snd_strerror(prep));
        }
        impl_->playback_lock_passes = 0;
        (void)applyEs8388I2cFix();
    }

    std::size_t written = 0;
    const std::size_t bytes_per_frame =
        static_cast<std::size_t>(cfg_.channels) * sizeof(int16_t);
    const auto* byte_ptr = reinterpret_cast<const uint8_t*>(pcm_in);

    while (written < num_frames && isOpen()) {
        const snd_pcm_sframes_t rc = snd_pcm_writei(
            impl_->pcm, byte_ptr + written * bytes_per_frame,
            static_cast<snd_pcm_uframes_t>(num_frames - written));
        if (rc > 0) {
            written += static_cast<std::size_t>(rc);
            if (impl_->playback_lock_passes < 3 &&
                snd_pcm_state(impl_->pcm) == SND_PCM_STATE_RUNNING) {
                ++impl_->playback_lock_passes;
                if (cfg_.enable_es8388_i2c_fix && cfg_.bits_per_sample == 16 &&
                    !cfg_.es8388_i2c_dev.empty()) {
                    uint64_t fast_retries = 0;
                    if (applyFastPlaybackLock(cfg_.es8388_i2c_dev, cfg_.es8388_i2c_addr,
                                              &fast_retries)) {
                        i2c_fix_count_.fetch_add(1, std::memory_order_release);
                    }
                    if (fast_retries > 0) {
                        i2c_retry_count_.fetch_add(fast_retries, std::memory_order_release);
                    }
                }
            }
            continue;
        }
        if (rc == -EAGAIN) {
            const int wait_rc = snd_pcm_wait(
                impl_->pcm, timeout_ms > 0 ? static_cast<int>(timeout_ms) : 100);
            if (wait_rc == 0) {
                out_frames = written;
                return core::Status::Error(core::ErrorCode::kTimeout, "ALSA write timeout");
            }
            if (wait_rc < 0 && wait_rc != -EPIPE) {
                out_frames = written;
                return core::Status::Error(core::ErrorCode::kIoError,
                                           std::string("snd_pcm_wait failed: ") +
                                               snd_strerror(wait_rc));
            }
            continue;
        }
        if (rc == -EPIPE || rc == -EBADFD) {
            const int prep = snd_pcm_prepare(impl_->pcm);
            if (prep < 0) {
                out_frames = written;
                return core::Status::Error(core::ErrorCode::kIoError,
                                           std::string("ALSA underrun prepare failed: ") +
                                               snd_strerror(prep));
            }
            const core::SteadyMs now_ms = core::steadyNowMs();
            if ((now_ms - impl_->last_epipe_heal_ms) >= 1000) {
                impl_->last_epipe_heal_ms = now_ms;
                impl_->playback_lock_passes = 0;
                if (cfg_.enable_es8388_i2c_fix && cfg_.bits_per_sample == 16 &&
                    !cfg_.es8388_i2c_dev.empty()) {
                    uint64_t fast_retries = 0;
                    if (applyFastPlaybackLock(cfg_.es8388_i2c_dev, cfg_.es8388_i2c_addr,
                                              &fast_retries)) {
                        i2c_fix_count_.fetch_add(1, std::memory_order_release);
                    }
                    if (fast_retries > 0) {
                        i2c_retry_count_.fetch_add(fast_retries, std::memory_order_release);
                    }
                }
            }
            continue;
        }
        if (rc == -ESTRPIPE) {
            (void)snd_pcm_resume(impl_->pcm);
            (void)snd_pcm_prepare(impl_->pcm);
            impl_->playback_lock_passes = 0;
            (void)applyEs8388I2cFix();
            continue;
        }
        out_frames = written;
        return core::Status::Error(core::ErrorCode::kIoError,
                                   std::string("snd_pcm_writei failed: ") +
                                       snd_strerror(static_cast<int>(rc)));
    }

    out_frames = written;
    return core::Status::Ok();
}

core::Status AlsaAudioDevice::drain() {
    if (!isOpen()) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "ALSA not open");
    }
    const int err = snd_pcm_drain(impl_->pcm);
    if (err < 0) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   std::string("snd_pcm_drain failed: ") + snd_strerror(err));
    }
    return core::Status::Ok();
}

core::Status AlsaAudioDevice::drop() {
    if (!isOpen()) {
        return core::Status::Ok();
    }
    const int err = snd_pcm_drop(impl_->pcm);
    if (err < 0) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   std::string("snd_pcm_drop failed: ") + snd_strerror(err));
    }
    return core::Status::Ok();
}

AudioDiagnostics AlsaAudioDevice::diagnostics() const noexcept {
    AudioDiagnostics diag{};
    diag.i2c_fix_count = i2c_fix_count_.load(std::memory_order_acquire);
    diag.i2c_retry_count = i2c_retry_count_.load(std::memory_order_acquire);
    diag.dead_adc_recovery_count = dead_adc_recovery_count_.load(std::memory_order_acquire);
    diag.active_mic_source =
        static_cast<CaptureMicSource>(active_mic_source_.load(std::memory_order_acquire));
    return diag;
}

}  // namespace luma::hal
