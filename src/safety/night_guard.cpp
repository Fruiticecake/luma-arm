#include "luma/safety/night_guard.hpp"

#include <atomic>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>

#ifdef __linux__
#include <unistd.h>
#endif

namespace luma::safety {

namespace {

std::atomic<bool> g_sim_silent_latched{false};

std::string_view trimWhitespace(std::string_view sv) noexcept {
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front())) != 0) {
        sv.remove_prefix(1);
    }
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back())) != 0) {
        sv.remove_suffix(1);
    }
    return sv;
}

char toLowerAscii(char c) noexcept {
    if (c >= 'A' && c <= 'Z') {
        return static_cast<char>(c - 'A' + 'a');
    }
    return c;
}

bool equalsIgnoreCase(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (toLowerAscii(a[i]) != toLowerAscii(b[i])) {
            return false;
        }
    }
    return true;
}

bool startsWith(std::string_view s, std::string_view prefix) noexcept {
    return s.size() >= prefix.size() && s.substr(0, prefix.size()) == prefix;
}

bool startsWithIgnoreCase(std::string_view s, std::string_view prefix) noexcept {
    return s.size() >= prefix.size() && equalsIgnoreCase(s.substr(0, prefix.size()), prefix);
}

bool containsIgnoreCase(std::string_view haystack, std::string_view needle) noexcept {
    if (needle.empty()) {
        return true;
    }
    if (haystack.size() < needle.size()) {
        return false;
    }
    const std::size_t limit = haystack.size() - needle.size();
    for (std::size_t i = 0; i <= limit; ++i) {
        if (equalsIgnoreCase(haystack.substr(i, needle.size()), needle)) {
            return true;
        }
    }
    return false;
}

std::string normalizePosixPath(std::string_view raw) {
    std::string collapsed;
    collapsed.reserve(raw.size());
    bool prev_slash = false;
    for (char ch : raw) {
        if (ch == '/') {
            if (!prev_slash) {
                collapsed.push_back('/');
                prev_slash = true;
            }
        } else {
            collapsed.push_back(ch);
            prev_slash = false;
        }
    }

    // Collapse "/./" segments so "/dev/./luma_nexarm" normalizes to "/dev/luma_nexarm".
    std::string out;
    out.reserve(collapsed.size());
    std::size_t i = 0;
    while (i < collapsed.size()) {
        if (i + 2 < collapsed.size() && collapsed[i] == '/' && collapsed[i + 1] == '.' &&
            collapsed[i + 2] == '/') {
            i += 2;
            continue;
        }
        out.push_back(collapsed[i]);
        ++i;
    }
    return out;
}

}  // namespace

bool NightGuard::parseTruthyEnvValue(const char* raw) noexcept {
    if (raw == nullptr) {
        return false;
    }
    const std::string_view sv = trimWhitespace(raw);
    if (sv.empty()) {
        return false;
    }
    return sv == "1" || equalsIgnoreCase(sv, "true") || equalsIgnoreCase(sv, "yes") ||
           equalsIgnoreCase(sv, "on");
}

bool NightGuard::isEnvSilentNight() noexcept {
    return parseTruthyEnvValue(std::getenv(kEnvVarName));
}

void NightGuard::setSimSilentActive(bool active) noexcept {
    g_sim_silent_latched.store(active, std::memory_order_release);
}

bool NightGuard::isSimSilentActive() noexcept {
    return g_sim_silent_latched.load(std::memory_order_acquire);
}

bool NightGuard::isActive(bool local_sim_silent) noexcept {
    return local_sim_silent || isSimSilentActive() || isEnvSilentNight();
}

NightGuardCliVerdict NightGuard::evaluateCli(int argc,
                                             const char* const* argv,
                                             bool env_silent_override,
                                             bool use_real_env) {
    NightGuardCliVerdict v{};
    v.env_silent = use_real_env ? isEnvSilentNight() : env_silent_override;

    if (argv != nullptr && argc > 1) {
        for (int i = 1; i < argc; ++i) {
            if (argv[i] == nullptr) {
                continue;
            }
            const std::string_view arg = trimWhitespace(argv[i]);
            if (arg == "--sim-silent" || equalsIgnoreCase(arg, "--sim-silent=1") ||
                equalsIgnoreCase(arg, "--sim-silent=true")) {
                v.sim_silent_flag = true;
            } else if (equalsIgnoreCase(arg, "--sim-silent=0") ||
                       equalsIgnoreCase(arg, "--sim-silent=false")) {
                v.sim_silent_flag = false;
            } else if (arg == "--execute" || equalsIgnoreCase(arg, "--execute=1") ||
                       equalsIgnoreCase(arg, "--execute=true")) {
                v.execute_requested = true;
            } else if (arg == "--mode" && (i + 1) < argc && argv[i + 1] != nullptr) {
                const std::string_view next_val = trimWhitespace(argv[i + 1]);
                if (next_val == "execute" || next_val == "goto") {
                    v.execute_requested = true;
                }
            } else if (arg == "--mode=execute" || arg == "--mode=goto") {
                v.execute_requested = true;
            }
        }
    }

    const bool latched_silent = use_real_env ? isSimSilentActive() : false;
    v.silent_active = v.env_silent || v.sim_silent_flag || latched_silent;

    if (v.silent_active && v.execute_requested) {
        v.blocked = true;
        v.exit_code = kRefusalExitCode;
        v.reason =
            "[NIGHT-GUARD] REFUSED: physical execution (--execute / --mode execute / --mode goto) "
            "is strictly forbidden while silent-night quarantine (LUMA_SILENT_NIGHT=1 or "
            "--sim-silent) is active.";
    }
    return v;
}

int NightGuard::enforceCliEntry(int argc,
                                const char* const* argv,
                                bool* out_silent_active) {
    const NightGuardCliVerdict verdict = evaluateCli(argc, argv, false, true);
    if (verdict.sim_silent_flag) {
        setSimSilentActive(true);
    }
    if (out_silent_active != nullptr) {
        *out_silent_active = verdict.silent_active;
    }
    if (verdict.blocked) {
        std::cerr << verdict.reason << "\n" << std::flush;
        return verdict.exit_code;
    }
    return 0;
}

bool NightGuard::isForbiddenPhysicalDevice(std::string_view path_or_id) noexcept {
    const std::string_view trimmed = trimWhitespace(path_or_id);
    if (trimmed.empty() || trimmed == "/dev/null" || equalsIgnoreCase(trimmed, "null") ||
        equalsIgnoreCase(trimmed, "none") || equalsIgnoreCase(trimmed, "mock") ||
        equalsIgnoreCase(trimmed, "sim")) {
        return false;
    }

    // 1. GStreamer / V4L2 pipeline strings referencing live cameras.
    if (containsIgnoreCase(trimmed, "v4l2src") || containsIgnoreCase(trimmed, "/dev/video")) {
        return true;
    }

    // 2. Linux /dev/* physical device nodes.
    if (trimmed.front() == '/') {
        const std::string norm = normalizePosixPath(trimmed);
        const std::string_view p(norm);
        if (p == "/dev/null") {
            return false;
        }
        if (startsWith(p, "/dev/luma_") || p == "/dev/luma" ||
            startsWith(p, "/dev/video") ||
            startsWith(p, "/dev/media") ||
            startsWith(p, "/dev/v4l-subdev") ||
            startsWith(p, "/dev/ttyUSB") ||
            startsWith(p, "/dev/ttyACM") ||
            startsWith(p, "/dev/ttyAMA") ||
            startsWith(p, "/dev/ttyS") ||
            startsWith(p, "/dev/ttyFIQ") ||
            startsWith(p, "/dev/i2c-") ||
            startsWith(p, "/dev/snd/") || p == "/dev/snd" ||
            startsWith(p, "/dev/dsp") ||
            startsWith(p, "/dev/audio")) {
            return true;
        }
        return false;
    }

    // 3. ALSA hardware / plugin PCM and mixer identifiers.
    if (startsWithIgnoreCase(trimmed, "hw:") ||
        startsWithIgnoreCase(trimmed, "plughw:") ||
        startsWithIgnoreCase(trimmed, "sysdefault") ||
        startsWithIgnoreCase(trimmed, "dmix:") ||
        startsWithIgnoreCase(trimmed, "dsnoop:") ||
        startsWithIgnoreCase(trimmed, "plug:") ||
        startsWithIgnoreCase(trimmed, "front:") ||
        startsWithIgnoreCase(trimmed, "surround") ||
        startsWithIgnoreCase(trimmed, "iec958") ||
        startsWithIgnoreCase(trimmed, "hdmi:") ||
        equalsIgnoreCase(trimmed, "default") ||
        equalsIgnoreCase(trimmed, "pulse") ||
        equalsIgnoreCase(trimmed, "pipewire")) {
        return true;
    }

    return false;
}

core::Status NightGuard::validateDeviceOpen(std::string_view path_or_id,
                                            bool local_sim_silent) {
    if (!isActive(local_sim_silent)) {
        return core::Status::Ok();
    }
    if (!isForbiddenPhysicalDevice(path_or_id)) {
        return core::Status::Ok();
    }
    const std::string msg =
        "[NIGHT-GUARD] Blocked physical device open in silent-night mode: " +
        std::string(trimWhitespace(path_or_id));
    std::cerr << msg << "\n" << std::flush;
    return core::Status::Error(core::ErrorCode::kSafetyViolation, msg);
}

std::vector<std::string> NightGuard::auditOpenPhysicalDeviceFds(int pid) {
    std::vector<std::string> violations;
#ifdef __linux__
    const int target_pid = (pid > 0) ? pid : static_cast<int>(::getpid());
    const std::filesystem::path fd_dir = "/proc/" + std::to_string(target_pid) + "/fd";
    std::error_code ec;
    if (!std::filesystem::exists(fd_dir, ec)) {
        return violations;
    }
    for (const auto& entry : std::filesystem::directory_iterator(fd_dir, ec)) {
        std::error_code link_ec;
        const std::filesystem::path target = std::filesystem::read_symlink(entry.path(), link_ec);
        if (link_ec) {
            continue;
        }
        const std::string target_str = target.string();
        if (isForbiddenPhysicalDevice(target_str)) {
            violations.push_back(target_str);
        }
    }
#else
    (void)pid;
#endif
    return violations;
}

}  // namespace luma::safety
