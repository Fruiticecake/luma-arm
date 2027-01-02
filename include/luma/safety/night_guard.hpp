#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::safety {

// ============================================================================
// NightGuard: Global Silent-Night Hardware Quarantine Gate (F01 / Issue #36)
//
// Enforces 4 hard safety invariants whenever LUMA_SILENT_NIGHT=1 is present in
// the process environment OR --sim-silent is passed on the command line:
//   1. Process-entry refusal: if physical actuation (--execute / --mode execute
//      / --mode goto) is requested while silent-night mode is active, log
//      [NIGHT-GUARD] refusal immediately and exit with code 2 BEFORE touching
//      any device.
//   2. Zero physical device opens: strictly forbid opening /dev/luma_*,
//      /dev/video*, /dev/ttyUSB*, /dev/ttyACM*, /dev/ttyAMA*, /dev/ttyS*,
//      /dev/i2c-*, /dev/snd/*, hw:*, plughw:*, default, etc.
//   3. Automatic mock/sim/null transport routing for bridges and daemons.
//   4. Auditable /proc/<pid>/fd verification confirming 0 open physical fds.
// ============================================================================

struct NightGuardCliVerdict {
    bool silent_active = false;
    bool env_silent = false;
    bool sim_silent_flag = false;
    bool execute_requested = false;
    bool blocked = false;
    int exit_code = 0;
    std::string reason;
};

class NightGuard {
public:
    static constexpr int kRefusalExitCode = 2;
    static constexpr const char* kEnvVarName = "LUMA_SILENT_NIGHT";

    // Parse truthy env value ("1", "true", "yes", "on", case-insensitive).
    static bool parseTruthyEnvValue(const char* raw) noexcept;

    // True if OS environment variable LUMA_SILENT_NIGHT holds a truthy value.
    static bool isEnvSilentNight() noexcept;

    // Process-wide latch set when --sim-silent is parsed at CLI entry.
    static void setSimSilentActive(bool active) noexcept;
    static bool isSimSilentActive() noexcept;

    // True if local_sim_silent, process --sim-silent latch, or LUMA_SILENT_NIGHT=1 is active.
    static bool isActive(bool local_sim_silent = false) noexcept;

    // Pure CLI evaluation against silent-night quarantine rules.
    static NightGuardCliVerdict evaluateCli(int argc,
                                            const char* const* argv,
                                            bool env_silent_override = false,
                                            bool use_real_env = true);

    // Process-entry guard for main(argc, argv):
    //   - Latches setSimSilentActive(true) if --sim-silent is present.
    //   - Writes verdict.silent_active into *out_silent_active (if non-null).
    //   - If silent mode is active AND physical execution is requested, logs
    //     [NIGHT-GUARD] refusal to stderr and returns kRefusalExitCode (2).
    //   - Returns 0 when allowed to proceed.
    static int enforceCliEntry(int argc,
                               const char* const* argv,
                               bool* out_silent_active = nullptr);

    static int enforceCliEntry(int argc,
                               char* const* argv,
                               bool* out_silent_active = nullptr) {
        return enforceCliEntry(argc, static_cast<const char* const*>(argv), out_silent_active);
    }

    // Returns true if path_or_id names a physical peripheral or ALSA hardware
    // endpoint forbidden during silent-night / --sim-silent operation.
    static bool isForbiddenPhysicalDevice(std::string_view path_or_id) noexcept;

    // Validates opening a device path/identifier under current NightGuard state.
    // Returns ErrorCode::kSafetyViolation (and logs [NIGHT-GUARD]) if silent
    // mode is active and path_or_id is a forbidden physical device.
    static core::Status validateDeviceOpen(std::string_view path_or_id,
                                           bool local_sim_silent = false);

    // Inspects /proc/<pid>/fd (pid <= 0 inspects current process) on Linux and
    // returns any open file descriptor symlink targets matching forbidden
    // physical hardware devices. Must be empty in silent-night mode.
    static std::vector<std::string> auditOpenPhysicalDeviceFds(int pid = 0);
};

}  // namespace luma::safety
