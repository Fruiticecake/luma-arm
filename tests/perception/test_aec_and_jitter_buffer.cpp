#include <cassert>
#include <cstdint>
#include <iostream>
#include <vector>

#include "luma/perception/aec_engine.hpp"

int main() {
    using namespace luma::perception;

    // 1. FarEndReferenceRing SPSC wraparound + zero-pad on underrun
    FarEndReferenceRing ring(320U);
    std::vector<int16_t> in_a(200U, 123);
    assert(ring.push(in_a.data(), in_a.size()) == 200U);
    assert(ring.available() == 200U);

    std::vector<int16_t> out_a(160U, -1);
    assert(ring.popOrZeroPad(out_a.data(), out_a.size()) == 160U);
    assert(out_a[0] == 123 && out_a[159] == 123);
    assert(ring.available() == 40U);

    // Pop past available -> remaining 120 samples must be zero-padded
    assert(ring.popOrZeroPad(out_a.data(), out_a.size()) == 40U);
    assert(out_a[39] == 123 && out_a[40] == 0 && out_a[159] == 0);

    // 2. AEC3 2 x 10ms split contract
    PassthroughAecEngine aec;
    std::vector<int16_t> near_20ms(kAecFrameSamples20ms, 42);
    std::vector<int16_t> clean_20ms(kAecFrameSamples20ms, 0);
    // Direct 20ms into process10ms MUST fail with kInvalidArg
    assert(aec.process10ms(near_20ms.data(), clean_20ms.data(), kAecFrameSamples20ms).code ==
           luma::core::ErrorCode::kInvalidArg);
    // process20ms splits into 2 x 10ms cleanly
    assert(aec.process20ms(near_20ms.data(), clean_20ms.data(), kAecFrameSamples20ms).ok());
    assert(aec.subFramesProcessed() == 2U);
    assert(clean_20ms[0] == 42 && clean_20ms[319] == 42);

    // 3. AdaptiveJitterBuffer: out-of-order reorder, PLC silence, late drop, barge-in flush
    AdaptiveJitterBuffer jb(2U, 8U);
    jb.push(10U, std::vector<int16_t>(320U, 10));
    // Not primed yet (needs 2 frames)
    std::vector<int16_t> popped;
    assert(!jb.popNext(popped));

    // Push seq 12 (skipping 11) -> primes starting at 10
    jb.push(12U, std::vector<int16_t>(320U, 12));
    assert(jb.popNext(popped) && popped[0] == 10);

    // Missing seq 11 triggers zero-PCM PLC
    assert(jb.popNext(popped) && popped.size() == 320U && popped[0] == 0);
    assert(jb.stats().plc_concealed == 1U);

    // Late packet seq 9 is dropped
    jb.push(9U, std::vector<int16_t>(320U, 9));
    assert(jb.stats().late_dropped == 1U);

    // seq 12 pops cleanly
    assert(jb.popNext(popped) && popped[0] == 12);

    // Instant barge-in flush clears all buffered frames
    jb.push(20U, std::vector<int16_t>(320U, 20));
    jb.push(21U, std::vector<int16_t>(320U, 21));
    assert(jb.flush() == 2U);
    assert(jb.bufferedFrames() == 0U);
    assert(!jb.popNext(popped));

    // 4. EchoGuardAecEngine: bit-exact passthrough on silence, echo suppression on single-talk
    //    speaker playback, and double-talk punch-through on loud barge-in or hardware DOA wake.
    EchoGuardConfig eg_cfg{};
    eg_cfg.barge_in_confirm_subframes = 2U;
    EchoGuardAecEngine eg(eg_cfg);

    std::vector<int16_t> quiet_speech(320U, 650);
    std::vector<int16_t> eg_out(320U, 0);
    assert(eg.process20ms(quiet_speech.data(), eg_out.data(), 320U).ok());
    assert(eg_out[0] == 650 && eg_out[319] == 650);
    assert(eg.stats().passthrough_subframes == 2U);

    // Speaker plays loud far-end audio (RMS=2000), mic hears attenuated echo (RMS=900) -> zeroed!
    std::vector<int16_t> far_loud(320U, 2000);
    std::vector<int16_t> near_echo(320U, 900);
    eg.pushFarEndReference(far_loud.data(), far_loud.size());
    assert(eg.process20ms(near_echo.data(), eg_out.data(), 320U).ok());
    assert(eg_out[0] == 0 && eg_out[319] == 0);
    assert(eg.stats().suppressed_subframes == 2U);

    // Near-end user barges in loudly (RMS=5500 > 2.2 * expected_echo) -> punches through!
    std::vector<int16_t> near_barge(320U, 5500);
    eg.pushFarEndReference(far_loud.data(), far_loud.size());
    assert(eg.process20ms(near_barge.data(), eg_out.data(), 320U).ok());
    assert(eg_out[160] == 5500 && eg_out[319] == 5500);
    assert(eg.stats().double_talk_subframes >= 1U);

    // requestReset() clears speaker tail so next quiet speech passes immediately
    eg.requestReset();
    std::fill(eg_out.begin(), eg_out.end(), 0);
    assert(eg.process20ms(quiet_speech.data(), eg_out.data(), 320U).ok());
    assert(eg_out[0] == 650);

    std::cout << "test_aec_and_jitter_buffer PASSED\n";
    return 0;
}
