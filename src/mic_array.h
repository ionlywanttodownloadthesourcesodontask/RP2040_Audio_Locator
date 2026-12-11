#pragma once
#include <cstddef>
#include <cstdint>
#include "pico/types.h"

// Sipeed 6+1 mic array (MSM261S4030H0 I2S MEMS mics) on one PIO state machine.
// All 4 data lines are sampled on the same bit-clock edge -> sample-synchronous channels.
//
// Slot numbering: slot = line * 2 + half
//   line = 0..3 (MIC_D0..MIC_D3), half = 0 (WS low / "left"), 1 (WS high / "right")
//   Slots 0..5 = the 6 outer mics, center mic shows up on slot 6 or 7 (if D3 is wired).
namespace mic_array {

    constexpr uint kNumLines      = 4;
    constexpr uint kNumSlots      = 8;
    constexpr uint kRingFrames    = 1024;   // DMA ring, ~21 ms at 48.8 kHz
    constexpr uint kMaxReadFrames = 768;    // keep a margin from the DMA write head

    struct Config {
        uint pin_data0      = 2;      // MIC_D0; D1..D3 must be pin_data0+1..+3
        uint pin_sck        = 6;      // MIC_CK; MIC_WS must be pin_sck+1
        uint sample_rate_hz = 48000;  // requested; actual is rounded to an integer PIO divider
    };

    // Starts the clocks and continuous DMA capture. Runs forever in the background.
    bool init(const Config& cfg = Config{});

    // Actual sample rate after divider rounding.
    uint32_t sample_rate();

    // Total frames captured since init (one frame = one sample on every slot).
    uint32_t frames_captured();

    // Copy out the most recent n_frames (oldest first) as signed 24-bit samples.
    // out[slot] may be nullptr to skip that slot. Returns false if not enough data
    // yet, n_frames too large, or the DMA overwrote data while we were reading.
    bool read_latest(int32_t* const out[kNumSlots], size_t n_frames);

    // Copy frames [first_frame, first_frame + n_frames) by absolute index (see frames_captured()).
    // Fails if they aren't fully captured yet or have already been overwritten in the ring.
    bool read_frames(uint32_t first_frame, size_t n_frames, int32_t* const out[kNumSlots]);

    // Debug: raw 32-bit slot words of the most recent frame, MSB = first bit clock.
    // Expected layout: bit 31 = junk (I2S 1-clock delay), bits 30..7 = sample, bits 6..0 ~ 0.
    bool read_latest_raw(uint32_t out[kNumSlots]);

}  // namespace mic_array