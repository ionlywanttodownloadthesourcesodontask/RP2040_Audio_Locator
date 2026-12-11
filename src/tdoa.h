#pragma once
#include <cstddef>
#include <cstdint>
#include "pico/types.h"

// Beacon direction finder for the Sipeed 6+1 mic array.
//
//   1. Detect    : one mic, 64-frame blocks, high-passed energy vs. noise floor. Triggers
//                  only where it goes from quiet to loud (a sound's onset). The floor is the
//                  quietest ~5 ms in the last ~250 ms, so the sound can't drag it up.
//   2. Baseband  : each mic is mixed down around the band we play (18-22 kHz -> +/-2 kHz),
//                  low-pass filtered and decimated (48.8 kHz -> 12.2 kHz). Everything after
//                  this only sees the beacon's band and runs on ~4x fewer samples.
//   3. Recognize : complex matched filter against the known sound -> envelope; reject others.
//   4. Echoes    : first strong envelope peak = direct path; only a short gate around it.
//   5. Direction : port of the tagalong fit_delays() method:
//                  - per pair: delay = peak of the ENVELOPE of the cross-correlation,
//                    interpolated to 1/16 of a baseband sample
//                  - weighted, outlier-robust least-squares plane-wave fit over all pairs
//   6. Beat lock : after 2 sounds on the expected period the result is marked locked.
//                  Later-than-beat sounds are echoes; earlier ones take over the beat.
//
// RTOS notes: no blocking, no sleeps, no heap. Call poll() from ONE core/task every 1-5 ms.
// A Locator is ~50 KB: make it static/global. Call mic_array::init() before begin().
namespace tdoa {

constexpr uint kMaxMics      = 7;                                // 6 outer + optional center
constexpr uint kMaxPairs     = kMaxMics * (kMaxMics - 1) / 2;    // 21
constexpr uint kBlockFrames  = 64;                               // detector block
constexpr uint kPreFrames    = 144;                              // window starts before trigger
constexpr uint kWindowFrames = 768;                              // analysis window (full rate)
constexpr int  kMaxLpf       = 48;                               // decimation filter taps
constexpr int  kMaxBb        = 400;                              // baseband samples per window
constexpr int  kMaxTb        = 320;                              // baseband template length
constexpr int  kMaxLagB      = 16;                               // +/- lag search (baseband)
constexpr int  kMaxGateB     = 24;                               // gate half-width (baseband)
constexpr int  kMaxPulseB    = 2 * (kMaxGateB + kMaxLagB) + 1;
constexpr int  kMinGateExtra = 8;                                // in full-rate samples

enum class Signal : uint8_t {
    Chirp,       // linear chirp chirp_f0_hz -> chirp_f1_hz, chirp_ms long (make_chirp.py)
    GapBeacon,   // friend's gap-beacon.wav: 18-22 kHz noise code (beacon_template.h)
};

struct Config {
    // Geometry
    float mic_radius_m    = 0.040f;
    float speed_of_sound  = 343.0f;
    uint  slot_for_mic[6] = {0, 1, 2, 3, 4, 5};   // outer mic k sits at k*60 deg clockwise
    bool  use_center_mic  = false;                // adds the center mic (needs MIC_D3 wired)
    uint  center_slot     = 7;                    // D3R on the Sipeed board

    // Output orientation (same idea as tagalong's mirror_view / heading_offset_deg)
    bool  mirror             = false;
    float heading_offset_deg = 0.0f;

    // The sound being played
    Signal signal      = Signal::Chirp;
    float  chirp_f0_hz = 2000.0f;    // Chirp only
    float  chirp_f1_hz = 10000.0f;   // Chirp only
    float  chirp_ms    = 10.0f;      // Chirp only
    float  taper_ms    = 1.0f;       // Chirp only
    float  period_ms   = 100.0f;     // repeat period; 0 disables the beat lock
    float  beat_tol_ms = 2.0f;
    uint   lock_after_beats    = 2;  // sounds in a row on the beat before locking
    uint   unlock_after_missed = 3;  // missed beats before the lock is dropped

    // Detection / recognition
    uint  detect_mic         = 0;       // outer mic 0..5
    float trigger_ratio      = 10.0f;
    float min_match          = 0.35f;
    float first_arrival_frac = 0.5f;
    uint  holdoff_ms         = 50;      // ignore new onsets this long after a recognized sound

    // Direction fit (looser than tagalong's 1.0 / 1.5 / 0.48: we fit a 10 ms slice).
    float min_pair_coherence = 0.60f;
    float max_fit_rms        = 1.4f;    // full-rate samples, pairs kept in the fit
    float max_all_rms        = 2.0f;    // full-rate samples, all pairs
    float min_quality        = 0.30f;
    float min_projection     = 0.35f;   // |u| for one far-field source in the plane is ~1.0
    float max_projection     = 1.35f;

    // Output smoothing (like tagalong): exponential on the heading's unit vector.
    // Low-quality fits move it less. 0 = off (azimuth_deg = this burst only).
    float smoothing_ms = 250.0f;
};

enum class Status : uint8_t {
    Ok,         // located; all fields valid
    NoMatch,    // loud, but doesn't look like the expected sound
    OffBeat,    // looks right but not on the expected beat (only when locked)
    FewPairs,   // too few mic pairs agreed on a delay
    Geometry,   // pair delays don't fit one far-field source
    Overrun,    // window was overwritten before it could be read
    DeadMic,    // a mic channel was all zeros
    Edge,       // sound too close to the window edge to gate it
};

struct Result {
    Status   status        = Status::Overrun;
    bool     locked        = false;
    float    azimuth_deg   = 0.0f;   // smoothed, after mirror/offset, 0..360 clockwise from mic 0
    float    instant_deg   = 0.0f;   // this burst only, after mirror/offset
    float    raw_deg       = 0.0f;   // this burst only, before mirror/offset
    float    quality       = 0.0f;
    float    match         = 0.0f;   // how much it looked like the expected sound, 0..1
    float    echo_ms       = 0.0f;
    float    snr_db        = 0.0f;
    float    fit_rms       = 0.0f;   // full-rate samples, pairs kept in the fit
    float    projection    = 0.0f;   // ~1.0 for a clean far-field source
    uint8_t  pairs_used    = 0;
    uint8_t  pairs_total   = 0;
    uint32_t arrival_frame = 0;
    uint32_t compute_us    = 0;
};

class Locator {
public:
    bool  begin(const Config& cfg = Config{});
    bool  poll(Result& out);          // non-blocking; true when an event was examined
    float noise_floor_db() const;
    int   decimation() const { return decim_; }

private:
    void   run_detector(uint32_t now);
    bool   beat_fresh(uint32_t frame) const;
    void   update_beat(Result& out);
    void   process(uint32_t start, Result& out);
    bool   to_baseband(const int32_t* raw, int n_raw, int16_t* out_r, int16_t* out_i, int n_out);
    Status fit_direction(int count, Result& out);
    void   smooth(Result& out);

    Config   cfg_{};
    bool     ready_          = false;
    float    fs_             = 0.0f;
    uint     n_mics_         = 6;
    uint     n_pairs_        = 15;
    uint32_t holdoff_frames_ = 0;
    float    period_frames_  = 0.0f;
    float    tol_frames_     = 0.0f;
    uint     slot_[kMaxMics]  = {};
    float    pos_x_[kMaxMics] = {};    // mic positions in full-rate samples: x = right, y = toward mic 0
    float    pos_y_[kMaxMics] = {};
    uint8_t  pair_i_[kMaxPairs] = {};
    uint8_t  pair_j_[kMaxPairs] = {};
    int16_t  lim16_[kMaxPairs]  = {};  // allowed |delay| per pair, 1/16 baseband samples

    // baseband conversion
    int      decim_     = 4;           // full-rate samples per baseband sample
    int      lpf_len_   = 0;
    int16_t  lpf_[kMaxLpf] = {};       // low-pass taps, Q14
    int16_t  lo_c_[kWindowFrames] = {};  // mixer cos/sin, Q14
    int16_t  lo_s_[kWindowFrames] = {};
    int      nb_        = 0;           // baseband samples per analysis window
    int      tb_len_    = 0;           // baseband template length
    int16_t  tb_r_[kMaxTb] = {};       // baseband template, +/-127
    int16_t  tb_i_[kMaxTb] = {};
    float    tb_energy_ = 0.0f;
    int      lag_b_     = 0;           // correlation lag half-range (incl. interpolator taps)
    int      gate_b_    = 0;           // gate half-width
    int      search_b_  = 4;           // samples after the first crossing to find its peak
    int16_t  lanczos_[16][8] = {};     // fractional-delay interpolator, Q14

    // detector
    uint32_t cursor_        = 0;
    bool     hist_valid_    = false;
    int32_t  hist_          = 0;
    bool     prev_loud_     = true;
    static constexpr int kFloorSegBlocks = 4;    // blocks averaged per floor segment (~5 ms)
    static constexpr int kFloorSegs      = 48;   // segments remembered (~250 ms)
    float    seg_sum_   = 0.0f;
    int      seg_n_     = 0;
    float    seg_ring_[kFloorSegs] = {};
    int      seg_pos_   = 0;
    int      seg_count_ = 0;
    float    floor_         = 0.0f;
    bool     pending_       = false;
    uint32_t onset_         = 0;
    float    onset_snr_db_  = 0.0f;
    uint32_t holdoff_until_ = 0;

    // beat lock
    bool     have_last_    = false;
    bool     locked_       = false;
    uint8_t  beats_        = 0;
    uint32_t last_arrival_ = 0;

    // output smoothing
    bool     have_smooth_  = false;
    float    smooth_x_     = 0.0f;
    float    smooth_y_     = 0.0f;
    uint32_t smooth_frame_ = 0;

    // work buffers
    int32_t det_buf_[kBlockFrames];
    int32_t raw_[kMaxMics][kWindowFrames];
    int16_t mix_r_[kWindowFrames];
    int16_t mix_i_[kWindowFrames];
    int32_t acc_r_[kMaxBb];
    int32_t acc_i_[kMaxBb];
    int16_t bb_r_[kMaxMics][kMaxBb];
    int16_t bb_i_[kMaxMics][kMaxBb];
    int32_t search_[kMaxBb];
    int32_t zacc_r_[kMaxPulseB];
    int32_t zacc_i_[kMaxPulseB];
    int16_t zr_[kMaxMics][kMaxPulseB];
    int16_t zi_[kMaxMics][kMaxPulseB];
    float   obs_ax_[kMaxPairs];
    float   obs_ay_[kMaxPairs];
    float   obs_tau_[kMaxPairs];
    float   obs_coh_[kMaxPairs];
};

}  // namespace tdoa
