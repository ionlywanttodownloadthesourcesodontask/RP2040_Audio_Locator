#include "tdoa.h"

#include <cmath>
#include "beacon_template.h"
#include "../src/mic_array.h"
#include "pico/time.h"
#include "../src/tdoa_dsp.h"

namespace tdoa {
namespace {

constexpr float kPi = 3.14159265f;

inline int32_t frame_diff(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b); }
inline int32_t iabs(int32_t v) { return v < 0 ? -v : v; }
inline int     ceil_div(int a, int b) { return (a + b - 1) / b; }

inline int shift_for(int32_t peak, int32_t limit) {
    int s = 0;
    while ((peak >> s) > limit) ++s;
    return s;
}

inline float sinc(float x) { return x == 0.0f ? 1.0f : std::sin(kPi * x) / (kPi * x); }

}  // namespace

// ---------------------------------------------------------------------------------------
bool Locator::begin(const Config& cfg) {
    cfg_   = cfg;
    ready_ = false;

    fs_ = static_cast<float>(mic_array::sample_rate());
    if (fs_ <= 0.0f) return false;                                  // mic_array::init() first
    if (cfg_.detect_mic >= 6) return false;

    const bool beacon = cfg_.signal == Signal::GapBeacon;
    if (beacon && std::fabs(fs_ - beacon::kRateHz) > 0.001f * beacon::kRateHz)
        return false;                       // the table was made for one mic sample rate
    const float f_lo = beacon ? beacon::kLowHz  : std::fmin(cfg_.chirp_f0_hz, cfg_.chirp_f1_hz);
    const float f_hi = beacon ? beacon::kHighHz : std::fmax(cfg_.chirp_f0_hz, cfg_.chirp_f1_hz);
    const float bw   = f_hi - f_lo;
    const float fc   = 0.5f * (f_lo + f_hi);
    if (bw < 500.0f || f_hi >= 0.47f * fs_) return false;

    n_mics_  = cfg_.use_center_mic ? 7 : 6;
    n_pairs_ = n_mics_ * (n_mics_ - 1) / 2;
    for (uint m = 0; m < 6; ++m) slot_[m] = cfg_.slot_for_mic[m];
    if (cfg_.use_center_mic) slot_[6] = cfg_.center_slot;
    for (uint m = 0; m < n_mics_; ++m)
        if (slot_[m] >= mic_array::kNumSlots) return false;

    // Mic positions in full-rate samples. Mic k at k*60 deg clockwise from mic 0.
    const float r_samp = cfg_.mic_radius_m * fs_ / cfg_.speed_of_sound;
    for (uint m = 0; m < 6; ++m) {
        const float phi = static_cast<float>(m) * (kPi / 3.0f);
        pos_x_[m] = r_samp * std::sin(phi);
        pos_y_[m] = r_samp * std::cos(phi);
    }
    pos_x_[6] = pos_y_[6] = 0.0f;

    // --- Baseband plan: mix fc down to 0 Hz, low-pass, keep every decim_-th sample -------
    decim_ = static_cast<int>(fs_ / (2.5f * bw));                   // ~2.5x oversampled band
    if (decim_ < 2) decim_ = 2;
    if (decim_ > 8) decim_ = 8;
    const float fs_b = fs_ / static_cast<float>(decim_);
    const float pass = 0.55f * bw;                                  // band edge + margin
    const float stop = fs_b - 0.55f * bw;                           // first alias into the band
    if (stop < pass + 500.0f) return false;
    lpf_len_ = static_cast<int>(std::ceil(3.3f * fs_ / (stop - pass)));   // Hamming, ~50 dB
    if (lpf_len_ < 8) lpf_len_ = 8;
    if (lpf_len_ > kMaxLpf) lpf_len_ = kMaxLpf;
    {
        const float wc = (pass + stop) / fs_;                       // 2 * cutoff / fs
        float h[kMaxLpf];
        float sum = 0.0f;
        for (int t = 0; t < lpf_len_; ++t) {
            const float x = static_cast<float>(t) - 0.5f * static_cast<float>(lpf_len_ - 1);
            const float w = 0.54f - 0.46f * std::cos(2.0f * kPi * t / static_cast<float>(lpf_len_ - 1));
            h[t] = wc * sinc(wc * x) * w;
            sum += h[t];
        }
        for (int t = 0; t < lpf_len_; ++t)
            lpf_[t] = static_cast<int16_t>(std::lround(h[t] / sum * 16384.0f));
    }
    for (uint n = 0; n < kWindowFrames; ++n) {                     // mixer, e^{-j 2 pi fc n / fs}
        const double ph = 2.0 * 3.141592653589793 * static_cast<double>(fc) * n / static_cast<double>(fs_);
        lo_c_[n] = static_cast<int16_t>(std::lround(16384.0 * std::cos(ph)));
        lo_s_[n] = static_cast<int16_t>(std::lround(16384.0 * std::sin(ph)));
    }
    const int W = static_cast<int>(kWindowFrames) - 1;              // after the first difference
    nb_ = (W - lpf_len_) / decim_ + 1;
    if (nb_ > kMaxBb) return false;

    // --- Pairs: physically allowed delay (+25% margin, as in tagalong) ---------------------
    float max_lim = 0.0f;
    uint p = 0;
    for (uint i = 0; i < n_mics_; ++i)
        for (uint j = i + 1; j < n_mics_; ++j) {
            const float dist = std::hypot(pos_x_[i] - pos_x_[j], pos_y_[i] - pos_y_[j]);
            const float lim  = dist * 1.25f + 0.25f;                // full-rate samples
            pair_i_[p] = static_cast<uint8_t>(i);
            pair_j_[p] = static_cast<uint8_t>(j);
            lim16_[p]  = static_cast<int16_t>(std::floor(lim * 16.0f / static_cast<float>(decim_)));
            if (lim > max_lim) max_lim = lim;
            ++p;
        }
    lag_b_ = static_cast<int>(std::ceil(max_lim / static_cast<float>(decim_))) + 4;  // +4: interp taps
    if (lag_b_ > kMaxLagB) return false;
    const int pulse_w    = static_cast<int>(std::ceil(fs_ / bw));   // compressed pulse ~ fs/bw
    const int gate_extra = pulse_w > kMinGateExtra ? pulse_w : kMinGateExtra;
    const int max_lag    = static_cast<int>(std::ceil(max_lim)) + 1;
    gate_b_   = ceil_div(max_lag + gate_extra, decim_);
    search_b_ = ceil_div(pulse_w > 12 ? pulse_w : 12, decim_);
    if (gate_b_ > kMaxGateB) return false;

    holdoff_frames_ = static_cast<uint32_t>(static_cast<float>(cfg_.holdoff_ms) * fs_ / 1000.0f);
    period_frames_  = cfg_.period_ms * 1e-3f * fs_;
    tol_frames_     = cfg_.beat_tol_ms * 1e-3f * fs_;

    // --- Template: the expected sound, pushed through the SAME path as the mics -----------
    int T = 0;
    if (beacon) {
        T = beacon::kLen;
        for (int n = 0; n < T; ++n) raw_[0][n] = static_cast<int32_t>(beacon::kI[n]) * 4096;
    } else {
        T = static_cast<int>(std::lround(cfg_.chirp_ms * 1e-3f * fs_));
        const int ntap = static_cast<int>(std::lround(cfg_.taper_ms * 1e-3f * fs_));
        if (T > static_cast<int>(kWindowFrames) || ntap < 1 || 2 * ntap > T) return false;
        const float sweep = (cfg_.chirp_f1_hz - cfg_.chirp_f0_hz) / (cfg_.chirp_ms * 1e-3f);
        for (int n = 0; n < T; ++n) {
            float w = 1.0f;
            if (n < ntap)      w = 0.5f - 0.5f * std::cos(kPi * static_cast<float>(n) / static_cast<float>(ntap));
            if (n >= T - ntap) w = 0.5f - 0.5f * std::cos(kPi * static_cast<float>(T - 1 - n) / static_cast<float>(ntap));
            const float t  = static_cast<float>(n) / fs_;
            const float ph = 2.0f * kPi * (cfg_.chirp_f0_hz * t + 0.5f * sweep * t * t);
            raw_[0][n] = static_cast<int32_t>(std::lround(w * std::sin(ph) * 524288.0f));
        }
    }
    tb_len_ = (T - 1 - lpf_len_) / decim_ + 1;
    if (tb_len_ < 8 || tb_len_ > kMaxTb || tb_len_ > nb_) return false;
    if (!to_baseband(raw_[0], T, bb_r_[0], bb_i_[0], tb_len_)) return false;
    {
        int32_t pk = 0;
        for (int n = 0; n < tb_len_; ++n) {
            if (iabs(bb_r_[0][n]) > pk) pk = iabs(bb_r_[0][n]);
            if (iabs(bb_i_[0][n]) > pk) pk = iabs(bb_i_[0][n]);
        }
        tb_energy_ = 0.0f;
        for (int n = 0; n < tb_len_; ++n) {
            tb_r_[n] = static_cast<int16_t>(std::lround(bb_r_[0][n] * 127.0f / static_cast<float>(pk)));
            tb_i_[n] = static_cast<int16_t>(std::lround(bb_i_[0][n] * 127.0f / static_cast<float>(pk)));
            tb_energy_ += static_cast<float>(tb_r_[n] * tb_r_[n] + tb_i_[n] * tb_i_[n]);
        }
    }

    // --- Fractional-delay interpolator: 8-tap Lanczos, 16 phases, Q14 ---------------------
    for (int ph = 0; ph < 16; ++ph) {
        const float mu = static_cast<float>(ph) / 16.0f;
        float w[8], sum = 0.0f;
        for (int t = 0; t < 8; ++t) {
            const float x = static_cast<float>(t - 3) - mu;
            w[t] = sinc(x) * sinc(x / 4.0f);
            sum += w[t];
        }
        for (int t = 0; t < 8; ++t)
            lanczos_[ph][t] = static_cast<int16_t>(std::lround(w[t] / sum * 16384.0f));
    }

    // The window must leave room for the gate + lag search on both sides.
    const int R = gate_b_ + lag_b_;
    if (2 * R + 1 > kMaxPulseB) return false;
    if (nb_ - tb_len_ + 1 < 2 * R + 1 + ceil_div(64, decim_)) return false;

    cursor_        = mic_array::frames_captured();
    hist_valid_    = false;
    prev_loud_     = true;
    floor_         = 0.0f;
    seg_sum_       = 0.0f;
    seg_n_         = 0;
    seg_pos_       = 0;
    seg_count_     = 0;
    pending_       = false;
    holdoff_until_ = cursor_;
    have_last_     = false;
    locked_        = false;
    beats_         = 0;
    have_smooth_   = false;
    ready_         = true;
    return true;
}

float Locator::noise_floor_db() const {
    return floor_ > 0.0f ? 10.0f * std::log10(floor_) : 0.0f;
}

// Full-rate samples -> complex baseband. First difference (kills DC/rumble), scale to
// +/-16383, mix down by fc, low-pass + decimate (fir2 runs from RAM), scale to +/-8191.
bool Locator::to_baseband(const int32_t* raw, int n_raw, int16_t* out_r, int16_t* out_i, int n_out) {
    const int nd = n_raw - 1;
    int32_t peak = 0;
    for (int n = 0; n < nd; ++n) {
        const int32_t d = iabs(raw[n + 1] - raw[n]);
        if (d > peak) peak = d;
    }
    if (peak == 0) return false;
    const int sh = shift_for(peak, 16383);
    for (int n = 0; n < nd; ++n) {
        const int32_t x = (raw[n + 1] - raw[n]) >> sh;
        mix_r_[n] = static_cast<int16_t>((x * lo_c_[n]) >> 14);
        mix_i_[n] = static_cast<int16_t>(-((x * lo_s_[n]) >> 14));
    }
    int32_t pk = 0;
    int32_t acc[2];
    for (int k = 0; k < n_out; ++k) {
        fir2(mix_r_ + k * decim_, mix_i_ + k * decim_, lpf_, lpf_len_, acc);
        acc_r_[k] = acc[0];
        acc_i_[k] = acc[1];
        if (iabs(acc[0]) > pk) pk = iabs(acc[0]);
        if (iabs(acc[1]) > pk) pk = iabs(acc[1]);
    }
    if (pk == 0) return false;
    const int sh2 = shift_for(pk, 8191);
    for (int k = 0; k < n_out; ++k) {
        out_r[k] = static_cast<int16_t>(acc_r_[k] >> sh2);
        out_i[k] = static_cast<int16_t>(acc_i_[k] >> sh2);
    }
    return true;
}

// ---------------------------------------------------------------------------------------
bool Locator::poll(Result& out) {
    if (!ready_) return false;
    const uint32_t now = mic_array::frames_captured();

    // Too many expected sounds missed -> drop the lock. last_arrival_ is kept, so if the
    // sound comes back on the same beat it re-locks on its first burst.
    const float missed_frames = (static_cast<float>(cfg_.unlock_after_missed) + 0.5f) * period_frames_;
    if (locked_ && frame_diff(now, last_arrival_) > static_cast<int32_t>(missed_frames)) {
        locked_ = false;
        beats_  = 0;
    }

    if (!pending_) {
        run_detector(now);
        return false;
    }

    const uint32_t start = onset_ - kPreFrames;
    if (frame_diff(now, start + kWindowFrames) < 1) return false;   // window not complete yet
    pending_ = false;

    process(start, out);

    // Any burst that matched the expected sound has a valid arrival time, even if the
    // direction fit was rejected: use it for the beat lock and to ignore the rest of it.
    const bool recognized = out.status != Status::NoMatch && out.status != Status::Overrun &&
                            out.status != Status::DeadMic;
    if (recognized) {
        update_beat(out);
        holdoff_until_ = out.arrival_frame + holdoff_frames_;
    }
    if (out.status == Status::Ok) smooth(out);
    out.locked = locked_;

    cursor_     = mic_array::frames_captured();   // skip what piled up during processing;
    hist_valid_ = false;                          // we may land mid-sound, so wait for quiet
    prev_loud_  = true;                           // before the next onset can trigger
    return true;
}

void Locator::smooth(Result& out) {
    const float rad = out.instant_deg * kPi / 180.0f;
    const float x = std::sin(rad), y = std::cos(rad);
    const float dt_ms = static_cast<float>(frame_diff(out.arrival_frame, smooth_frame_)) * 1000.0f / fs_;
    if (cfg_.smoothing_ms <= 0.0f || !have_smooth_ || dt_ms <= 0.0f || dt_ms > 1000.0f) {
        smooth_x_ = x;                                  // first reading, or a long gap: restart
        smooth_y_ = y;
    } else {
        float alpha = 1.0f - std::exp(-dt_ms / cfg_.smoothing_ms);
        const float trust = out.quality / 0.6f;         // weak fits move the estimate less
        alpha *= trust < 1.0f ? trust : 1.0f;
        smooth_x_ += alpha * (x - smooth_x_);
        smooth_y_ += alpha * (y - smooth_y_);
    }
    have_smooth_  = true;
    smooth_frame_ = out.arrival_frame;
    float az = std::atan2(smooth_x_, smooth_y_) * 180.0f / kPi;
    if (az < 0.0f) az += 360.0f;
    out.azimuth_deg = az;
}

void Locator::run_detector(uint32_t now) {
    if (frame_diff(now, cursor_) > static_cast<int32_t>(mic_array::kRingFrames / 2)) {
        cursor_     = now - kBlockFrames - 1;     // starved: jump ahead
        hist_valid_ = false;
        prev_loud_  = true;
    }

    int32_t* slots[mic_array::kNumSlots] = {};
    slots[slot_[cfg_.detect_mic]] = det_buf_;

    while (frame_diff(now, cursor_) >= static_cast<int32_t>(kBlockFrames + 1)) {
        const uint32_t block_start = cursor_;
        if (!mic_array::read_frames(block_start, kBlockFrames, slots)) {
            cursor_     = mic_array::frames_captured();
            hist_valid_ = false;
            prev_loud_  = true;
            return;
        }
        cursor_ += kBlockFrames;

        if (!hist_valid_) {
            hist_       = det_buf_[0];
            hist_valid_ = true;
        }
        int32_t x1 = hist_;
        int64_t e  = 0;
        for (uint n = 0; n < kBlockFrames; ++n) {
            const int32_t x = det_buf_[n];
            const int32_t d = (x - x1) >> 6;          // x[n]-x[n-1]: high-pass
            e += static_cast<int64_t>(d) * d;
            x1 = x;
        }
        hist_ = x1;
        const float energy = static_cast<float>(e) + 1.0f;

        // Noise floor = quietest ~5 ms stretch in the last ~250 ms. The gaps between sounds
        // are always in there, so the sound can't drag the floor up.
        seg_sum_ += energy;
        if (++seg_n_ == kFloorSegBlocks) {
            seg_ring_[seg_pos_] = seg_sum_ / static_cast<float>(kFloorSegBlocks);
            seg_pos_ = (seg_pos_ + 1) % kFloorSegs;
            if (seg_count_ < kFloorSegs) ++seg_count_;
            seg_sum_ = 0.0f;
            seg_n_   = 0;
            float m = seg_ring_[0];
            for (int s = 1; s < seg_count_; ++s)
                if (seg_ring_[s] < m) m = seg_ring_[s];
            floor_ = m;
        }
        if (floor_ <= 0.0f) continue;                  // still collecting the first segment

        const bool loud  = energy > floor_ * cfg_.trigger_ratio;
        const bool onset = loud && !prev_loud_;
        prev_loud_ = loud;
        if (!onset) continue;                          // quiet, or still inside the same sound
        if (frame_diff(block_start, holdoff_until_) < 0) continue;

        pending_      = true;
        onset_        = block_start;
        onset_snr_db_ = 10.0f * std::log10(energy / floor_);
        return;
    }
}

// The next expected sound hasn't been missed yet (we're within 1.5 periods of the last one).
bool Locator::beat_fresh(uint32_t frame) const {
    return have_last_ &&
           static_cast<float>(frame_diff(frame, last_arrival_)) <= 1.5f * period_frames_;
}

void Locator::update_beat(Result& out) {
    if (period_frames_ <= 0.0f) return;
    const uint32_t a = out.arrival_frame;
    const uint8_t  need = cfg_.lock_after_beats > 1 ? static_cast<uint8_t>(cfg_.lock_after_beats - 1) : 0;
    if (!have_last_) {
        have_last_    = true;
        last_arrival_ = a;
        beats_        = 0;
        locked_       = need == 0;
        return;
    }
    const float d   = static_cast<float>(frame_diff(a, last_arrival_));
    const float n   = std::round(d / period_frames_);
    const float err = d - n * period_frames_;          // < 0: earlier than the beat
    const bool on_beat = n >= 1.0f && n <= 10.0f && std::fabs(err) <= tol_frames_;

    if (on_beat) {
        last_arrival_ = a;                 // follows slow drift (speaker clock, motion)
        if (beats_ < 255) ++beats_;
        if (beats_ >= need) locked_ = true;
    } else if (locked_ && beat_fresh(a) && err > 0.0f) {
        out.status = Status::OffBeat;      // later than a live beat: an echo or stray sound
    } else {
        // Earlier than the beat (the direct sound is back after being blocked), or the beat
        // was missed / never locked: follow this arrival now. The reading itself is kept.
        last_arrival_ = a;
        beats_        = 0;
        locked_       = need == 0;
    }
}

// ---------------------------------------------------------------------------------------
void Locator::process(uint32_t start, Result& out) {
    const uint32_t t0 = time_us_32();
    out             = Result{};
    out.snr_db      = onset_snr_db_;
    out.pairs_total = static_cast<uint8_t>(n_pairs_);
    auto done = [&](Status s) {
        out.status     = s;
        out.compute_us = time_us_32() - t0;
    };

    int32_t* slots[mic_array::kNumSlots] = {};
    for (uint m = 0; m < n_mics_; ++m) slots[slot_[m]] = raw_[m];
    if (!mic_array::read_frames(start, kWindowFrames, slots)) return done(Status::Overrun);

    for (uint m = 0; m < n_mics_; ++m)
        if (!to_baseband(raw_[m], kWindowFrames, bb_r_[m], bb_i_[m], nb_)) return done(Status::DeadMic);

    // --- Recognize: matched filter on the detect mic -> envelope ------------------------
    const int T = tb_len_;
    const int K = nb_ - T + 1;
    const int16_t* yr = bb_r_[cfg_.detect_mic];
    const int16_t* yi = bb_i_[cfg_.detect_mic];
    int32_t acc[2];
    int32_t emax = 0;
    int     kmax = 0;
    for (int k = 0; k < K; ++k) {
        cmac_conj(yr + k, yi + k, tb_r_, tb_i_, T, acc);
        const float fr = static_cast<float>(acc[0]), fi = static_cast<float>(acc[1]);
        search_[k] = static_cast<int32_t>(std::sqrt(fr * fr + fi * fi));
        if (search_[k] > emax) { emax = search_[k]; kmax = k; }
    }
    if (emax == 0) return done(Status::NoMatch);
    int64_t ey = 0;
    for (int n = 0; n < T; ++n)
        ey += static_cast<int32_t>(yr[kmax + n]) * yr[kmax + n] + static_cast<int32_t>(yi[kmax + n]) * yi[kmax + n];
    out.match = ey > 0 ? static_cast<float>(emax) / std::sqrt(tb_energy_ * static_cast<float>(ey)) : 0.0f;
    if (out.match < cfg_.min_match) return done(Status::NoMatch);

    // --- Echoes: direct path = first envelope peak above a fraction of the strongest ---
    const int32_t thresh = static_cast<int32_t>(cfg_.first_arrival_frac * static_cast<float>(emax));
    int kfirst = kmax;
    for (int k = 0; k < kmax; ++k)
        if (search_[k] >= thresh) { kfirst = k; break; }
    int k0 = kfirst;
    const int kend = (kfirst + search_b_ < K - 1) ? kfirst + search_b_ : K - 1;
    for (int k = kfirst + 1; k <= kend; ++k)
        if (search_[k] > search_[k0]) k0 = k;
    out.echo_ms       = static_cast<float>((kmax - k0) * decim_) * 1000.0f / fs_;
    out.arrival_frame = start + static_cast<uint32_t>(k0 * decim_);

    // --- Compressed pulses on every mic, around the direct arrival ----------------------
    const int L = lag_b_;
    const int G = gate_b_;
    const int R = G + L;
    const int P = 2 * R + 1;
    if (k0 - R < 0 || k0 + R > K - 1) return done(Status::Edge);

    int64_t energy[kMaxMics];
    for (uint m = 0; m < n_mics_; ++m) {
        int32_t peak = 0;
        for (int i = 0; i < P; ++i) {
            cmac_conj(bb_r_[m] + (k0 - R + i), bb_i_[m] + (k0 - R + i), tb_r_, tb_i_, T, acc);
            zacc_r_[i] = acc[0];
            zacc_i_[i] = acc[1];
            if (iabs(acc[0]) > peak) peak = iabs(acc[0]);
            if (iabs(acc[1]) > peak) peak = iabs(acc[1]);
        }
        if (peak == 0) return done(Status::DeadMic);
        const int sh = shift_for(peak, 2047);
        int64_t em = 0;
        for (int i = 0; i < P; ++i) {
            zr_[m][i] = static_cast<int16_t>(zacc_r_[i] >> sh);
            zi_[m][i] = static_cast<int16_t>(zacc_i_[i] >> sh);
            if (i >= L && i <= L + 2 * G)
                em += static_cast<int32_t>(zr_[m][i]) * zr_[m][i] + static_cast<int32_t>(zi_[m][i]) * zi_[m][i];
        }
        if (em == 0) return done(Status::DeadMic);
        energy[m] = em;
    }

    // --- Per pair: group delay = peak of the cross-correlation ENVELOPE -----------------
    //     r[l] = sum z_i[n] * conj(z_j[n+l]) peaks at l = t_j - t_i. It's computed at whole
    //     baseband lags, then interpolated (8-tap Lanczos) on a 1/16-sample grid.
    int used = 0;
    for (uint p = 0; p < n_pairs_; ++p) {
        const uint i = pair_i_[p], j = pair_j_[p];
        int32_t cr[2 * kMaxLagB + 1], ci[2 * kMaxLagB + 1];
        int32_t cpk = 0;
        for (int l = -L; l <= L; ++l) {
            cmac_conj(zr_[i] + L, zi_[i] + L, zr_[j] + L + l, zi_[j] + L + l, 2 * G + 1, acc);
            cr[l + L] = acc[0];
            ci[l + L] = acc[1];
            if (iabs(acc[0]) > cpk) cpk = iabs(acc[0]);
            if (iabs(acc[1]) > cpk) cpk = iabs(acc[1]);
        }
        if (cpk == 0) continue;
        const int csh = shift_for(cpk, 32767);
        int16_t rr[2 * kMaxLagB + 1], ri[2 * kMaxLagB + 1];
        for (int l = 0; l <= 2 * L; ++l) {
            rr[l] = static_cast<int16_t>(cr[l] >> csh);
            ri[l] = static_cast<int16_t>(ci[l] >> csh);
        }
        auto mag2 = [&](int t16) -> int64_t {         // |r(t16 / 16)|^2, scaled
            const int i0 = t16 >> 4;                   // floor, also for negatives
            const int16_t* w = lanczos_[t16 & 15];
            const int base = i0 - 3 + L;
            int32_t re = 0, im = 0;
            for (int t = 0; t < 8; ++t) {
                re += rr[base + t] * w[t];
                im += ri[base + t] * w[t];
            }
            re >>= 14;
            im >>= 14;
            return static_cast<int64_t>(re) * re + static_cast<int64_t>(im) * im;
        };

        const int lim16 = lim16_[p];
        int64_t best = -1, worst = INT64_MAX;
        int     bt   = 0;
        for (int t16 = -lim16; t16 <= lim16; ++t16) {
            const int64_t m2 = mag2(t16);
            if (m2 > best)  { best = m2; bt = t16; }
            if (m2 < worst) worst = m2;
        }
        const float norm  = std::ldexp(1.0f, csh) /
                            std::sqrt(static_cast<float>(energy[i]) * static_cast<float>(energy[j]));
        const float coh   = std::sqrt(static_cast<float>(best)) * norm;
        const float flat  = std::sqrt(static_cast<float>(worst)) * norm;
        if (coh < cfg_.min_pair_coherence || coh - flat < 0.012f) continue;    // weak / flat pair

        float lag16 = static_cast<float>(bt);
        if (bt > -lim16 && bt < lim16) {                // parabolic refinement on |r|
            const float a = std::sqrt(static_cast<float>(mag2(bt - 1)));
            const float b = std::sqrt(static_cast<float>(best));
            const float c = std::sqrt(static_cast<float>(mag2(bt + 1)));
            const float curv = a - 2.0f * b + c;
            if (curv < 0.0f) {
                float d = 0.5f * (a - c) / curv;
                if (d > 0.5f)  d = 0.5f;
                if (d < -0.5f) d = -0.5f;
                lag16 += d;
            }
        }
        obs_ax_[used]  = pos_x_[i] - pos_x_[j];
        obs_ay_[used]  = pos_y_[i] - pos_y_[j];
        obs_tau_[used] = lag16 / 16.0f * static_cast<float>(decim_);   // full-rate samples
        obs_coh_[used] = coh;
        ++used;
    }

    done(fit_direction(used, out));
}

// Weighted, outlier-robust plane-wave fit:  (p_i - p_j) . u = t_j - t_i   (full-rate samples).
// u points toward the source; |u| ~ 1 for a far-field source in the array plane.
Status Locator::fit_direction(int count, Result& out) {
    out.pairs_used = static_cast<uint8_t>(count);
    const int half = (static_cast<int>(n_pairs_) + 1) / 2;
    const int need = half > 6 ? half : 6;
    if (count < need) return Status::FewPairs;

    float w[kMaxPairs], rob[kMaxPairs], res[kMaxPairs];
    bool  keep[kMaxPairs];
    for (int k = 0; k < count; ++k) {
        const float c2 = obs_coh_[k] * obs_coh_[k];
        w[k]    = c2 * c2;                 // coherence^4
        rob[k]  = w[k];
        keep[k] = true;
    }

    float ux = 0.0f, uy = 0.0f;
    auto solve = [&](const float* wt) -> bool {
        float sxx = 0, sxy = 0, syy = 0, bx = 0, by = 0;
        for (int k = 0; k < count; ++k) {
            if (!keep[k]) continue;
            const float ax = obs_ax_[k], ay = obs_ay_[k], t = obs_tau_[k], ww = wt[k];
            sxx += ww * ax * ax;  sxy += ww * ax * ay;  syy += ww * ay * ay;
            bx  += ww * ax * t;   by  += ww * ay * t;
        }
        const float det = sxx * syy - sxy * sxy;
        if (std::fabs(det) < 1e-9f) return false;
        ux = (syy * bx - sxy * by) / det;
        uy = (sxx * by - sxy * bx) / det;
        for (int k = 0; k < count; ++k) res[k] = obs_ax_[k] * ux + obs_ay_[k] * uy - obs_tau_[k];
        return true;
    };

    for (int it = 0; it < 4; ++it) {                   // iteratively down-weight outliers
        if (!solve(rob)) return Status::Geometry;
        for (int k = 0; k < count; ++k) {
            const float r = std::fabs(res[k]) > 1e-9f ? std::fabs(res[k]) : 1e-9f;
            rob[k] = w[k] * (0.65f / r < 1.0f ? 0.65f / r : 1.0f);
        }
    }
    if (count >= 10) {                                 // drop at most 20% worst pairs, refit
        for (int d = 0; d < count / 5; ++d) {
            int worst = -1;
            for (int k = 0; k < count; ++k)
                if (keep[k] && (worst < 0 || std::fabs(res[k]) > std::fabs(res[worst]))) worst = k;
            keep[worst] = false;
        }
        if (!solve(w)) return Status::Geometry;
    }

    float sw_all = 0, se_all = 0, sw = 0, se = 0;
    int kept = 0;
    for (int k = 0; k < count; ++k) {
        sw_all += w[k];
        se_all += w[k] * res[k] * res[k];
        if (keep[k]) { sw += w[k]; se += w[k] * res[k] * res[k]; ++kept; }
    }
    const float all_rms = std::sqrt(se_all / sw_all);
    const float rms     = std::sqrt(se / sw);

    float coh[kMaxPairs];                              // median coherence (insertion sort)
    for (int k = 0; k < count; ++k) {
        const float v = obs_coh_[k];
        int q = k;
        while (q > 0 && coh[q - 1] > v) { coh[q] = coh[q - 1]; --q; }
        coh[q] = v;
    }
    const float median = (count & 1) ? coh[count / 2] : 0.5f * (coh[count / 2 - 1] + coh[count / 2]);

    out.projection = std::hypot(ux, uy);
    out.fit_rms    = rms;
    out.quality    = median * std::exp(-0.5f * (rms / 0.9f) * (rms / 0.9f)) *
                     static_cast<float>(kept) / static_cast<float>(n_pairs_);

    float raw = std::atan2(ux, uy) * 180.0f / kPi;
    if (raw < 0.0f) raw += 360.0f;
    out.raw_deg = raw;
    float az = (cfg_.mirror ? -raw : raw) + cfg_.heading_offset_deg;
    az = std::fmod(az, 360.0f);
    if (az < 0.0f) az += 360.0f;
    out.instant_deg = az;
    out.azimuth_deg = az;                              // smooth() replaces this when Ok

    if (out.projection < cfg_.min_projection || out.projection > cfg_.max_projection ||
        rms > cfg_.max_fit_rms || all_rms > cfg_.max_all_rms || out.quality < cfg_.min_quality)
        return Status::Geometry;
    return Status::Ok;
}

}  // namespace tdoa
