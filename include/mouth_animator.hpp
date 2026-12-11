#pragma once
// Speech-like lid movement ("mouth mimic"). Pure logic with an injected clock
// so it can be unit-tested; the caller applies the returned opening to the
// lid servo. Not synced to audio loudness: it is a rhythm pattern that runs
// while the audio worker reports PLAYING.
//
// Each syllable opens to a random amount then dips back (the servo is slow,
// so a full close between syllables would never be reached); every few
// syllables the mouth closes for a breath between "words".
#include <chrono>
#include <cstdint>
#include <random>

namespace trashtalk {

struct MouthConfig {
    bool enabled{true};         // false = old fixed OPEN/CLOSED toggle every lid_toggle_ms
    int open_min_pct{35};       // syllable peak, % of closed..open travel
    int open_max_pct{100};
    int syllable_min_ms{150};   // servo needs ~100 ms per 60 deg: keep >= 150
    int syllable_max_ms{320};
    int pause_every{5};         // closed pause after 1..pause_every syllables
    int pause_ms{250};
    int max_pct_per_s{250};     // lid speed limit (0 = jump straight to each target); lower = softer
};

class MouthAnimator {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    explicit MouthAnimator(MouthConfig cfg = {}, std::uint32_t seed = 1)
        : cfg_(cfg), rng_(seed) {}

    void SetConfig(const MouthConfig& cfg) { cfg_ = cfg; }

    // Begin a speaking run; the first target is due immediately.
    void Start(TimePoint now) {
        next_ = now;
        pausing_ = dip_ = false;
        left_ = Pick(1, cfg_.pause_every);
    }

    // New opening (0..100 %) when one is due, else -1.
    int Next(TimePoint now) {
        if (now < next_) return -1;
        if (dip_) {  // second half of a syllable: partial close
            dip_ = false;
            next_ = now + std::chrono::milliseconds(half_ms_);
            return peak_ / 2;
        }
        if (pausing_) {
            pausing_ = false;
            left_ = Pick(1, cfg_.pause_every);
        } else if (left_ == 0) {
            pausing_ = true;
            next_ = now + std::chrono::milliseconds(cfg_.pause_ms);
            return 0;
        }
        --left_;
        peak_ = Pick(cfg_.open_min_pct, cfg_.open_max_pct);
        half_ms_ = Pick(cfg_.syllable_min_ms, cfg_.syllable_max_ms) / 2;
        dip_ = true;
        next_ = now + std::chrono::milliseconds(half_ms_);
        return peak_;
    }

private:
    int Pick(int lo, int hi) {
        if (hi < lo) hi = lo;
        return std::uniform_int_distribution<int>(lo, hi)(rng_);
    }

    MouthConfig cfg_;
    std::mt19937 rng_;
    TimePoint next_{};
    bool pausing_{false};
    bool dip_{false};
    int left_{0};
    int peak_{0};
    int half_ms_{75};
};

}  // namespace trashtalk
