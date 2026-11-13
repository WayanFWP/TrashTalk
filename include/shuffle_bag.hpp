#pragma once
// Phase 3 shuffle bag (PRD §5): pure C++, owned by the FSM process and
// unit-testable with a seeded RNG (P3-T11/T12). Invariants (P3-R12):
//   - a clip cannot repeat until every clip has played (refill on exhaustion)
//   - no back-to-back repeat across the reshuffle boundary
//   - a canceled request returns its clip to the bag (Return)
//   - done/error/timeout simply never return a clip, so it is consumed
//   - explicit ids (manual `say <id>`) never call Draw(), so the bag is
//     untouched by manual playback
#include <algorithm>
#include <cstdint>
#include <functional>
#include <optional>
#include <random>
#include <utility>
#include <vector>

namespace trashtalk {

class ShuffleBag {
public:
    // Uniform draw in [0, n); injectable for deterministic tests.
    using Rng = std::function<std::size_t(std::size_t)>;

    explicit ShuffleBag(std::vector<std::uint32_t> ids, Rng rng = nullptr)
        : all_(std::move(ids)), bag_(all_), rng_(std::move(rng)) {
        if (!rng_) {
            engine_.seed(std::random_device{}());
            rng_ = [this](std::size_t n) {
                return std::uniform_int_distribution<std::size_t>(0, n - 1)(engine_);
            };
        }
    }

    // Draw the next clip and consume it; cancel (Return) is the way back in.
    //
    // Refills build a FULL permutation of the manifest so a clip cannot
    // repeat before every clip has played; the no-back-to-back rule applies
    // exactly at the reshuffle boundary: the first draw of a fresh cycle
    // excludes the last-played clip, then it is back in the pool.
    std::optional<std::uint32_t> Draw() {
        if (all_.empty()) return std::nullopt;
        if (bag_.empty()) {
            bag_ = all_;
            if (last_played_ && bag_.size() > 1) boundary_excluded_ = last_played_;
        }
        std::uint32_t picked;
        if (boundary_excluded_) {
            std::vector<std::uint32_t> pool;
            for (const std::uint32_t id : bag_)
                if (id != *boundary_excluded_) pool.push_back(id);
            picked = pool[rng_(pool.size())];
            const auto it = std::find(bag_.begin(), bag_.end(), picked);
            *it = bag_.back();
            bag_.pop_back();
        } else {
            const std::size_t i = rng_(bag_.size());
            picked = bag_[i];
            bag_[i] = bag_.back();
            bag_.pop_back();
        }
        boundary_excluded_.reset();
        last_played_ = picked;
        return picked;
    }

    // Canceled request: the clip becomes playable again before exhaustion.
    void Return(std::uint32_t id) {
        if (std::find(bag_.begin(), bag_.end(), id) != bag_.end()) return;
        if (std::find(all_.begin(), all_.end(), id) == all_.end()) return;
        bag_.push_back(id);
    }

    std::size_t remaining() const { return bag_.size(); }
    const std::vector<std::uint32_t>& all() const { return all_; }

private:
    std::vector<std::uint32_t> all_;   // full manifest ids, used for refills
    std::vector<std::uint32_t> bag_;   // not-yet-played ids
    std::optional<std::uint32_t> last_played_;
    std::optional<std::uint32_t> boundary_excluded_;  // first draw after refill
    Rng rng_;
    std::mt19937 engine_;
};

}  // namespace trashtalk
