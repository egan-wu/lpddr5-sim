#pragma once
#include "types.h"
#include "timing.h"
#include <array>
#include <cstdint>

namespace lpddr5 {

enum class RefreshMode { AllBank, PerBank };

// ---------------------------------------------------------------------------
// RefreshArbiter
//
// Tracks refresh obligations for a single rank.
// Uses a token-bucket model:
//   - A token is credited every nREFI cycles.
//   - One token is consumed per issued REFab (or per complete REFpb round).
//   - Up to 8 tokens may be deferred (JEDEC allows 9 stacking, use 8 for margin).
//   - When tokens >= 1 and urgency threshold is reached, raises is_urgent().
//
// For per-bank mode each of the 16 banks (4BG × 4bank) has an independent
// nREFI_pb deadline.
// ---------------------------------------------------------------------------
class RefreshArbiter {
public:
    static constexpr int kMaxDefer = 8;  // max deferred refreshes
    static constexpr uint8_t kNoBankPending = 0xFF;

    RefreshArbiter() = default;
    RefreshArbiter(uint8_t rank_id,
                   const TimingParams& tp,
                   RefreshMode mode,
                   uint8_t num_bgs,
                   uint8_t banks_per_bg);

    // Advance the arbiter by one tick.
    void tick(Tick current_tick);

    // Number of pending (owed) refreshes.
    int pending() const { return pending_; }

    // Returns true if any refresh must be issued within `slack` CK cycles.
    bool is_urgent(uint32_t slack, Tick current_tick) const;

    // True if at least one refresh is owed right now.
    bool needs_refresh() const { return pending_ > 0; }

    // Record that a REFab was issued at current_tick.
    void record_refab(Tick current_tick);

    // Record that a REFpb was issued to (bg, bank).
    void record_refpb(uint8_t bg, uint8_t bank, Tick current_tick);

    RefreshMode mode() const { return mode_; }

    // For PerBank mode: returns {bg, bank} of the highest-priority overdue bank,
    // or {0xFF, 0xFF} if none are overdue.
    struct BankId { uint8_t bg; uint8_t bank; };
    BankId next_pb_bank(Tick current_tick) const;

private:
    RefreshMode mode_        = RefreshMode::AllBank;
    uint8_t    num_bgs_      = 4;
    uint8_t    banks_per_bg_ = 4;

    const TimingParams* tp_ = nullptr;

    // All-bank tracking
    Tick  next_token_tick_  = 0;   // when next credit is earned
    Tick  next_deadline_    = 0;   // latest tick for next refresh
    int   pending_          = 0;

    // Per-bank tracking (4BG × 4bank = 16 entries)
    static constexpr uint8_t kMaxBanks = 16;
    std::array<Tick, kMaxBanks> pb_deadline_{};
    uint8_t pb_round_robin_ = 0;  // rotates through banks to break ties

    uint8_t flat(uint8_t bg, uint8_t b) const { return bg * banks_per_bg_ + b; }
};

} // namespace lpddr5
