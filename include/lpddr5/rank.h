#pragma once
#include "bank.h"
#include "timing.h"
#include <array>
#include <cstdint>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// FawTracker — Four-Activate Window constraint
//
// At most 4 ACTs may be issued within any nFAW-cycle window across all banks
// in the rank.
// ---------------------------------------------------------------------------
class FawTracker {
public:
    FawTracker() = default;
    explicit FawTracker(uint32_t nFAW);

    // Returns true if a new activation is allowed at current_tick.
    bool can_activate(Tick current_tick) const;

    // Record that an ACT was issued at current_tick.
    void record_activate(Tick current_tick);

private:
    uint32_t nFAW_ = 0;
    // Circular buffer of last 4 ACT ticks (oldest first after wrap)
    std::array<Tick, 4> acts_{};
    int head_ = 0;   // points to the oldest entry
    int count_= 0;   // how many entries are valid (0..4)
};

// ---------------------------------------------------------------------------
// Rank power/operation states
// ---------------------------------------------------------------------------
enum class RankState : uint8_t {
    Normal,           // All banks operational
    PowerDown,        // CKE low — banks frozen
    SelfRefresh,      // Deepest low-power
    PowerDownExit,    // nXP countdown after PDX
    SelfRefreshExit,  // nXS countdown after SRX
};

const char* rank_state_name(RankState s);

// ---------------------------------------------------------------------------
// Rank
//
// Owns all BankFSMs for a single DRAM rank.  Enforces rank-level timing:
//   - FAW / tRRD  (ACT pacing)
//   - tCCD        (CAS pacing, per BG)
//   - tWTRS/L     (write-to-read)
//   - tRRD_L/S    (ACT-to-ACT)
//   - Power-state machine
//
// tRFC (all-bank refresh) is enforced at the rank level: when REFab is issued
// all banks are frozen until nRFCab cycles pass.
// ---------------------------------------------------------------------------
class Rank {
public:
    static constexpr uint8_t kMaxBG    = 4;
    static constexpr uint8_t kMaxBanks = 4;   // per BG

    Rank() = default;
    Rank(uint8_t rank_id,
         const TimingParams& tp,
         uint8_t num_bgs,
         uint8_t banks_per_bg);

    // Advance all state machines by one tick.
    void tick(Tick current_tick);

    // Check whether the given command is legal at the rank level
    // (does NOT re-check bank-local constraints; caller checks both).
    bool can_issue(CmdType cmd, uint8_t bg, uint8_t bank,
                   uint32_t row, Tick current_tick) const;

    // Issue command — updates rank-level timing state.
    // call can_issue() first to verify legality.
    void issue(CmdType cmd, uint8_t bg, uint8_t bank,
               uint32_t row, Tick current_tick);

    // Per-bank access
    BankFSM&       bank_fsm(uint8_t bg, uint8_t b)       { return banks_[bg][b]; }
    const BankFSM& bank_fsm(uint8_t bg, uint8_t b) const { return banks_[bg][b]; }

    uint8_t   rank_id()  const { return rank_id_; }
    RankState state()    const { return rank_state_; }
    uint8_t   num_bgs()  const { return num_bgs_; }
    uint8_t   banks_per_bg() const { return banks_per_bg_; }

    // Returns true if all banks are Idle (needed before PDE/SRE)
    bool all_banks_idle() const;

    // Track cycles spent in low-power states (for stats)
    uint64_t power_down_cycles()   const { return pd_cycles_; }
    uint64_t self_refresh_cycles() const { return sr_cycles_; }

private:
    uint8_t    rank_id_      = 0;
    uint8_t    num_bgs_      = 4;
    uint8_t    banks_per_bg_ = 4;
    RankState  rank_state_   = RankState::Normal;
    Tick       state_timer_  = 0;   // deadline for exit latency transitions

    const TimingParams* tp_ = nullptr;
    FawTracker faw_;

    std::array<std::array<BankFSM, kMaxBanks>, kMaxBG> banks_;

    // Rank-level timing deadlines
    Tick rfc_avail_  = 0;   // All commands blocked until REFab completes
    Tick rrd_avail_  = 0;   // Next ACT can be issued (different BG, tRRD)
    std::array<Tick, kMaxBG> rrd_L_avail_{};  // Next ACT per BG (tRRD_L)
    Tick cas_avail_  = 0;   // Next CAS (tCCD_S)
    std::array<Tick, kMaxBG> cas_L_avail_{};  // Next CAS per BG (tCCD)
    Tick wtr_avail_  = 0;   // WR→RD (different BG, tWTRS)
    std::array<Tick, kMaxBG> wtr_L_avail_{};  // WR→RD same BG (tWTRL)

    // Low-power cycle counters
    uint64_t pd_cycles_ = 0;
    uint64_t sr_cycles_ = 0;
    Tick     last_state_entry_ = 0;
};

} // namespace lpddr5
