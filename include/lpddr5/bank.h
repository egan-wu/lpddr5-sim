#pragma once
#include "types.h"
#include "timing.h"
#include <cstdint>
#include <limits>

namespace lpddr5 {

enum class BankState : uint8_t {
    Idle,           // Precharged, waiting for ACT
    Activating,     // ACT issued, tRCD countdown in progress
    Active,         // Row open, ready for RD/WR/PRE
    Precharging,    // PRE issued, tRP countdown
    RefreshingPB,   // Per-bank REF in progress
};

// Returns a human-readable name for a BankState.
const char* bank_state_name(BankState s);

// Per-bank state-cycle breakdown (accumulated over device lifetime)
struct BankStateCycles {
    uint64_t idle        = 0;
    uint64_t activating  = 0;
    uint64_t active      = 0;
    uint64_t precharging = 0;
    uint64_t refresh_pb  = 0;
    uint64_t total()     const { return idle + activating + active + precharging + refresh_pb; }
};

// ---------------------------------------------------------------------------
// BankFSM
//
// Tracks the state of a single LPDDR5 bank. All timing constraints are
// enforced via "earliest available cycle" fields. The scheduler calls
// can_issue() before committing a command and issue() to advance state.
// ---------------------------------------------------------------------------
class BankFSM {
public:
    BankFSM() = default;
    explicit BankFSM(const TimingParams& tp, uint8_t bg_id, uint8_t bank_id);

    // --- Query interface ---
    BankState state()    const { return state_; }
    uint32_t  open_row() const { return open_row_; }
    uint8_t   bg_id()    const { return bg_id_; }
    uint8_t   bank_id()  const { return bank_id_; }

    // Accumulated state-cycle counters (since device creation or last reset)
    const BankStateCycles& state_cycles() const { return sc_; }
    void reset_counters() { sc_ = {}; }

    // Returns true if the command (with optional row address for ACT/RD/WR) can be
    // issued at current_tick, considering bank-local timing constraints only.
    // Rank-level constraints (FAW, tRRD, tCCD) are checked by the Rank class.
    bool can_issue(CmdType cmd, uint32_t row, Tick current_tick) const;

    // Unconditional issue — updates state and timing counters.
    // Caller must ensure can_issue() == true first.
    void issue(CmdType cmd, uint32_t row, Tick current_tick);

    // Earliest tick at which the given command would be legal at this bank.
    Tick earliest_issue(CmdType cmd, uint32_t row, Tick current_tick) const;

    // Advance simulated time — drives Activating→Active and Precharging→Idle
    // transitions when their deadlines pass.
    void tick(Tick current_tick);

    // Reset to power-on default
    void reset();

private:
    const TimingParams* tp_ = nullptr;
    uint8_t   bg_id_    = 0;
    uint8_t   bank_id_  = 0;
    BankState state_    = BankState::Idle;
    uint32_t  open_row_ = 0;

    static constexpr Tick kInf = std::numeric_limits<Tick>::max();

    // Deadline fields: earliest CK cycle when constraint is satisfied.
    Tick rcd_avail_  = 0;   // CAS avail after ACT  (ACT_tick + nRCD)
    Tick ras_avail_  = 0;   // PRE avail after ACT  (ACT_tick + nRAS)
    Tick rtp_avail_  = 0;   // PRE avail after RD   (RD_tick  + nRTP)
    Tick wr_avail_   = 0;   // PRE avail after WR   (WR_tick  + nWR)
    Tick pre_avail_  = 0;   // ACT avail after PRE  (PRE_tick + nRPpb/nRPab)
    Tick ref_avail_  = 0;   // ACT avail after REFpb (REFpb_tick + nRFCpb + nPBR2ACT)

    // Per-bank state cycle counters
    BankStateCycles sc_;

    // State transition deadlines
    Tick activate_done_ = 0;  // Activating → Active at this tick
    Tick precharge_done_= 0;  // Precharging → Idle  at this tick
    Tick refpb_done_    = 0;  // RefreshingPB → Idle at this tick
};

} // namespace lpddr5
