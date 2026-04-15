#pragma once
#include "types.h"
#include "timing.h"
#include "address_map.h"
#include "rank.h"
#include "refresh.h"
#include <array>
#include <deque>
#include <vector>
#include <cstdint>
#include <limits>

namespace lpddr5 {

enum class SchedulerPolicy { OpenPage, ClosedPage };

// ---------------------------------------------------------------------------
// Per-channel statistics
// ---------------------------------------------------------------------------
struct ChannelStats {
    // --- Transaction counts ---
    uint64_t reads_issued       = 0;
    uint64_t writes_issued      = 0;

    // --- Row access breakdown ---
    uint64_t row_hits           = 0;
    uint64_t row_misses         = 0;
    uint64_t row_conflicts      = 0;

    // --- Refresh ---
    uint64_t refab_count        = 0;
    uint64_t refpb_count        = 0;

    // --- Queue / stalls ---
    uint64_t stall_cycles       = 0;   // cycles where queue was full
    uint64_t queue_occ_sum      = 0;   // sum of queue depth each tick
    uint64_t queue_peak         = 0;   // max observed queue depth

    // --- Time / utilization ---
    uint64_t total_ticks        = 0;   // total CK cycles simulated
    uint64_t cas_busy_cycles    = 0;   // cycles with ≥1 in-flight CAS

    // --- Command counts ---
    uint64_t act_count          = 0;
    uint64_t cas_count          = 0;
    uint64_t pre_count          = 0;

    // --- Read latency (CK cycles from enqueue to data-complete) ---
    uint64_t rd_lat_sum         = 0;
    uint64_t rd_lat_min         = std::numeric_limits<uint64_t>::max();
    uint64_t rd_lat_max         = 0;
    uint64_t rd_lat_count       = 0;

    // --- Write latency ---
    uint64_t wr_lat_sum         = 0;
    uint64_t wr_lat_min         = std::numeric_limits<uint64_t>::max();
    uint64_t wr_lat_max         = 0;
    uint64_t wr_lat_count       = 0;

    // --- Convenience helpers ---
    double row_hit_rate()     const {
        uint64_t t = row_hits + row_misses + row_conflicts;
        return t ? static_cast<double>(row_hits) / t : 0.0;
    }
    double avg_rd_latency()   const {
        return rd_lat_count ? static_cast<double>(rd_lat_sum) / rd_lat_count : 0.0;
    }
    double avg_wr_latency()   const {
        return wr_lat_count ? static_cast<double>(wr_lat_sum) / wr_lat_count : 0.0;
    }
    double avg_queue_depth()  const {
        return total_ticks ? static_cast<double>(queue_occ_sum) / total_ticks : 0.0;
    }
    double bus_utilization()  const {          // fraction of ticks with ≥1 in-flight
        return total_ticks ? static_cast<double>(cas_busy_cycles) / total_ticks : 0.0;
    }
};

// ---------------------------------------------------------------------------
// Aggregated bank-state cycle counts across all banks in the channel
// ---------------------------------------------------------------------------
struct BankStateSummary {
    uint64_t idle_cycles        = 0;
    uint64_t activating_cycles  = 0;
    uint64_t active_cycles      = 0;
    uint64_t precharging_cycles = 0;
    uint64_t refresh_pb_cycles  = 0;
    uint32_t num_banks          = 0;   // total banks included in sum
};

// ---------------------------------------------------------------------------
// Pending transaction (user request not yet fully serviced)
// ---------------------------------------------------------------------------
struct PendingTxn {
    uint32_t req_id;
    Addr     addr;
    bool     is_write;
    Tick     arrival_tick;
    PhysAddr phys;

    // Set once ACT is issued; cleared when CAS is issued.
    bool     act_in_flight = false;
};

// ---------------------------------------------------------------------------
// In-flight CAS (command issued, awaiting data completion)
// ---------------------------------------------------------------------------
struct InFlightCas {
    uint32_t req_id;
    bool     is_write;
    Tick     complete_tick;   // tick of last data beat
    Tick     arrival_tick;    // original enqueue tick (for latency measurement)
};

// ---------------------------------------------------------------------------
// Channel
//
// Owns up to 2 Rank objects and one RefreshArbiter per rank.
// Implements a simple open-page scheduler (one CA command per tick).
// ---------------------------------------------------------------------------
class Channel {
public:
    static constexpr uint8_t kMaxRanks = 2;

    Channel() = delete;
    Channel(uint8_t channel_id,
            const TimingParams& tp,
            const AddressMapConfig& amap_cfg,
            uint8_t num_ranks,
            uint8_t num_bgs,
            uint8_t banks_per_bg,
            SchedulerPolicy policy,
            RefreshMode refresh_mode,
            uint32_t queue_depth = 32);

    // Advance one CK cycle; fires completion_cb for completed transactions.
    void tick(Tick current_tick, const CompletionCB& cb);

    // Enqueue a user read/write request.
    // Returns true on success, false if queue is full.
    bool enqueue(uint32_t req_id, Addr addr, bool is_write, Tick current_tick);

    // Explicit power-state commands (caller decides when to issue them).
    bool power_down_enter  (uint8_t rank_id, Tick current_tick);
    bool power_down_exit   (uint8_t rank_id, Tick current_tick);
    bool self_refresh_enter(uint8_t rank_id, Tick current_tick);
    bool self_refresh_exit (uint8_t rank_id, Tick current_tick);

    const ChannelStats& stats()          const { return stats_; }
    void reset_stats()                         { stats_ = ChannelStats{}; }

    // Aggregate bank-state cycle counters across all ranks/bgs/banks.
    BankStateSummary bank_state_summary() const;

    // Direct rank access — for controller look-ahead scheduling.
    const Rank& rank_ref(uint8_t r) const { return ranks_[r]; }

    uint8_t channel_id() const { return channel_id_; }
    bool    queue_full()  const { return pending_.size() >= queue_depth_; }
    size_t  queue_size()  const { return pending_.size(); }

private:
    uint8_t          channel_id_  = 0;
    uint32_t         queue_depth_ = 32;
    uint8_t          num_ranks_   = 1;
    SchedulerPolicy  policy_      = SchedulerPolicy::OpenPage;

    const TimingParams* tp_ = nullptr;
    AddressMap          amap_;

    std::array<Rank,           kMaxRanks> ranks_;
    std::array<RefreshArbiter, kMaxRanks> refresh_;

    std::deque<PendingTxn>  pending_;
    std::vector<InFlightCas> in_flight_;

    ChannelStats stats_;

    // --- internal scheduling helpers ---

    // Attempt to issue one command this tick. Returns true if something issued.
    bool try_schedule(Tick current_tick);

    // Issue ACT to open a row for a pending transaction.
    // Returns true if ACT was legally issuable and issued.
    bool try_act(PendingTxn& txn, Tick current_tick);

    // Issue RD/WR for a transaction whose bank already has the right row open.
    // Returns true if issued.
    bool try_cas(PendingTxn& txn, Tick current_tick);

    // Issue PRE to a bank that has a conflicting row open.
    bool try_pre(const PendingTxn& txn, Tick current_tick);

    // Handle refresh obligations for all ranks.
    // Returns true if a REF command was issued (consumes the schedule slot).
    bool handle_refresh(Tick current_tick);

    // Classify a pending transaction relative to its target bank.
    enum class RowStatus { Hit, Miss, Conflict, Busy };
    RowStatus row_status(const PendingTxn& txn) const;
};

} // namespace lpddr5
