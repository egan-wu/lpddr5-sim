#pragma once
#include "device.h"
#include "axi_traffic.h"
#include <array>
#include <deque>
#include <functional>
#include <unordered_map>
#include <vector>
#include <cstdint>
#include <limits>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// Feature-flag configuration for the DRAM controller layer.
// Each feature can be independently enabled/disabled.
// ---------------------------------------------------------------------------
struct ControllerConfig {
    // 1. Separate RD/WR queues with watermark-based mode switching.
    //    Disabled → single FIFO queue (reads and writes interleaved).
    bool     enable_rdwr_queues    = true;

    // 2. Read-write grouping: once in a mode (RD or WR), stay in it until
    //    the watermark threshold is crossed.  Reduces WTR/RTW stalls.
    //    Has no effect when enable_rdwr_queues = false.
    bool     enable_rw_grouping    = true;

    // 3. Write coalescing: merge writes targeting the same 32-byte DRAM
    //    granule.  Later writes to the same granule absorb earlier ones,
    //    reducing DRAM write count.
    bool     enable_wr_coalescing  = true;

    // 4. Out-of-order AXI completion: transactions with different AXI IDs
    //    may complete in any order.  Same-ID transactions remain in-order.
    //    Disabled → all completions are fired in strict submission order.
    bool     enable_ooo_completion = true;

    // 5. QoS scheduling: higher-priority (higher qos field) requests are
    //    served before lower-priority ones within the same RD/WR direction.
    bool     enable_qos            = true;

    // 6. Page-hit priority: scan the head of the queue (up to
    //    page_hit_lookahead entries) and promote a page-hit candidate to
    //    the front, avoiding unnecessary ACT+PRE overhead.
    bool     enable_page_hit_prio  = true;

    // --- RD/WR watermarks ---
    uint32_t rd_queue_depth        = 64;   // max entries per QoS level
    uint32_t wr_queue_depth        = 64;
    uint32_t wr_high_watermark     = 48;   // enter write-drain mode above this
    uint32_t wr_low_watermark      = 16;   // leave write-drain mode below this

    // --- QoS ---
    uint8_t  num_qos_levels        = 4;    // 0 (lowest) … 3 (highest)

    // --- Page-hit look-ahead ---
    uint32_t page_hit_lookahead    = 8;    // max candidates to scan per tick
};

// ---------------------------------------------------------------------------
// Statistics collected by the controller layer
// ---------------------------------------------------------------------------
struct ControllerStats {
    // Request counts
    uint64_t rd_submitted          = 0;
    uint64_t wr_submitted          = 0;
    uint64_t wr_coalesced          = 0;    // DRAM ops eliminated by coalescing

    // Mode-switching (only meaningful when enable_rdwr_queues = true)
    uint64_t mode_switches_to_wr   = 0;
    uint64_t mode_switches_to_rd   = 0;

    // Scheduling choices
    uint64_t page_hit_promotions   = 0;    // times a non-head entry was promoted
    uint64_t ooo_completions       = 0;    // AXI completions fired OOO

    // Stalls
    uint64_t stall_cycles          = 0;    // cycles where pending work but channel full

    // Queue occupancy accumulators
    uint64_t rd_queue_occ_sum      = 0;
    uint64_t wr_queue_occ_sum      = 0;
    uint64_t total_ticks           = 0;

    double avg_rd_queue_depth() const {
        return total_ticks ? static_cast<double>(rd_queue_occ_sum) / total_ticks : 0.0;
    }
    double avg_wr_queue_depth() const {
        return total_ticks ? static_cast<double>(wr_queue_occ_sum) / total_ticks : 0.0;
    }
};

// ---------------------------------------------------------------------------
// DramController
//
// Sits between the AXI traffic source and the DRAM Channel.  Accepts
// AxiTransactions, expands them to 32-byte DRAM granules, manages separate
// RD/WR queues with watermark switching, coalesces writes, enforces AXI-ID
// ordering for completions, and forwards requests to the Lpddr5Device.
// ---------------------------------------------------------------------------
class DramController {
public:
    static constexpr uint32_t kGranule = 32;
    static constexpr uint8_t  kMaxQos  = 4;

    // Callback fired when an AXI transaction fully completes.
    // (axi_txn_idx, complete_tick, is_write)
    using AxiCB = std::function<void(uint32_t, Tick, bool)>;

    DramController(Lpddr5Device& device, const ControllerConfig& cfg);

    // ── Transaction submission ────────────────────────────────────────────
    // Expand txn into DRAM granules and enqueue internally.
    // axi_id  : AXI transaction ID — same ID → in-order completion.
    //           Pass unique values per txn for maximum OOO; same value for
    //           strict ordering.
    // qos     : 0 (lowest) .. num_qos_levels-1 (highest)
    // Returns false if the appropriate queue is full (back-pressure).
    bool submit(const AxiTransaction& txn,
                uint32_t axi_txn_idx,
                uint32_t axi_id,
                uint8_t  qos,
                Tick     t);

    // ── Tick ─────────────────────────────────────────────────────────────
    // Advance one CK cycle.  Feeds requests to the DRAM and fires cb for
    // each AXI transaction whose last DRAM granule has completed.
    void tick(Tick t, const AxiCB& cb = {});

    // ── Status ───────────────────────────────────────────────────────────
    bool rd_queue_full()  const;
    bool wr_queue_full()  const;
    // True when all queues are empty and all in-flight requests have completed.
    bool all_idle()       const;

    const ControllerStats& stats() const { return stats_; }
    void reset_stats()                   { stats_ = {}; }
    const ControllerConfig& config() const { return cfg_; }

private:
    // ── Internal queue entry ─────────────────────────────────────────────
    struct CtrlEntry {
        uint64_t dram_addr;
        bool     is_write;
        uint32_t axi_txn_idx;  // index into caller's txn list
        uint32_t ctrl_id;      // unique internal ID sent to Channel
        uint8_t  qos;
        Tick     arrival_tick;
    };

    // ── Per-AXI-transaction completion state ─────────────────────────────
    struct TxnState {
        uint32_t total_ops;        // total DRAM granules for this txn
        uint32_t done_ops;         // completed granules so far
        Tick     last_done_tick;
        bool     is_write;
        uint32_t axi_id;
    };

    // ── OOO tracking: per AXI-ID ordered completion queue ────────────────
    struct OooSlot {
        uint32_t axi_txn_idx;
        bool     ready;
        Tick     complete_tick;
        bool     is_write;
    };

    enum class CtrlMode { Read, Write };

    // ── Members ───────────────────────────────────────────────────────────
    Lpddr5Device&    dram_;
    ControllerConfig cfg_;
    ControllerStats  stats_;

    // RD: one deque per QoS level.
    // WR: single deque (coalescing set guards duplicates).
    // When enable_rdwr_queues=false, everything goes into rd_queues_[0].
    std::array<std::deque<CtrlEntry>, kMaxQos> rd_queues_;
    std::deque<CtrlEntry>                       wr_queue_;

    // Write coalescing: addr → true if already has a pending entry in wr_queue_
    std::unordered_map<uint64_t, bool> wr_coalesce_set_;

    // ctrl_id → axi_txn_idx (for resolving DRAM completions)
    std::unordered_map<uint32_t, uint32_t> in_flight_;

    // Per-transaction completion tracking
    std::unordered_map<uint32_t, TxnState> txn_states_;

    // OOO completion: axi_id → ordered queue of pending completions
    std::unordered_map<uint32_t, std::deque<OooSlot>> ooo_queues_;

    CtrlMode mode_        = CtrlMode::Read;
    uint32_t next_ctrl_id = 1;

    // ── Helpers ───────────────────────────────────────────────────────────

    // Expand txn address range to DRAM granules and enqueue them.
    void enqueue_granules(const AxiTransaction& txn,
                          uint32_t axi_txn_idx,
                          uint32_t axi_id,
                          uint8_t  qos,
                          Tick     t);

    // Update mode_ based on watermark state.
    void update_mode();

    // Pop one entry from the rd queues respecting QoS + page-hit prio.
    // Returns false if all rd queues are empty.
    bool pop_rd(CtrlEntry& out);

    // Pop one entry from wr_queue_ respecting page-hit prio.
    bool pop_wr(CtrlEntry& out);

    // Apply page-hit promotion to the front of a deque (modifies in-place).
    void promote_page_hit(std::deque<CtrlEntry>& q);

    // Query whether a given request would be a page hit right now.
    bool is_page_hit(const CtrlEntry& e) const;

    // Called when the DRAM signals a ctrl_id completion.
    void on_dram_done(uint32_t ctrl_id, Tick t, const AxiCB& cb);

    // Fire AXI-level callbacks through the OOO ordering logic.
    void fire_ooo(uint32_t axi_id, const AxiCB& cb);

    bool rd_queues_empty() const;
    uint32_t rd_queue_total_size() const;
};

} // namespace lpddr5
