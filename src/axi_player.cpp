#include "lpddr5/axi_player.h"
#include <unordered_map>
#include <cassert>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// Constructors
// ---------------------------------------------------------------------------
AxiPlayer::AxiPlayer(Lpddr5Device& device) : dram_(device) {}

AxiPlayer::AxiPlayer(Lpddr5Device& device, const ControllerConfig& ctrl_cfg)
    : dram_(device),
      ctrl_(std::make_unique<DramController>(device, ctrl_cfg))
{}

const ControllerStats* AxiPlayer::ctrl_stats() const {
    return ctrl_ ? &ctrl_->stats() : nullptr;
}

// ---------------------------------------------------------------------------
// run — dispatch to direct or controller path
// ---------------------------------------------------------------------------
PlaybackStats AxiPlayer::run(const std::vector<AxiTransaction>& txns) {
    dram_.reset_stats();
    if (ctrl_) {
        ctrl_->reset_stats();
        return run_ctrl(txns);
    }
    return run_direct(txns);
}

// ---------------------------------------------------------------------------
// gather_axi_stats — common AXI-level counters
// ---------------------------------------------------------------------------
void AxiPlayer::gather_axi_stats(const std::vector<AxiTransaction>& txns,
                                   PlaybackStats& ps) {
    for (const auto& t : txns) {
        switch (t.type) {
        case AxiTxnType::AR:
            ps.axi_read_txns++;
            ps.axi_read_bytes += t.total_bytes();
            break;
        case AxiTxnType::AW:
            ps.axi_fullwrite_txns++;
            ps.axi_write_bytes += t.total_bytes();
            break;
        case AxiTxnType::AWS:
            ps.axi_strobewrite_txns++;
            ps.axi_write_bytes  += t.total_bytes();
            ps.axi_strobe_bytes += t.strobe_byte_count();
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// expand — build per-granule DramRequest list (direct mode)
// ---------------------------------------------------------------------------
void AxiPlayer::expand(const std::vector<AxiTransaction>& txns) {
    dram_reqs_.clear();
    dram_reqs_.reserve(txns.size() * 2);

    for (uint32_t idx = 0; idx < static_cast<uint32_t>(txns.size()); ++idx) {
        const auto& t = txns[idx];
        const uint64_t mask  = ~static_cast<uint64_t>(kDramGranule - 1);
        const uint64_t first = t.addr & mask;
        const uint64_t last  = (t.addr + t.total_bytes() - 1) & mask;
        for (uint64_t a = first; a <= last; a += kDramGranule)
            dram_reqs_.push_back({ a, t.is_write(), idx });
    }
}

// ---------------------------------------------------------------------------
// run_direct — original direct-injection path
// ---------------------------------------------------------------------------
PlaybackStats AxiPlayer::run_direct(const std::vector<AxiTransaction>& txns) {
    PlaybackStats ps;
    gather_axi_stats(txns, ps);
    expand(txns);

    for (const auto& r : dram_reqs_) {
        if (r.is_write) ps.dram_write_requests++;
        else            ps.dram_read_requests++;
    }

    if (dram_reqs_.empty()) return ps;

    const uint64_t capacity = dram_.capacity_bytes();
    auto wrap = [&](uint64_t a) { return a % capacity; };

    struct Meta { Tick issue; };
    std::unordered_map<uint32_t, Meta> in_flight;
    in_flight.reserve(dram_.config().queue_depth * 4);

    uint32_t next_id  = 1;
    size_t   submitted = 0;
    uint64_t completed = 0;
    const size_t total = dram_reqs_.size();

    auto on_done = [&](const CompletionEvent& ev) {
        in_flight.erase(ev.req_id);
        completed++;
    };

    for (Tick t = 0; completed < total; ++t) {
        bool any_stall = true;
        while (submitted < total) {
            const auto& req = dram_reqs_[submitted];
            bool ok = req.is_write
                ? dram_.write(wrap(req.dram_addr), next_id, t)
                : dram_.read (wrap(req.dram_addr), next_id, t);
            if (!ok) break;
            in_flight[next_id++] = { t };
            submitted++;
            any_stall = false;
        }
        if (submitted < total && any_stall) ps.stall_cycles++;
        dram_.tick(t, on_done);
        ps.total_cycles = t + 1;
    }

    return ps;
}

// ---------------------------------------------------------------------------
// run_ctrl — controller-mediated path
// ---------------------------------------------------------------------------
PlaybackStats AxiPlayer::run_ctrl(const std::vector<AxiTransaction>& txns) {
    PlaybackStats ps;
    gather_axi_stats(txns, ps);

    if (txns.empty()) return ps;

    const uint64_t capacity = dram_.capacity_bytes();

    // Pre-count DRAM ops (controller may coalesce writes later, but we track
    // the raw expansion for the report).
    for (const auto& t : txns) {
        const uint64_t mask  = ~static_cast<uint64_t>(kDramGranule - 1);
        const uint64_t first = t.addr & mask;
        const uint64_t last  = (t.addr + t.total_bytes() - 1) & mask;
        uint64_t ops = (last - first) / kDramGranule + 1;
        if (t.is_write()) ps.dram_write_requests += ops;
        else              ps.dram_read_requests  += ops;
    }

    // Completion tracking: count how many AXI transactions have completed
    uint64_t completed = 0;
    const size_t total = txns.size();

    auto on_axi_done = [&](uint32_t /*idx*/, Tick /*tick*/, bool /*wr*/) {
        completed++;
    };

    // Assign AXI IDs:
    //   OOO enabled  → each txn gets its own unique ID (max reordering)
    //   OOO disabled → all txns share ID 0 (strict in-order)
    const bool ooo = ctrl_->config().enable_ooo_completion;

    uint32_t next_id   = 1;
    uint32_t submitted = 0;

    for (Tick t = 0; completed < total; ++t) {
        // Try to submit pending transactions to the controller
        bool any_stall = (submitted < total);
        while (submitted < static_cast<uint32_t>(total)) {
            const auto& txn  = txns[submitted];
            uint32_t axi_id  = ooo ? submitted : 0;
            uint8_t  qos     = 0;  // default QoS; caller can extend this

            // Wrap address to device capacity
            AxiTransaction wrapped = txn;
            wrapped.addr = txn.addr % capacity;

            bool ok = ctrl_->submit(wrapped, submitted, axi_id, qos, t);
            if (!ok) break;   // queue full, retry next cycle
            submitted++;
            any_stall = false;
            (void)next_id;
        }
        if (submitted < static_cast<uint32_t>(total) && any_stall)
            ps.stall_cycles++;

        ctrl_->tick(t, on_axi_done);
        ps.total_cycles = t + 1;
    }

    return ps;
}

} // namespace lpddr5
