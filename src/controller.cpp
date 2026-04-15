#include "lpddr5/controller.h"
#include <algorithm>
#include <cassert>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// Constructor
// ---------------------------------------------------------------------------
DramController::DramController(Lpddr5Device& device, const ControllerConfig& cfg)
    : dram_(device), cfg_(cfg)
{
    assert(cfg_.num_qos_levels >= 1 && cfg_.num_qos_levels <= kMaxQos);
    assert(cfg_.wr_high_watermark > cfg_.wr_low_watermark);
}

// ---------------------------------------------------------------------------
// submit
// ---------------------------------------------------------------------------
bool DramController::submit(const AxiTransaction& txn,
                             uint32_t axi_txn_idx,
                             uint32_t axi_id,
                             uint8_t  qos,
                             Tick     t)
{
    uint8_t eff_qos = std::min(qos,
        static_cast<uint8_t>(cfg_.num_qos_levels - 1));

    // Back-pressure: refuse if target queue is at capacity
    if (txn.is_write()) {
        if (wr_queue_.size() >= cfg_.wr_queue_depth) return false;
    } else {
        if (rd_queues_[eff_qos].size() >= cfg_.rd_queue_depth) return false;
    }

    enqueue_granules(txn, axi_txn_idx, axi_id, eff_qos, t);
    return true;
}

// ---------------------------------------------------------------------------
// enqueue_granules — expand AXI txn into 32B DRAM entries
// ---------------------------------------------------------------------------
void DramController::enqueue_granules(const AxiTransaction& txn,
                                       uint32_t axi_txn_idx,
                                       uint32_t axi_id,
                                       uint8_t  qos,
                                       Tick     t)
{
    const bool is_wr = txn.is_write();

    // Compute aligned address range
    const uint64_t mask  = ~static_cast<uint64_t>(kGranule - 1);
    const uint64_t first = txn.addr & mask;
    const uint64_t last  = (txn.addr + txn.total_bytes() - 1) & mask;

    uint32_t enqueued = 0;

    for (uint64_t a = first; a <= last; a += kGranule) {
        // Write coalescing: skip if an identical granule is already pending
        if (is_wr && cfg_.enable_wr_coalescing) {
            if (wr_coalesce_set_.count(a)) {
                stats_.wr_coalesced++;
                continue;
            }
            wr_coalesce_set_[a] = true;
        }

        CtrlEntry e;
        e.dram_addr    = a;
        e.is_write     = is_wr;
        e.axi_txn_idx  = axi_txn_idx;
        e.ctrl_id      = next_ctrl_id++;
        e.qos          = qos;
        e.arrival_tick = t;

        if (is_wr && cfg_.enable_rdwr_queues) {
            wr_queue_.push_back(e);
        } else {
            // Reads always go into rd_queues_[qos].
            // When enable_rdwr_queues=false, writes also go into rd_queues_[0].
            uint8_t idx = cfg_.enable_rdwr_queues ? qos : 0;
            rd_queues_[idx].push_back(e);
        }

        enqueued++;
    }

    // Register transaction completion state
    TxnState ts;
    ts.total_ops      = enqueued;
    ts.done_ops       = 0;
    ts.last_done_tick = t;
    ts.is_write       = is_wr;
    ts.axi_id         = axi_id;
    txn_states_[axi_txn_idx] = ts;

    // Register in OOO queue (one slot per transaction, ordered by submission)
    OooSlot slot;
    slot.axi_txn_idx   = axi_txn_idx;
    slot.ready         = (enqueued == 0);  // immediately done if all coalesced
    slot.complete_tick = t;
    slot.is_write      = is_wr;
    ooo_queues_[axi_id].push_back(slot);

    if (is_wr) stats_.wr_submitted++;
    else       stats_.rd_submitted++;
}

// ---------------------------------------------------------------------------
// tick
// ---------------------------------------------------------------------------
void DramController::tick(Tick t, const AxiCB& cb) {
    // 1. Advance DRAM; collect completions
    dram_.tick(t, [&](const CompletionEvent& ev) {
        on_dram_done(ev.req_id, ev.complete_tick, cb);
    });

    // 2. Feed the channel: keep submitting while channel can accept
    bool any_pending = !rd_queues_empty() || !wr_queue_.empty();
    bool submitted_any = false;

    update_mode();

    while (true) {
        CtrlEntry e;
        bool got = false;

        if (cfg_.enable_rdwr_queues) {
            if (mode_ == CtrlMode::Write) {
                got = pop_wr(e);
                if (!got) got = pop_rd(e);   // fallback to reads if no writes
            } else {
                got = pop_rd(e);
                if (!got) got = pop_wr(e);   // fallback to writes if no reads
            }
        } else {
            // Single queue (rd_queues_[0] holds everything)
            got = pop_rd(e);
        }

        if (!got) break;

        bool ok = e.is_write
            ? dram_.write(e.dram_addr, e.ctrl_id, t)
            : dram_.read (e.dram_addr, e.ctrl_id, t);

        if (!ok) {
            // Channel queue full — put entry back at the front of its queue
            if (e.is_write && cfg_.enable_rdwr_queues) {
                wr_queue_.push_front(e);
            } else {
                rd_queues_[e.qos].push_front(e);
            }
            break;
        }

        in_flight_[e.ctrl_id] = e.axi_txn_idx;
        // Clear coalesce-set entry so future writes to same addr can be queued
        if (e.is_write)
            wr_coalesce_set_.erase(e.dram_addr);

        submitted_any = true;
    }

    // 3. Stall accounting
    if (any_pending && !submitted_any)
        stats_.stall_cycles++;

    // 4. Update occupancy stats
    stats_.rd_queue_occ_sum += rd_queue_total_size();
    stats_.wr_queue_occ_sum += wr_queue_.size();
    stats_.total_ticks++;
}

// ---------------------------------------------------------------------------
// on_dram_done — called when Channel fires a completion for ctrl_id
// ---------------------------------------------------------------------------
void DramController::on_dram_done(uint32_t ctrl_id, Tick t, const AxiCB& cb) {
    auto fit = in_flight_.find(ctrl_id);
    if (fit == in_flight_.end()) return;  // stale or unknown — ignore

    uint32_t axi_idx = fit->second;
    in_flight_.erase(fit);

    auto sit = txn_states_.find(axi_idx);
    if (sit == txn_states_.end()) return;

    TxnState& ts = sit->second;
    ts.done_ops++;
    ts.last_done_tick = t;

    if (ts.done_ops < ts.total_ops) return;  // txn not yet fully complete

    // All DRAM granules for this txn are done — mark OOO slot as ready
    uint32_t axi_id = ts.axi_id;
    auto& oq = ooo_queues_[axi_id];
    for (auto& slot : oq) {
        if (slot.axi_txn_idx == axi_idx) {
            slot.ready         = true;
            slot.complete_tick = t;
            break;
        }
    }

    fire_ooo(axi_id, cb);
    txn_states_.erase(sit);
}

// ---------------------------------------------------------------------------
// fire_ooo — drain the head of an AXI-ID queue while entries are ready
// ---------------------------------------------------------------------------
void DramController::fire_ooo(uint32_t axi_id, const AxiCB& cb) {
    auto qit = ooo_queues_.find(axi_id);
    if (qit == ooo_queues_.end()) return;

    auto& q = qit->second;
    bool first = true;

    while (!q.empty() && q.front().ready) {
        const auto& slot = q.front();
        if (cb) cb(slot.axi_txn_idx, slot.complete_tick, slot.is_write);
        if (!first) stats_.ooo_completions++;   // non-head fires = OOO
        first = false;
        q.pop_front();
    }

    if (q.empty()) ooo_queues_.erase(qit);
}

// ---------------------------------------------------------------------------
// update_mode — watermark-based RD/WR mode switching
// ---------------------------------------------------------------------------
void DramController::update_mode() {
    if (!cfg_.enable_rdwr_queues) return;

    const size_t wr_sz = wr_queue_.size();

    if (mode_ == CtrlMode::Read) {
        if (wr_sz >= cfg_.wr_high_watermark) {
            mode_ = CtrlMode::Write;
            stats_.mode_switches_to_wr++;
        }
    } else {  // Write mode
        bool drain_done = wr_sz <= cfg_.wr_low_watermark;
        // Without grouping: switch back as soon as reads are waiting
        if (!cfg_.enable_rw_grouping && !rd_queues_empty()) drain_done = true;
        if (drain_done) {
            mode_ = CtrlMode::Read;
            stats_.mode_switches_to_rd++;
        }
    }
}

// ---------------------------------------------------------------------------
// pop_rd — pop highest-QoS entry from rd queues, with page-hit promotion
// ---------------------------------------------------------------------------
bool DramController::pop_rd(CtrlEntry& out) {
    // Scan from highest to lowest QoS level
    int levels = static_cast<int>(cfg_.enable_qos
        ? cfg_.num_qos_levels
        : 1);  // when QoS disabled, only look at level 0

    for (int q = levels - 1; q >= 0; --q) {
        auto& dq = rd_queues_[q];
        if (dq.empty()) continue;
        if (cfg_.enable_page_hit_prio) promote_page_hit(dq);
        out = dq.front();
        dq.pop_front();
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// pop_wr — pop entry from wr queue with page-hit promotion
// ---------------------------------------------------------------------------
bool DramController::pop_wr(CtrlEntry& out) {
    if (wr_queue_.empty()) return false;
    if (cfg_.enable_page_hit_prio) promote_page_hit(wr_queue_);
    out = wr_queue_.front();
    wr_queue_.pop_front();
    return true;
}

// ---------------------------------------------------------------------------
// promote_page_hit — scan up to page_hit_lookahead entries, swap best to front
// ---------------------------------------------------------------------------
void DramController::promote_page_hit(std::deque<CtrlEntry>& dq) {
    if (dq.size() < 2) return;

    size_t limit = std::min(dq.size(),
        static_cast<size_t>(cfg_.page_hit_lookahead));

    // If front is already a hit, nothing to do
    if (is_page_hit(dq[0])) return;

    for (size_t i = 1; i < limit; ++i) {
        if (is_page_hit(dq[i])) {
            std::swap(dq[0], dq[i]);
            stats_.page_hit_promotions++;
            return;
        }
    }
}

// ---------------------------------------------------------------------------
// is_page_hit — check if a request targets a currently-open row
// ---------------------------------------------------------------------------
bool DramController::is_page_hit(const CtrlEntry& e) const {
    PhysAddr p = dram_.addrmap().decode(e.dram_addr);
    if (p.channel >= dram_.config().num_channels) return false;

    const auto& ch   = dram_.channel_ref(p.channel);
    if (p.rank >= dram_.config().ranks_per_ch) return false;

    const auto& rank = ch.rank_ref(p.rank);
    if (rank.state() != RankState::Normal) return false;

    const auto& bk   = rank.bank_fsm(p.bank_group, p.bank);
    return bk.state() == BankState::Active && bk.open_row() == p.row;
}

// ---------------------------------------------------------------------------
// Status helpers
// ---------------------------------------------------------------------------
bool DramController::rd_queue_full() const {
    // Full if highest-QoS level is full (conservative check)
    uint8_t top = static_cast<uint8_t>(cfg_.num_qos_levels - 1);
    return rd_queues_[top].size() >= cfg_.rd_queue_depth;
}

bool DramController::wr_queue_full() const {
    return wr_queue_.size() >= cfg_.wr_queue_depth;
}

bool DramController::all_idle() const {
    return rd_queues_empty()
        && wr_queue_.empty()
        && in_flight_.empty()
        && txn_states_.empty();
}

bool DramController::rd_queues_empty() const {
    for (const auto& q : rd_queues_)
        if (!q.empty()) return false;
    return true;
}

uint32_t DramController::rd_queue_total_size() const {
    uint32_t n = 0;
    for (const auto& q : rd_queues_) n += static_cast<uint32_t>(q.size());
    return n;
}

} // namespace lpddr5
