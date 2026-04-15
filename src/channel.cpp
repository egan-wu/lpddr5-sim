#include "lpddr5/channel.h"
#include <algorithm>
#include <cassert>

namespace lpddr5 {

Channel::Channel(uint8_t channel_id,
                 const TimingParams& tp,
                 const AddressMapConfig& amap_cfg,
                 uint8_t num_ranks,
                 uint8_t num_bgs,
                 uint8_t banks_per_bg,
                 SchedulerPolicy policy,
                 RefreshMode refresh_mode,
                 uint32_t queue_depth)
    : channel_id_(channel_id), queue_depth_(queue_depth),
      num_ranks_(num_ranks), policy_(policy),
      tp_(&tp), amap_(amap_cfg)
{
    for (uint8_t r = 0; r < num_ranks_; ++r) {
        ranks_[r] = Rank(r, tp, num_bgs, banks_per_bg);
        refresh_[r] = RefreshArbiter(r, tp, refresh_mode, num_bgs, banks_per_bg);
    }
}

void Channel::tick(Tick t, const CompletionCB& cb) {
    // 1. Advance rank FSMs
    for (uint8_t r = 0; r < num_ranks_; ++r)
        ranks_[r].tick(t);

    // 2. Advance refresh arbiters
    for (uint8_t r = 0; r < num_ranks_; ++r)
        refresh_[r].tick(t);

    // 3. Fire completions; accumulate latency stats
    auto it = in_flight_.begin();
    while (it != in_flight_.end()) {
        if (t >= it->complete_tick) {
            if (cb) cb({ it->req_id, it->complete_tick, it->is_write });
            // Record latency = complete_tick − arrival_tick
            uint64_t lat = it->complete_tick - it->arrival_tick;
            if (it->is_write) {
                stats_.wr_lat_sum   += lat;
                stats_.wr_lat_count++;
                if (lat < stats_.wr_lat_min) stats_.wr_lat_min = lat;
                if (lat > stats_.wr_lat_max) stats_.wr_lat_max = lat;
            } else {
                stats_.rd_lat_sum   += lat;
                stats_.rd_lat_count++;
                if (lat < stats_.rd_lat_min) stats_.rd_lat_min = lat;
                if (lat > stats_.rd_lat_max) stats_.rd_lat_max = lat;
            }
            it = in_flight_.erase(it);
        } else {
            ++it;
        }
    }

    // 4. Schedule one command this tick
    if (!handle_refresh(t))
        try_schedule(t);

    // 5. Update time / utilization counters (after scheduling so in_flight is current)
    stats_.total_ticks++;
    stats_.queue_occ_sum += pending_.size();
    if (pending_.size() > stats_.queue_peak)
        stats_.queue_peak = static_cast<uint64_t>(pending_.size());
    if (!in_flight_.empty())
        stats_.cas_busy_cycles++;
}

bool Channel::enqueue(uint32_t req_id, Addr addr, bool is_write, Tick t) {
    if (queue_full()) {
        stats_.stall_cycles++;
        return false;
    }
    PhysAddr phys = amap_.decode(addr);
    pending_.push_back({ req_id, addr, is_write, t, phys, false });
    if (is_write) stats_.writes_issued++;
    else          stats_.reads_issued++;
    return true;
}

// ---------------------------------------------------------------------------
// Row status classification
// ---------------------------------------------------------------------------
Channel::RowStatus Channel::row_status(const PendingTxn& txn) const {
    const auto& rank = ranks_[txn.phys.rank];
    if (rank.state() != RankState::Normal) return RowStatus::Busy;

    const auto& bk = rank.bank_fsm(txn.phys.bank_group, txn.phys.bank);
    switch (bk.state()) {
    case BankState::Idle:         return RowStatus::Miss;
    case BankState::Activating:
        // ACT in flight — could still become a hit
        return (bk.open_row() == txn.phys.row) ? RowStatus::Busy : RowStatus::Conflict;
    case BankState::Active:
        return (bk.open_row() == txn.phys.row) ? RowStatus::Hit : RowStatus::Conflict;
    case BankState::Precharging:
    case BankState::RefreshingPB: return RowStatus::Busy;
    default:                       return RowStatus::Busy;
    }
}

// ---------------------------------------------------------------------------
// Refresh handling — returns true if a REF command was issued this tick
// ---------------------------------------------------------------------------
bool Channel::handle_refresh(Tick t) {
    constexpr uint32_t kUrgentSlack = 50;  // start issuing if deadline within 50 CK

    for (uint8_t r = 0; r < num_ranks_; ++r) {
        if (ranks_[r].state() != RankState::Normal) continue;
        auto& arb = refresh_[r];
        arb.tick(t);

        if (arb.mode() == RefreshMode::AllBank && arb.is_urgent(kUrgentSlack, t)) {
            // Precharge any open banks first
            bool any_open = false;
            for (uint8_t bg = 0; bg < ranks_[r].num_bgs(); ++bg) {
                for (uint8_t b = 0; b < ranks_[r].banks_per_bg(); ++b) {
                    const auto& bk = ranks_[r].bank_fsm(bg, b);
                    if (bk.state() == BankState::Active) {
                        if (ranks_[r].can_issue(CmdType::PRE, bg, b, 0, t)) {
                            ranks_[r].issue(CmdType::PRE, bg, b, 0, t);
                            stats_.pre_count++;
                            any_open = true;
                            goto done_pre;  // one command per tick
                        }
                        any_open = true;
                    }
                }
            }
            done_pre:
            if (any_open) return true;  // used the command slot for PRE

            // All banks idle: issue REFab
            if (ranks_[r].can_issue(CmdType::REFab, 0, 0, 0, t)) {
                ranks_[r].issue(CmdType::REFab, 0, 0, 0, t);
                arb.record_refab(t);
                stats_.refab_count++;
                return true;
            }
        }

        if (arb.mode() == RefreshMode::PerBank) {
            auto bid = arb.next_pb_bank(t);
            if (bid.bg != 0xFF) {
                const auto& bk = ranks_[r].bank_fsm(bid.bg, bid.bank);
                // Precharge if open
                if (bk.state() == BankState::Active) {
                    if (ranks_[r].can_issue(CmdType::PRE, bid.bg, bid.bank, 0, t)) {
                        ranks_[r].issue(CmdType::PRE, bid.bg, bid.bank, 0, t);
                        stats_.pre_count++;
                        return true;
                    }
                    return false;  // wait for bank to become precharge-ready
                }
                if (ranks_[r].can_issue(CmdType::REFpb, bid.bg, bid.bank, 0, t)) {
                    ranks_[r].issue(CmdType::REFpb, bid.bg, bid.bank, 0, t);
                    arb.record_refpb(bid.bg, bid.bank, t);
                    stats_.refpb_count++;
                    // Bump round-robin pointer
                    refresh_[r].record_refpb(bid.bg, bid.bank, t);
                    return true;
                }
            }
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// Main scheduling logic
// ---------------------------------------------------------------------------
bool Channel::try_schedule(Tick t) {
    if (pending_.empty()) return false;

    // Priority 1: row hits
    for (auto& txn : pending_) {
        if (row_status(txn) == RowStatus::Hit) {
            if (try_cas(txn, t)) return true;
        }
    }

    // Priority 2: row misses (issue ACT).
    // Also clear stale act_in_flight when the bank returned to Idle
    // (e.g. the earlier ACT was preempted by a refresh PRE or conflict PRE).
    for (auto& txn : pending_) {
        if (row_status(txn) == RowStatus::Miss) {
            if (txn.act_in_flight) txn.act_in_flight = false;   // stale — re-ACT
            if (try_act(txn, t)) return true;
        }
    }

    // Priority 3: process in-flight ACTs that have now become hits
    for (auto& txn : pending_) {
        if (txn.act_in_flight) {
            const auto& bk = ranks_[txn.phys.rank]
                                .bank_fsm(txn.phys.bank_group, txn.phys.bank);
            if (bk.state() == BankState::Active && bk.open_row() == txn.phys.row)
                if (try_cas(txn, t)) return true;
        }
    }

    // Priority 4: row conflicts — precharge conflicting bank
    for (auto& txn : pending_) {
        if (row_status(txn) == RowStatus::Conflict) {
            if (try_pre(txn, t)) return true;
        }
    }

    // Priority 5 (closed-page only): precharge any active bank with no
    // pending hits, so it returns to Idle sooner and reduces row-open time.
    if (policy_ == SchedulerPolicy::ClosedPage) {
        for (uint8_t r = 0; r < num_ranks_; ++r) {
            if (ranks_[r].state() != RankState::Normal) continue;
            for (uint8_t bg = 0; bg < ranks_[r].num_bgs(); ++bg) {
                for (uint8_t b = 0; b < ranks_[r].banks_per_bg(); ++b) {
                    const auto& bk = ranks_[r].bank_fsm(bg, b);
                    if (bk.state() != BankState::Active) continue;
                    // Check if any pending txn would be a hit on this bank
                    bool has_hit = false;
                    for (const auto& txn : pending_) {
                        if (txn.phys.rank == r && txn.phys.bank_group == bg &&
                            txn.phys.bank == b && txn.phys.row == bk.open_row()) {
                            has_hit = true;
                            break;
                        }
                    }
                    if (!has_hit) {
                        if (ranks_[r].can_issue(CmdType::PRE, bg, b, 0, t)) {
                            ranks_[r].issue(CmdType::PRE, bg, b, 0, t);
                            stats_.pre_count++;
                            return true;
                        }
                    }
                }
            }
        }
    }

    return false;
}

bool Channel::try_act(PendingTxn& txn, Tick t) {
    auto& rank = ranks_[txn.phys.rank];
    if (!rank.can_issue(CmdType::ACT,
                        txn.phys.bank_group, txn.phys.bank,
                        txn.phys.row, t))
        return false;

    rank.issue(CmdType::ACT,
               txn.phys.bank_group, txn.phys.bank,
               txn.phys.row, t);
    txn.act_in_flight = true;
    stats_.row_misses++;
    stats_.act_count++;
    return true;
}

bool Channel::try_cas(PendingTxn& txn, Tick t) {
    auto& rank = ranks_[txn.phys.rank];
    CmdType cmd = txn.is_write ? CmdType::WR : CmdType::RD;

    if (!rank.can_issue(cmd,
                        txn.phys.bank_group, txn.phys.bank,
                        txn.phys.row, t))
        return false;

    rank.issue(cmd,
               txn.phys.bank_group, txn.phys.bank,
               txn.phys.row, t);

    // Schedule completion
    Tick lat = txn.is_write
               ? (tp_->nCWL + tp_->nBL)
               : (tp_->nCL  + tp_->nBL);
    in_flight_.push_back({ txn.req_id, txn.is_write, t + lat, txn.arrival_tick });

    if (!txn.act_in_flight) stats_.row_hits++;   // true hit
    stats_.cas_count++;

    // Capture bank info before erasing txn from pending
    uint8_t cas_rank = txn.phys.rank;
    uint8_t cas_bg   = txn.phys.bank_group;
    uint8_t cas_bank = txn.phys.bank;

    // Remove from pending queue
    for (auto it = pending_.begin(); it != pending_.end(); ++it) {
        if (it->req_id == txn.req_id) { pending_.erase(it); break; }
    }

    // Closed-page: auto-precharge if no other pending txn targets the same
    // open row in this bank (avoids premature close when back-to-back hits
    // are still queued).
    if (policy_ == SchedulerPolicy::ClosedPage) {
        bool another_hit = false;
        uint32_t open_row = ranks_[cas_rank].bank_fsm(cas_bg, cas_bank).open_row();
        for (const auto& p : pending_) {
            if (p.phys.rank == cas_rank && p.phys.bank_group == cas_bg &&
                p.phys.bank == cas_bank && p.phys.row == open_row) {
                another_hit = true;
                break;
            }
        }
        if (!another_hit) {
            // Schedule precharge — will be issued when tRTP/tWR allows
            // (handled by try_pre on next tick via synthetic conflict)
        }
    }

    return true;
}

bool Channel::try_pre(const PendingTxn& txn, Tick t) {
    auto& rank = ranks_[txn.phys.rank];
    if (!rank.can_issue(CmdType::PRE,
                        txn.phys.bank_group, txn.phys.bank,
                        0, t))
        return false;

    rank.issue(CmdType::PRE,
               txn.phys.bank_group, txn.phys.bank,
               0, t);
    stats_.row_conflicts++;
    stats_.pre_count++;
    return true;
}

// ---------------------------------------------------------------------------
// Power state control
// ---------------------------------------------------------------------------
bool Channel::power_down_enter(uint8_t r, Tick t) {
    if (r >= num_ranks_) return false;
    if (!ranks_[r].can_issue(CmdType::PDE, 0, 0, 0, t)) return false;
    ranks_[r].issue(CmdType::PDE, 0, 0, 0, t);
    return true;
}

bool Channel::power_down_exit(uint8_t r, Tick t) {
    if (r >= num_ranks_) return false;
    if (!ranks_[r].can_issue(CmdType::PDX, 0, 0, 0, t)) return false;
    ranks_[r].issue(CmdType::PDX, 0, 0, 0, t);
    return true;
}

bool Channel::self_refresh_enter(uint8_t r, Tick t) {
    if (r >= num_ranks_) return false;
    if (!ranks_[r].can_issue(CmdType::SRE, 0, 0, 0, t)) return false;
    ranks_[r].issue(CmdType::SRE, 0, 0, 0, t);
    return true;
}

bool Channel::self_refresh_exit(uint8_t r, Tick t) {
    if (r >= num_ranks_) return false;
    if (!ranks_[r].can_issue(CmdType::SRX, 0, 0, 0, t)) return false;
    ranks_[r].issue(CmdType::SRX, 0, 0, 0, t);
    return true;
}

// ---------------------------------------------------------------------------
// Bank-state summary — aggregate BankStateCycles over all banks
// ---------------------------------------------------------------------------
BankStateSummary Channel::bank_state_summary() const {
    BankStateSummary bs;
    for (uint8_t r = 0; r < num_ranks_; ++r) {
        for (uint8_t bg = 0; bg < ranks_[r].num_bgs(); ++bg) {
            for (uint8_t b = 0; b < ranks_[r].banks_per_bg(); ++b) {
                const auto& sc = ranks_[r].bank_fsm(bg, b).state_cycles();
                bs.idle_cycles        += sc.idle;
                bs.activating_cycles  += sc.activating;
                bs.active_cycles      += sc.active;
                bs.precharging_cycles += sc.precharging;
                bs.refresh_pb_cycles  += sc.refresh_pb;
                bs.num_banks++;
            }
        }
    }
    return bs;
}

} // namespace lpddr5
