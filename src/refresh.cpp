#include "lpddr5/refresh.h"
#include <algorithm>
#include <stdexcept>

namespace lpddr5 {

RefreshArbiter::RefreshArbiter(uint8_t /*rank_id*/, const TimingParams& tp,
                               RefreshMode mode,
                               uint8_t num_bgs, uint8_t banks_per_bg)
    : mode_(mode),
      num_bgs_(num_bgs), banks_per_bg_(banks_per_bg), tp_(&tp)
{
    next_token_tick_ = tp_->nREFI;
    next_deadline_   = tp_->nREFI * kMaxDefer;

    // For per-bank mode, stagger initial deadlines across banks so they
    // don't all come due at the same tick.
    uint8_t total_banks = num_bgs_ * banks_per_bg_;
    for (uint8_t i = 0; i < kMaxBanks; ++i) {
        if (i < total_banks)
            pb_deadline_[i] = static_cast<Tick>(tp_->nREFI_pb)
                              * (i + 1) / total_banks + 1;
        else
            pb_deadline_[i] = static_cast<Tick>(-1);  // unused
    }
}

void RefreshArbiter::tick(Tick t) {
    if (mode_ == RefreshMode::AllBank) {
        // Credit one token every nREFI cycles
        while (t >= next_token_tick_) {
            if (pending_ < kMaxDefer) pending_++;
            next_token_tick_ += tp_->nREFI;
        }
    }
    // PerBank mode tracks individual deadlines; no token bucket needed.
}

bool RefreshArbiter::is_urgent(uint32_t slack, Tick t) const {
    if (mode_ == RefreshMode::AllBank) {
        return pending_ > 0 && (t + slack >= next_deadline_);
    }
    // Per-bank: check if any bank's deadline is within slack cycles
    uint8_t total = num_bgs_ * banks_per_bg_;
    for (uint8_t i = 0; i < total; ++i) {
        if (t + slack >= pb_deadline_[i]) return true;
    }
    return false;
}

void RefreshArbiter::record_refab(Tick t) {
    if (pending_ > 0) pending_--;
    // Push back deadline by one nREFI window
    next_deadline_ = t + static_cast<Tick>(tp_->nREFI) * (kMaxDefer - pending_);
}

void RefreshArbiter::record_refpb(uint8_t bg, uint8_t bank, Tick t) {
    uint8_t idx = flat(bg, bank);
    pb_deadline_[idx] = t + tp_->nREFI_pb;
}

RefreshArbiter::BankId RefreshArbiter::next_pb_bank(Tick t) const {
    uint8_t total = num_bgs_ * banks_per_bg_;
    uint8_t best  = kNoBankPending;
    Tick    earliest_dl = static_cast<Tick>(-1);

    for (uint8_t i = 0; i < total; ++i) {
        // Use round-robin offset to spread the load
        uint8_t idx = (pb_round_robin_ + i) % total;
        if (pb_deadline_[idx] <= t && pb_deadline_[idx] < earliest_dl) {
            earliest_dl = pb_deadline_[idx];
            best = idx;
        }
    }
    if (best == kNoBankPending) return { 0xFF, 0xFF };
    return { static_cast<uint8_t>(best / banks_per_bg_),
             static_cast<uint8_t>(best % banks_per_bg_) };
}

} // namespace lpddr5
