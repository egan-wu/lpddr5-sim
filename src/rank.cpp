#include "lpddr5/rank.h"
#include <stdexcept>
#include <algorithm>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// FawTracker
// ---------------------------------------------------------------------------
FawTracker::FawTracker(uint32_t nFAW) : nFAW_(nFAW) {
    acts_.fill(0);
}

bool FawTracker::can_activate(Tick t) const {
    if (count_ < 4) return true;
    // The 4th-oldest activation is at head_; if it is within the window, blocked.
    return (t - acts_[head_]) >= nFAW_;
}

void FawTracker::record_activate(Tick t) {
    if (count_ < 4) {
        int slot = (head_ + count_) % 4;
        acts_[slot] = t;
        count_++;
    } else {
        // Overwrite oldest
        acts_[head_] = t;
        head_ = (head_ + 1) % 4;
    }
}

// ---------------------------------------------------------------------------
// Rank
// ---------------------------------------------------------------------------
const char* rank_state_name(RankState s) {
    switch (s) {
    case RankState::Normal:          return "Normal";
    case RankState::PowerDown:       return "PowerDown";
    case RankState::SelfRefresh:     return "SelfRefresh";
    case RankState::PowerDownExit:   return "PowerDownExit";
    case RankState::SelfRefreshExit: return "SelfRefreshExit";
    default:                         return "Unknown";
    }
}

Rank::Rank(uint8_t rank_id, const TimingParams& tp,
           uint8_t num_bgs, uint8_t banks_per_bg)
    : rank_id_(rank_id), num_bgs_(num_bgs), banks_per_bg_(banks_per_bg),
      tp_(&tp), faw_(tp.nFAW)
{
    if (num_bgs > kMaxBG || banks_per_bg > kMaxBanks)
        throw std::invalid_argument("bank group/bank count exceeds maximum");

    rrd_L_avail_.fill(0);
    cas_L_avail_.fill(0);
    wtr_L_avail_.fill(0);

    for (uint8_t bg = 0; bg < num_bgs_; ++bg)
        for (uint8_t b = 0; b < banks_per_bg_; ++b)
            banks_[bg][b] = BankFSM(tp, bg, b);
}

void Rank::tick(Tick t) {
    if (rank_state_ == RankState::PowerDownExit && t >= state_timer_) {
        pd_cycles_ += (t - last_state_entry_);
        rank_state_  = RankState::Normal;
    } else if (rank_state_ == RankState::SelfRefreshExit && t >= state_timer_) {
        sr_cycles_ += (t - last_state_entry_);
        rank_state_  = RankState::Normal;
    }

    // Tick bank FSMs only in normal operation
    if (rank_state_ == RankState::Normal) {
        for (uint8_t bg = 0; bg < num_bgs_; ++bg)
            for (uint8_t b = 0; b < banks_per_bg_; ++b)
                banks_[bg][b].tick(t);
    }

    // Accumulate low-power cycles
    if (rank_state_ == RankState::PowerDown)
        pd_cycles_++;
    else if (rank_state_ == RankState::SelfRefresh)
        sr_cycles_++;
}

bool Rank::all_banks_idle() const {
    for (uint8_t bg = 0; bg < num_bgs_; ++bg)
        for (uint8_t b = 0; b < banks_per_bg_; ++b)
            if (banks_[bg][b].state() != BankState::Idle)
                return false;
    return true;
}

bool Rank::can_issue(CmdType cmd, uint8_t bg, uint8_t bank,
                     uint32_t row, Tick t) const
{
    // No commands except PDX/SRX allowed when not in Normal state
    if (rank_state_ != RankState::Normal) {
        return (cmd == CmdType::PDX && rank_state_ == RankState::PowerDown) ||
               (cmd == CmdType::SRX && rank_state_ == RankState::SelfRefresh);
    }

    // All-bank refresh blocks everything until nRFCab is done
    if (t < rfc_avail_) return false;

    switch (cmd) {
    case CmdType::ACT:
        if (!faw_.can_activate(t))          return false;
        if (t < rrd_avail_)                 return false;   // tRRD (diff BG)
        if (t < rrd_L_avail_[bg])           return false;   // tRRD_L (same BG)
        return banks_[bg][bank].can_issue(cmd, row, t);

    case CmdType::RD:
    case CmdType::RDA:
        if (t < cas_avail_)                 return false;   // tCCD_S
        if (t < cas_L_avail_[bg])           return false;   // tCCD (same BG)
        if (t < wtr_avail_)                 return false;   // tWTRS
        if (t < wtr_L_avail_[bg])           return false;   // tWTRL
        return banks_[bg][bank].can_issue(cmd, row, t);

    case CmdType::WR:
    case CmdType::WRA:
        if (t < cas_avail_)                 return false;
        if (t < cas_L_avail_[bg])           return false;
        return banks_[bg][bank].can_issue(cmd, row, t);

    case CmdType::PRE:
    case CmdType::PREA:
        return banks_[bg][bank].can_issue(cmd, row, t);

    case CmdType::REFab:
        return all_banks_idle();

    case CmdType::REFpb:
        return banks_[bg][bank].can_issue(cmd, row, t);

    case CmdType::PDE:
        return all_banks_idle();

    case CmdType::SRE:
        return all_banks_idle();

    default:
        return false;
    }
}

void Rank::issue(CmdType cmd, uint8_t bg, uint8_t bank,
                 uint32_t row, Tick t)
{
    switch (cmd) {
    case CmdType::ACT:
        faw_.record_activate(t);
        // tRRD_S (diff BG)
        rrd_avail_ = t + tp_->nRRD;
        // tRRD_L (same BG)
        rrd_L_avail_[bg] = t + tp_->nRRD_L;
        banks_[bg][bank].issue(cmd, row, t);
        break;

    case CmdType::RD:
    case CmdType::RDA:
        cas_avail_ = t + tp_->nCCD_S;             // diff-BG CAS pacing
        cas_L_avail_[bg] = t + tp_->nCCD;         // same-BG CAS pacing
        banks_[bg][bank].issue(cmd, row, t);
        break;

    case CmdType::WR:
    case CmdType::WRA:
        cas_avail_ = t + tp_->nCCD_S;
        cas_L_avail_[bg] = t + tp_->nCCD;
        // Write-to-read timing
        wtr_avail_    = t + tp_->nCWL + tp_->nBL + tp_->nWTRS;
        wtr_L_avail_[bg] = t + tp_->nCWL + tp_->nBL + tp_->nWTRL;
        banks_[bg][bank].issue(cmd, row, t);
        break;

    case CmdType::PRE:
    case CmdType::PREA:
        banks_[bg][bank].issue(cmd, row, t);
        break;

    case CmdType::REFab:
        // All banks must already be Idle before REFab is issued.
        // (The scheduler in Channel::handle_refresh() ensures this by
        // precharging open banks before attempting REFab.)
        for (uint8_t g = 0; g < num_bgs_; ++g)
            for (uint8_t b2 = 0; b2 < banks_per_bg_; ++b2) {
                banks_[g][b2].issue(CmdType::REFab, 0, t);
            }
        rfc_avail_ = t + tp_->nRFCab;
        break;

    case CmdType::REFpb:
        banks_[bg][bank].issue(cmd, row, t);
        break;

    case CmdType::PDE:
        rank_state_       = RankState::PowerDown;
        last_state_entry_ = t;
        break;

    case CmdType::PDX:
        rank_state_  = RankState::PowerDownExit;
        state_timer_ = t + tp_->nXP;
        last_state_entry_ = t;
        break;

    case CmdType::SRE:
        rank_state_       = RankState::SelfRefresh;
        last_state_entry_ = t;
        break;

    case CmdType::SRX:
        rank_state_  = RankState::SelfRefreshExit;
        state_timer_ = t + tp_->nXS;
        last_state_entry_ = t;
        break;

    default:
        break;
    }
}

} // namespace lpddr5
