#include "lpddr5/bank.h"
#include <stdexcept>
#include <algorithm>

namespace lpddr5 {

const char* bank_state_name(BankState s) {
    switch (s) {
    case BankState::Idle:          return "Idle";
    case BankState::Activating:    return "Activating";
    case BankState::Active:        return "Active";
    case BankState::Precharging:   return "Precharging";
    case BankState::RefreshingPB:  return "RefreshingPB";
    default:                       return "Unknown";
    }
}

BankFSM::BankFSM(const TimingParams& tp, uint8_t bg_id, uint8_t bank_id)
    : tp_(&tp), bg_id_(bg_id), bank_id_(bank_id) {}

void BankFSM::reset() {
    sc_            = {};
    state_         = BankState::Idle;
    open_row_      = 0;
    rcd_avail_     = 0;
    ras_avail_     = 0;
    rtp_avail_     = 0;
    wr_avail_      = 0;
    pre_avail_     = 0;
    ref_avail_     = 0;
    activate_done_ = 0;
    precharge_done_= 0;
    refpb_done_    = 0;
}

void BankFSM::tick(Tick t) {
    // Accumulate one cycle in the current state before any transition
    switch (state_) {
    case BankState::Idle:          sc_.idle++;        break;
    case BankState::Activating:    sc_.activating++;  break;
    case BankState::Active:        sc_.active++;      break;
    case BankState::Precharging:   sc_.precharging++; break;
    case BankState::RefreshingPB:  sc_.refresh_pb++;  break;
    }

    switch (state_) {
    case BankState::Activating:
        if (t >= activate_done_)
            state_ = BankState::Active;
        break;
    case BankState::Precharging:
        if (t >= precharge_done_)
            state_ = BankState::Idle;
        break;
    case BankState::RefreshingPB:
        if (t >= refpb_done_)
            state_ = BankState::Idle;
        break;
    default:
        break;
    }
}

bool BankFSM::can_issue(CmdType cmd, uint32_t row, Tick t) const {
    switch (cmd) {
    case CmdType::ACT:
        return state_ == BankState::Idle
            && t >= pre_avail_
            && t >= ref_avail_;

    case CmdType::RD:
    case CmdType::RDA:
        return state_ == BankState::Active
            && open_row_ == row
            && t >= rcd_avail_;

    case CmdType::WR:
    case CmdType::WRA:
        return state_ == BankState::Active
            && open_row_ == row
            && t >= rcd_avail_;

    case CmdType::PRE:
    case CmdType::PREA:
        return (state_ == BankState::Active || state_ == BankState::Idle)
            && t >= ras_avail_
            && t >= rtp_avail_
            && t >= wr_avail_;

    case CmdType::REFpb:
        return state_ == BankState::Idle
            && t >= pre_avail_
            && t >= ref_avail_;

    case CmdType::REFab:
        // REFab is issued at rank level after all banks are precharged;
        // individual bank does not gate REFab, rank does.
        return state_ == BankState::Idle;

    default:
        return false;
    }
}

void BankFSM::issue(CmdType cmd, uint32_t row, Tick t) {
    switch (cmd) {
    case CmdType::ACT:
        open_row_       = row;
        state_          = BankState::Activating;
        activate_done_  = t + tp_->nRCD;
        rcd_avail_      = t + tp_->nRCD;          // CAS avail
        ras_avail_      = t + tp_->nRAS;           // PRE avail (tRAS)
        // Reset read/write precharge guards for this new row
        rtp_avail_      = 0;
        wr_avail_       = 0;
        break;

    case CmdType::RD:
    case CmdType::RDA:
        rtp_avail_ = t + tp_->nRTP;               // PRE must wait tRTP after RD
        if (cmd == CmdType::RDA) {
            // Auto-precharge: bank will start precharging after nRTP
            pre_avail_      = t + tp_->nRTP + tp_->nRPpb;
            precharge_done_ = t + tp_->nRTP + tp_->nRPpb;
            state_          = BankState::Precharging;
        }
        break;

    case CmdType::WR:
    case CmdType::WRA:
        wr_avail_ = t + tp_->nWR;                 // PRE must wait tWR after WR
        if (cmd == CmdType::WRA) {
            pre_avail_      = t + tp_->nWR + tp_->nRPpb;
            precharge_done_ = t + tp_->nWR + tp_->nRPpb;
            state_          = BankState::Precharging;
        }
        break;

    case CmdType::PRE:
        state_          = BankState::Precharging;
        precharge_done_ = t + tp_->nRPpb;
        pre_avail_      = t + tp_->nRPpb;
        break;

    case CmdType::PREA:
        state_          = BankState::Precharging;
        precharge_done_ = t + tp_->nRPab;
        pre_avail_      = t + tp_->nRPab;
        break;

    case CmdType::REFpb:
        state_      = BankState::RefreshingPB;
        refpb_done_ = t + tp_->nRFCpb;
        // After REFpb, must wait nPBR2ACT before ACT
        ref_avail_  = t + tp_->nRFCpb + tp_->nPBR2ACT;
        pre_avail_  = t + tp_->nRFCpb + tp_->nPBR2ACT;
        break;

    case CmdType::REFab:
        // Rank-level command; bank is forced Idle by Rank::issue()
        pre_avail_ = t;   // will be overridden by rank-level nRFCab
        break;

    default:
        break;
    }
}

Tick BankFSM::earliest_issue(CmdType cmd, uint32_t row, Tick t) const {
    switch (cmd) {
    case CmdType::ACT:
        if (state_ != BankState::Idle)
            return (state_ == BankState::Precharging)
                    ? std::max(pre_avail_, t) : kInf;
        return std::max({pre_avail_, ref_avail_, t});

    case CmdType::RD:
    case CmdType::WR:
    case CmdType::RDA:
    case CmdType::WRA:
        if (state_ == BankState::Activating)
            return std::max(rcd_avail_, t);
        if (state_ == BankState::Active && open_row_ == row)
            return std::max(rcd_avail_, t);
        return kInf;

    case CmdType::PRE:
    case CmdType::PREA:
        if (state_ == BankState::Idle) return t;
        if (state_ == BankState::Active)
            return std::max({ras_avail_, rtp_avail_, wr_avail_, t});
        return kInf;

    case CmdType::REFpb:
        if (state_ == BankState::Idle)
            return std::max({pre_avail_, ref_avail_, t});
        return kInf;

    default:
        return kInf;
    }
}

} // namespace lpddr5
