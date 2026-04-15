#include "lpddr5/device.h"
#include <cstdio>
#include <stdexcept>

namespace lpddr5 {

Lpddr5Device::Lpddr5Device(const DeviceConfig& cfg) : cfg_(cfg) {
    if (cfg_.num_channels < 1 || cfg_.num_channels > 2)
        throw std::invalid_argument("num_channels must be 1 or 2");
    if (cfg_.ranks_per_ch < 1 || cfg_.ranks_per_ch > 2)
        throw std::invalid_argument("ranks_per_ch must be 1 or 2");

    tp_ = make_timing(cfg_.speed_grade, cfg_.density);
    if (cfg_.custom_tCK_ps != 0)
        tp_ = rescale(tp_, cfg_.custom_tCK_ps);

    AddressMapConfig amap_cfg;
    amap_cfg.policy          = cfg_.addr_policy;
    amap_cfg.num_channels    = cfg_.num_channels;
    amap_cfg.num_ranks       = cfg_.ranks_per_ch;
    amap_cfg.num_bank_groups = cfg_.bank_groups;
    amap_cfg.banks_per_bg    = cfg_.banks_per_bg;
    // col_bits / row_bits / bus_width stay at defaults (6, 15, 2 for 8Gb x16)
    amap_cfg.custom_bits     = cfg_.custom_bits;
    amap_cfg.bank_hash       = cfg_.bank_hash;
    amap_ = std::make_unique<AddressMap>(amap_cfg);

    for (uint8_t ch = 0; ch < cfg_.num_channels; ++ch) {
        channels_.push_back(std::make_unique<Channel>(
            ch, tp_, amap_cfg,
            cfg_.ranks_per_ch,
            cfg_.bank_groups,
            cfg_.banks_per_bg,
            cfg_.sched_policy,
            cfg_.refresh_mode,
            cfg_.queue_depth));
    }
}

void Lpddr5Device::tick(Tick t, CompletionCB cb) {
    for (auto& ch : channels_)
        ch->tick(t, cb);
}

bool Lpddr5Device::read(Addr addr, uint32_t req_id, Tick t) {
    PhysAddr p = amap_->decode(addr);
    if (p.channel >= cfg_.num_channels) return false;
    return channels_[p.channel]->enqueue(req_id, addr, false, t);
}

bool Lpddr5Device::write(Addr addr, uint32_t req_id, Tick t) {
    PhysAddr p = amap_->decode(addr);
    if (p.channel >= cfg_.num_channels) return false;
    return channels_[p.channel]->enqueue(req_id, addr, true, t);
}

bool Lpddr5Device::power_down_enter(uint8_t ch, uint8_t rank, Tick t) {
    if (ch >= cfg_.num_channels) return false;
    return channels_[ch]->power_down_enter(rank, t);
}

bool Lpddr5Device::power_down_exit(uint8_t ch, uint8_t rank, Tick t) {
    if (ch >= cfg_.num_channels) return false;
    return channels_[ch]->power_down_exit(rank, t);
}

bool Lpddr5Device::self_refresh_enter(uint8_t ch, uint8_t rank, Tick t) {
    if (ch >= cfg_.num_channels) return false;
    return channels_[ch]->self_refresh_enter(rank, t);
}

bool Lpddr5Device::self_refresh_exit(uint8_t ch, uint8_t rank, Tick t) {
    if (ch >= cfg_.num_channels) return false;
    return channels_[ch]->self_refresh_exit(rank, t);
}

const ChannelStats& Lpddr5Device::stats(uint8_t ch) const {
    if (ch >= cfg_.num_channels)
        throw std::out_of_range("channel index out of range");
    return channels_[ch]->stats();
}

void Lpddr5Device::reset_stats() {
    for (auto& ch : channels_) ch->reset_stats();
}

uint64_t Lpddr5Device::capacity_bytes() const {
    // Each channel: ranks × bank_groups × banks_per_bg × rows × cols × bus_width
    // For 8Gb density, x16 device: 2^15 rows × 2^6 cols × 4BG × 4bank × 2 bytes
    const auto& ac = amap_->config();
    uint64_t per_ch = static_cast<uint64_t>(ac.num_ranks)
                    * ac.num_bank_groups
                    * ac.banks_per_bg
                    * (1u << ac.row_bits)
                    * (1u << ac.col_bits)
                    * ac.bus_width_bytes
                    * ac.burst_len;
    return per_ch * cfg_.num_channels;
}

void Lpddr5Device::print_stats(uint8_t ch) const {
    if (ch >= cfg_.num_channels)
        throw std::out_of_range("channel index out of range");

    const auto& s   = channels_[ch]->stats();
    const auto  bs  = channels_[ch]->bank_state_summary();
    const double ns_per_ck  = tp_.tCK_ps / 1000.0;
    const double ck_freq_mhz = 1e6 / tp_.tCK_ps;   // MHz
    const uint64_t total = s.total_ticks ? s.total_ticks : 1; // guard /0

    // Per-channel theoretical peak BW = 32 B × CK_freq / nCCD
    const double single_ch_peak_gbps =
        32.0 * (1e12 / tp_.tCK_ps) / tp_.nCCD / 1e9;

    // Effective BW: (reads+writes) * 32 B / elapsed_ns
    const uint64_t completed = s.rd_lat_count + s.wr_lat_count;
    const double elapsed_ns  = total * ns_per_ck;
    const double bw_gbps     = elapsed_ns > 0
        ? (static_cast<double>(completed) * 32.0) / elapsed_ns
        : 0.0;

    // Bank-state percentages relative to total bank·cycles
    const uint64_t bank_total_cycles = bs.idle_cycles + bs.activating_cycles
        + bs.active_cycles + bs.precharging_cycles + bs.refresh_pb_cycles;
    const uint64_t btc = bank_total_cycles ? bank_total_cycles : 1;
    const double b_idle  = 100.0 * bs.idle_cycles        / btc;
    const double b_act   = 100.0 * bs.activating_cycles  / btc;
    const double b_open  = 100.0 * bs.active_cycles      / btc;
    const double b_pre   = 100.0 * bs.precharging_cycles / btc;
    const double b_ref   = 100.0 * bs.refresh_pb_cycles  / btc;

    // Avg active banks per cycle (across all ranks/bgs/banks)
    const double avg_idle  = bs.num_banks > 0 ? (double)bs.idle_cycles        / total / bs.num_banks * bs.num_banks : 0;
    // simpler: avg banks in each state = (state_total_cycles / total_ticks)
    const double avg_banks_active = (double)bs.active_cycles      / total;
    const double avg_banks_idle   = (double)bs.idle_cycles        / total;
    const double avg_banks_act    = (double)bs.activating_cycles  / total;
    const double avg_banks_pre    = (double)bs.precharging_cycles / total;
    const double avg_banks_ref    = (double)bs.refresh_pb_cycles  / total;
    (void)avg_idle;

    // Refresh overhead %  (REFab occupies nRFCab cycles each)
    const double refab_overhead_pct = total > 0
        ? 100.0 * s.refab_count * tp_.nRFCab / total : 0.0;

    // Data-bus utilization = (cas_count × nBL) / total_ticks
    const double bus_util_pct = 100.0 * s.cas_count * tp_.nBL / total;

    const char* sep = "-------------------------------------------------------------------";

    printf("\n");
    printf("===================================================================\n");
    printf(" LPDDR5 Channel %u  —  Statistics Report\n", ch);
    printf("===================================================================\n");

    printf(" Simulation\n");
    printf("   Duration    : %llu CK cycles  (%.3f µs @ %.0f MHz, tCK=%.3f ns)\n",
           (unsigned long long)total,
           total * ns_per_ck / 1e3,
           ck_freq_mhz,
           ns_per_ck);
    printf("\n");

    printf(" Transactions\n");
    printf("   Reads  issued : %6llu    completed : %llu\n",
           (unsigned long long)s.reads_issued,
           (unsigned long long)s.rd_lat_count);
    printf("   Writes issued : %6llu    completed : %llu\n",
           (unsigned long long)s.writes_issued,
           (unsigned long long)s.wr_lat_count);
    printf("   Total         : %6llu\n",
           (unsigned long long)(s.reads_issued + s.writes_issued));
    printf("\n");

    printf(" Bandwidth & Utilization\n");
    printf("   Effective BW        : %.3f GB/s  (%.1f%% of single-ch peak %.2f GB/s)\n",
           bw_gbps, bw_gbps / single_ch_peak_gbps * 100.0, single_ch_peak_gbps);
    printf("   Data bus utilization: %.1f%%  (%llu CAS × nBL=%u / %llu cycles)\n",
           bus_util_pct,
           (unsigned long long)s.cas_count, tp_.nBL,
           (unsigned long long)total);
    printf("   In-flight coverage  : %.1f%%  (cycles with ≥1 CAS in-flight)\n",
           s.bus_utilization() * 100.0);
    printf("\n");

    printf(" Row Access & Commands\n");
    {
        uint64_t row_total = s.row_hits + s.row_misses + s.row_conflicts;
        printf("   Row hits      : %6llu  (%4.1f%%)\n",
               (unsigned long long)s.row_hits,
               row_total ? 100.0 * s.row_hits / row_total : 0.0);
        printf("   Row misses    : %6llu  (%4.1f%%)\n",
               (unsigned long long)s.row_misses,
               row_total ? 100.0 * s.row_misses / row_total : 0.0);
        printf("   Row conflicts : %6llu  (%4.1f%%)\n",
               (unsigned long long)s.row_conflicts,
               row_total ? 100.0 * s.row_conflicts / row_total : 0.0);
        printf("   Commands issued: ACT=%-6llu  CAS=%-6llu  PRE=%-6llu\n",
               (unsigned long long)s.act_count,
               (unsigned long long)s.cas_count,
               (unsigned long long)s.pre_count);
    }
    printf("\n");

    printf(" Bank State Breakdown  (%u banks, avg over %llu cycles each)\n",
           bs.num_banks, (unsigned long long)total);
    printf("   Idle        : %5.1f%%  (avg %5.2f banks/cycle)\n", b_idle,  avg_banks_idle);
    printf("   Activating  : %5.1f%%  (avg %5.2f banks/cycle)\n", b_act,   avg_banks_act);
    printf("   Active      : %5.1f%%  (avg %5.2f banks/cycle)\n", b_open,  avg_banks_active);
    printf("   Precharging : %5.1f%%  (avg %5.2f banks/cycle)\n", b_pre,   avg_banks_pre);
    printf("   Refresh PB  : %5.1f%%  (avg %5.2f banks/cycle)\n", b_ref,   avg_banks_ref);
    printf("\n");

    printf(" Refresh\n");
    printf("   All-bank REFab : %llu  (overhead ≈ %.1f%% — %llu×%u CK / %llu)\n",
           (unsigned long long)s.refab_count,
           refab_overhead_pct,
           (unsigned long long)s.refab_count,
           tp_.nRFCab,
           (unsigned long long)total);
    printf("   Per-bank REFpb : %llu\n", (unsigned long long)s.refpb_count);
    printf("\n");

    printf(" Queue\n");
    printf("   Avg depth    : %.2f entries  (peak : %llu)\n",
           s.avg_queue_depth(),
           (unsigned long long)s.queue_peak);
    printf("   Stall cycles : %llu  (queue-full back-pressure)\n",
           (unsigned long long)s.stall_cycles);
    printf("\n");

    printf(" Latency  (CK cycles  →  nanoseconds @ %.3f ns/CK)\n", ns_per_ck);
    if (s.rd_lat_count > 0) {
        printf("   Read  : avg=%6.1f CK (%6.1f ns)   min=%llu  max=%llu CK\n",
               s.avg_rd_latency(),
               s.avg_rd_latency() * ns_per_ck,
               (unsigned long long)s.rd_lat_min,
               (unsigned long long)s.rd_lat_max);
    } else {
        printf("   Read  : ---\n");
    }
    if (s.wr_lat_count > 0) {
        printf("   Write : avg=%6.1f CK (%6.1f ns)   min=%llu  max=%llu CK\n",
               s.avg_wr_latency(),
               s.avg_wr_latency() * ns_per_ck,
               (unsigned long long)s.wr_lat_min,
               (unsigned long long)s.wr_lat_max);
    } else {
        printf("   Write : ---\n");
    }
    printf("===================================================================\n");
    printf("%s\n", sep);
}

} // namespace lpddr5
