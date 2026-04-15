// =============================================================================
// LPDDR5 AXI Traffic Player
// =============================================================================
// Usage:
//   axi_player <log_file> [options]
//
// DRAM device options:
//   --channels  <1|2>              Number of channels         (default: 2)
//   --ranks     <1|2>              Ranks per channel          (default: 1)
//   --refresh   <allbank|perbank>  Refresh mode               (default: allbank)
//   --queue     <depth>            Per-channel queue depth    (default: 32)
//   --tck       <ps>               Custom tCK in picoseconds  (default: 0=6400)
//   --grade     <6400|5500|4267>   Speed grade                (default: 6400)
//
// Address mapping options:
//   --addr-map  <spec>             Custom bit assignment, e.g.:
//                                    "ch=0 col=1-6 bank=7-8 bg=9-10 rank=11 row=12-26"
//                                  Overrides --addr-policy.
//   --addr-policy <policy>         RoRaBgBaCoCh (default) | RoCoBgBaRaCh
//   --bank-hash                    Enable default XOR bank hash
//   --bank-hash-xor <spec>         Custom XOR hash, e.g.:
//                                    "bg0=r0,r2,r4 bg1=r1,r3 bank0=r0,r1 bank1=r2,r3"
//
// Controller options:
//   --ctrl                         Enable controller layer    (default: off)
//   --no-rdwr-queues               Disable RD/WR queue split
//   --no-rw-grouping               Disable watermark hysteresis
//   --no-wr-coalescing             Disable write coalescing
//   --no-ooo                       Disable OOO AXI completion
//   --no-qos                       Disable QoS scheduling
//   --no-page-hit                  Disable page-hit priority
//   --wr-hi  <n>                   WR high watermark          (default: 48)
//   --wr-lo  <n>                   WR low  watermark          (default: 16)
//   --ctrl-rd-queue <n>            Controller RD queue depth  (default: 64)
//   --ctrl-wr-queue <n>            Controller WR queue depth  (default: 64)
// =============================================================================

#include "lpddr5/device.h"
#include "lpddr5/address_map.h"
#include "lpddr5/axi_traffic.h"
#include "lpddr5/axi_player.h"
#include "lpddr5/controller.h"
#include "lpddr5/timing.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace lpddr5;

// ---------------------------------------------------------------------------
// CLI parsing helpers
// ---------------------------------------------------------------------------
static const char* find_arg(int argc, char** argv, const char* key) {
    for (int i = 1; i < argc - 1; ++i)
        if (std::strcmp(argv[i], key) == 0) return argv[i + 1];
    return nullptr;
}
static bool has_flag(int argc, char** argv, const char* key) {
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], key) == 0) return true;
    return false;
}

// ---------------------------------------------------------------------------
// Print the playback statistics report
// ---------------------------------------------------------------------------
static void print_playback_report(const PlaybackStats&              ps,
                                   const std::vector<AxiTransaction>& txns,
                                   const TimingParams&                tp,
                                   uint8_t                            num_ch) {
    const double ns_per_ck = tp.tCK_ps / 1000.0;
    const double ck_mhz    = 1e6 / tp.tCK_ps;

    // Peak single-channel BW: 32 B × CK_freq / nCCD
    const double peak_ch   = 32.0 * (1e12 / tp.tCK_ps) / tp.nCCD / 1e9;
    const double peak_total = peak_ch * num_ch;

    // Effective BW: DRAM-level bytes / elapsed time
    const uint64_t dram_bytes = (ps.dram_read_requests + ps.dram_write_requests)
                                * AxiPlayer::kDramGranule;
    const double elapsed_ns   = ps.total_cycles * ns_per_ck;
    const double bw_gbps      = elapsed_ns > 0
        ? static_cast<double>(dram_bytes) / elapsed_ns : 0.0;

    const char* sep = "===================================================================";
    printf("\n%s\n", sep);
    printf(" AXI Traffic Playback Report\n");
    printf("%s\n", sep);

    // ── Device configuration ────────────────────────────────────────────────
    printf(" Device : LPDDR5  CK=%.0f MHz (tCK=%.3f ns)\n", ck_mhz, ns_per_ck);
    printf("          %u channel%s | nRFCab=%u | nCL=%u | nCWL=%u\n\n",
           num_ch, num_ch > 1 ? "s" : "",
           tp.nRFCab, tp.nCL, tp.nCWL);

    // ── AXI-level summary ───────────────────────────────────────────────────
    const uint64_t total_axi = ps.axi_read_txns
                             + ps.axi_fullwrite_txns
                             + ps.axi_strobewrite_txns;
    printf(" AXI Transactions\n");
    printf("   Total            : %llu\n", (unsigned long long)total_axi);
    printf("   Reads  (ARx)     : %llu\n", (unsigned long long)ps.axi_read_txns);
    printf("   Writes (AWx)     : %llu\n", (unsigned long long)ps.axi_fullwrite_txns);
    printf("   Strobe (AWs)     : %llu\n", (unsigned long long)ps.axi_strobewrite_txns);
    printf("\n");

    // ── AXI byte breakdown ──────────────────────────────────────────────────
    printf(" AXI Payload Bytes\n");
    printf("   Read  payload    : %llu B\n", (unsigned long long)ps.axi_read_bytes);
    printf("   Write payload    : %llu B  (AXI burst total)\n",
           (unsigned long long)ps.axi_write_bytes);
    if (ps.axi_strobewrite_txns > 0) {
        uint64_t masked = ps.axi_write_bytes - ps.axi_strobe_bytes;
        printf("   Strobe-enabled   : %llu B  (%.1f%% of write payload)\n",
               (unsigned long long)ps.axi_strobe_bytes,
               ps.axi_write_bytes > 0
                   ? 100.0 * ps.axi_strobe_bytes / ps.axi_write_bytes : 0.0);
        printf("   Strobe-masked    : %llu B  (zeros / don't-care)\n",
               (unsigned long long)masked);
    }
    printf("\n");

    // ── DRAM expansion ──────────────────────────────────────────────────────
    printf(" DRAM Request Expansion  (granule = %u B)\n", AxiPlayer::kDramGranule);
    printf("   DRAM reads       : %llu  (%llu B)\n",
           (unsigned long long)ps.dram_read_requests,
           (unsigned long long)(ps.dram_read_requests  * AxiPlayer::kDramGranule));
    printf("   DRAM writes      : %llu  (%llu B)\n",
           (unsigned long long)ps.dram_write_requests,
           (unsigned long long)(ps.dram_write_requests * AxiPlayer::kDramGranule));
    printf("   DRAM total       : %llu  (%llu B)\n",
           (unsigned long long)(ps.dram_read_requests + ps.dram_write_requests),
           (unsigned long long)dram_bytes);

    // Expansion ratio: DRAM bytes / AXI payload bytes
    uint64_t axi_total_bytes = ps.axi_read_bytes + ps.axi_write_bytes;
    if (axi_total_bytes > 0) {
        printf("   Expansion ratio  : %.2fx  (DRAM bytes / AXI payload bytes)\n",
               static_cast<double>(dram_bytes) / axi_total_bytes);
    }
    printf("\n");

    // ── AXI burst size distribution ─────────────────────────────────────────
    {
        uint64_t size_hist[7] = {};
        uint64_t len_sum  = 0;
        uint64_t len_max  = 0;
        for (const auto& t : txns) {
            if (t.axi_size < 7) size_hist[t.axi_size]++;
            len_sum += t.num_beats();
            if (t.num_beats() > len_max) len_max = t.num_beats();
        }
        printf(" AXI Burst Distribution\n");
        printf("   Beat size histogram:\n");
        for (int s = 0; s <= 6; ++s) {
            if (size_hist[s] == 0) continue;
            printf("     %2dB/beat (size=%d) : %llu txns\n",
                   1 << s, s, (unsigned long long)size_hist[s]);
        }
        if (!txns.empty()) {
            printf("   Avg beats/txn     : %.1f\n",
                   static_cast<double>(len_sum) / txns.size());
            printf("   Max beats/txn     : %llu\n", (unsigned long long)len_max);
        }
        printf("\n");
    }

    // ── Simulation performance ──────────────────────────────────────────────
    printf(" Simulation Performance\n");
    printf("   Duration         : %llu CK  (%.3f µs @ %.0f MHz)\n",
           (unsigned long long)ps.total_cycles,
           ps.total_cycles * ns_per_ck / 1e3,
           ck_mhz);
    printf("   Stall cycles     : %llu  (queue-full back-pressure)\n",
           (unsigned long long)ps.stall_cycles);
    printf("   Effective BW     : %.3f GB/s  (%.1f%% of %u-ch peak %.2f GB/s)\n",
           bw_gbps, bw_gbps / peak_total * 100.0,
           num_ch, peak_total);
    printf("\n");
}

// ---------------------------------------------------------------------------
// Print controller-layer statistics
// ---------------------------------------------------------------------------
static void print_ctrl_report(const ControllerStats& cs,
                               const ControllerConfig& cc,
                               const TimingParams& tp) {
    const char* on  = "ON ";
    const char* off = "off";
    const char* sep = "===================================================================";
    printf("\n%s\n", sep);
    printf(" DRAM Controller  —  Statistics Report\n");
    printf("%s\n", sep);

    printf(" Feature flags\n");
    printf("   RD/WR queues      : %s  (hi=%u  lo=%u)\n",
           cc.enable_rdwr_queues ? on : off,
           cc.wr_high_watermark, cc.wr_low_watermark);
    printf("   RW grouping       : %s\n", cc.enable_rw_grouping    ? on : off);
    printf("   Write coalescing  : %s\n", cc.enable_wr_coalescing  ? on : off);
    printf("   OOO completion    : %s\n", cc.enable_ooo_completion ? on : off);
    printf("   QoS scheduling    : %s  (%u levels)\n",
           cc.enable_qos ? on : off, cc.num_qos_levels);
    printf("   Page-hit priority : %s  (lookahead=%u)\n\n",
           cc.enable_page_hit_prio ? on : off, cc.page_hit_lookahead);

    printf(" Requests\n");
    printf("   RD submitted      : %llu\n", (unsigned long long)cs.rd_submitted);
    printf("   WR submitted      : %llu\n", (unsigned long long)cs.wr_submitted);
    if (cc.enable_wr_coalescing && cs.wr_coalesced > 0) {
        double saved_pct = cs.wr_submitted > 0
            ? 100.0 * cs.wr_coalesced / (cs.wr_submitted + cs.wr_coalesced) : 0.0;
        printf("   WR coalesced      : %llu  (%.1f%% of raw WR ops saved)\n",
               (unsigned long long)cs.wr_coalesced, saved_pct);
    }
    printf("\n");

    if (cc.enable_rdwr_queues) {
        printf(" RD/WR queue\n");
        printf("   Mode switches → WR: %llu\n",
               (unsigned long long)cs.mode_switches_to_wr);
        printf("   Mode switches → RD: %llu\n",
               (unsigned long long)cs.mode_switches_to_rd);
        printf("   Avg RD queue depth: %.2f\n", cs.avg_rd_queue_depth());
        printf("   Avg WR queue depth: %.2f\n", cs.avg_wr_queue_depth());
        printf("\n");
    }

    if (cc.enable_page_hit_prio && cs.page_hit_promotions > 0) {
        printf(" Page-hit scheduling\n");
        printf("   Promotions        : %llu  (non-head entries reordered)\n",
               (unsigned long long)cs.page_hit_promotions);
        printf("\n");
    }

    if (cc.enable_ooo_completion && cs.ooo_completions > 0) {
        printf(" Out-of-order completion\n");
        printf("   OOO events        : %llu\n",
               (unsigned long long)cs.ooo_completions);
        printf("\n");
    }

    printf(" Stall cycles       : %llu  (queues active but channel full)\n",
           (unsigned long long)cs.stall_cycles);
    printf("%s\n", sep);
    (void)tp;
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    // ── Usage check ──────────────────────────────────────────────────────────
    if (argc < 2 || has_flag(argc, argv, "--help") || has_flag(argc, argv, "-h")) {
        printf("Usage: %s <log_file> [options]\n\n", argv[0]);
        printf("DRAM device options:\n");
        printf("  --channels  <1|2>              Number of channels         (default: 2)\n");
        printf("  --ranks     <1|2>              Ranks per channel          (default: 1)\n");
        printf("  --refresh   <allbank|perbank>  Refresh mode               (default: allbank)\n");
        printf("  --queue     <depth>            Per-channel queue depth    (default: 32)\n");
        printf("  --tck       <ps>               Custom tCK (ps)            (default: 0=6400)\n");
        printf("  --grade     <6400|5500|4267>   Speed grade                (default: 6400)\n");
        printf("\nController options:\n");
        printf("  --ctrl                         Enable controller layer    (default: off)\n");
        printf("  --no-rdwr-queues               Disable RD/WR queue split\n");
        printf("  --no-rw-grouping               Disable watermark hysteresis\n");
        printf("  --no-wr-coalescing             Disable write coalescing\n");
        printf("  --no-ooo                       Disable OOO AXI completion\n");
        printf("  --no-qos                       Disable QoS scheduling\n");
        printf("  --no-page-hit                  Disable page-hit priority\n");
        printf("  --wr-hi  <n>                   WR high watermark          (default: 48)\n");
        printf("  --wr-lo  <n>                   WR low  watermark          (default: 16)\n");
        printf("  --ctrl-rd-queue <n>            Controller RD queue depth  (default: 64)\n");
        printf("  --ctrl-wr-queue <n>            Controller WR queue depth  (default: 64)\n");
        printf("\nExample:\n");
        printf("  %s traffic.log --ctrl --tck 1563\n", argv[0]);
        printf("  %s traffic.log --ctrl --no-wr-coalescing --no-ooo\n", argv[0]);
        return 1;
    }

    const char* log_file = argv[1];

    // ── DRAM device options ───────────────────────────────────────────────────
    const char* p;

    uint8_t num_channels = 2;
    if ((p = find_arg(argc, argv, "--channels"))) num_channels = (uint8_t)atoi(p);

    uint8_t ranks_per_ch = 1;
    if ((p = find_arg(argc, argv, "--ranks"))) ranks_per_ch = (uint8_t)atoi(p);

    RefreshMode refresh_mode = RefreshMode::AllBank;
    if ((p = find_arg(argc, argv, "--refresh"))) {
        if (std::string(p) == "perbank") refresh_mode = RefreshMode::PerBank;
    }

    uint32_t queue_depth = 32;
    if ((p = find_arg(argc, argv, "--queue"))) queue_depth = (uint32_t)atoi(p);

    uint32_t custom_tck = 0;
    if ((p = find_arg(argc, argv, "--tck"))) custom_tck = (uint32_t)atoi(p);

    SpeedGrade grade = SpeedGrade::LPDDR5_6400;
    if ((p = find_arg(argc, argv, "--grade"))) {
        std::string g(p);
        if      (g == "5500") grade = SpeedGrade::LPDDR5_5500;
        else if (g == "4267") grade = SpeedGrade::LPDDR5_4267;
    }

    // ── Address mapping options ───────────────────────────────────────────────
    InterleavingPolicy addr_policy = InterleavingPolicy::RoRaBgBaCoCh;
    if ((p = find_arg(argc, argv, "--addr-policy"))) {
        if (std::string(p) == "RoCoBgBaRaCh")
            addr_policy = InterleavingPolicy::RoCoBgBaRaCh;
    }

    CustomBitSpec custom_bits;
    bool use_custom_map = false;
    if ((p = find_arg(argc, argv, "--addr-map"))) {
        try {
            custom_bits   = CustomBitSpec::parse(std::string(p));
            addr_policy   = InterleavingPolicy::Custom;
            use_custom_map = true;
        } catch (const std::exception& e) {
            fprintf(stderr, "Error parsing --addr-map: %s\n", e.what());
            return 2;
        }
    }

    BankHashConfig bank_hash;
    if (has_flag(argc, argv, "--bank-hash")) {
        bank_hash = BankHashConfig::default_xor();
    }
    if ((p = find_arg(argc, argv, "--bank-hash-xor"))) {
        try {
            bank_hash = BankHashConfig::parse(std::string(p));
        } catch (const std::exception& e) {
            fprintf(stderr, "Error parsing --bank-hash-xor: %s\n", e.what());
            return 2;
        }
    }

    // ── Controller options ────────────────────────────────────────────────────
    bool use_ctrl = has_flag(argc, argv, "--ctrl");

    ControllerConfig cc;
    if (has_flag(argc, argv, "--no-rdwr-queues"))   cc.enable_rdwr_queues    = false;
    if (has_flag(argc, argv, "--no-rw-grouping"))   cc.enable_rw_grouping    = false;
    if (has_flag(argc, argv, "--no-wr-coalescing")) cc.enable_wr_coalescing  = false;
    if (has_flag(argc, argv, "--no-ooo"))           cc.enable_ooo_completion = false;
    if (has_flag(argc, argv, "--no-qos"))           cc.enable_qos            = false;
    if (has_flag(argc, argv, "--no-page-hit"))      cc.enable_page_hit_prio  = false;
    if ((p = find_arg(argc, argv, "--wr-hi")))       cc.wr_high_watermark     = (uint32_t)atoi(p);
    if ((p = find_arg(argc, argv, "--wr-lo")))       cc.wr_low_watermark      = (uint32_t)atoi(p);
    if ((p = find_arg(argc, argv, "--ctrl-rd-queue"))) cc.rd_queue_depth      = (uint32_t)atoi(p);
    if ((p = find_arg(argc, argv, "--ctrl-wr-queue"))) cc.wr_queue_depth      = (uint32_t)atoi(p);

    // ── Parse the log ────────────────────────────────────────────────────────
    printf("Parsing AXI log: %s\n", log_file);
    ParseResult pr;
    try {
        pr = parse_axi_log(log_file);
    } catch (const std::exception& e) {
        fprintf(stderr, "Error: %s\n", e.what());
        return 2;
    }

    printf("  Lines parsed   : %llu\n", (unsigned long long)pr.lines_parsed);
    printf("  Transactions   : %llu\n", (unsigned long long)pr.txns.size());
    if (pr.parse_errors > 0)
        printf("  Parse errors   : %llu  (lines skipped)\n",
               (unsigned long long)pr.parse_errors);

    if (pr.txns.empty()) {
        printf("No transactions found — nothing to simulate.\n");
        return 0;
    }

    // ── Configure device ─────────────────────────────────────────────────────
    DeviceConfig cfg;
    cfg.speed_grade    = grade;
    cfg.density        = DieDensity::Gb8;
    cfg.num_channels   = num_channels;
    cfg.ranks_per_ch   = ranks_per_ch;
    cfg.bank_groups    = 4;
    cfg.banks_per_bg   = 4;
    cfg.refresh_mode   = refresh_mode;
    cfg.sched_policy   = SchedulerPolicy::OpenPage;
    cfg.queue_depth    = queue_depth;
    cfg.custom_tCK_ps  = custom_tck;
    cfg.addr_policy    = addr_policy;
    cfg.custom_bits    = custom_bits;
    cfg.bank_hash      = bank_hash;

    Lpddr5Device dram(cfg);
    const TimingParams& tp = dram.timing();

    printf("\nDevice: LPDDR5  CK=%.0f MHz (tCK=%.3f ns)  "
           "%u-ch  %u-rank/ch  4BG×4bank  8Gb\n",
           1e6 / tp.tCK_ps, tp.tCK_ps / 1000.0,
           cfg.num_channels, cfg.ranks_per_ch);
    if (use_custom_map)
        printf("  Addr map (custom): %s\n", custom_bits.to_string().c_str());
    else {
        const char* pname = (addr_policy == InterleavingPolicy::RoCoBgBaRaCh)
                            ? "RoCoBgBaRaCh" : "RoRaBgBaCoCh";
        printf("  Addr map policy : %s\n", pname);
    }
    if (bank_hash.enable)
        printf("  Bank hash (XOR) : %s\n", bank_hash.to_string().c_str());
    printf("\n");

    // ── Pre-count DRAM requests for the progress line ────────────────────────
    uint64_t raw_dram_ops = 0;
    for (const auto& t : pr.txns) {
        uint64_t first = t.addr & ~31ULL;
        uint64_t last  = (t.addr + t.total_bytes() - 1) & ~31ULL;
        raw_dram_ops += (last - first) / 32 + 1;
    }

    printf("Running simulation (%llu DRAM requests%s)...\n",
           (unsigned long long)raw_dram_ops,
           use_ctrl ? " via controller" : " direct");

    // ── Run playback ─────────────────────────────────────────────────────────
    PlaybackStats ps;
    if (use_ctrl) {
        AxiPlayer player(dram, cc);
        ps = player.run(pr.txns);

        // Controller stats
        if (player.ctrl_stats())
            print_ctrl_report(*player.ctrl_stats(), cc, tp);
    } else {
        AxiPlayer player(dram);
        ps = player.run(pr.txns);
    }

    // ── Print reports ─────────────────────────────────────────────────────────
    print_playback_report(ps, pr.txns, tp, cfg.num_channels);

    // Per-channel detailed stats from the DRAM simulator
    for (uint8_t ch = 0; ch < cfg.num_channels; ++ch)
        dram.print_stats(ch);

    return 0;
}
