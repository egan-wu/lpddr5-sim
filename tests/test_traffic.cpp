// =============================================================================
// LPDDR5 Traffic Benchmark
// =============================================================================
// Runs 13 distinct traffic patterns against a simulated LPDDR5-6400 device and
// reports bandwidth, latency, row hit rate, and refresh activity.
//
// Build via CMake or directly:
//   g++ -std=c++17 -O2 -I../include ../src/*.cpp test_traffic.cpp \
//       -o test_traffic && ./test_traffic
// =============================================================================

#include "lpddr5/device.h"
#include "lpddr5/address_map.h"
#include "lpddr5/timing.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <functional>
#include <numeric>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

using namespace lpddr5;

// =============================================================================
// Utility: latency statistics accumulator
// =============================================================================
struct LatStats {
    uint64_t sum   = 0;
    uint64_t count = 0;
    uint64_t min_v = UINT64_MAX;
    uint64_t max_v = 0;
    std::vector<uint64_t> samples;   // kept for percentile computation

    void add(uint64_t lat) {
        sum += lat;
        count++;
        min_v = std::min(min_v, lat);
        max_v = std::max(max_v, lat);
        samples.push_back(lat);
    }
    double avg() const { return count ? static_cast<double>(sum) / count : 0.0; }
    uint64_t percentile(double p) {
        if (samples.empty()) return 0;
        std::sort(samples.begin(), samples.end());
        size_t idx = static_cast<size_t>(p / 100.0 * samples.size());
        if (idx >= samples.size()) idx = samples.size() - 1;
        return samples[idx];
    }
};

// =============================================================================
// Benchmark result
// =============================================================================
struct BenchResult {
    std::string name;
    std::string pattern_desc;
    uint32_t    total_txns   = 0;
    uint32_t    completed    = 0;
    Tick        start_cycle  = 0;
    Tick        end_cycle    = 0;

    LatStats    read_lat;
    LatStats    write_lat;

    // Aggregated channel stats
    uint64_t row_hits      = 0;
    uint64_t row_misses    = 0;
    uint64_t row_conflicts = 0;
    uint64_t refab_count   = 0;
    uint64_t refpb_count   = 0;

    Tick elapsed() const { return end_cycle > start_cycle ? end_cycle - start_cycle : 1; }

    // Effective bandwidth in GB/s
    // Each CAS transfers burst_granule bytes (32 B for x16 BL16).
    double bw_gbps(uint32_t tCK_ps) const {
        const double burst_bytes = 32.0;
        double ck_freq_ghz = 1000.0 / tCK_ps;  // e.g. 1000/1250 = 0.8 GHz
        return completed * burst_bytes * ck_freq_ghz / static_cast<double>(elapsed());
    }

    double row_hit_rate() const {
        uint64_t total = row_hits + row_misses + row_conflicts;
        return total ? 100.0 * row_hits / total : 0.0;
    }
};

// =============================================================================
// Traffic scenario configuration
// =============================================================================
using AddrFn  = std::function<Addr(uint32_t, uint64_t, uint32_t)>;
using WriteFn = std::function<bool(uint32_t)>;

struct ScenarioConfig {
    std::string name;
    std::string description;
    uint32_t    num_txns = 0;
    AddrFn      addr_fn;    // (txn_idx, capacity_bytes, granule) → Addr
    WriteFn     write_fn;   // (txn_idx) → true = write

    ScenarioConfig() = default;
    ScenarioConfig(std::string n, std::string d, uint32_t t,
                   WriteFn wf, AddrFn af)
        : name(std::move(n)), description(std::move(d)),
          num_txns(t), addr_fn(std::move(af)), write_fn(std::move(wf)) {}
};

// =============================================================================
// Address generators
// =============================================================================
namespace gen {

// Simple LCG seeded per-scenario for reproducibility
static std::mt19937_64 rng(0xDEADBEEF12345678ULL);

inline void seed(uint64_t s) { rng.seed(s); }

// Uniform random within [0, max_addr), aligned to granule
inline Addr rand_aligned(uint64_t capacity, uint32_t granule) {
    uint64_t blocks = capacity / granule;
    return (rng() % blocks) * granule;
}

// Hotspot: `hot_frac` of addresses to `hot_range` of space (Pareto-like)
inline Addr hotspot(uint64_t capacity, uint32_t granule,
                    double hot_frac, double hot_range) {
    double r = static_cast<double>(rng() & 0xFFFF) / 65536.0;
    uint64_t space = (r < hot_frac) ? static_cast<uint64_t>(capacity * hot_range)
                                    : capacity;
    uint64_t blocks = space / granule;
    return (rng() % blocks) * granule;
}

} // namespace gen

// =============================================================================
// Run a single scenario: create a fresh device, inject transactions, tick
// until all complete. Returns populated BenchResult.
// print_stats_ch >= 0 → call dram.print_stats() on that channel at the end.
// =============================================================================
static BenchResult run_scenario(const DeviceConfig& dev_cfg,
                                const ScenarioConfig& sc,
                                int print_stats_ch = -1) {
    // Fresh device for every scenario — no state leaks between patterns.
    Lpddr5Device dram(dev_cfg);

    const uint64_t capacity  = dram.capacity_bytes();
    const uint32_t granule   = dram.addrmap().burst_granule();   // 32 bytes
    const uint32_t tCK_ps    = dram.timing().tCK_ps;
    const uint32_t timeout_cycles = 200000;  // safety limit per scenario

    BenchResult result;
    result.name        = sc.name;
    result.pattern_desc= sc.description;
    result.total_txns  = sc.num_txns;

    // Per-request tracking: req_id → (issue_tick, is_write)
    struct ReqMeta { Tick issue; bool is_write; };
    std::unordered_map<uint32_t, ReqMeta> in_flight;
    in_flight.reserve(dram.config().queue_depth * 4);

    uint32_t next_id   = 1;
    uint32_t submitted = 0;

    auto on_complete = [&](const CompletionEvent& ev) {
        auto it = in_flight.find(ev.req_id);
        if (it == in_flight.end()) return;
        uint64_t lat = ev.complete_tick - it->second.issue;
        if (it->second.is_write) result.write_lat.add(lat);
        else                     result.read_lat.add(lat);
        in_flight.erase(it);
        result.completed++;
    };

    result.start_cycle = 0;
    Tick t = 0;

    for (; t < timeout_cycles; ++t) {
        // Inject up to queue_depth outstanding at a time
        while (submitted < sc.num_txns) {
            Addr addr    = sc.addr_fn(submitted, capacity, granule);
            bool is_write = sc.write_fn(submitted);
            bool ok = is_write ? dram.write(addr, next_id, t)
                               : dram.read (addr, next_id, t);
            if (!ok) break;   // queue full, try again next cycle
            in_flight[next_id++] = { t, is_write };
            submitted++;
        }

        dram.tick(t, on_complete);

        if (result.completed == sc.num_txns) break;
    }

    result.end_cycle = t;

    // Collect aggregate stats from all channels
    for (uint8_t ch = 0; ch < dram.config().num_channels; ++ch) {
        const auto& s   = dram.stats(ch);
        result.row_hits      += s.row_hits;
        result.row_misses    += s.row_misses;
        result.row_conflicts += s.row_conflicts;
        result.refab_count   += s.refab_count;
        result.refpb_count   += s.refpb_count;
    }

    // Optionally print the device statistics report
    if (print_stats_ch >= 0 &&
        static_cast<uint8_t>(print_stats_ch) < dram.config().num_channels) {
        printf("\n  [print_stats] Scenario: %s\n", sc.name.c_str());
        dram.print_stats(static_cast<uint8_t>(print_stats_ch));
    }

    // Suppress unused-variable warning
    (void)tCK_ps;
    return result;
}

// =============================================================================
// Build all scenario definitions
// =============================================================================
static std::vector<ScenarioConfig> build_scenarios() {
    // Seed RNG deterministically so results are reproducible
    gen::seed(0xCAFEBABE);

    // All scenarios use 512 transactions as a default
    constexpr uint32_t N = 512;

    // Write decision helpers
    auto all_reads  = [](uint32_t) { return false; };
    auto all_writes = [](uint32_t) { return true; };
    auto mix = [](double wr_ratio) {
        return [wr_ratio](uint32_t i) -> bool {
            // Simple deterministic pattern based on index
            return static_cast<double>(i % 100) / 100.0 < wr_ratio;
        };
    };
    auto rand_mix = [](double wr_ratio) {
        return [wr_ratio](uint32_t) -> bool {
            static std::mt19937 r(42);
            return static_cast<double>(r() & 0xFF) / 256.0 < wr_ratio;
        };
    };

    std::vector<ScenarioConfig> scenarios;

    // Helper: build and append a scenario without brace-init (avoids std::function issues)
    auto add = [&](const char* name, const char* desc, uint32_t n,
                   WriteFn wf, AddrFn af) {
        ScenarioConfig sc;
        sc.name        = name;
        sc.description = desc;
        sc.num_txns    = n;
        sc.write_fn    = std::move(wf);
        sc.addr_fn     = std::move(af);
        scenarios.push_back(std::move(sc));
    };

    // -------------------------------------------------------------------------
    // 1. Sequential Read
    //    Addresses increment by burst_granule. After the first activate, every
    //    column in the same row is a row hit. Expect very high hit rate.
    // -------------------------------------------------------------------------
    add("seq_read",
        "Sequential read (stride=burst_granule) — high row-hit rate",
        N, all_reads,
        [](uint32_t idx, uint64_t cap, uint32_t g) -> Addr {
            return static_cast<uint64_t>(idx) * g % cap;
        });

    // -------------------------------------------------------------------------
    // 2. Sequential Write
    // -------------------------------------------------------------------------
    add("seq_write",
        "Sequential write (stride=burst_granule) — high row-hit rate",
        N, all_writes,
        [](uint32_t idx, uint64_t cap, uint32_t g) -> Addr {
            return static_cast<uint64_t>(idx) * g % cap;
        });

    // -------------------------------------------------------------------------
    // 3. Pure Random Read
    //    Uniform random addresses → low hit rate, many ACT/PRE cycles.
    // -------------------------------------------------------------------------
    add("rand_read",
        "Random read (uniform) — low row-hit rate",
        N, all_reads,
        [](uint32_t, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 r(0x1111);
            return (r() % (cap / g)) * g;
        });

    // -------------------------------------------------------------------------
    // 4. Pure Random Write
    // -------------------------------------------------------------------------
    add("rand_write",
        "Random write (uniform) — low row-hit rate",
        N, all_writes,
        [](uint32_t, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 r(0x2222);
            return (r() % (cap / g)) * g;
        });

    // -------------------------------------------------------------------------
    // 5. Heavy Read / Light Write  (90% RD / 10% WR)
    //    Models cache-line read-dominant workload (web server, GPU inference).
    // -------------------------------------------------------------------------
    add("read90_write10",
        "90% read / 10% write, random addrs",
        N, rand_mix(0.10),
        [](uint32_t, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 r(0x3333);
            return (r() % (cap / g)) * g;
        });

    // -------------------------------------------------------------------------
    // 6. Heavy Write / Light Read  (10% RD / 90% WR)
    //    Write-back flush, logging, capture workloads. WR→RD turnaround hurts.
    // -------------------------------------------------------------------------
    add("write90_read10",
        "10% read / 90% write, random addrs",
        N, rand_mix(0.90),
        [](uint32_t, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 r(0x4444);
            return (r() % (cap / g)) * g;
        });

    // -------------------------------------------------------------------------
    // 7. Balanced Mixed (50% RD / 50% WR)
    //    General-purpose OLTP / GPU compute. tWTRS stalls visible.
    // -------------------------------------------------------------------------
    add("mixed_50_50",
        "50% read / 50% write, random addrs",
        N, mix(0.50),
        [](uint32_t, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 r(0x5555);
            return (r() % (cap / g)) * g;
        });

    // -------------------------------------------------------------------------
    // 8. Hotspot Read (80/20 locality)
    //    80% of accesses land in 5% of the address space. Simulates hot pages
    //    (OS page tables, neural-net weight matrix).
    // -------------------------------------------------------------------------
    add("hotspot_80_20",
        "80% accesses in 5% of space (Pareto), all reads",
        N, all_reads,
        [](uint32_t, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 r(0x6666);
            double frac = static_cast<double>(r() & 0xFFFF) / 65536.0;
            uint64_t space = (frac < 0.80) ? cap / 20 : cap;
            return (r() % (space / g)) * g;
        });

    // -------------------------------------------------------------------------
    // 9. Row Thrash  (worst-case row conflicts)
    //    All accesses alternate between two addresses that map to the SAME bank
    //    but DIFFERENT rows. With queue depth 32 the open-page scheduler can
    //    reorder to batch same-row requests, so we inject only 2 outstanding at
    //    a time by using addresses in groups of 2 (even=row0, odd=row1) and
    //    relying on the scheduler seeing at most one of each at a time.
    //
    //    Layout: RoRaBgBaCoCh, 2ch/4BG/4bank, sub_burst=5 bits
    //      After >>5: bit[0]=ch, bit[1-6]=col, bit[7-8]=bank, bit[9-10]=bg,
    //                 bit[11]=rank, bit[12-26]=row
    //    We spread across 16 different banks (varying col per pair) so the
    //    scheduler cannot reorder across bank boundaries, forcing true thrash.
    // -------------------------------------------------------------------------
    add("row_thrash",
        "Alternating 2 rows across banks — high row conflict rate",
        N, all_reads,
        [](uint32_t idx, uint64_t, uint32_t) -> Addr {
            // Each pair: even→row0, odd→row1, same bank.
            // Rotate through banks to prevent scheduler reordering across pairs.
            uint32_t pair  = idx / 2;
            uint32_t phase = idx & 1;
            // bank/bg selection from pair index (4BG×4bank = 16 banks)
            uint8_t  bg   = (pair >> 0) & 0x3;
            uint8_t  bank = (pair >> 2) & 0x3;
            // After sub_burst shift of 5 bits:
            //   ch=bit0, col=bit1-6, bank=bit7-8, bg=bit9-10, rank=bit11, row=bit12+
            // Construct address bits (post-shift), then shift left by 5
            uint64_t a = 0;
            a |= (0);                                     // ch=0
            a |= (static_cast<uint64_t>(bank) << 7);      // bank bits
            a |= (static_cast<uint64_t>(bg)   << 9);      // bg bits
            a |= (static_cast<uint64_t>(phase) << 12);    // row=0 or row=1
            return a << 5;
        });

    // -------------------------------------------------------------------------
    // 10. Bank-Local Read  (very high spatial locality — max row hits)
    //     All accesses stay in 2 specific banks. Open-page policy keeps rows
    //     open → near-100% hit rate after the first access to each row.
    // -------------------------------------------------------------------------
    add("bank_local_read",
        "All reads within 2 banks (bg=0, bank=0/1) — max row hits",
        N, all_reads,
        [](uint32_t idx, uint64_t, uint32_t g) -> Addr {
            // bank bit offset after sub_burst shift: bit[7] << 5 = bit[12]
            // Bank 0 base = 0; Bank 1 base = (1<<7)<<5 = 1<<12 = 4096
            static const uint32_t row_bytes = 64 * 32;   // 64 cols × 32 B = 2048 B
            uint32_t bank_sel   = idx & 1;
            uint32_t col_offset = ((idx / 2) % (row_bytes / g)) * g;
            return (static_cast<Addr>(bank_sel) << 12) + col_offset;
        });

    // -------------------------------------------------------------------------
    // 11. Stride 1KB
    //     A 1024-byte stride. A row covers 64 cols × 32 B = 2048 B, so stride
    //     crosses a row boundary every 2 accesses → ~50% row hit rate.
    // -------------------------------------------------------------------------
    add("stride_1k",
        "1 KB stride reads — ~50% row hit (stride within 2x row size)",
        N, all_reads,
        [](uint32_t idx, uint64_t cap, uint32_t) -> Addr {
            constexpr uint64_t stride = 1024;
            return (static_cast<uint64_t>(idx) * stride) % cap;
        });

    // -------------------------------------------------------------------------
    // 12. Stride 8KB  (cross-bank stride — very low hit rate)
    //     8 KB jumps typically land in a completely different bank each time.
    // -------------------------------------------------------------------------
    add("stride_8k",
        "8 KB stride reads — low row-hit rate (new bank each stride)",
        N, all_reads,
        [](uint32_t idx, uint64_t cap, uint32_t) -> Addr {
            constexpr uint64_t stride = 8192;
            return (static_cast<uint64_t>(idx) * stride) % cap;
        });

    // -------------------------------------------------------------------------
    // 13. Write-Intensive Hotspot  (write-back / frame-buffer flush)
    //     80% writes / 20% reads in a hot 10% of the address space.
    //     Models CPU cache eviction or GPU frame buffer writeback.
    // -------------------------------------------------------------------------
    add("writeback_hotspot",
        "80% write / 20% read in 10% of space (writeback flush model)",
        N, rand_mix(0.80),
        [](uint32_t, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 r(0x8888);
            double frac = static_cast<double>(r() & 0xFFFF) / 65536.0;
            uint64_t space = (frac < 0.80) ? cap / 10 : cap;
            return (r() % (space / g)) * g;
        });

    return scenarios;
}

// =============================================================================
// Result printing helpers
// =============================================================================

static void print_bar(const char* name, double bw, double peak_bw,
                      int bar_width = 30) {
    int filled = static_cast<int>(bw / peak_bw * bar_width + 0.5);
    filled = std::max(0, std::min(bar_width, filled));
    printf("  %-22s [", name);
    for (int i = 0; i < filled; ++i)    putchar('#');
    for (int i = filled; i < bar_width; ++i) putchar('.');
    printf("] %5.2f GB/s\n", bw);
}

static void print_header() {
    printf("\n");
    printf(" %-22s %-5s %-8s %-9s %-6s %-8s %-8s %-6s\n",
           "Pattern", "Txns", "Cycles", "BW(GB/s)", "Hit%",
           "AvgRdLat", "AvgWrLat", "REFab");
    printf(" %s\n", std::string(82, '-').c_str());
}

static void print_row(const BenchResult& r, uint32_t tCK_ps) {
    double bw   = r.bw_gbps(tCK_ps);
    double hit  = r.row_hit_rate();
    double rLat = r.read_lat.avg();
    double wLat = r.write_lat.avg();
    char rd_buf[16], wr_buf[16];
    if (r.read_lat.count  > 0) snprintf(rd_buf, sizeof(rd_buf), "%7.1f", rLat);
    else                       snprintf(rd_buf, sizeof(rd_buf), "    ---");
    if (r.write_lat.count > 0) snprintf(wr_buf, sizeof(wr_buf), "%7.1f", wLat);
    else                       snprintf(wr_buf, sizeof(wr_buf), "    ---");

    printf(" %-22s %5u %8llu %9.3f %5.1f%% %s %s %6llu\n",
           r.name.c_str(),
           r.completed,
           (unsigned long long)r.elapsed(),
           bw, hit,
           rd_buf, wr_buf,
           (unsigned long long)r.refab_count);
}

static void print_detail(const BenchResult& r, uint32_t tCK_ps) {
    printf("\n  [%s]  %s\n", r.name.c_str(), r.pattern_desc.c_str());
    printf("    Completed: %u / %u txns in %llu CK cycles\n",
           r.completed, r.total_txns, (unsigned long long)r.elapsed());
    printf("    Bandwidth: %.3f GB/s\n", r.bw_gbps(tCK_ps));
    printf("    Row events: hits=%llu  misses=%llu  conflicts=%llu  "
           "(hit rate=%.1f%%)\n",
           (unsigned long long)r.row_hits,
           (unsigned long long)r.row_misses,
           (unsigned long long)r.row_conflicts,
           r.row_hit_rate());
    if (r.read_lat.count > 0) {
        printf("    Read  latency: avg=%.1f  min=%llu  max=%llu  "
               "p99=%llu CK cycles\n",
               r.read_lat.avg(),
               (unsigned long long)r.read_lat.min_v,
               (unsigned long long)r.read_lat.max_v,
               (unsigned long long)const_cast<LatStats&>(r.read_lat).percentile(99));
    }
    if (r.write_lat.count > 0) {
        printf("    Write latency: avg=%.1f  min=%llu  max=%llu  "
               "p99=%llu CK cycles\n",
               r.write_lat.avg(),
               (unsigned long long)r.write_lat.min_v,
               (unsigned long long)r.write_lat.max_v,
               (unsigned long long)const_cast<LatStats&>(r.write_lat).percentile(99));
    }
    if (r.refab_count > 0)
        printf("    Refresh: REFab=%llu  REFpb=%llu\n",
               (unsigned long long)r.refab_count,
               (unsigned long long)r.refpb_count);
}

// =============================================================================
// Main
// =============================================================================
int main() {
    // --- Device configuration ---
    // Set custom_tCK_ps to override the speed-grade default frequency.
    // e.g. 1563 ps → ~640 MHz   |   1111 ps → ~900 MHz   |   0 = use grade default
    constexpr uint32_t kCustomTckPs = 0;   // 0 = use LPDDR5-6400 default (1250 ps)

    DeviceConfig cfg;
    cfg.speed_grade    = SpeedGrade::LPDDR5_6400;
    cfg.density        = DieDensity::Gb8;
    cfg.num_channels   = 2;
    cfg.ranks_per_ch   = 1;
    cfg.bank_groups    = 4;
    cfg.banks_per_bg   = 4;
    cfg.refresh_mode   = RefreshMode::AllBank;
    cfg.sched_policy   = SchedulerPolicy::OpenPage;
    cfg.queue_depth    = 32;
    cfg.custom_tCK_ps  = kCustomTckPs;    // 0 = keep speed-grade default

    Lpddr5Device dram(cfg);
    const TimingParams& tp = dram.timing();

    // --- Device summary header ---
    printf("==================================================================="
           "=========\n");
    printf(" LPDDR5-6400 Traffic Benchmark\n");
    printf(" CK=%.0f MHz (tCK=%.3f ns) | %u-channel | %u-rank/ch | "
           "%ux%u banks | 8Gb/die\n",
           1e6 / tp.tCK_ps, tp.tCK_ps / 1000.0,
           cfg.num_channels, cfg.ranks_per_ch,
           cfg.bank_groups, cfg.banks_per_bg);
    if (kCustomTckPs != 0)
        printf(" ** Custom frequency override: tCK=%u ps (%.0f MHz) **\n",
               tp.tCK_ps, 1e6 / tp.tCK_ps);
    printf(" Scheduler: Open-Page | Refresh: All-Bank | Queue depth: %u\n",
           cfg.queue_depth);
    printf(" Device capacity: %llu MB\n",
           (unsigned long long)(dram.capacity_bytes() / (1024 * 1024)));
    printf("==================================================================="
           "=========\n");

    // Key timing info
    printf("\n Timing reference (CK cycles @ %.0f MHz):\n",
           1000.0 / tp.tCK_ps * 1000.0);
    printf("   nRCD=%-3u  nRAS=%-3u  nRPpb=%-3u  nCL=%-3u  nCWL=%-3u  "
           "nBL=%-3u  nFAW=%-3u\n",
           tp.nRCD, tp.nRAS, tp.nRPpb, tp.nCL, tp.nCWL, tp.nBL, tp.nFAW);
    printf("   nWR=%-4u  nRTP=%-3u  nCCD=%-3u  nRRD=%-3u  nRFCab=%-4u  "
           "nREFI=%-5u\n\n",
           tp.nWR, tp.nRTP, tp.nCCD, tp.nRRD, tp.nRFCab, tp.nREFI);

    // Single-channel peak BW = 32 B / nCCD cycles × CK frequency
    // ck_freq_hz = 1e12 / tCK_ps  (tCK_ps in picoseconds)
    double ck_freq_hz     = 1e12 / tp.tCK_ps;           // 800e6 Hz for LP5-6400
    double single_ch_peak = 32.0 * ck_freq_hz / tp.nCCD / 1e9;  // GB/s
    double dual_ch_peak   = single_ch_peak * cfg.num_channels;
    printf(" Theoretical peak BW (nCCD limited):\n");
    printf("   Single channel: %.2f GB/s\n", single_ch_peak);
    printf("   Dual channel:   %.2f GB/s\n\n", dual_ch_peak);

    // --- Build and run scenarios ---
    auto scenarios = build_scenarios();
    std::vector<BenchResult> results;

    printf(" Running %zu traffic scenarios (%u transactions each)...\n\n",
           scenarios.size(), 512u);

    // Scenarios that get a full print_stats report (channel 0):
    //   index 0 = seq_read   (best-case high-hit-rate workload)
    //   index 2 = rand_read  (worst-case low-hit-rate workload)
    const int kPrintStatsIdx[] = { 0, 2 };

    for (size_t i = 0; i < scenarios.size(); ++i) {
        auto& sc = scenarios[i];
        printf("  %-22s ... ", sc.name.c_str());
        fflush(stdout);
        int ps_ch = -1;
        for (int ki : kPrintStatsIdx)
            if (static_cast<int>(i) == ki) ps_ch = 0;
        auto r = run_scenario(cfg, sc, ps_ch);
        printf("done (%u cycles)\n", static_cast<uint32_t>(r.elapsed()));
        results.push_back(std::move(r));
    }

    // --- Summary table ---
    printf("\n==================================================================="
           "=========\n");
    printf(" Summary Table\n");
    printf("==================================================================="
           "=========\n");
    print_header();
    for (const auto& r : results)
        print_row(r, tp.tCK_ps);
    printf(" %s\n", std::string(82, '-').c_str());
    printf(" %-22s %42s\n",
           "(AvgRdLat / AvgWrLat in CK cycles)",
           "(REFab = All-Bank Refreshes issued)");

    // --- Detailed breakdown ---
    printf("\n==================================================================="
           "=========\n");
    printf(" Detailed Results\n");
    printf("==================================================================="
           "=========\n");
    for (const auto& r : results)
        print_detail(r, tp.tCK_ps);

    // --- Throughput bar chart ---
    printf("\n==================================================================="
           "=========\n");
    printf(" Effective Bandwidth  (relative to dual-channel peak %.2f GB/s)\n",
           dual_ch_peak);
    printf("==================================================================="
           "=========\n");
    for (const auto& r : results)
        print_bar(r.name.c_str(), r.bw_gbps(tp.tCK_ps), dual_ch_peak);

    // --- Key observations ---
    printf("\n==================================================================="
           "=========\n");
    printf(" Key Observations\n");
    printf("==================================================================="
           "=========\n");

    // Find best/worst bandwidth
    auto best  = std::max_element(results.begin(), results.end(),
        [&](const BenchResult& a, const BenchResult& b) {
            return a.bw_gbps(tp.tCK_ps) < b.bw_gbps(tp.tCK_ps); });
    auto worst = std::min_element(results.begin(), results.end(),
        [&](const BenchResult& a, const BenchResult& b) {
            return a.bw_gbps(tp.tCK_ps) < b.bw_gbps(tp.tCK_ps); });
    // Highest / lowest row hit rate
    auto best_hit  = std::max_element(results.begin(), results.end(),
        [](const BenchResult& a, const BenchResult& b) {
            return a.row_hit_rate() < b.row_hit_rate(); });
    auto worst_hit = std::min_element(results.begin(), results.end(),
        [](const BenchResult& a, const BenchResult& b) {
            return a.row_hit_rate() < b.row_hit_rate(); });

    printf("\n  Best  BW : %-22s  %.3f GB/s (%.1f%% of peak)\n",
           best->name.c_str(), best->bw_gbps(tp.tCK_ps),
           best->bw_gbps(tp.tCK_ps) / dual_ch_peak * 100.0);
    printf("  Worst BW : %-22s  %.3f GB/s (%.1f%% of peak)\n",
           worst->name.c_str(), worst->bw_gbps(tp.tCK_ps),
           worst->bw_gbps(tp.tCK_ps) / dual_ch_peak * 100.0);
    printf("  Best  hit: %-22s  %.1f%%\n",
           best_hit->name.c_str(),  best_hit->row_hit_rate());
    printf("  Worst hit: %-22s  %.1f%%\n\n",
           worst_hit->name.c_str(), worst_hit->row_hit_rate());

    printf("  Bandwidth degradation (row_thrash vs seq_read):\n");
    auto* seq  = &results[0];   // seq_read
    auto* thrash = &results[8]; // row_thrash
    if (!seq->name.empty() && !thrash->name.empty()) {
        double deg = (1.0 - thrash->bw_gbps(tp.tCK_ps) / seq->bw_gbps(tp.tCK_ps)) * 100.0;
        printf("    %s (%.3f GB/s) vs %s (%.3f GB/s): %.1f%% degradation\n",
               seq->name.c_str(),   seq->bw_gbps(tp.tCK_ps),
               thrash->name.c_str(), thrash->bw_gbps(tp.tCK_ps), deg);
    }

    printf("\n  Read vs. Write latency delta (random workload):\n");
    const auto& rr = results[2];  // rand_read
    const auto& rw = results[3];  // rand_write
    if (rr.read_lat.count && rw.write_lat.count) {
        printf("    Avg read  latency (rand_read):  %.1f CK = %.1f ns\n",
               rr.read_lat.avg(), rr.read_lat.avg() * tp.tCK_ps / 1000.0);
        printf("    Avg write latency (rand_write): %.1f CK = %.1f ns\n",
               rw.write_lat.avg(), rw.write_lat.avg() * tp.tCK_ps / 1000.0);
        printf("    (nCL=%u, nCWL=%u → read is %u CK longer before data ready)\n",
               tp.nCL, tp.nCWL, tp.nCL - tp.nCWL);
    }

    printf("\n");
    return 0;
}
