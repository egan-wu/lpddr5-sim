// =============================================================================
// LPDDR5 Real-World Application Scenarios
// =============================================================================
// Five realistic traffic patterns modeled after actual DDR workloads:
//   1. General PC Desktop (browsing, office, multitasking)
//   2. Video Editing (4K ProRes decode/encode, timeline scrubbing)
//   3. Hardcore Gaming (GPU texture streaming + CPU game logic)
//   4. AI Training (large matrix multiply, weight update, gradient all-reduce)
//   5. AI Inference (batch=1 low-latency, weight streaming, KV-cache)
//
// Each scenario models the characteristic memory access pattern with realistic
// address distributions, R/W ratios, stride patterns, and locality behavior.
// =============================================================================

#include "lpddr5/device.h"
#include "lpddr5/timing.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdint>
#include <functional>
#include <numeric>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

using namespace lpddr5;

// =============================================================================
// Utility
// =============================================================================
struct LatStats {
    uint64_t sum = 0, count = 0, min_v = UINT64_MAX, max_v = 0;
    std::vector<uint64_t> samples;
    void add(uint64_t lat) {
        sum += lat; count++; min_v = std::min(min_v, lat);
        max_v = std::max(max_v, lat); samples.push_back(lat);
    }
    double avg() const { return count ? (double)sum / count : 0.0; }
    uint64_t percentile(double p) {
        if (samples.empty()) return 0;
        std::sort(samples.begin(), samples.end());
        size_t idx = static_cast<size_t>(p / 100.0 * samples.size());
        if (idx >= samples.size()) idx = samples.size() - 1;
        return samples[idx];
    }
};

struct BenchResult {
    std::string name, desc;
    uint32_t total_txns = 0, completed = 0;
    Tick start_cycle = 0, end_cycle = 0;
    LatStats read_lat, write_lat;
    uint64_t row_hits = 0, row_misses = 0, row_conflicts = 0;
    uint64_t refab_count = 0, refpb_count = 0;
    uint64_t act_count = 0, cas_count = 0, pre_count = 0;
    Tick elapsed() const { return end_cycle > start_cycle ? end_cycle - start_cycle : 1; }
    double bw_gbps(uint32_t tCK_ps) const {
        double ck_ghz = 1000.0 / tCK_ps;
        return completed * 32.0 * ck_ghz / (double)elapsed();
    }
    double row_hit_rate() const {
        uint64_t t = row_hits + row_misses + row_conflicts;
        return t ? 100.0 * row_hits / t : 0.0;
    }
};

using AddrFn  = std::function<Addr(uint32_t, uint64_t, uint32_t)>;
using WriteFn = std::function<bool(uint32_t)>;

struct Scenario {
    std::string name, desc;
    uint32_t num_txns;
    WriteFn write_fn;
    AddrFn  addr_fn;
};

static BenchResult run_scenario(const DeviceConfig& dev_cfg, const Scenario& sc) {
    Lpddr5Device dram(dev_cfg);
    const uint64_t cap = dram.capacity_bytes();
    const uint32_t g   = dram.addrmap().burst_granule();

    BenchResult r;
    r.name = sc.name; r.desc = sc.desc; r.total_txns = sc.num_txns;

    struct ReqMeta { Tick issue; bool is_write; };
    std::unordered_map<uint32_t, ReqMeta> inflight;
    inflight.reserve(256);

    auto on_complete = [&](const CompletionEvent& ev) {
        auto it = inflight.find(ev.req_id);
        if (it == inflight.end()) return;
        uint64_t lat = ev.complete_tick - it->second.issue;
        if (it->second.is_write) r.write_lat.add(lat);
        else                     r.read_lat.add(lat);
        inflight.erase(it);
        r.completed++;
    };

    uint32_t next_id = 1, submitted = 0;
    Tick t = 0;
    constexpr uint32_t kTimeout = 500000;

    for (; t < kTimeout; ++t) {
        while (submitted < sc.num_txns) {
            Addr addr = sc.addr_fn(submitted, cap, g);
            bool is_w = sc.write_fn(submitted);
            bool ok = is_w ? dram.write(addr, next_id, t)
                           : dram.read(addr, next_id, t);
            if (!ok) break;
            inflight[next_id++] = {t, is_w};
            submitted++;
        }
        dram.tick(t, on_complete);
        if (r.completed == sc.num_txns) break;
    }
    r.start_cycle = 0;  r.end_cycle = t;

    for (uint8_t ch = 0; ch < dram.config().num_channels; ++ch) {
        const auto& s = dram.stats(ch);
        r.row_hits += s.row_hits;      r.row_misses += s.row_misses;
        r.row_conflicts += s.row_conflicts;
        r.refab_count += s.refab_count; r.refpb_count += s.refpb_count;
        r.act_count += s.act_count;     r.cas_count += s.cas_count;
        r.pre_count += s.pre_count;
    }
    return r;
}

// =============================================================================
// Scenario Definitions
// =============================================================================

static std::vector<Scenario> build_scenarios() {
    std::vector<Scenario> v;

    // -------------------------------------------------------------------------
    // 1. General PC Desktop
    //    Characteristics:
    //    - Mixed R/W: 75% read (app loading, page faults) / 25% write (swap, logs)
    //    - Moderate locality: burst of 64 sequential (DLL load), then 64 random
    //      within a small hot set (8 pages × 4KB = 32KB → fits a few rows)
    //    - 2048 txns to see refresh interaction
    // -------------------------------------------------------------------------
    {
        Scenario s;
        s.name = "pc_desktop";
        s.desc = "General PC: 75%RD/25%WR, burst seq + random in 32KB hotset";
        s.num_txns = 2048;
        s.write_fn = [](uint32_t i) -> bool { return (i % 4) == 3; };
        s.addr_fn = [](uint32_t idx, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 rng(0xAC01);
            static uint64_t seq_base = 0;
            uint32_t group = idx / 64;
            uint32_t off   = idx % 64;
            if (off == 0) {
                // Pick a new base every 64 txns, but only from 16 regions
                // to keep row reuse high
                seq_base = (rng() % 16) * 128 * 1024;
            }
            if ((group & 1) == 0) {
                // Sequential burst
                return (seq_base + static_cast<uint64_t>(off) * g) % cap;
            } else {
                // Random within a 32KB hot region near seq_base
                return (seq_base + (rng() % (32*1024 / g)) * g) % cap;
            }
        };
        v.push_back(std::move(s));
    }

    // -------------------------------------------------------------------------
    // 2. Video Editing (4K ProRes)
    //    Characteristics:
    //    - Read-dominant during playback (85% RD / 15% WR for decode buffers)
    //    - Large sequential reads (4K frame = ~12 MB at ProRes 422)
    //    - Write bursts to display buffer (stride = frame width * bytes_per_pixel)
    //    - High sequential locality → high row hit rate expected
    //    - ~4000 txns to model a few frames
    // -------------------------------------------------------------------------
    {
        Scenario s;
        s.name = "video_edit_4k";
        s.desc = "4K Video Edit: 85%RD/15%WR, sequential frame read + stride write";
        s.num_txns = 4000;
        s.write_fn = [](uint32_t i) -> bool {
            // Reads dominate; every ~6th transaction is a write (decoded pixel writeback)
            return (i % 7) < 1;
        };
        s.addr_fn = [](uint32_t idx, uint64_t cap, uint32_t g) -> Addr {
            // Frame buffer read: sequential scan of ~12 MB (375k granules)
            // Display writeback: stride = 3840 pixels × 4 bytes = 15360 bytes
            static std::mt19937_64 rng(0xB1D0);
            bool is_wr = (idx % 7) < 1;
            if (!is_wr) {
                // Sequential frame read — large contiguous region
                static uint64_t frame_base = 0;
                if (idx % 2000 == 0) {
                    // New frame: pick a random 12MB-aligned base
                    frame_base = (rng() % (cap / (12*1024*1024))) * 12*1024*1024;
                }
                return (frame_base + static_cast<uint64_t>(idx) * g) % cap;
            } else {
                // Stride write: display buffer at 15360B stride (one scanline)
                static uint64_t disp_base = cap / 2;
                uint64_t scanline = (idx / 7);
                uint64_t offset   = scanline * 15360 + (rng() % 480) * g;
                return (disp_base + offset) % cap;
            }
        };
        v.push_back(std::move(s));
    }

    // -------------------------------------------------------------------------
    // 3. Hardcore Gaming
    //    Characteristics:
    //    - 70% RD / 30% WR  (texture stream RD + frame buffer WR)
    //    - Texture: sequential reads from a fixed 128KB texture page
    //    - Game logic: random reads within a 64KB entity pool (high reuse)
    //    - Frame buffer: sequential writes at scanline stride (7680B)
    // -------------------------------------------------------------------------
    {
        Scenario s;
        s.name = "gaming_fps";
        s.desc = "FPS Gaming: 70%RD/30%WR, texture seq + entity random + FB stride";
        s.num_txns = 4000;
        s.write_fn = [](uint32_t i) -> bool { return (i % 10) < 3; };
        s.addr_fn = [](uint32_t idx, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 rng(0xDA3E);
            // Fixed bases to ensure high spatial locality
            const uint64_t tex_base  = 0;
            const uint64_t pool_base = 1024 * 1024;     // 1MB offset
            const uint64_t pool_size = 64 * 1024;       // 64KB entity pool
            const uint64_t fb_base   = 2 * 1024 * 1024; // 2MB offset

            uint32_t phase = idx % 10;
            if (phase < 4) {
                // Texture: sequential within 128KB region
                return (tex_base + static_cast<uint64_t>(idx) * g) % (128*1024);
            } else if (phase < 7) {
                // Entity pool: random within 64KB
                return pool_base + (rng() % (pool_size / g)) * g;
            } else {
                // Frame buffer write: sequential scanline stride
                uint32_t scanline = idx / 10;
                uint32_t pixel    = (idx % 10 - 7) * 80;  // ~80 granules per WR
                return (fb_base + static_cast<uint64_t>(scanline) * 7680
                        + static_cast<uint64_t>(pixel) * g) % cap;
            }
        };
        v.push_back(std::move(s));
    }

    // -------------------------------------------------------------------------
    // 4. AI Training (Large Batch GEMM + Weight Update)
    //    Characteristics:
    //    - Forward: sequential read of weight rows (256 elements × 2B = 512B/row)
    //    - Backward: interleaved read-gradient + write-gradient to same region
    //    - Stride = 512 bytes per matrix row → crosses row boundary every ~4 rows
    //    - 50% RD / 50% WR
    //    - 4000 txns (forward+backward for a small matrix tile)
    // -------------------------------------------------------------------------
    {
        Scenario s;
        s.name = "ai_training";
        s.desc = "AI Training: 50%RD/50%WR, 512B-stride matrix tile read+write";
        s.num_txns = 4000;
        s.write_fn = [](uint32_t i) -> bool { return (i % 2) == 1; };
        s.addr_fn = [](uint32_t idx, uint64_t cap, uint32_t g) -> Addr {
            // Weight tile at base 0, gradient tile at base 512KB
            constexpr uint64_t kWeightBase = 0;
            constexpr uint64_t kGradBase   = 512 * 1024;
            constexpr uint64_t kRowStride  = 512;   // 256 × FP16

            bool is_wr = (idx % 2) == 1;
            uint64_t base = is_wr ? kGradBase : kWeightBase;

            // Sequential row access; within each row, sequential granules
            uint32_t linear = idx / 2;
            uint32_t row  = linear / (kRowStride / g);
            uint32_t col  = linear % (kRowStride / g);

            return (base + static_cast<uint64_t>(row) * kRowStride
                    + static_cast<uint64_t>(col) * g) % cap;
        };
        v.push_back(std::move(s));
    }

    // -------------------------------------------------------------------------
    // 5. AI Inference (Batch=1, Low Latency)
    //    Characteristics:
    //    - Read-dominant: 95% RD (weight streaming) / 5% WR (KV-cache append)
    //    - Weight streaming: sequential large reads (entire layer weights)
    //    - KV-cache: small sequential writes to a growing buffer
    //    - Activation reads: small random from a 1MB working set
    //    - Latency-sensitive: every CK matters for token generation
    //    - ~3000 txns
    // -------------------------------------------------------------------------
    {
        Scenario s;
        s.name = "ai_inference";
        s.desc = "AI Inference B=1: 95%RD/5%WR, weight stream + KV-cache write + activation";
        s.num_txns = 3000;
        s.write_fn = [](uint32_t i) -> bool {
            return (i % 20) == 19;  // 5% write (KV-cache append)
        };
        s.addr_fn = [](uint32_t idx, uint64_t cap, uint32_t g) -> Addr {
            static std::mt19937_64 rng(0x1EF2);
            uint32_t phase = idx % 20;

            if (phase < 15) {
                // Weight streaming: large sequential read through 64MB weight block
                constexpr uint64_t kWeightSize = 64ULL * 1024 * 1024;
                uint64_t weight_base = 0;
                return (weight_base + static_cast<uint64_t>(idx) * g) % std::min(cap, kWeightSize);
            } else if (phase < 19) {
                // Activation buffer: random reads within 1MB working set
                constexpr uint64_t kActSize = 1024 * 1024;
                uint64_t act_base = cap / 2;
                return act_base + (rng() % (kActSize / g)) * g;
            } else {
                // KV-cache append: sequential writes to a growing 8MB buffer
                constexpr uint64_t kKVSize = 8ULL * 1024 * 1024;
                uint64_t kv_base = cap * 3 / 4;
                static uint32_t kv_head = 0;
                uint64_t addr = kv_base + static_cast<uint64_t>(kv_head) * g;
                kv_head = (kv_head + 1) % static_cast<uint32_t>(kKVSize / g);
                return addr % cap;
            }
        };
        v.push_back(std::move(s));
    }

    return v;
}

// =============================================================================
// Report
// =============================================================================
static void print_scenario_report(const BenchResult& r, uint32_t tCK_ps) {
    double ns_per_ck = tCK_ps / 1000.0;
    double bw = r.bw_gbps(tCK_ps);
    double peak_single = 32.0 * (1e12 / tCK_ps) / 4.0 / 1e9;  // nCCD=4
    double peak_dual   = peak_single * 2;

    printf("\n========================================================================\n");
    printf(" Scenario: %s\n", r.name.c_str());
    printf(" %s\n", r.desc.c_str());
    printf("========================================================================\n");
    printf("  Completed   : %u / %u txns in %llu CK (%.2f us)\n",
           r.completed, r.total_txns,
           (unsigned long long)r.elapsed(),
           r.elapsed() * ns_per_ck / 1000.0);
    printf("  Bandwidth   : %.3f GB/s  (%.1f%% of dual-ch peak %.2f GB/s)\n",
           bw, bw / peak_dual * 100.0, peak_dual);

    printf("\n  Row Access:\n");
    printf("    Hits       : %6llu  (%.1f%%)\n",
           (unsigned long long)r.row_hits, r.row_hit_rate());
    printf("    Misses     : %6llu\n", (unsigned long long)r.row_misses);
    printf("    Conflicts  : %6llu\n", (unsigned long long)r.row_conflicts);
    printf("    Commands   : ACT=%llu  CAS=%llu  PRE=%llu\n",
           (unsigned long long)r.act_count,
           (unsigned long long)r.cas_count,
           (unsigned long long)r.pre_count);

    // Overhead analysis
    uint64_t act_pre_overhead = r.act_count * 15 + r.pre_count * 15;  // nRCD+nRPpb approx
    double overhead_pct = r.elapsed() > 0
        ? 100.0 * act_pre_overhead / r.elapsed() : 0.0;
    printf("    ACT+PRE overhead: ~%llu CK (%.1f%% of elapsed)\n",
           (unsigned long long)act_pre_overhead, overhead_pct);

    printf("\n  Latency (CK → ns @ %.3f ns/CK):\n", ns_per_ck);
    if (r.read_lat.count > 0) {
        printf("    Read  : avg=%.1f (%.1f ns)  min=%llu  max=%llu  p50=%llu  p99=%llu\n",
               r.read_lat.avg(), r.read_lat.avg() * ns_per_ck,
               (unsigned long long)r.read_lat.min_v,
               (unsigned long long)r.read_lat.max_v,
               (unsigned long long)const_cast<LatStats&>(r.read_lat).percentile(50),
               (unsigned long long)const_cast<LatStats&>(r.read_lat).percentile(99));
    }
    if (r.write_lat.count > 0) {
        printf("    Write : avg=%.1f (%.1f ns)  min=%llu  max=%llu  p50=%llu  p99=%llu\n",
               r.write_lat.avg(), r.write_lat.avg() * ns_per_ck,
               (unsigned long long)r.write_lat.min_v,
               (unsigned long long)r.write_lat.max_v,
               (unsigned long long)const_cast<LatStats&>(r.write_lat).percentile(50),
               (unsigned long long)const_cast<LatStats&>(r.write_lat).percentile(99));
    }

    if (r.refab_count > 0)
        printf("\n  Refresh: REFab=%llu  REFpb=%llu\n",
               (unsigned long long)r.refab_count,
               (unsigned long long)r.refpb_count);
}

// =============================================================================
// Main
// =============================================================================
int main() {
    DeviceConfig cfg;
    cfg.speed_grade   = SpeedGrade::LPDDR5_6400;
    cfg.density       = DieDensity::Gb8;
    cfg.num_channels  = 2;
    cfg.ranks_per_ch  = 1;
    cfg.bank_groups   = 4;
    cfg.banks_per_bg  = 4;
    cfg.refresh_mode  = RefreshMode::AllBank;
    cfg.sched_policy  = SchedulerPolicy::OpenPage;
    cfg.queue_depth   = 32;

    Lpddr5Device dram(cfg);
    const auto& tp = dram.timing();

    printf("============================================================================\n");
    printf(" LPDDR5-6400 Real-World Application Scenario Benchmark\n");
    printf(" CK=%.0f MHz | %u-ch | %u-rank | %ux%u banks | 8Gb/die\n",
           1e6 / tp.tCK_ps, cfg.num_channels, cfg.ranks_per_ch,
           cfg.bank_groups, cfg.banks_per_bg);
    printf(" Scheduler: Open-Page | Refresh: All-Bank | Queue: %u\n", cfg.queue_depth);
    printf(" Device capacity: %llu MB\n",
           (unsigned long long)(dram.capacity_bytes() / (1024*1024)));
    printf("============================================================================\n");

    double peak_single = 32.0 * (1e12 / tp.tCK_ps) / tp.nCCD / 1e9;
    double peak_dual   = peak_single * cfg.num_channels;
    printf("\n Peak BW: single-ch=%.2f GB/s  dual-ch=%.2f GB/s\n\n", peak_single, peak_dual);

    auto scenarios = build_scenarios();
    std::vector<BenchResult> results;

    for (auto& sc : scenarios) {
        printf("  Running %-20s ... ", sc.name.c_str());
        fflush(stdout);
        auto r = run_scenario(cfg, sc);
        printf("done (%llu CK, %.3f GB/s)\n",
               (unsigned long long)r.elapsed(), r.bw_gbps(tp.tCK_ps));
        results.push_back(std::move(r));
    }

    // Detailed reports
    for (auto& r : results)
        print_scenario_report(r, tp.tCK_ps);

    // Comparison table
    printf("\n============================================================================\n");
    printf(" Comparison Summary\n");
    printf("============================================================================\n");
    printf(" %-18s %5s %8s %9s %6s %7s %7s %5s\n",
           "Scenario", "Txns", "Cycles", "BW(GB/s)", "Hit%",
           "RdLat", "WrLat", "REFab");
    printf(" %s\n", std::string(78, '-').c_str());
    for (const auto& r : results) {
        char rd[16] = "   ---", wr[16] = "   ---";
        if (r.read_lat.count)  snprintf(rd, sizeof(rd), "%6.1f", r.read_lat.avg());
        if (r.write_lat.count) snprintf(wr, sizeof(wr), "%6.1f", r.write_lat.avg());
        printf(" %-18s %5u %8llu %9.3f %5.1f%% %7s %7s %5llu\n",
               r.name.c_str(), r.completed,
               (unsigned long long)r.elapsed(),
               r.bw_gbps(tp.tCK_ps), r.row_hit_rate(),
               rd, wr, (unsigned long long)r.refab_count);
    }

    // BW bar chart
    printf("\n Effective Bandwidth (relative to dual-ch peak %.2f GB/s)\n", peak_dual);
    printf(" %s\n", std::string(60, '-').c_str());
    for (const auto& r : results) {
        double bw = r.bw_gbps(tp.tCK_ps);
        int filled = static_cast<int>(bw / peak_dual * 30 + 0.5);
        filled = std::max(0, std::min(30, filled));
        printf("  %-18s [", r.name.c_str());
        for (int i = 0; i < filled; i++) putchar('#');
        for (int i = filled; i < 30; i++) putchar('.');
        printf("] %.2f GB/s (%.0f%%)\n", bw, bw/peak_dual*100);
    }

    printf("\n");
    return 0;
}
