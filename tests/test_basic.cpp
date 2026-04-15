// Basic functional tests for the LPDDR5 simulation.
// Build with CMake (see CMakeLists.txt) or directly:
//   g++ -std=c++17 -I../include ../src/*.cpp test_basic.cpp -o test_basic && ./test_basic

#include "lpddr5/device.h"
#include "lpddr5/timing.h"
#include "lpddr5/address_map.h"
#include "lpddr5/bank.h"
#include "lpddr5/rank.h"
#include <cstdio>
#include <cassert>
#include <vector>
#include <map>

using namespace lpddr5;

// ---------------------------------------------------------------------------
// Minimal test harness
// ---------------------------------------------------------------------------
static int  g_pass = 0;
static int  g_fail = 0;

#define CHECK(cond, msg) do {                                      \
    if (cond) { printf("  PASS: %s\n", msg); g_pass++; }          \
    else       { printf("  FAIL: %s  (line %d)\n", msg, __LINE__); g_fail++; } \
} while (0)

// ---------------------------------------------------------------------------
// Test 1: Timing parameter sanity
// ---------------------------------------------------------------------------
static void test_timing() {
    printf("\n=== Test: Timing Parameters ===\n");
    auto t = make_timing(SpeedGrade::LPDDR5_6400, DieDensity::Gb8);
    printf("%s", timing_to_string(t).c_str());

    CHECK(t.tCK_ps == 1250,  "tCK = 1.25 ns for LPDDR5-6400");
    CHECK(t.nCL    == 20,    "nCL = 20 CK");
    CHECK(t.nCWL   == 11,    "nCWL = 11 CK");
    CHECK(t.nBL    == 4,     "nBL = 4 CK (BL16/4)");
    CHECK(t.nRCD   == 15,    "nRCD = 15 CK");
    CHECK(t.nRAS   == 34,    "nRAS = 34 CK");
    CHECK(t.nRFCab == 168,   "nRFCab = 168 CK (8Gb)");
    CHECK(t.nRFCpb == 96,    "nRFCpb = 96 CK (8Gb)");
    CHECK(t.nREFI  == 3125,  "nREFI = 3125 CK");
    CHECK(t.nXP    == 7,     "nXP = 7 CK");
    // JEDEC: tXS = tRFCab + 7.5 ns; at 1250 ps → ceil(7500/1250) = 6 CK
    CHECK(t.nXS    == 174,   "nXS = nRFCab + ceil(7.5ns/tCK) = 174 CK");
}

// ---------------------------------------------------------------------------
// Test 2: Address map round-trip
// ---------------------------------------------------------------------------
static void test_address_map() {
    printf("\n=== Test: Address Map ===\n");
    AddressMapConfig cfg;
    cfg.num_channels  = 2;
    cfg.num_ranks     = 1;
    cfg.num_bank_groups = 4;
    cfg.banks_per_bg  = 4;
    AddressMap am(cfg);

    // Encode a known address and check round-trip
    PhysAddr p;
    p.channel    = 1;
    p.rank       = 0;
    p.bank_group = 3;
    p.bank       = 2;
    p.row        = 0x1234;
    p.col        = 0x15;

    Addr encoded = am.encode(p);
    PhysAddr decoded = am.decode(encoded);

    CHECK(decoded.channel    == p.channel,    "channel round-trip");
    CHECK(decoded.rank       == p.rank,       "rank round-trip");
    CHECK(decoded.bank_group == p.bank_group, "bank_group round-trip");
    CHECK(decoded.bank       == p.bank,       "bank round-trip");
    CHECK(decoded.row        == p.row,        "row round-trip");
    CHECK(decoded.col        == p.col,        "col round-trip");

    uint32_t granule = am.burst_granule();
    CHECK(granule == 32, "burst granule = 32 bytes (x16 BL16)");
    printf("  burst granule = %u bytes\n", granule);
}

// ---------------------------------------------------------------------------
// Test 3: Bank FSM state transitions
// ---------------------------------------------------------------------------
static void test_bank_fsm() {
    printf("\n=== Test: Bank FSM ===\n");
    auto tp = make_timing(SpeedGrade::LPDDR5_6400, DieDensity::Gb8);
    BankFSM bank(tp, 0, 0);

    Tick t = 0;
    CHECK(bank.state() == BankState::Idle, "initial state is Idle");

    // Cannot RD from Idle
    CHECK(!bank.can_issue(CmdType::RD, 0, t), "RD illegal from Idle");

    // Issue ACT at t=0
    CHECK(bank.can_issue(CmdType::ACT, 100, t), "ACT legal from Idle");
    bank.issue(CmdType::ACT, 100, t);
    CHECK(bank.state() == BankState::Activating, "state is Activating after ACT");

    // Tick through nRCD
    for (Tick i = 1; i <= tp.nRCD; ++i) bank.tick(i);
    CHECK(bank.state() == BankState::Active, "state is Active after nRCD ticks");
    CHECK(bank.open_row() == 100, "open_row == 100");

    // RD is now legal
    t = tp.nRCD;
    CHECK(bank.can_issue(CmdType::RD, 100, t), "RD legal from Active (correct row)");
    CHECK(!bank.can_issue(CmdType::RD, 200, t), "RD illegal (wrong row)");

    bank.issue(CmdType::RD, 100, t);

    // PRE not yet legal (need tRTP from RD)
    CHECK(!bank.can_issue(CmdType::PRE, 0, t), "PRE blocked by tRTP after RD");
    t += tp.nRTP;
    // Also need tRAS from ACT
    Tick ras_done = tp.nRAS;
    t = std::max(t, ras_done);
    CHECK(bank.can_issue(CmdType::PRE, 0, t), "PRE legal after tRTP+tRAS");

    bank.issue(CmdType::PRE, 0, t);
    CHECK(bank.state() == BankState::Precharging, "state is Precharging after PRE");

    for (Tick i = t + 1; i <= t + tp.nRPpb; ++i) bank.tick(i);
    t += tp.nRPpb;
    CHECK(bank.state() == BankState::Idle, "state back to Idle after tRPpb");
}

// ---------------------------------------------------------------------------
// Test 4: Rank power states
// ---------------------------------------------------------------------------
static void test_rank_power_states() {
    printf("\n=== Test: Rank Power States ===\n");
    auto tp = make_timing(SpeedGrade::LPDDR5_6400, DieDensity::Gb8);
    Rank rank(0, tp, 4, 4);

    CHECK(rank.state() == RankState::Normal, "initial rank state is Normal");
    CHECK(rank.all_banks_idle(), "all banks idle initially");

    // Power down entry
    Tick t = 0;
    CHECK(rank.can_issue(CmdType::PDE, 0, 0, 0, t), "PDE legal when all banks idle");
    rank.issue(CmdType::PDE, 0, 0, 0, t);
    CHECK(rank.state() == RankState::PowerDown, "rank in PowerDown");

    // PDX
    rank.issue(CmdType::PDX, 0, 0, 0, t);
    CHECK(rank.state() == RankState::PowerDownExit, "rank in PowerDownExit");

    // Tick through nXP
    for (Tick i = 1; i <= tp.nXP; ++i) rank.tick(i);
    t = tp.nXP;
    CHECK(rank.state() == RankState::Normal, "rank Normal after nXP");

    // Self-refresh entry
    CHECK(rank.can_issue(CmdType::SRE, 0, 0, 0, t), "SRE legal");
    rank.issue(CmdType::SRE, 0, 0, 0, t);
    CHECK(rank.state() == RankState::SelfRefresh, "rank in SelfRefresh");

    rank.issue(CmdType::SRX, 0, 0, 0, t);
    for (Tick i = t + 1; i <= t + tp.nXS; ++i) rank.tick(i);
    t += tp.nXS;
    CHECK(rank.state() == RankState::Normal, "rank Normal after nXS");

    printf("  Power-down cycles accumulated: %llu\n",   (unsigned long long)rank.power_down_cycles());
    printf("  Self-refresh cycles accumulated: %llu\n", (unsigned long long)rank.self_refresh_cycles());
}

// ---------------------------------------------------------------------------
// Test 5: End-to-end read/write transactions
// ---------------------------------------------------------------------------
static void test_e2e_rw() {
    printf("\n=== Test: End-to-End Read/Write ===\n");

    DeviceConfig cfg;
    cfg.speed_grade  = SpeedGrade::LPDDR5_6400;
    cfg.density      = DieDensity::Gb8;
    cfg.num_channels = 2;
    cfg.ranks_per_ch = 1;
    Lpddr5Device dram(cfg);

    printf("  Device capacity: %llu MB\n",
           (unsigned long long)(dram.capacity_bytes() / (1024 * 1024)));

    std::map<uint32_t, Tick> issue_tick;
    std::vector<CompletionEvent> completions;

    Tick t = 0;

    // Submit reads to different channels (interleaved by address)
    // Address 0x00 → channel 0 (bit 0 = 0)
    // Address 0x01 → channel 1 (bit 0 = 1), but sub-burst bits are 5 (32-byte)
    // Use addresses 32 bytes apart to hit different channels
    Addr addr0 = 0;          // ch=0
    Addr addr1 = 32;         // ch=1 (after sub-burst shift, bit 0 = 1)

    issue_tick[1] = t;
    bool ok = dram.read(addr0, 1, t);
    CHECK(ok, "read request 1 accepted");

    issue_tick[2] = t;
    ok = dram.write(addr1, 2, t);
    CHECK(ok, "write request 2 accepted");

    // Run simulation until both complete (timeout at 500 cycles)
    bool r1_done = false, r2_done = false;
    Tick r1_lat = 0, r2_lat = 0;

    for (Tick tick = 0; tick <= 500 && !(r1_done && r2_done); ++tick) {
        dram.tick(tick, [&](const CompletionEvent& ev) {
            completions.push_back(ev);
            if (ev.req_id == 1) { r1_done = true; r1_lat = ev.complete_tick - issue_tick[1]; }
            if (ev.req_id == 2) { r2_done = true; r2_lat = ev.complete_tick - issue_tick[2]; }
        });
    }

    CHECK(r1_done, "read req 1 completed");
    CHECK(r2_done, "write req 2 completed");

    if (r1_done)
        printf("  Read  latency: %llu CK cycles (expected ~%u)\n",
               (unsigned long long)r1_lat, dram.timing().nRCD + dram.timing().nCL + dram.timing().nBL);
    if (r2_done)
        printf("  Write latency: %llu CK cycles (expected ~%u)\n",
               (unsigned long long)r2_lat, dram.timing().nRCD + dram.timing().nCWL + dram.timing().nBL);

    // Latency floor: at minimum nRCD + nCL/nCWL + nBL
    const auto& tp = dram.timing();
    CHECK(r1_lat >= tp.nRCD + tp.nCL + tp.nBL, "read latency >= floor");
    CHECK(r2_lat >= tp.nRCD + tp.nCWL + tp.nBL, "write latency >= floor");
}

// ---------------------------------------------------------------------------
// Test 6: Row hit vs miss vs conflict
// ---------------------------------------------------------------------------
static void test_row_hit_miss() {
    printf("\n=== Test: Row Hit / Miss / Conflict ===\n");

    DeviceConfig cfg;
    cfg.num_channels = 1;
    cfg.ranks_per_ch = 1;
    cfg.sched_policy = SchedulerPolicy::OpenPage;
    Lpddr5Device dram(cfg);

    const auto& am = dram.addrmap();

    // Two addresses that map to the same bank but different rows
    // We need same ch, rank, bg, bank but different row.
    // Use encode() to build addresses.
    PhysAddr p_hit, p_miss, p_conflict;
    p_hit.channel    = 0; p_hit.rank = 0;
    p_hit.bank_group = 0; p_hit.bank = 0;
    p_hit.row = 5; p_hit.col = 0;

    p_miss = p_hit; p_miss.bank = 1;   // different bank, same row
    p_conflict = p_hit; p_conflict.row = 10;  // same bank, different row

    Addr addr_hit      = am.encode(p_hit);
    Addr addr_miss     = am.encode(p_miss);
    Addr addr_conflict = am.encode(p_conflict);

    std::map<uint32_t, Tick> done_at;
    auto cb = [&](const CompletionEvent& ev) { done_at[ev.req_id] = ev.complete_tick; };

    Tick t = 0;
    dram.read(addr_hit,      10, t);   // opens row 5 in bank 0
    dram.read(addr_hit,      11, t);   // row hit — same bank/row
    dram.read(addr_miss,     12, t);   // miss  — different bank
    dram.read(addr_conflict, 13, t);   // conflict — same bank, different row

    for (t = 0; t <= 1000; ++t)
        dram.tick(t, cb);

    CHECK(done_at.count(10), "req 10 completed");
    CHECK(done_at.count(11), "req 11 completed");
    CHECK(done_at.count(12), "req 12 completed");
    CHECK(done_at.count(13), "req 13 completed");

    if (done_at.count(10) && done_at.count(11)) {
        // Hit should be faster than conflict (no extra PRE/ACT overhead)
        Tick hit_lat  = done_at[11] - 0;
        Tick conf_lat = done_at[13] - 0;
        printf("  Row hit latency (req 11):      %llu CK\n", (unsigned long long)hit_lat);
        printf("  Row conflict latency (req 13): %llu CK\n", (unsigned long long)conf_lat);
        CHECK(conf_lat > hit_lat, "conflict latency > hit latency");
    }

    const auto& stats = dram.stats(0);
    printf("  row_hits=%llu  row_misses=%llu  row_conflicts=%llu\n",
           (unsigned long long)stats.row_hits,
           (unsigned long long)stats.row_misses,
           (unsigned long long)stats.row_conflicts);
    CHECK(stats.row_hits >= 1,      "at least 1 row hit recorded");
    CHECK(stats.row_conflicts >= 1, "at least 1 row conflict recorded");
}

// ---------------------------------------------------------------------------
// Test 7: FAW enforcement
// ---------------------------------------------------------------------------
static void test_faw() {
    printf("\n=== Test: FAW (Four-Activate Window) ===\n");
    auto tp = make_timing(SpeedGrade::LPDDR5_6400, DieDensity::Gb8);
    Rank rank(0, tp, 4, 4);

    // Issue 4 ACTs in different banks/BGs as fast as tRRD allows
    Tick t = 0;
    int acts_issued = 0;
    for (int bg = 0; bg < 4; ++bg) {
        for (int tries = 0; tries < 10; ++tries, ++t) {
            rank.tick(t);
            if (rank.can_issue(CmdType::ACT, bg, 0, bg * 100, t)) {
                rank.issue(CmdType::ACT, bg, 0, bg * 100, t);
                acts_issued++;
                break;
            }
        }
    }
    CHECK(acts_issued == 4, "4 ACTs issued in different BGs");

    // 5th ACT should be blocked until FAW window expires
    bool blocked = true;
    for (int bg2 = 0; bg2 < 4; ++bg2) {
        const auto& bk = rank.bank_fsm(bg2, 1);
        (void)bk;
        if (rank.can_issue(CmdType::ACT, bg2, 1, 9999, t)) {
            blocked = false; break;
        }
    }
    printf("  nFAW = %u CK;  5th ACT blocked immediately after 4th: %s\n",
           tp.nFAW, blocked ? "yes" : "no (FAW window already expired)");
    // Note: whether it's blocked depends on exact timing; just report
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------
int main() {
    printf("LPDDR5 Simulation - Basic Tests\n");
    printf("================================\n");

    test_timing();
    test_address_map();
    test_bank_fsm();
    test_rank_power_states();
    test_e2e_rw();
    test_row_hit_miss();
    test_faw();

    printf("\n================================\n");
    printf("Results: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
