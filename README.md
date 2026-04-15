# LPDDR5 Functional Simulator

A cycle-accurate, functional simulator for LPDDR5 DRAM written in C++17.
Models bank/rank state machines, open- and closed-page scheduling, all-bank and
per-bank refresh, multi-channel operation, and power states (power-down /
self-refresh).  The simulation is driven by a tick-based API that integrates
naturally into larger system-level simulators.

---

## Table of Contents

1. [Features](#1-features)
2. [Architecture Overview](#2-architecture-overview)
3. [Directory Structure](#3-directory-structure)
4. [Requirements & Build](#4-requirements--build)
5. [Quick Start](#5-quick-start)
6. [API Reference](#6-api-reference)
   - 6.1 [DeviceConfig](#61-deviceconfig)
   - 6.2 [Lpddr5Device](#62-lpddr5device)
   - 6.3 [Timing Parameters](#63-timing-parameters)
   - 6.4 [Address Map](#64-address-map)
   - 6.5 [Statistics](#65-statistics)
7. [Adjusting the Clock Frequency](#7-adjusting-the-clock-frequency)
8. [Refresh Modes](#8-refresh-modes)
9. [Scheduler Policies](#9-scheduler-policies)
10. [Power States](#10-power-states)
11. [Statistics Report — `print_stats()`](#11-statistics-report--print_stats)
12. [Traffic Benchmark](#12-traffic-benchmark)
13. [Running the Tests](#13-running-the-tests)
14. [Integration Guide](#14-integration-guide)
15. [Timing Reference](#15-timing-reference)

---

## 1. Features

| Feature | Detail |
|---|---|
| **Speed grades** | LPDDR5-6400, LPDDR5-5500, LPDDR5-4267 |
| **Custom frequency** | Override `tCK` at runtime; all cycle values rescale automatically |
| **Die densities** | 2 Gb, 4 Gb, 8 Gb, 16 Gb (affects nRFCab / nRFCpb) |
| **Multi-channel** | 1 or 2 independent channels, each with its own scheduler |
| **Multi-rank** | 1 or 2 ranks per channel |
| **Bank groups** | 4 BG × 4 banks = 16 banks per rank (configurable) |
| **Bank FSM** | Idle → Activating → Active → Precharging → Idle + RefreshingPB |
| **Rank timing** | FAW, tRRD/tRRD_L, tCCD/tCCD_S, tWTRS/tWTRL |
| **Refresh** | All-bank (REFab) token-bucket arbiter; per-bank (REFpb) round-robin |
| **Scheduler** | Open-page and closed-page policies with 4-priority ordering |
| **Power states** | PowerDown and SelfRefresh entry/exit with nXP / nXS latencies |
| **Statistics** | Per-channel BW, bus utilization, bank-state breakdown, latency (min/avg/max), queue depth, refresh overhead |
| **Test suite** | 53 unit tests + 13-scenario traffic benchmark |

---

## 2. Architecture Overview

```
┌───────────────────────────────────────────────────────┐
│                   Lpddr5Device                        │
│  DeviceConfig  TimingParams  AddressMap               │
│  ┌──────────────────┐  ┌──────────────────┐           │
│  │   Channel 0      │  │   Channel 1      │  ...      │
│  │  ┌────────────┐  │  │  ┌────────────┐  │           │
│  │  │  Rank 0    │  │  │  │  Rank 0    │  │           │
│  │  │ ┌────────┐ │  │  │  │ ┌────────┐ │  │           │
│  │  │ │BankFSM │ │  │  │  │ │BankFSM │ │  │           │
│  │  │ │ ×16    │ │  │  │  │ │ ×16    │ │  │           │
│  │  │ └────────┘ │  │  │  │ └────────┘ │  │           │
│  │  │ FawTracker │  │  │  │ FawTracker │  │           │
│  │  └────────────┘  │  │  └────────────┘  │           │
│  │  RefreshArbiter  │  │  RefreshArbiter  │           │
│  │  Scheduler       │  │  Scheduler       │           │
│  │  PendingQueue    │  │  PendingQueue    │           │
│  └──────────────────┘  └──────────────────┘           │
└───────────────────────────────────────────────────────┘
```

**Simulation loop** (caller responsibility):

```
tick 0 → tick 1 → tick 2 → … → tick N
         ↓
  dram.read/write(addr, id, t)   — enqueue transactions
  dram.tick(t, completion_cb)   — advance all state machines
                                  fires cb for completed requests
```

Each call to `tick()` does, in order:
1. Advance all rank FSMs (power-state transitions, REFab lockout timers).
2. Advance all refresh arbiters (token accrual, deadline tracking).
3. Fire completion callbacks for any in-flight CAS whose deadline ≤ `t`.
4. Issue one CA command per channel (refresh has priority over normal traffic).
5. Update statistics counters.

---

## 3. Directory Structure

```
lpddr5-sim/
├── CMakeLists.txt
├── README.md
├── include/
│   └── lpddr5/
│       ├── types.h          — Tick, Addr, CmdType, CompletionEvent, CompletionCB
│       ├── timing.h         — TimingParams struct, make_timing(), rescale()
│       ├── address_map.h    — AddressMapConfig, AddressMap, InterleavingPolicy
│       ├── bank.h           — BankState, BankStateCycles, BankFSM
│       ├── rank.h           — RankState, FawTracker, Rank
│       ├── refresh.h        — RefreshMode, RefreshArbiter
│       ├── channel.h        — ChannelStats, BankStateSummary, Channel
│       └── device.h         — DeviceConfig, Lpddr5Device
└── src/
│   ├── timing.cpp
│   ├── address_map.cpp
│   ├── bank.cpp
│   ├── rank.cpp
│   ├── refresh.cpp
│   ├── channel.cpp
│   └── device.cpp
└── tests/
    ├── test_basic.cpp       — 53 unit tests
    └── test_traffic.cpp     — 13-scenario traffic benchmark
```

---

## 4. Requirements & Build

### Prerequisites

| Tool | Minimum version |
|---|---|
| CMake | 3.16 |
| C++ compiler | GCC 8 / Clang 9 / MSVC 2019 (C++17 required) |

### Build (CMake — recommended)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

Artifacts produced:

| File | Description |
|---|---|
| `build/liblpddr5_sim.a` | Static library to link against |
| `build/test_basic` | Unit test binary |
| `build/test_traffic` | Traffic benchmark binary |

### Build with sanitizers (debug)

```bash
cmake -S . -B build_san -DCMAKE_BUILD_TYPE=Debug -DLPDDR5_SANITIZE=ON
cmake --build build_san --parallel
```

### Single-file compilation (no CMake)

```bash
g++ -std=c++17 -O2 -I include \
    src/timing.cpp src/address_map.cpp src/bank.cpp \
    src/rank.cpp src/refresh.cpp src/channel.cpp src/device.cpp \
    tests/test_traffic.cpp -o test_traffic
```

---

## 5. Quick Start

```cpp
#include "lpddr5/device.h"
using namespace lpddr5;

int main() {
    // 1. Configure the device
    DeviceConfig cfg;
    cfg.speed_grade  = SpeedGrade::LPDDR5_6400;   // 800 MHz CK
    cfg.density      = DieDensity::Gb8;
    cfg.num_channels = 2;
    cfg.ranks_per_ch = 1;
    cfg.bank_groups  = 4;
    cfg.banks_per_bg = 4;
    cfg.refresh_mode = RefreshMode::AllBank;
    cfg.sched_policy = SchedulerPolicy::OpenPage;
    cfg.queue_depth  = 32;
    // cfg.custom_tCK_ps = 1563;  // optional: ~640 MHz override

    Lpddr5Device dram(cfg);

    // 2. Track outstanding requests
    std::unordered_map<uint32_t, uint64_t> issue_tick;
    uint32_t next_id = 1;

    // 3. Completion callback — called by tick() when a request finishes
    auto on_done = [&](const CompletionEvent& ev) {
        uint64_t latency = ev.complete_tick - issue_tick[ev.req_id];
        printf("req %u %s done at tick %llu  latency=%llu CK\n",
               ev.req_id, ev.is_write ? "WR" : "RD",
               (unsigned long long)ev.complete_tick,
               (unsigned long long)latency);
        issue_tick.erase(ev.req_id);
    };

    // 4. Submit a read and a write
    Tick t = 0;
    dram.read (0x0000'0000, next_id,   t);   issue_tick[next_id++] = t;
    dram.write(0x0000'1000, next_id,   t);   issue_tick[next_id++] = t;

    // 5. Run until all requests complete
    for (; !issue_tick.empty() && t < 500; ++t)
        dram.tick(t, on_done);

    // 6. Print statistics for channel 0
    dram.print_stats(0);
    return 0;
}
```

Compile alongside the library and run — expect output like:

```
req 1 RD done at tick 39  latency=39 CK
req 2 WR done at tick 30  latency=30 CK
```

---

## 6. API Reference

### 6.1 `DeviceConfig`

```cpp
struct DeviceConfig {
    SpeedGrade         speed_grade    = SpeedGrade::LPDDR5_6400;
    DieDensity         density        = DieDensity::Gb8;
    uint8_t            num_channels   = 2;       // 1 or 2
    uint8_t            ranks_per_ch   = 1;       // 1 or 2
    uint8_t            bank_groups    = 4;       // bank groups per rank
    uint8_t            banks_per_bg   = 4;       // banks per bank group
    RefreshMode        refresh_mode   = RefreshMode::AllBank;
    SchedulerPolicy    sched_policy   = SchedulerPolicy::OpenPage;
    InterleavingPolicy addr_policy    = InterleavingPolicy::RoRaBgBaCoCh;
    uint32_t           queue_depth    = 32;      // per-channel pending queue
    uint32_t           custom_tCK_ps  = 0;       // 0 = use speed-grade default
};
```

| Field | Notes |
|---|---|
| `speed_grade` | Sets base timing parameters (see §15) |
| `density` | Affects `nRFCab` / `nRFCpb` (JEDEC Table 194) |
| `custom_tCK_ps` | Non-zero value overrides clock period. See §7. |
| `refresh_mode` | `AllBank` = standard REFab; `PerBank` = fine-grained REFpb |
| `sched_policy` | `OpenPage` keeps rows open; `ClosedPage` precharges after each CAS |
| `addr_policy` | Controls bit layout of flat addresses. See §6.4. |
| `queue_depth` | Max outstanding requests per channel before back-pressure |

**Speed grades:**

| Enum | CK freq | tCK |
|---|---|---|
| `LPDDR5_6400` | 800 MHz | 1.250 ns |
| `LPDDR5_5500` | ~688 MHz | 1.454 ns |
| `LPDDR5_4267` | ~533 MHz | 1.875 ns |

**Die densities:**

| Enum | nRFCab | nRFCpb |
|---|---|---|
| `Gb2` | 104 CK | 48 CK |
| `Gb4` | 124 CK | 62 CK |
| `Gb8` | 168 CK | 96 CK |
| `Gb16` | 224 CK | 112 CK |

*(Values shown at LPDDR5-6400 / 800 MHz)*

---

### 6.2 `Lpddr5Device`

```cpp
class Lpddr5Device {
public:
    explicit Lpddr5Device(const DeviceConfig& cfg);

    // ── Main loop ──────────────────────────────────────────────────────────
    // Advance simulation by one CK cycle.
    // Fires completion_cb for every request that completes this tick.
    void tick(Tick current_tick, CompletionCB completion_cb = {});

    // ── Transaction submission ──────────────────────────────────────────────
    // Returns true if accepted, false if the channel queue is full.
    // byte_addr is a flat physical byte address.
    bool read (Addr byte_addr, uint32_t req_id, Tick current_tick);
    bool write(Addr byte_addr, uint32_t req_id, Tick current_tick);

    // ── Power-state control ─────────────────────────────────────────────────
    // Returns false if the rank is busy or the transition is illegal.
    bool power_down_enter  (uint8_t channel, uint8_t rank, Tick t);
    bool power_down_exit   (uint8_t channel, uint8_t rank, Tick t);
    bool self_refresh_enter(uint8_t channel, uint8_t rank, Tick t);
    bool self_refresh_exit (uint8_t channel, uint8_t rank, Tick t);

    // ── Statistics ──────────────────────────────────────────────────────────
    const ChannelStats& stats(uint8_t channel) const;
    void reset_stats();
    void print_stats(uint8_t channel) const;   // human-readable report

    // ── Accessors ───────────────────────────────────────────────────────────
    const DeviceConfig& config()   const;
    const TimingParams& timing()   const;
    const AddressMap&   addrmap()  const;
    uint64_t            capacity_bytes() const;
};
```

**Key rules:**

- Call `tick(t, cb)` exactly **once per CK cycle**, in order (t = 0, 1, 2, …).
- Submit transactions with `read()` / `write()` **before** calling `tick()` on the
  same cycle, or on any earlier cycle. The scheduler picks them up on the next
  available command slot.
- If `read()` / `write()` returns `false`, the queue is full. Retry on the next
  cycle (do **not** increment `req_id`).
- `req_id` must be unique among all in-flight requests on the same channel.
  Duplicate IDs across channels are safe.
- `print_stats()` is meaningful only after at least one `tick()` call; call it
  after the simulation completes.

---

### 6.3 Timing Parameters

`TimingParams` is populated by `make_timing()` and optionally rescaled by
`rescale()`.  All values are in **CK cycles**.

```cpp
TimingParams tp = make_timing(SpeedGrade::LPDDR5_6400, DieDensity::Gb8);

// Override clock period (all fields rescale):
TimingParams tp_slow = rescale(tp, 1563);   // ~640 MHz
```

Key fields:

| Field | Meaning |
|---|---|
| `tCK_ps` | Clock period in picoseconds |
| `nCL` | CAS read latency (RL) |
| `nCWL` | CAS write latency (WL) |
| `nBL` | Burst length in CK cycles (fixed at 4 for BL16 / WCK:CK=4:1) |
| `nRCD` | ACT → first CAS |
| `nRAS` | Minimum row active time (ACT → PRE) |
| `nRPpb` | PRE per-bank → next ACT |
| `nRPab` | PREA all-bank → next ACT |
| `nWR` | Write recovery (WR → PRE) |
| `nRTP` | Read-to-precharge (RD → PRE) |
| `nCCD` | CAS-to-CAS same bank group |
| `nCCD_S` | CAS-to-CAS different bank group |
| `nRRD` | ACT-to-ACT different bank group |
| `nRRD_L` | ACT-to-ACT same bank group |
| `nWTRS` | WR-to-RD different bank group |
| `nWTRL` | WR-to-RD same bank group |
| `nFAW` | Four-activate window |
| `nRFCab` | All-bank refresh time |
| `nRFCpb` | Per-bank refresh time |
| `nPBR2ACT` | Per-bank REF → next ACT |
| `nREFI` | Refresh interval |
| `nXP` | Power-down exit latency |
| `nXS` | Self-refresh exit latency (`nRFCab + 10`) |

Use `timing_to_string(tp)` to print all values at once.

---

### 6.4 Address Map

Flat byte addresses are decoded by `AddressMap::decode()` into a `PhysAddr`
(channel, rank, bank_group, bank, row, col).

Two interleaving policies are available:

| Policy | Bit layout (MSB → LSB) | Best for |
|---|---|---|
| `RoRaBgBaCoCh` | Row \| Rank \| BG \| Bank \| Col \| Channel | Maximum bank parallelism |
| `RoCoBgBaRaCh` | Row \| Col  \| BG \| Bank \| Rank \| Channel | Cache-line sequential streams |

Default (`RoRaBgBaCoCh`) bit layout for 2ch / 1-rank / 4BG / 4bank / 8Gb:

```
Bit  0        → channel   (1 bit)
Bits 1 – 6   → column    (6 bits, 64 column addresses)
Bits 7 – 8   → bank      (2 bits)
Bits 9 – 10  → bank group (2 bits)
Bit  11       → rank      (1 bit)
Bits 12 – 26 → row       (15 bits, 32768 rows)
```

The minimum addressable granule (one CAS burst) is:

```
burst_granule = bus_width_bytes × burst_len = 2 × 16 = 32 bytes
```

All addresses passed to `read()` / `write()` must be aligned to `burst_granule`.

---

### 6.5 Statistics

`ChannelStats` is accessible via `dram.stats(ch)`:

```cpp
const ChannelStats& s = dram.stats(0);

s.reads_issued        // total read requests accepted
s.writes_issued       // total write requests accepted
s.row_hits            // CAS served to already-open row
s.row_misses          // ACT issued (bank was idle)
s.row_conflicts       // PRE issued to close wrong row
s.refab_count         // REFab commands issued
s.refpb_count         // REFpb commands issued
s.stall_cycles        // cycles where queue was full

s.total_ticks         // CK cycles simulated
s.cas_busy_cycles     // cycles with ≥1 in-flight CAS
s.act_count           // total ACT commands issued
s.cas_count           // total RD/WR CAS commands issued
s.pre_count           // total PRE commands issued

s.queue_occ_sum       // sum of queue depth each tick
s.queue_peak          // max observed queue depth

s.rd_lat_sum / rd_lat_min / rd_lat_max / rd_lat_count
s.wr_lat_sum / wr_lat_min / wr_lat_max / wr_lat_count

// Derived helpers:
s.row_hit_rate()      // → double  [0, 1]
s.avg_rd_latency()    // → double  CK cycles
s.avg_wr_latency()    // → double  CK cycles
s.avg_queue_depth()   // → double  entries
s.bus_utilization()   // → double  [0, 1]
```

For a formatted multi-section report, call `dram.print_stats(ch)`.
See §11 for the full description of the output.

---

## 7. Adjusting the Clock Frequency

Set `DeviceConfig::custom_tCK_ps` to any positive value to run the simulation
at a non-standard clock period. All cycle values are rescaled using:

```
new_cycles = ceil(base_cycles × base_tCK_ps / new_tCK_ps)
```

`nBL` is always kept at 4 (protocol constant — tied to BL16 / WCK:CK=4:1).
`nXS` is always re-derived as `rescaled(nRFCab) + 10`.

**Examples:**

| `custom_tCK_ps` | CK frequency | Use case |
|---|---|---|
| `0` | speed-grade default | standard simulation |
| `1563` | ~640 MHz | power-gated / efficiency mode |
| `1250` | 800 MHz | same as LPDDR5-6400 default |
| `1111` | ~900 MHz | overclocked / binned part |
| `1042` | ~960 MHz | upper bound for LP5 spec |

```cpp
DeviceConfig cfg;
cfg.speed_grade    = SpeedGrade::LPDDR5_6400;   // supplies base timings
cfg.custom_tCK_ps  = 1563;                       // run at ~640 MHz instead
Lpddr5Device dram(cfg);

printf("Effective tCK = %u ps\n", dram.timing().tCK_ps);  // 1563
```

You can also call `rescale()` directly to inspect the resulting `TimingParams`
before constructing a device:

```cpp
TimingParams base = make_timing(SpeedGrade::LPDDR5_6400, DieDensity::Gb8);
TimingParams slow = rescale(base, 1563);
printf("%s", timing_to_string(slow).c_str());
```

---

## 8. Refresh Modes

### All-Bank (`RefreshMode::AllBank`)

The default mode, matching standard LPDDR5 operation.

- A refresh token is earned every `nREFI` CK cycles.
- Up to 8 tokens may be deferred (JEDEC allows 9; 8 provides margin).
- When a token is pending and the deadline is within 50 CK, the scheduler
  enters "refresh-priority" mode: it first precharges any open banks
  (one PRE per tick), then issues REFab.
- All 16 banks per rank are frozen for `nRFCab` cycles.

**Good for:** Most general-purpose workloads.

### Per-Bank (`RefreshMode::PerBank`)

```cpp
cfg.refresh_mode = RefreshMode::PerBank;
```

- Each of the 16 banks has an independent `nREFI_pb` deadline.
- A round-robin arbiter selects the most-overdue bank each cycle.
- Only the target bank is locked (for `nRFCpb` cycles); all other banks
  continue to serve traffic.
- tPBR2ACT spacing is enforced between REFpb completion and the next ACT
  to the same bank.

**Good for:** Latency-sensitive workloads where the ~168 CK all-bank stall
is unacceptable.

---

## 9. Scheduler Policies

### Open-Page (`SchedulerPolicy::OpenPage`)

The default. Rows remain open after a CAS command. The scheduler uses
four priority levels each tick:

| Priority | Action |
|---|---|
| 1 — Row Hit | Issue CAS immediately (row already open, nRCD satisfied) |
| 2 — Row Miss | Issue ACT to an idle bank |
| 3 — In-flight ACT | Issue CAS once an earlier ACT completes (Activating → Active) |
| 4 — Row Conflict | Issue PRE to close the wrong row; next tick it becomes a miss |

**Best for:** Sequential and localised access patterns (high row-hit rate).

### Closed-Page (`SchedulerPolicy::ClosedPage`)

```cpp
cfg.sched_policy = SchedulerPolicy::ClosedPage;
```

The scheduler inserts a PRE after each CAS (via auto-precharge or explicit
PRE on the next conflict). Row hits are sacrificed to keep rows precharged,
minimising worst-case latency variance.

**Best for:** Workloads with poor spatial locality (random access, many
different rows) where keeping rows open gains nothing.

---

## 10. Power States

Power states are requested via explicit API calls.  The rank must have all
banks idle before entering power-down or self-refresh.

### Power-Down

```cpp
// Enter — returns false if rank is busy
bool ok = dram.power_down_enter(channel, rank, current_tick);

// … later …
dram.power_down_exit(channel, rank, wakeup_tick);
// Rank is unavailable for nXP cycles after PDX
```

The rank FSM transitions:
```
Normal → PowerDown → (PDX issued) → PowerDownExit → Normal
                                     ← nXP cycles →
```

### Self-Refresh

```cpp
dram.self_refresh_enter(channel, rank, current_tick);
// … external memory maintenance window …
dram.self_refresh_exit(channel, rank, wakeup_tick);
// Rank is unavailable for nXS cycles after SRX
```

```
Normal → SelfRefresh → (SRX issued) → SelfRefreshExit → Normal
                                        ← nXS cycles →
```

`nXS = nRFCab + 10` (typically ~180 CK at 800 MHz).

Power and self-refresh cycle counts are tracked internally and accessible
via `rank.power_down_cycles()` / `rank.self_refresh_cycles()` through the
`Channel` interface.

---

## 11. Statistics Report — `print_stats()`

```cpp
dram.print_stats(0);   // print report for channel 0
```

Example output (seq_read scenario, LPDDR5-6400, 800 MHz):

```
===================================================================
 LPDDR5 Channel 0  —  Statistics Report
===================================================================
 Simulation
   Duration    : 1060 CK cycles  (1.325 µs @ 800 MHz, tCK=1.250 ns)

 Transactions
   Reads  issued :    256    completed : 256
   Writes issued :      0    completed : 0
   Total         :    256

 Bandwidth & Utilization
   Effective BW        : 6.183 GB/s  (96.6% of single-ch peak 6.40 GB/s)
   Data bus utilization: 96.6%  (256 CAS × nBL=4 / 1060 cycles)
   In-flight coverage  : 98.5%  (cycles with ≥1 CAS in-flight)

 Row Access & Commands
   Row hits      :    252  (98.4%)
   Row misses    :      4  ( 1.6%)
   Row conflicts :      0  ( 0.0%)
   Commands issued: ACT=4       CAS=256     PRE=0

 Bank State Breakdown  (16 banks, avg over 1060 cycles each)
   Idle        :  82.1%  (avg 13.14 banks/cycle)
   Activating  :   0.4%  (avg  0.06 banks/cycle)
   Active      :  17.5%  (avg  2.81 banks/cycle)
   Precharging :   0.0%  (avg  0.00 banks/cycle)
   Refresh PB  :   0.0%  (avg  0.00 banks/cycle)

 Refresh
   All-bank REFab : 0  (overhead ≈ 0.0% — 0×168 CK / 1060)
   Per-bank REFpb : 0

 Queue
   Avg depth    : 29.16 entries  (peak : 32)
   Stall cycles : 908  (queue-full back-pressure)

 Latency  (CK cycles  →  nanoseconds @ 1.250 ns/CK)
   Read  : avg= 144.8 CK ( 180.9 ns)   min=39  max=163 CK
   Write : ---
===================================================================
```

### Reading the report

| Section | What to look for |
|---|---|
| **Bandwidth** | `Effective BW` vs single-channel peak — a well-pipelined sequential workload should reach >90% |
| **Data bus utilization** | `CAS × nBL / total_ticks` — direct measure of bus efficiency |
| **In-flight coverage** | Fraction of cycles with at least one outstanding transaction — low value means the host isn't keeping the pipe full |
| **Row Access** | High hit rate (>80%) = good locality; low hit rate = consider closed-page policy |
| **Commands** | `PRE count ≫ ACT count` indicates many conflicts; balance them means healthy scheduling |
| **Bank State** | High "Active %" and low "Idle %" = good utilisation; high "Precharging %" = too many conflicts |
| **Refresh overhead** | `REFab × nRFCab / total_ticks` — typically 5–7% for normal operation |
| **Queue depth** | Near-peak average depth with stall cycles means the host is faster than DRAM can service; increase `queue_depth` or add a channel |
| **Latency min** | Should equal `nRCD + nCL + nBL` for a perfect row hit |

---

## 12. Traffic Benchmark

```bash
./build/test_traffic
```

The benchmark runs 13 distinct access patterns against a 2-channel
LPDDR5-6400 device (512 transactions each) and reports bandwidth,
latency, row hit rate, refresh activity, and a visual bar chart.

### Scenarios

| # | Name | Pattern | Expected behaviour |
|---|---|---|---|
| 1 | `seq_read` | Sequential, stride=32 B | ~98% hit rate, near-peak BW |
| 2 | `seq_write` | Sequential writes | ~98% hit rate, near-peak BW |
| 3 | `rand_read` | Uniform random reads | 0% hits, many conflicts |
| 4 | `rand_write` | Uniform random writes | 0% hits, WR latency visible |
| 5 | `read90_write10` | 90% RD / 10% WR, random | tWTRS turnaround penalty |
| 6 | `write90_read10` | 10% RD / 90% WR, random | Long read queuing latency |
| 7 | `mixed_50_50` | 50/50, random | Balanced WTR penalty |
| 8 | `hotspot_80_20` | 80% in 5% of space | Pareto locality, moderate BW |
| 9 | `row_thrash` | 2 rows alternating, same bank | 100% conflicts, ~55% BW loss |
| 10 | `bank_local_read` | 2 banks only | ~99% hits, peak BW |
| 11 | `stride_1k` | 1 KB stride | ~60% hit rate |
| 12 | `stride_8k` | 8 KB stride | 0% hits, worst random BW |
| 13 | `writeback_hotspot` | 80% WR in 10% of space | Write-back cache flush model |

### Custom frequency demo

At the top of `test_traffic.cpp`, change:

```cpp
constexpr uint32_t kCustomTckPs = 0;      // 0 = LPDDR5-6400 default (1250 ps)
// to:
constexpr uint32_t kCustomTckPs = 1563;   // ~640 MHz
```

Rebuild and re-run. The header will show:

```
** Custom frequency override: tCK=1563 ps (640 MHz) **
```

All timing parameters, bandwidth calculations, and latency reports
automatically reflect the new clock period.

---

## 13. Running the Tests

```bash
# Run unit tests
./build/test_basic

# Run all tests via CTest
cd build && ctest --output-on-failure

# Run traffic benchmark
./build/test_traffic
```

Expected unit test output:
```
Results: 53 passed, 0 failed
```

The unit tests cover:
- Timing parameter correctness for all speed grades and densities
- Address map round-trip encode/decode
- Bank FSM state transitions and all timing guards (tRCD, tRAS, tRTP, tWR, tRP)
- Rank power state entry/exit with nXP / nXS enforcement
- End-to-end read/write latency (≥ nRCD + nCL + nBL for reads)
- Row hit / miss / conflict classification
- FAW (Four-Activate Window) enforcement

---

## 14. Integration Guide

### Linking against the library

```cmake
# In your project's CMakeLists.txt:
add_subdirectory(lpddr5-sim)                       # or use find_package / FetchContent
target_link_libraries(my_simulator PRIVATE lpddr5_sim)
```

### Minimal integration pattern

```cpp
#include "lpddr5/device.h"
using namespace lpddr5;

class MemorySystem {
    Lpddr5Device dram_;
    uint32_t     next_id_ = 1;
    uint64_t     tick_    = 0;

public:
    explicit MemorySystem(const DeviceConfig& cfg) : dram_(cfg) {}

    // Called by your CPU/GPU model when it generates a memory access.
    // Returns a token (req_id) to match the completion callback.
    uint32_t issue_read(uint64_t addr) {
        while (!dram_.read(addr, next_id_, tick_)) {
            advance();   // queue full — drain one cycle
        }
        return next_id_++;
    }

    // Advance simulation by one cycle; fires cb for any completed requests.
    void advance(CompletionCB cb = {}) {
        dram_.tick(tick_++, cb);
    }
};
```

### Multi-cycle injection

If your system issues bursts of requests, keep submitting until the queue
reports full, then tick once before retrying:

```cpp
for (uint32_t i = 0; i < total_requests; ++i) {
    Addr addr = generate_addr(i);
    bool accepted = false;
    while (!accepted) {
        accepted = dram.read(addr, next_id_, t);
        if (!accepted) dram.tick(t++, on_done);
    }
    issue_tick[next_id_++] = t;
}
// Drain remaining in-flight requests
while (!in_flight.empty())
    dram.tick(t++, on_done);
```

### Collecting statistics per phase

```cpp
dram.reset_stats();           // start of phase
run_phase(dram, ...);         // simulate traffic
dram.print_stats(0);          // end of phase — report
```

---

## 15. Timing Reference

Default cycle values for **LPDDR5-6400 / 8 Gb** (CK = 800 MHz, tCK = 1.25 ns):

| Parameter | CK cycles | nanoseconds | Description |
|---|---|---|---|
| `nCL` | 20 | 25.0 | CAS read latency |
| `nCWL` | 11 | 13.75 | CAS write latency |
| `nBL` | 4 | 5.0 | Burst length (BL16 / WCK:CK=4:1) |
| `nRCD` | 15 | 18.75 | ACT to first CAS |
| `nRAS` | 34 | 42.5 | Min row active time |
| `nRPpb` | 15 | 18.75 | PRE per-bank to ACT |
| `nRPab` | 17 | 21.25 | PREA all-bank to ACT |
| `nWR` | 28 | 35.0 | Write recovery |
| `nRTP` | 4 | 5.0 | Read to precharge |
| `nCCD` | 4 | 5.0 | CAS-to-CAS same BG |
| `nCCD_S` | 4 | 5.0 | CAS-to-CAS diff BG |
| `nRRD` | 4 | 5.0 | ACT-to-ACT diff BG |
| `nRRD_L` | 6 | 7.5 | ACT-to-ACT same BG |
| `nWTRS` | 5 | 6.25 | WR to RD diff BG |
| `nWTRL` | 10 | 12.5 | WR to RD same BG |
| `nFAW` | 16 | 20.0 | Four-activate window |
| `nRFCab` | 168 | 210.0 | All-bank refresh time |
| `nRFCpb` | 96 | 120.0 | Per-bank refresh time |
| `nPBR2ACT` | 7 | 8.75 | REFpb to next ACT |
| `nREFI` | 3125 | 3906.25 | Refresh interval |
| `nCKE` | 5 | 6.25 | Min CKE pulse width |
| `nXP` | 7 | 8.75 | Power-down exit |
| `nXS` | 178 | 222.5 | Self-refresh exit (`nRFCab + 10`) |

### Derived minimum latencies

| Operation | Formula | CK cycles | nanoseconds |
|---|---|---|---|
| Read (row hit) | nCL + nBL | 24 | 30.0 |
| Read (row miss) | nRCD + nCL + nBL | 39 | 48.75 |
| Write (row hit) | nCWL + nBL | 15 | 18.75 |
| Write (row miss) | nRCD + nCWL + nBL | 30 | 37.5 |
| Read with conflict | nRPpb + nRCD + nCL + nBL | 54 | 67.5 |

> These are the absolute minimum latencies measured from request enqueue
> (assuming the bank is already in the correct initial state and no
> rank-level timing constraints are active).

### Bandwidth ceiling

Single-channel peak bandwidth (nCCD-limited, 32 B per CAS):

```
BW_peak = 32 B × CK_freq / nCCD
        = 32 × 800 MHz / 4
        = 6.4 GB/s per channel
        = 12.8 GB/s dual-channel
```

---

*Reference: JEDEC JESD209-5C — Low Power Double Data Rate 5 (LPDDR5)*
