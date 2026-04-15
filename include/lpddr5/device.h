#pragma once
#include "types.h"
#include "timing.h"
#include "address_map.h"
#include "channel.h"
#include <memory>
#include <vector>
#include <cstdint>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// DeviceConfig — top-level configuration for an LPDDR5 device
// ---------------------------------------------------------------------------
struct DeviceConfig {
    SpeedGrade       speed_grade    = SpeedGrade::LPDDR5_6400;
    DieDensity       density        = DieDensity::Gb8;
    uint8_t          num_channels   = 2;
    uint8_t          ranks_per_ch   = 1;
    uint8_t          bank_groups    = 4;
    uint8_t          banks_per_bg   = 4;
    RefreshMode      refresh_mode   = RefreshMode::AllBank;
    SchedulerPolicy  sched_policy   = SchedulerPolicy::OpenPage;
    InterleavingPolicy addr_policy  = InterleavingPolicy::RoRaBgBaCoCh;
    uint32_t         queue_depth    = 32;

    // Optional frequency override: set tCK_ps here to rescale all timing
    // parameters from the speed-grade default (0 = use grade default).
    // e.g. 1563 ps → ~640 MHz;  1111 ps → ~900 MHz;  1042 ps → ~960 MHz
    uint32_t         custom_tCK_ps  = 0;

    // Custom address mapping (used when addr_policy == InterleavingPolicy::Custom)
    CustomBitSpec    custom_bits;

    // Optional bank address XOR hash (applied on top of any addr_policy)
    BankHashConfig   bank_hash;

    // Convenience: 8 Gb per die, 2 channels (total ~2 GB device)
    static DeviceConfig lpddr5_8gb_2ch() {
        return {};  // defaults match this configuration
    }
};

// ---------------------------------------------------------------------------
// Lpddr5Device — top-level simulation object
//
// Usage:
//   DeviceConfig cfg;
//   Lpddr5Device dram(cfg);
//
//   uint64_t cycle = 0;
//   dram.read(addr, req_id, cycle);
//
//   while (running) {
//       dram.tick(cycle++, [](const CompletionEvent& e) {
//           printf("req %u done at tick %lu\n", e.req_id, e.complete_tick);
//       });
//   }
// ---------------------------------------------------------------------------
class Lpddr5Device {
public:
    explicit Lpddr5Device(const DeviceConfig& cfg);
    ~Lpddr5Device() = default;

    // Non-copyable
    Lpddr5Device(const Lpddr5Device&)            = delete;
    Lpddr5Device& operator=(const Lpddr5Device&) = delete;

    // -----------------------------------------------------------------
    // Main simulation loop entry point.
    // Call once per CK cycle. Drives all internal state machines.
    // completion_cb is invoked for every transaction completed this tick.
    // -----------------------------------------------------------------
    void tick(Tick current_tick, CompletionCB completion_cb = {});

    // -----------------------------------------------------------------
    // Transaction submission (non-blocking).
    // Returns true if accepted, false if the channel queue is full.
    // byte_addr is a flat physical byte address; the device decodes the
    // channel automatically via the configured address map.
    // -----------------------------------------------------------------
    bool read (Addr byte_addr, uint32_t req_id, Tick current_tick);
    bool write(Addr byte_addr, uint32_t req_id, Tick current_tick);

    // -----------------------------------------------------------------
    // Power-state control (must be called between transactions).
    // Returns false if the rank is busy or the transition is illegal.
    // -----------------------------------------------------------------
    bool power_down_enter  (uint8_t channel, uint8_t rank, Tick current_tick);
    bool power_down_exit   (uint8_t channel, uint8_t rank, Tick current_tick);
    bool self_refresh_enter(uint8_t channel, uint8_t rank, Tick current_tick);
    bool self_refresh_exit (uint8_t channel, uint8_t rank, Tick current_tick);

    // -----------------------------------------------------------------
    // Statistics
    // -----------------------------------------------------------------
    const ChannelStats& stats(uint8_t channel) const;
    void reset_stats();

    // Print a detailed per-channel statistics report to stdout.
    // Call after a simulation run to see BW, utilization, bank-state
    // breakdown, refresh overhead, queue depth, and latency.
    void print_stats(uint8_t channel) const;

    // -----------------------------------------------------------------
    // Accessors
    // -----------------------------------------------------------------
    const DeviceConfig&  config()  const { return cfg_; }
    const TimingParams&  timing()  const { return tp_; }
    const AddressMap&    addrmap() const { return *amap_; }

    // Direct channel access — for controller look-ahead scheduling.
    const Channel& channel_ref(uint8_t ch) const { return *channels_.at(ch); }

    uint64_t capacity_bytes() const;

private:
    DeviceConfig                         cfg_;
    TimingParams                         tp_;
    std::unique_ptr<AddressMap>          amap_;
    std::vector<std::unique_ptr<Channel>> channels_;
};

} // namespace lpddr5
