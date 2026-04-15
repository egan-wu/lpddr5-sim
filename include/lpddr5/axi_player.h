#pragma once
#include "device.h"
#include "axi_traffic.h"
#include "controller.h"
#include <cstdint>
#include <memory>
#include <vector>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// One DRAM-level request derived from an AXI transaction.
// ---------------------------------------------------------------------------
struct DramRequest {
    uint64_t dram_addr;   // 32-byte aligned DRAM address
    bool     is_write;
    uint32_t axi_txn_idx;
};

// ---------------------------------------------------------------------------
// Statistics collected during playback
// ---------------------------------------------------------------------------
struct PlaybackStats {
    // AXI-level counts
    uint64_t axi_read_txns         = 0;
    uint64_t axi_fullwrite_txns    = 0;
    uint64_t axi_strobewrite_txns  = 0;

    // AXI-level byte counts
    uint64_t axi_read_bytes        = 0;
    uint64_t axi_write_bytes       = 0;
    uint64_t axi_strobe_bytes      = 0;

    // DRAM-level counts (after 32B granule expansion)
    uint64_t dram_read_requests    = 0;
    uint64_t dram_write_requests   = 0;

    // Simulation
    uint64_t total_cycles          = 0;
    uint64_t stall_cycles          = 0;
};

// ---------------------------------------------------------------------------
// AXI traffic player
//
// Two modes:
//   Direct mode  (no controller): AxiPlayer(device)
//     Expands AXI txns to 32B DRAM requests and injects directly.
//     Original behaviour — no extra scheduling features.
//
//   Controller mode: AxiPlayer(device, ctrl_cfg)
//     Routes through DramController for separate RD/WR queues, coalescing,
//     OOO completion, QoS, and page-hit priority.
// ---------------------------------------------------------------------------
class AxiPlayer {
public:
    static constexpr uint32_t kDramGranule = 32;

    // Direct mode (no controller)
    explicit AxiPlayer(Lpddr5Device& device);

    // Controller mode
    AxiPlayer(Lpddr5Device& device, const ControllerConfig& ctrl_cfg);

    // Run the full transaction list.
    PlaybackStats run(const std::vector<AxiTransaction>& txns);

    // Access controller stats after run() (nullptr if in direct mode)
    const ControllerStats* ctrl_stats() const;

    // Expanded DRAM request list (populated after run() in direct mode only)
    const std::vector<DramRequest>& dram_requests() const { return dram_reqs_; }

private:
    Lpddr5Device&                  dram_;
    std::unique_ptr<DramController> ctrl_;   // null in direct mode
    std::vector<DramRequest>        dram_reqs_;

    // Direct-mode run
    PlaybackStats run_direct  (const std::vector<AxiTransaction>& txns);
    // Controller-mode run
    PlaybackStats run_ctrl    (const std::vector<AxiTransaction>& txns);

    void expand(const std::vector<AxiTransaction>& txns);

    static void gather_axi_stats(const std::vector<AxiTransaction>& txns,
                                  PlaybackStats& ps);
};

} // namespace lpddr5
