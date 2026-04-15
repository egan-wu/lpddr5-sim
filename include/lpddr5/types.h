#pragma once
#include <cstdint>
#include <functional>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// Fundamental types
// ---------------------------------------------------------------------------
using Tick    = uint64_t;   // CK cycles since simulation start
using Addr    = uint64_t;   // flat byte address

// Physical address components (decoded from flat byte address)
struct PhysAddr {
    uint8_t  channel    = 0;
    uint8_t  rank       = 0;
    uint8_t  bank_group = 0;
    uint8_t  bank       = 0;
    uint32_t row        = 0;
    uint16_t col        = 0;
};

// Commands the scheduler issues internally to BankFSM / Rank
enum class CmdType : uint8_t {
    ACT,        // Activate row
    PRE,        // Precharge (close row)
    PREA,       // Precharge all banks in rank
    RD,         // Read (no auto-precharge)
    WR,         // Write (no auto-precharge)
    RDA,        // Read with auto-precharge
    WRA,        // Write with auto-precharge
    REFab,      // All-bank refresh
    REFpb,      // Per-bank refresh
    PDE,        // Power-down entry
    PDX,        // Power-down exit
    SRE,        // Self-refresh entry
    SRX,        // Self-refresh exit
    NOP,        // No operation
};

// Result of a completion notification
struct CompletionEvent {
    uint32_t req_id;
    Tick     complete_tick;   // tick of last data beat
    bool     is_write;
};

// Completion callback type — invoked by Channel::tick() when a CAS finishes
using CompletionCB = std::function<void(const CompletionEvent&)>;

} // namespace lpddr5
