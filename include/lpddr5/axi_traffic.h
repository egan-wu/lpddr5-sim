#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include <stdexcept>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// AXI transaction types
// ---------------------------------------------------------------------------
enum class AxiTxnType : uint8_t {
    AR,   // read
    AW,   // full write (no strobe)
    AWS,  // strobe write
};

// ---------------------------------------------------------------------------
// A single AXI transaction parsed from the traffic log.
//
// Format:
//   ARx  <addr_hex> <axi_size> <axi_len>
//   AWx  <addr_hex> <axi_size> <axi_len>
//   AWs  <addr_hex> <axi_size> <axi_len>
//   <strobe_bitmap_beat_0>          ← only for AWs
//   <strobe_bitmap_beat_1>
//   ...  (axi_len+1 lines total)
//
// axi_size : encoded as log2(bytes) per AXI spec  (0→1B … 6→64B)
// axi_len  : zero-based  → num_beats = axi_len + 1
// strobes  : binary string of width (1 << axi_size), one per beat
// ---------------------------------------------------------------------------
struct AxiTransaction {
    AxiTxnType           type;
    uint64_t             addr;
    uint8_t              axi_size;   // 0–6  (encoded)
    uint16_t             axi_len;    // 0–255 zero-based

    // For AWS only: axi_len+1 entries, each a binary string of
    // length (1 << axi_size).  Bit index 0 = byte 0 of the beat.
    std::vector<std::string> strobes;

    // --- Derived helpers ---

    uint32_t beat_bytes()  const { return 1u << axi_size; }
    uint32_t num_beats()   const { return static_cast<uint32_t>(axi_len) + 1; }
    uint64_t total_bytes() const { return static_cast<uint64_t>(beat_bytes()) * num_beats(); }
    bool     is_write()    const { return type == AxiTxnType::AW || type == AxiTxnType::AWS; }

    // Count how many bytes are actually enabled across all strobes.
    // For AR / AW (no strobe) this equals total_bytes().
    uint64_t strobe_byte_count() const {
        if (type != AxiTxnType::AWS) return total_bytes();
        uint64_t n = 0;
        for (const auto& s : strobes)
            for (char c : s)
                if (c == '1') ++n;
        return n;
    }
};

// ---------------------------------------------------------------------------
// Parse result
// ---------------------------------------------------------------------------
struct ParseResult {
    std::vector<AxiTransaction> txns;
    uint64_t lines_parsed  = 0;
    uint64_t parse_errors  = 0;    // lines skipped due to format errors
};

// ---------------------------------------------------------------------------
// Parse a traffic log file.
// Throws std::runtime_error if the file cannot be opened.
// Malformed lines are counted in parse_errors and skipped.
// ---------------------------------------------------------------------------
ParseResult parse_axi_log(const std::string& filename);

} // namespace lpddr5
