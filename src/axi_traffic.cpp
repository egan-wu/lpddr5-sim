#include "lpddr5/axi_traffic.h"
#include <fstream>
#include <sstream>
#include <cctype>
#include <cstring>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------
namespace {

// Trim leading/trailing whitespace from a string.
static std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return {};
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

// Returns true if the string looks like a binary bitmap ("0" and "1" only).
static bool is_bitmap(const std::string& s) {
    if (s.empty()) return false;
    for (char c : s)
        if (c != '0' && c != '1') return false;
    return true;
}

} // anonymous namespace

// ---------------------------------------------------------------------------
// parse_axi_log
// ---------------------------------------------------------------------------
ParseResult parse_axi_log(const std::string& filename) {
    std::ifstream f(filename);
    if (!f.is_open())
        throw std::runtime_error("Cannot open AXI traffic log: " + filename);

    ParseResult result;
    std::string line;

    // When we are mid-way through reading AWs strobe lines, this points to
    // the transaction being filled.
    AxiTransaction* pending_aws = nullptr;
    uint32_t        strobes_remaining = 0;

    auto flush_pending = [&]() {
        pending_aws      = nullptr;
        strobes_remaining = 0;
    };

    while (std::getline(f, line)) {
        ++result.lines_parsed;
        std::string s = trim(line);
        if (s.empty() || s[0] == '#') {
            // Empty or comment — if we were collecting strobes, it's an error.
            if (strobes_remaining > 0) {
                ++result.parse_errors;
                flush_pending();
            }
            continue;
        }

        // ── Strobe collection mode ────────────────────────────────────────
        if (strobes_remaining > 0) {
            if (!is_bitmap(s)) {
                // Expected a bitmap line but got something else.
                ++result.parse_errors;
                flush_pending();
                // Fall through to re-parse this line as a command.
            } else {
                pending_aws->strobes.push_back(s);
                --strobes_remaining;
                if (strobes_remaining == 0)
                    flush_pending();
                continue;
            }
        }

        // ── Parse a command line ──────────────────────────────────────────
        // Expected token 0: "ARx", "AWx", "AWs"
        std::istringstream ss(s);
        std::string cmd;
        ss >> cmd;
        if (ss.fail()) { ++result.parse_errors; continue; }

        AxiTxnType type;
        if      (cmd == "ARx") type = AxiTxnType::AR;
        else if (cmd == "AWx") type = AxiTxnType::AW;
        else if (cmd == "AWs") type = AxiTxnType::AWS;
        else {
            // Unknown command — skip.
            ++result.parse_errors;
            continue;
        }

        // Token 1: address (hex, with 0x prefix)
        std::string addr_str;
        ss >> addr_str;
        if (ss.fail()) { ++result.parse_errors; continue; }

        uint64_t addr = 0;
        try {
            addr = std::stoull(addr_str, nullptr, 16);
        } catch (...) {
            ++result.parse_errors;
            continue;
        }

        // Token 2: axi_size (decimal, 0–6)
        uint32_t axi_size_raw = 0;
        ss >> axi_size_raw;
        if (ss.fail() || axi_size_raw > 6) {
            ++result.parse_errors;
            continue;
        }

        // Token 3: axi_len (decimal, 0–255, zero-based)
        uint32_t axi_len_raw = 0;
        ss >> axi_len_raw;
        if (ss.fail() || axi_len_raw > 255) {
            ++result.parse_errors;
            continue;
        }

        // Build the transaction
        AxiTransaction txn;
        txn.type     = type;
        txn.addr     = addr;
        txn.axi_size = static_cast<uint8_t>(axi_size_raw);
        txn.axi_len  = static_cast<uint16_t>(axi_len_raw);

        result.txns.push_back(std::move(txn));

        // If AWs, arm strobe collection for the next (axi_len+1) lines.
        if (type == AxiTxnType::AWS) {
            pending_aws       = &result.txns.back();
            strobes_remaining = axi_len_raw + 1;
        }
    }

    // File ended while still expecting strobe lines.
    if (strobes_remaining > 0)
        ++result.parse_errors;

    return result;
}

} // namespace lpddr5
