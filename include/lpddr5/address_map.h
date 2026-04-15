#pragma once
#include "types.h"
#include <cstdint>
#include <string>
#include <vector>
#include <stdexcept>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// BitField — contiguous bit range descriptor (internal use)
// ---------------------------------------------------------------------------
struct BitField {
    uint8_t offset;
    uint8_t width;
};

inline uint64_t bf_extract(uint64_t val, BitField f) {
    return (val >> f.offset) & ((1ULL << f.width) - 1);
}
inline uint64_t bf_insert(uint64_t val, BitField f, uint64_t field_val) {
    uint64_t mask = ((1ULL << f.width) - 1) << f.offset;
    return (val & ~mask) | ((field_val << f.offset) & mask);
}

// ---------------------------------------------------------------------------
// InterleavingPolicy
// ---------------------------------------------------------------------------
enum class InterleavingPolicy {
    // Row | Rank | BG | Bank | Col | Channel — maximizes bank-level parallelism
    RoRaBgBaCoCh,
    // Row | Col | BG | Bank | Rank | Channel — cache-line-friendly sequential
    RoCoBgBaRaCh,
    // User-defined bit-per-dimension assignment (see CustomBitSpec below)
    Custom,
};

// ---------------------------------------------------------------------------
// CustomBitSpec — arbitrary bit assignment for the Custom policy.
//
// Each field holds the flat address bit indices (post-sub-burst-shift) that
// map to that DRAM dimension, ordered LSB-first.
//
// Example — equivalent to RoRaBgBaCoCh (2ch/1rank/4BG/4bank/64col/32k-row):
//   ch   = {0}
//   col  = {1,2,3,4,5,6}
//   bank = {7,8}
//   bg   = {9,10}
//   rank = {11}
//   row  = {12,13,14,15,16,17,18,19,20,21,22,23,24,25,26}
//
// CLI string format (parsed by parse_custom_bit_spec()):
//   "ch=0 col=1-6 bank=7-8 bg=9-10 rank=11 row=12-26"
//
//   Each token is  dim=spec  where spec is one of:
//     N        single bit
//     lo-hi    contiguous range [lo, hi] inclusive
//   Multiple ranges for the same dim are not supported (keep it simple).
// ---------------------------------------------------------------------------
struct CustomBitSpec {
    std::vector<uint8_t> ch;
    std::vector<uint8_t> rank;
    std::vector<uint8_t> bg;
    std::vector<uint8_t> bank;
    std::vector<uint8_t> col;
    std::vector<uint8_t> row;

    // Parse from a string such as "ch=0 col=1-6 bank=7-8 bg=9-10 rank=11 row=12-26".
    // Throws std::invalid_argument on syntax errors.
    static CustomBitSpec parse(const std::string& s);

    // Validate that bit widths are consistent with the given topology counts.
    // Returns an empty string on success, or an error message.
    std::string validate(uint8_t num_ch, uint8_t num_ranks,
                         uint8_t num_bgs, uint8_t banks_per_bg,
                         uint8_t col_bits, uint8_t row_bits) const;

    // Reconstruct a human-readable summary string.
    std::string to_string() const;
};

// ---------------------------------------------------------------------------
// BankHashConfig — XOR-folding bank address hash.
//
// After address decode, each bank-group/bank bit is XOR-ed with selected
// row bits.  Because XOR is self-inverse, the same operation is used to
// encode back.
//
// bg_xor[i]   = list of row-field bit indices to XOR into bank-group bit i
// bank_xor[i] = list of row-field bit indices to XOR into bank bit i
//
// "row-field bit 0" means the LSB of the decoded row address (not the raw
// flat-address bit), so the hash is independent of the address map layout.
//
// CLI string format (parsed by BankHashConfig::parse()):
//   "bg0=r0,r2,r4 bg1=r1,r3 bank0=r0,r1 bank1=r2,r3"
//
//   bgN=rA,rB,...    → XOR row bits A,B,... into BG bit N
//   bankN=rA,rB,...  → XOR row bits A,B,... into bank bit N
// ---------------------------------------------------------------------------
struct BankHashConfig {
    bool enable = false;

    // Outer index = BG/bank bit position; inner = row bit indices to XOR in.
    std::vector<std::vector<uint8_t>> bg_xor;    // size = num_bg_bits
    std::vector<std::vector<uint8_t>> bank_xor;  // size = num_bank_bits

    // Returns a config with no XOR terms (hash disabled).
    static BankHashConfig none() { return {}; }

    // Returns the recommended default XOR hash for 4BG × 4bank (2-bit each):
    //   BG[0]   ^= Row[0] ^ Row[2] ^ Row[4]
    //   BG[1]   ^= Row[1] ^ Row[3]
    //   Bank[0] ^= Row[0] ^ Row[1]
    //   Bank[1] ^= Row[2] ^ Row[3]
    static BankHashConfig default_xor();

    // Parse from a CLI string. Throws std::invalid_argument on syntax errors.
    static BankHashConfig parse(const std::string& s);

    std::string to_string() const;
};

// ---------------------------------------------------------------------------
// AddressMapConfig
// ---------------------------------------------------------------------------
struct AddressMapConfig {
    InterleavingPolicy policy          = InterleavingPolicy::RoRaBgBaCoCh;
    uint8_t  num_channels              = 2;
    uint8_t  num_ranks                 = 1;
    uint8_t  num_bank_groups           = 4;
    uint8_t  banks_per_bg              = 4;
    uint8_t  col_bits                  = 6;   // 64 column addresses
    uint8_t  row_bits                  = 15;  // 32 768 rows
    uint8_t  bus_width_bytes           = 2;   // x16
    uint8_t  burst_len                 = 16;  // BL16

    // Populated when policy == Custom:
    CustomBitSpec  custom_bits;

    // Optional bank address hash (applied on top of any policy):
    BankHashConfig bank_hash;
};

// ---------------------------------------------------------------------------
// AddressMap
// ---------------------------------------------------------------------------
class AddressMap {
public:
    explicit AddressMap(const AddressMapConfig& cfg);

    PhysAddr decode(Addr addr) const;
    Addr     encode(const PhysAddr& p) const;

    // Minimum addressable granule (one CAS command) in bytes
    uint32_t burst_granule() const {
        return cfg_.bus_width_bytes * cfg_.burst_len;
    }

    const AddressMapConfig& config() const { return cfg_; }

private:
    AddressMapConfig cfg_;

    // Standard-policy fields (used when policy != Custom)
    BitField f_ch_, f_rank_, f_bg_, f_bank_, f_col_, f_row_;

    uint8_t  sub_burst_bits_;  // log2(burst_granule)

    void build_fields();

    // Helpers for Custom policy
    static uint64_t extract_bits(uint64_t val,
                                  const std::vector<uint8_t>& bits);
    static uint64_t insert_bits (uint64_t val,
                                  const std::vector<uint8_t>& bits,
                                  uint64_t field_val);

    // Apply / unapply XOR bank hash (XOR is self-inverse)
    void apply_bank_hash  (PhysAddr& p) const;
};

} // namespace lpddr5
