#include "lpddr5/address_map.h"
#include <sstream>
#include <algorithm>
#include <stdexcept>
#include <cassert>

namespace lpddr5 {

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------
static uint8_t log2_ceil(uint32_t v) {
    if (v <= 1) return 0;
    uint8_t bits = 0;
    v--;
    while (v) { v >>= 1; bits++; }
    return bits;
}

// ============================================================================
// CustomBitSpec
// ============================================================================

CustomBitSpec CustomBitSpec::parse(const std::string& s) {
    CustomBitSpec spec;
    std::istringstream ss(s);
    std::string token;

    while (ss >> token) {
        // Split at '='
        auto eq = token.find('=');
        if (eq == std::string::npos)
            throw std::invalid_argument("Custom addr-map token missing '=': " + token);

        std::string dim  = token.substr(0, eq);
        std::string spec_str = token.substr(eq + 1);

        // Parse bit spec: either "N" or "lo-hi"
        std::vector<uint8_t> bits;
        auto dash = spec_str.find('-');
        if (dash == std::string::npos) {
            // Single bit
            bits.push_back(static_cast<uint8_t>(std::stoul(spec_str)));
        } else {
            uint8_t lo = static_cast<uint8_t>(std::stoul(spec_str.substr(0, dash)));
            uint8_t hi = static_cast<uint8_t>(std::stoul(spec_str.substr(dash + 1)));
            if (lo > hi)
                throw std::invalid_argument("addr-map range lo>hi in: " + token);
            for (uint8_t b = lo; b <= hi; ++b) bits.push_back(b);
        }

        if      (dim == "ch"   || dim == "channel") spec.ch   = bits;
        else if (dim == "rank")                     spec.rank = bits;
        else if (dim == "bg"   || dim == "bankgroup") spec.bg  = bits;
        else if (dim == "bank")                     spec.bank = bits;
        else if (dim == "col"  || dim == "column")  spec.col  = bits;
        else if (dim == "row")                      spec.row  = bits;
        else
            throw std::invalid_argument("Unknown addr-map dimension: " + dim);
    }
    return spec;
}

std::string CustomBitSpec::validate(uint8_t num_ch, uint8_t num_ranks,
                                     uint8_t num_bgs, uint8_t banks_per_bg,
                                     uint8_t col_bits_needed,
                                     uint8_t row_bits_needed) const {
    auto check = [](const std::vector<uint8_t>& bits, uint8_t needed,
                    const char* name) -> std::string {
        if (bits.size() < needed)
            return std::string("addr-map: '") + name + "' needs " +
                   std::to_string(needed) + " bits, got " +
                   std::to_string(bits.size());
        return {};
    };

    std::string err;
    if ((err = check(ch,   log2_ceil(num_ch),       "ch"))  .size()) return err;
    if ((err = check(rank, log2_ceil(num_ranks),    "rank")).size()) return err;
    if ((err = check(bg,   log2_ceil(num_bgs),      "bg"))  .size()) return err;
    if ((err = check(bank, log2_ceil(banks_per_bg), "bank")).size()) return err;
    if ((err = check(col,  col_bits_needed,         "col")) .size()) return err;
    if ((err = check(row,  row_bits_needed,         "row")) .size()) return err;
    return {};
}

std::string CustomBitSpec::to_string() const {
    auto dim_str = [](const std::string& name, const std::vector<uint8_t>& bits) {
        if (bits.empty()) return std::string();
        std::string s = name + "=";
        // Try to represent as contiguous range
        bool contiguous = true;
        for (size_t i = 1; i < bits.size(); ++i)
            if (bits[i] != bits[i-1] + 1) { contiguous = false; break; }
        if (contiguous && bits.size() > 1) {
            s += std::to_string(bits.front()) + "-" + std::to_string(bits.back());
        } else {
            for (size_t i = 0; i < bits.size(); ++i) {
                if (i) s += ",";
                s += std::to_string(bits[i]);
            }
        }
        return s;
    };
    std::string r;
    auto app = [&](const std::string& s){ if (!s.empty()) { if (!r.empty()) r+=' '; r+=s; } };
    app(dim_str("ch",   ch));
    app(dim_str("col",  col));
    app(dim_str("bank", bank));
    app(dim_str("bg",   bg));
    app(dim_str("rank", rank));
    app(dim_str("row",  row));
    return r;
}

// ============================================================================
// BankHashConfig
// ============================================================================

BankHashConfig BankHashConfig::default_xor() {
    BankHashConfig h;
    h.enable = true;
    // For 4 BG × 4 bank (2 bits each):
    //   BG[0]   ^= Row[0] ^ Row[2] ^ Row[4]
    //   BG[1]   ^= Row[1] ^ Row[3]
    //   Bank[0] ^= Row[0] ^ Row[1]
    //   Bank[1] ^= Row[2] ^ Row[3]
    h.bg_xor   = { {0, 2, 4}, {1, 3} };
    h.bank_xor = { {0, 1},    {2, 3} };
    return h;
}

BankHashConfig BankHashConfig::parse(const std::string& s) {
    BankHashConfig h;
    h.enable = true;

    std::istringstream ss(s);
    std::string token;

    while (ss >> token) {
        auto eq = token.find('=');
        if (eq == std::string::npos)
            throw std::invalid_argument("bank-hash token missing '=': " + token);

        std::string lhs = token.substr(0, eq);
        std::string rhs = token.substr(eq + 1);

        // Determine which bit of which dimension
        bool is_bg   = (lhs.substr(0, 2) == "bg");
        bool is_bank = (lhs.substr(0, 4) == "bank");
        if (!is_bg && !is_bank)
            throw std::invalid_argument("bank-hash: unknown field '" + lhs +
                                        "' (expect bgN or bankN)");

        size_t idx = static_cast<size_t>(
            std::stoul(lhs.substr(is_bg ? 2 : 4)));

        // Parse comma-separated row bit indices (rN format)
        std::vector<uint8_t> row_bits;
        std::istringstream rs(rhs);
        std::string rbstr;
        while (std::getline(rs, rbstr, ',')) {
            if (rbstr.empty()) continue;
            if (rbstr[0] == 'r' || rbstr[0] == 'R')
                rbstr = rbstr.substr(1);
            row_bits.push_back(static_cast<uint8_t>(std::stoul(rbstr)));
        }

        auto& vec = is_bg ? h.bg_xor : h.bank_xor;
        if (idx >= vec.size()) vec.resize(idx + 1);
        vec[idx] = std::move(row_bits);
    }
    return h;
}

std::string BankHashConfig::to_string() const {
    if (!enable) return "(disabled)";
    std::string r;
    for (size_t i = 0; i < bg_xor.size(); ++i) {
        if (!r.empty()) r += ' ';
        r += "bg" + std::to_string(i) + "=";
        for (size_t j = 0; j < bg_xor[i].size(); ++j) {
            if (j) r += ',';
            r += 'r' + std::to_string(bg_xor[i][j]);
        }
    }
    for (size_t i = 0; i < bank_xor.size(); ++i) {
        if (!r.empty()) r += ' ';
        r += "bank" + std::to_string(i) + "=";
        for (size_t j = 0; j < bank_xor[i].size(); ++j) {
            if (j) r += ',';
            r += 'r' + std::to_string(bank_xor[i][j]);
        }
    }
    return r;
}

// ============================================================================
// AddressMap — constructor
// ============================================================================

AddressMap::AddressMap(const AddressMapConfig& cfg) : cfg_(cfg) {
    if (cfg_.policy == InterleavingPolicy::Custom) {
        // Validate the custom spec
        sub_burst_bits_ = log2_ceil(cfg_.bus_width_bytes * cfg_.burst_len);
        std::string err = cfg_.custom_bits.validate(
            cfg_.num_channels, cfg_.num_ranks,
            cfg_.num_bank_groups, cfg_.banks_per_bg,
            cfg_.col_bits, cfg_.row_bits);
        if (!err.empty())
            throw std::invalid_argument(err);
        // f_*_ fields unused in Custom mode — zero-init is fine
    } else {
        build_fields();
    }
}

// ============================================================================
// AddressMap — build_fields (standard policies)
// ============================================================================

void AddressMap::build_fields() {
    sub_burst_bits_ = log2_ceil(cfg_.bus_width_bytes * cfg_.burst_len);

    uint8_t ch_bits   = log2_ceil(cfg_.num_channels);
    uint8_t rank_bits = log2_ceil(cfg_.num_ranks);
    uint8_t bg_bits   = log2_ceil(cfg_.num_bank_groups);
    uint8_t bank_bits = log2_ceil(cfg_.banks_per_bg);
    uint8_t col_bits  = cfg_.col_bits;
    uint8_t row_bits  = cfg_.row_bits;

    uint8_t off = 0;

    switch (cfg_.policy) {
    case InterleavingPolicy::RoRaBgBaCoCh:
        f_ch_   = { off, ch_bits };   off += ch_bits;
        f_col_  = { off, col_bits };  off += col_bits;
        f_bank_ = { off, bank_bits }; off += bank_bits;
        f_bg_   = { off, bg_bits };   off += bg_bits;
        f_rank_ = { off, rank_bits }; off += rank_bits;
        f_row_  = { off, row_bits };
        break;

    case InterleavingPolicy::RoCoBgBaRaCh:
        f_ch_   = { off, ch_bits };   off += ch_bits;
        f_rank_ = { off, rank_bits }; off += rank_bits;
        f_bank_ = { off, bank_bits }; off += bank_bits;
        f_bg_   = { off, bg_bits };   off += bg_bits;
        f_col_  = { off, col_bits };  off += col_bits;
        f_row_  = { off, row_bits };
        break;

    default:
        throw std::invalid_argument("unsupported interleaving policy");
    }
}

// ============================================================================
// Custom policy bit helpers
// ============================================================================

uint64_t AddressMap::extract_bits(uint64_t val,
                                   const std::vector<uint8_t>& bits) {
    uint64_t result = 0;
    for (size_t i = 0; i < bits.size(); ++i)
        result |= ((val >> bits[i]) & 1ULL) << i;
    return result;
}

uint64_t AddressMap::insert_bits(uint64_t val,
                                  const std::vector<uint8_t>& bits,
                                  uint64_t field_val) {
    for (size_t i = 0; i < bits.size(); ++i) {
        uint64_t bit = (field_val >> i) & 1ULL;
        val = (val & ~(1ULL << bits[i])) | (bit << bits[i]);
    }
    return val;
}

// ============================================================================
// Bank hash — XOR is self-inverse, so apply == unapply
// ============================================================================

void AddressMap::apply_bank_hash(PhysAddr& p) const {
    const auto& h = cfg_.bank_hash;
    if (!h.enable) return;

    // XOR selected row bits into each BG bit
    for (size_t i = 0; i < h.bg_xor.size(); ++i) {
        uint8_t xor_bit = 0;
        for (uint8_t rb : h.bg_xor[i])
            xor_bit ^= static_cast<uint8_t>((p.row >> rb) & 1u);
        p.bank_group ^= (xor_bit << i);
    }

    // XOR selected row bits into each bank bit
    for (size_t i = 0; i < h.bank_xor.size(); ++i) {
        uint8_t xor_bit = 0;
        for (uint8_t rb : h.bank_xor[i])
            xor_bit ^= static_cast<uint8_t>((p.row >> rb) & 1u);
        p.bank ^= (xor_bit << i);
    }
}

// ============================================================================
// decode / encode
// ============================================================================

PhysAddr AddressMap::decode(Addr addr) const {
    Addr a = addr >> sub_burst_bits_;
    PhysAddr p;

    if (cfg_.policy == InterleavingPolicy::Custom) {
        const auto& cb = cfg_.custom_bits;
        p.channel    = static_cast<uint8_t> (extract_bits(a, cb.ch));
        p.rank       = static_cast<uint8_t> (extract_bits(a, cb.rank));
        p.bank_group = static_cast<uint8_t> (extract_bits(a, cb.bg));
        p.bank       = static_cast<uint8_t> (extract_bits(a, cb.bank));
        p.col        = static_cast<uint16_t>(extract_bits(a, cb.col));
        p.row        = static_cast<uint32_t>(extract_bits(a, cb.row));
    } else {
        p.channel    = static_cast<uint8_t> (bf_extract(a, f_ch_));
        p.rank       = static_cast<uint8_t> (bf_extract(a, f_rank_));
        p.bank_group = static_cast<uint8_t> (bf_extract(a, f_bg_));
        p.bank       = static_cast<uint8_t> (bf_extract(a, f_bank_));
        p.col        = static_cast<uint16_t>(bf_extract(a, f_col_));
        p.row        = static_cast<uint32_t>(bf_extract(a, f_row_));
    }

    apply_bank_hash(p);
    return p;
}

Addr AddressMap::encode(const PhysAddr& p) const {
    // Undo the bank hash first (XOR is self-inverse)
    PhysAddr q = p;
    apply_bank_hash(q);

    Addr a = 0;
    if (cfg_.policy == InterleavingPolicy::Custom) {
        const auto& cb = cfg_.custom_bits;
        a = insert_bits(a, cb.ch,   q.channel);
        a = insert_bits(a, cb.rank, q.rank);
        a = insert_bits(a, cb.bg,   q.bank_group);
        a = insert_bits(a, cb.bank, q.bank);
        a = insert_bits(a, cb.col,  q.col);
        a = insert_bits(a, cb.row,  q.row);
    } else {
        a = bf_insert(a, f_ch_,   q.channel);
        a = bf_insert(a, f_rank_, q.rank);
        a = bf_insert(a, f_bg_,   q.bank_group);
        a = bf_insert(a, f_bank_, q.bank);
        a = bf_insert(a, f_col_,  q.col);
        a = bf_insert(a, f_row_,  q.row);
    }
    return a << sub_burst_bits_;
}

} // namespace lpddr5
