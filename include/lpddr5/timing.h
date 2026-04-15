#pragma once
#include <cstdint>
#include <string>

namespace lpddr5 {

enum class SpeedGrade { LPDDR5_6400, LPDDR5_5500, LPDDR5_4267 };
enum class DieDensity { Gb2, Gb4, Gb8, Gb16 };

// All timing values are in CK cycles.
// tCK = 1.25 ns for LPDDR5-6400 (CK = 800 MHz; WCK:CK = 4:1).
struct TimingParams {
    SpeedGrade grade;
    DieDensity density;
    uint32_t   tCK_ps;      // clock period in picoseconds

    // --- Core DRAM timing ---
    uint32_t nCL;           // CAS read latency (RL)
    uint32_t nCWL;          // CAS write latency (WL)
    uint32_t nBL;           // Burst duration in CK cycles (BL16 / 4 = 4 at WCK:CK=4)
    uint32_t nRCD;          // ACT to first CAS
    uint32_t nRPpb;         // PRE per-bank to next ACT
    uint32_t nRPab;         // PREA all-bank to next ACT
    uint32_t nRAS;          // Minimum row active time (ACT to PRE)
    uint32_t nWR;           // WR to PRE (write recovery)
    uint32_t nRTP;          // RD to PRE (read to precharge)

    // --- CAS-to-CAS / ACT-to-ACT timing ---
    uint32_t nCCD;          // CAS to CAS (same bank group)
    uint32_t nCCD_S;        // CAS to CAS (different bank group)
    uint32_t nRRD;          // ACT to ACT (different bank group)
    uint32_t nRRD_L;        // ACT to ACT (same bank group)
    uint32_t nWTRS;         // WR to RD (different bank group)
    uint32_t nWTRL;         // WR to RD (same bank group)
    uint32_t nFAW;          // Four-activate window

    // --- Refresh ---
    uint32_t nRFCab;        // All-bank refresh time
    uint32_t nRFCpb;        // Per-bank refresh time
    uint32_t nPBR2PBR;      // Per-bank REF to same-bank REF spacing
    uint32_t nPBR2ACT;      // Per-bank REF to ACT spacing
    uint32_t nREFI;         // Refresh interval (tREFI = 3906 ns)
    uint32_t nREFI_pb;      // Per-bank refresh interval (nREFI / num_banks * 16)

    // --- Power states ---
    uint32_t nCKE;          // Minimum CKE high/low pulse width
    uint32_t nCKESR;        // Minimum CKE low for self-refresh
    uint32_t nXP;           // Power-down exit latency
    uint32_t nXS;           // Self-refresh exit latency (nRFCab + 10)
};

// Factory: returns fully populated TimingParams for the given speed/density.
TimingParams make_timing(SpeedGrade grade, DieDensity density);

// Convenience: ceiling division of nanoseconds by tCK_ps
inline uint32_t ns_to_ck(double ns, uint32_t tCK_ps) {
    // ns * 1000 / tCK_ps, rounded up
    uint64_t ps = static_cast<uint64_t>(ns * 1000.0 + 0.5);
    return static_cast<uint32_t>((ps + tCK_ps - 1) / tCK_ps);
}

// Rescale every cycle-value proportionally to a new tCK period.
// Formula:  new_cycles = ceil(old_cycles * old_tCK_ps / new_tCK_ps)
// nBL is kept fixed at 4 (protocol constant; tied to BL16/WCK:CK=4:1).
// nXS is re-derived as rescaled(nRFCab) + 10 after all other fields.
// Useful for running the simulation at a custom frequency without
// specifying a full speed grade (e.g. 900 MHz → custom_tCK_ps=1111).
TimingParams rescale(const TimingParams& base, uint32_t new_tCK_ps);

std::string timing_to_string(const TimingParams& t);

} // namespace lpddr5
