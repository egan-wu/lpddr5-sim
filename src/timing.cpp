#include "lpddr5/timing.h"
#include <sstream>
#include <stdexcept>

namespace lpddr5 {

// nRFCab / nRFCpb are density-dependent (JEDEC JESD209-5C Table 194)
static void apply_density_refresh(TimingParams& t) {
    // Values are ceiling(ns / tCK_ps)
    struct Entry { double rfc_ab_ns, rfc_pb_ns, pbr2pbr_ns; };
    // Index matches DieDensity enum (Gb2=0, Gb4=1, Gb8=2, Gb16=3)
    static const Entry kTable[] = {
        { 130.0,  60.0,  60.0 },  // 2Gb
        { 180.0,  90.0,  90.0 },  // 4Gb
        { 210.0, 120.0, 112.5 },  // 8Gb
        { 280.0, 140.0, 140.0 },  // 16Gb
    };
    auto idx = static_cast<int>(t.density);
    if (idx >= 4) throw std::invalid_argument("unsupported density");
    const auto& e = kTable[idx];
    t.nRFCab   = ns_to_ck(e.rfc_ab_ns,  t.tCK_ps);
    t.nRFCpb   = ns_to_ck(e.rfc_pb_ns,  t.tCK_ps);
    t.nPBR2PBR = ns_to_ck(e.pbr2pbr_ns, t.tCK_ps);
    // JEDEC: tXS = tRFCab + 7.5 ns
    t.nXS = t.nRFCab + ns_to_ck(7.5, t.tCK_ps);
}

TimingParams make_timing(SpeedGrade grade, DieDensity density) {
    TimingParams t{};
    t.grade   = grade;
    t.density = density;

    switch (grade) {
    // -------------------------------------------------------------------
    // LPDDR5-6400  CK = 800 MHz, tCK = 1.25 ns
    // WCK:CK = 4:1,  BL16 → nBL = 16/(4*2) = 2 WCK-pairs = 4 CK cycles
    // -------------------------------------------------------------------
    case SpeedGrade::LPDDR5_6400:
        t.tCK_ps = 1250;
        t.nCL    = 20;   // RL = 20 CK = 80 WCK beats
        t.nCWL   = 11;   // WL = 11 CK
        t.nBL    = 4;    // BL16 in CK cycles
        t.nRCD   = 15;   // ceil(18.75 / 1.25)
        t.nRPpb  = 15;
        t.nRPab  = 17;   // ceil(21.25 / 1.25)
        t.nRAS   = 34;   // ceil(42.5  / 1.25)
        t.nWR    = 28;   // ceil(35.0  / 1.25)
        t.nRTP   = 4;    // ceil(5.0   / 1.25)
        t.nCCD   = 4;    // same-BG CAS-to-CAS
        t.nCCD_S = 4;    // diff-BG CAS-to-CAS (LPDDR5 same as nCCD)
        t.nRRD   = 4;    // diff-BG ACT-to-ACT
        t.nRRD_L = 6;    // same-BG ACT-to-ACT
        t.nWTRS  = 5;    // WR→RD diff-BG  ceil(6.25/1.25)
        t.nWTRL  = 10;   // WR→RD same-BG  ceil(12.5/1.25)
        t.nFAW   = 16;   // 4-activate window  ceil(20.0/1.25)
        t.nREFI  = 3125; // ceil(3906.25 / 1.25)
        // nREFI_pb: per-bank interval = 16 × nREFI / 16 banks = nREFI each,
        // but banks are staggered so effective PB interval per bank = 16 × nREFI
        // per full round → each bank gets tREFI * 16 / 16 = tREFI ceiling
        // JEDEC says tREFI_pb = 488 ns at normal temp → ~391 CK cycles
        // Use a round-robin period of 16 × nREFI / 16 banks = nREFI per bank
        t.nREFI_pb = t.nREFI;   // each bank refreshed once per tREFI
        t.nPBR2ACT = 7;         // ceil(8.0 / 1.25)
        t.nCKE     = 5;
        t.nCKESR   = 5;
        t.nXP      = 7;         // ceil(8.75 / 1.25)
        break;

    // -------------------------------------------------------------------
    // LPDDR5-5500  CK = ~687.5 MHz, tCK ≈ 1.455 ns  (round to 1454 ps)
    // -------------------------------------------------------------------
    case SpeedGrade::LPDDR5_5500:
        t.tCK_ps = 1454;
        t.nCL    = 17;
        t.nCWL   = 9;
        t.nBL    = 4;
        t.nRCD   = 13;
        t.nRPpb  = 13;
        t.nRPab  = 15;
        t.nRAS   = 30;
        t.nWR    = 25;
        t.nRTP   = 4;
        t.nCCD   = 4;
        t.nCCD_S = 4;
        t.nRRD   = 4;
        t.nRRD_L = 5;
        t.nWTRS  = 4;
        t.nWTRL  = 9;
        t.nFAW   = 14;
        t.nREFI  = 2685; // 3906 ns / 1.454 ns
        t.nREFI_pb = t.nREFI;
        t.nPBR2ACT = 6;
        t.nCKE     = 4;
        t.nCKESR   = 4;
        t.nXP      = 6;
        break;

    // -------------------------------------------------------------------
    // LPDDR5-4267  CK = ~533 MHz, tCK ≈ 1.875 ns
    // -------------------------------------------------------------------
    case SpeedGrade::LPDDR5_4267:
        t.tCK_ps = 1875;
        t.nCL    = 14;
        t.nCWL   = 7;
        t.nBL    = 4;
        t.nRCD   = 10;
        t.nRPpb  = 10;
        t.nRPab  = 12;
        t.nRAS   = 23;
        t.nWR    = 19;
        t.nRTP   = 3;
        t.nCCD   = 4;
        t.nCCD_S = 4;
        t.nRRD   = 3;
        t.nRRD_L = 4;
        t.nWTRS  = 3;
        t.nWTRL  = 7;
        t.nFAW   = 11;
        t.nREFI  = 2084; // 3906 ns / 1.875 ns
        t.nREFI_pb = t.nREFI;
        t.nPBR2ACT = 5;
        t.nCKE     = 3;
        t.nCKESR   = 3;
        t.nXP      = 5;
        break;

    default:
        throw std::invalid_argument("unsupported speed grade");
    }

    apply_density_refresh(t);
    return t;
}

// ---------------------------------------------------------------------------
// rescale — derive a new TimingParams for a different CK frequency
// ---------------------------------------------------------------------------
TimingParams rescale(const TimingParams& b, uint32_t new_tCK_ps) {
    if (new_tCK_ps == 0)
        throw std::invalid_argument("new_tCK_ps must be > 0");

    // Integer ceiling: ceil(cycles * old_tCK / new_tCK)
    auto sc = [&](uint32_t cycles) -> uint32_t {
        uint64_t num = static_cast<uint64_t>(cycles) * b.tCK_ps;
        return static_cast<uint32_t>((num + new_tCK_ps - 1) / new_tCK_ps);
    };

    TimingParams t = b;
    t.grade    = b.grade;
    t.density  = b.density;
    t.tCK_ps   = new_tCK_ps;

    t.nCL      = sc(b.nCL);
    t.nCWL     = sc(b.nCWL);
    t.nBL      = b.nBL;        // protocol constant — never scaled
    t.nRCD     = sc(b.nRCD);
    t.nRPpb    = sc(b.nRPpb);
    t.nRPab    = sc(b.nRPab);
    t.nRAS     = sc(b.nRAS);
    t.nWR      = sc(b.nWR);
    t.nRTP     = sc(b.nRTP);

    t.nCCD     = std::max(b.nBL, sc(b.nCCD));    // min = burst length
    t.nCCD_S   = std::max(b.nBL, sc(b.nCCD_S));
    t.nRRD     = std::max(2u, sc(b.nRRD));
    t.nRRD_L   = std::max(2u, sc(b.nRRD_L));
    t.nWTRS    = std::max(2u, sc(b.nWTRS));
    t.nWTRL    = std::max(2u, sc(b.nWTRL));
    t.nFAW     = sc(b.nFAW);

    t.nRFCab   = sc(b.nRFCab);
    t.nRFCpb   = sc(b.nRFCpb);
    t.nPBR2PBR = sc(b.nPBR2PBR);
    t.nPBR2ACT = sc(b.nPBR2ACT);
    t.nREFI    = sc(b.nREFI);
    t.nREFI_pb = sc(b.nREFI_pb);

    t.nCKE     = sc(b.nCKE);
    t.nCKESR   = sc(b.nCKESR);
    t.nXP      = sc(b.nXP);
    // JEDEC: tXS = tRFCab + 7.5 ns (not a fixed +10 CK)
    t.nXS      = t.nRFCab + ns_to_ck(7.5, new_tCK_ps);

    return t;
}

std::string timing_to_string(const TimingParams& t) {
    std::ostringstream ss;
    ss << "LPDDR5 Timing @ tCK=" << t.tCK_ps << "ps\n"
       << "  nCL=" << t.nCL << "  nCWL=" << t.nCWL << "  nBL=" << t.nBL << "\n"
       << "  nRCD=" << t.nRCD << "  nRPpb=" << t.nRPpb << "  nRPab=" << t.nRPab << "\n"
       << "  nRAS=" << t.nRAS << "  nWR="   << t.nWR   << "  nRTP=" << t.nRTP   << "\n"
       << "  nCCD=" << t.nCCD << "  nCCD_S=" << t.nCCD_S
       << "  nRRD=" << t.nRRD << "  nRRD_L=" << t.nRRD_L << "\n"
       << "  nWTRS=" << t.nWTRS << "  nWTRL=" << t.nWTRL
       << "  nFAW="  << t.nFAW << "\n"
       << "  nRFCab=" << t.nRFCab << "  nRFCpb=" << t.nRFCpb
       << "  nPBR2PBR=" << t.nPBR2PBR << "  nPBR2ACT=" << t.nPBR2ACT << "\n"
       << "  nREFI=" << t.nREFI << "  nREFI_pb=" << t.nREFI_pb << "\n"
       << "  nCKE=" << t.nCKE << "  nCKESR=" << t.nCKESR
       << "  nXP=" << t.nXP << "  nXS=" << t.nXS << "\n";
    return ss.str();
}

} // namespace lpddr5
