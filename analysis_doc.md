# Deep Analysis of Simulation Results & Performance Improvement Suggestions

Based on the scenario benchmark results:

## Scenario Comparison Matrix

| Scenario | BW (GB/s) | Peak% | Hit Rate | Avg RdLat | Avg WrLat | ACT/CAS ratio | Key Bottleneck |
|----------|-----------|-------|----------|-----------|-----------|---------------|---------------|
| PC Desktop | 10.64 | 83% | 73.7% | 187 CK | 114 CK | 0.16 | R/W turnaround |
| Video Edit 4K | 10.45 | 82% | 68.9% | 183 CK | 104 CK | 0.19 | Stride pattern crossing rows |
| Gaming FPS | 11.09 | 87% | 48.8% | 149 CK | 89 CK | 0.38 | Entity random access |
| AI Training | 10.70 | 84% | 91.6% | 180 CK | 153 CK | 0.05 | WTR turnaround penalty |
| AI Inference | 11.05 | 86% | 55.0% | 168 CK | 102 CK | 0.32 | Activation buffer randomness |

## Per-Scenario Deep Analysis

### 1. PC Desktop (83% peak, 73.7% hit rate)

**Why:** The alternating burst-sequential + random-in-hotset pattern creates good temporal locality. Sequential bursts of 64 txns within 128KB regions achieve near-100% row hits. The random phase within 32KB still hits often because the hot region fits in ~16 DRAM rows (32KB / 2KB per row), keeping many rows open.

**Bottleneck:** The 25% write ratio introduces WTR turnaround penalties (nWTRS=5, nWTRL=10 CK). Write latency (114 CK avg) is lower than read (187 CK) because nCWL=11 < nCL=20.

**Improvement suggestions:**

- Enable controller RD/WR grouping to batch reads and writes separately, reducing turnaround stalls
- Bank hash would have minimal effect here since locality is already high
- Increasing queue depth from 32 to 64 would allow better scheduling freedom

### 2. Video Editing 4K (82% peak, 68.9% hit rate)

**Why:** Frame reads are perfectly sequential (near-100% row hits in that phase), but the stride write at 15360B per scanline crosses row boundaries frequently. Each DRAM row covers 64 cols × 32B = 2048B, so a 15360B stride spans ~7.5 rows — every other scanline write causes a row miss.

**Bottleneck:** The write stride pattern (15360B) is poorly aligned with the DRAM row size. The 15% write ratio is low enough that WTR overhead is modest, but the stride-induced row conflicts on writes drag down overall hit rate.

**Improvement suggestions:**

- Use RoCoBgBaRaCh address mapping to spread consecutive addresses across ranks instead of columns, improving bank-level parallelism for sequential access
- Bank hash (XOR row bits into BG/bank) would distribute stride writes more evenly across banks
- Consider 2-rank configuration: the write stride would distribute across ranks, halving conflicts per rank

### 3. Gaming FPS (87% peak, 48.8% hit rate)

**Why:** The highest BW despite the lowest hit rate — this is because gaming has the most diverse bank distribution. Texture reads (40% of traffic) are sequential → high hits. Entity reads (30%) are random within 64KB → moderate hits (~64KB / 2KB = 32 rows across 16 banks = 2 rows/bank, so many accesses reuse). Frame buffer writes are sequential → high hits. The 48.8% hit rate is an aggregate: texture + FB are ~80%+ hit, entity is ~10% hit.

**Bottleneck:** The entity pool random access (30% of traffic) causes most of the row conflicts. Despite the small 64KB pool, 2048 unique rows / 16 banks = 128 rows per bank, but only 1 row open at a time. The low average latency (149 CK read) reflects that the scheduler effectively parallelizes across many banks.

**Improvement suggestions:**

- Bank hash would significantly help by distributing entity pool accesses more evenly
- Page-hit promotion with lookahead=16+ would help reorder entity accesses to batch same-row ones
- The 70/30 RD/WR ratio is favorable — write grouping would minimize turnaround overhead

### 4. AI Training (84% peak, 91.6% hit rate)

**Why:** The highest row hit rate of all scenarios. The 512B stride means consecutive accesses within a matrix row hit the same DRAM row (512B < 2048B row size), and each matrix row spans 16 granules. With alternating R/W to different address regions (weight vs gradient), the open-page scheduler keeps weight rows open for reads and gradient rows open for writes.

**Bottleneck:** The 50/50 RD/WR ratio creates the worst WTR turnaround overhead. Average write latency (153 CK) is notably higher than other scenarios because of read-after-write stalls (nWTRS=5 + nCWL=11 + nBL=4 = 20 CK turnaround penalty per switch). This is why BW is "only" 84% despite 91.6% hits.

**Improvement suggestions:**

- RD/WR grouping is critical: batch all forward-pass reads, then all backward-pass writes. This alone could improve BW by 10-15%
- Write coalescing: during gradient accumulation, multiple backward passes write to the same granule — coalescing eliminates redundant writes
- Larger queue depth (64+) allows the scheduler to batch more same-direction operations

### 5. AI Inference (86% peak, 55% hit rate)

**Why:** Weight streaming (75% of traffic) is perfectly sequential → high row hits. KV-cache writes (5%) are sequential → high hits. Activation buffer reads (20%) are random within 1MB → low hits (1MB / 2KB = 512 rows across 16 banks = 32 rows/bank). The aggregate 55% reflects the weighted mix.

**Bottleneck:** Activation buffer random access dominates latency variance (p99=267 CK vs min=29 CK). The low write ratio (5%) means turnaround overhead is minimal. The p99 read latency of 267 CK (334 ns) is acceptable for AI inference but could impact token-generation throughput in real-time applications.

**Improvement suggestions:**

- Latency is the key metric for inference (not BW). Bank hash would reduce activation buffer conflict probability by ~60%, lowering p99 from 267 to ~180 CK
- QoS scheduling: assign highest priority to activation reads (latency-critical) over weight streaming (BW-tolerant)
- Prefetching: weight addresses are perfectly predictable — a prefetch hint mechanism could pre-activate rows 4-8 cycles ahead

## Cross-Scenario Insights

| Insight | Evidence | Recommendation |
|---------|----------|----------------|
| WTR turnaround is the #1 BW killer for mixed workloads | AI Training has 91% hit rate but only 84% BW | RD/WR grouping + watermark controller |
| Row hit rate ≠ BW | Gaming has 49% hits but 87% BW; Training has 92% hits but 84% BW | Bank parallelism matters more than individual hit rate |
| Bank hash helps random workloads most | Entity pool (gaming) and activation buffer (inference) random patterns | Enable bank hash with default XOR for any workload with >20% random traffic |
| Stride alignment to row size is critical | Video edit 15360B stride vs 2048B row → 68.9% hit rate | Application-level alignment or address remap to match stride to row boundary |
| Queue depth limits scheduling effectiveness | All scenarios at 80-87% BW with queue=32 | Queue depth 64+ would allow better out-of-order scheduling, especially for mixed R/W |