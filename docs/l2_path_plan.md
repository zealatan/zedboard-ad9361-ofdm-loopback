# L=2 datapath plan — stage 0 (mode table + spec deltas)

Status: **all stages complete** (stage-3 results: FIFO 65-bit suite 144/144 +
T2 soak 16/16 + T11 full-rate soak 2M words 0-overflow with occupancy
distribution; E2E ALL PASS; `l2_top` two-clock closure — iteration record and
the directive-dependence caveat in `rtl_zedboard/synth_results.md` §13.3).
- Stage 1: `sync_top_l2` @123 MHz — WNS +0.109 MET, iteration 1 (commit a0d9091).
- Stage 2: `rate_adapter` — RTL gates ALL PASS, OOC WNS +1.504 MET, iteration 1
  (commit 98d95f7; see `rtl_zedboard/microarch_rate_adapter.md` §7).
- Stage 3: FIFO 65-bit suite/soak + **E2E sim (amendment-1 gate): ALL PASS** —
  `rtl_l2top_gates.py`, two-clock (8138/8130 ps) Verilator sim of
  `l2_top` = FIFO → rate_adapter → sync_top_l2, D=1/2/4/8 × both RAM styles,
  corrected output bit-exact vs the full golden composition, ε exact,
  m_start == the §4 offset table (0/7/14/15); overflow-drop window (755 drops,
  exactly accounted by the status CDC) followed by lock + bit-exact output on
  the accepted stream. Defect the gate caught (recorded before fixing, house
  rule): the first E2E driver streamed immediately on arst_n release, so the
  FIFO's wr-domain reset sync silently ate the first 2 beats — every case
  failed with m_start shifted −4 samples; fixed by an 8-wr-clock warmup
  (the "tvalid ignored during reset" contract applies to the source too).

## Design principles (restated, binding for all stages)

1. Every datapath block processes **≥2 samples/clock (L=2)**; no L=1 block on this path.
2. One interface everywhere: **L=2 AXI-Stream, `{sample1, sample0}`, each `{Q,I}` S16**
   (64-bit payload). Rate reduction after decimation is expressed **only through
   gapped `tvalid`** — the beat format never changes.
3. The sync chain is **`sync_top_l2` only** (L=1 chain stays out of this path).
4. `rate_adapter` output is repacked to L=2 beats; golden vectors keep their **values**
   and change **packing only**.
5. `axis_async_fifo` is instantiated at the 2-sample word width and the functional
   suite re-runs at that width.
6. `L` stays a parameter where it is cheap to keep, but **only L=2 is implemented,
   verified and timing-closed in this scope. No L=4.**

Top-level goal: **D=1 end-to-end at 246 MSPS on a 123 MHz clock** (simulation and OOC P&R basis, not a board measurement — AD9361 maximum is 61.44 MSPS) (2 samp/clk through
FIFO → rate_adapter(bypass) → sync_top_l2).

## Stage-0 mode table (replaces the rate/duty items in `microarch_rate_adapter.md` §1)

Clock `F` = processing clock; input saturated at one L=2 beat per clock (2F samp/s).
Numbers shown at the closure target **F = 123 MHz**.

| D | input rate (samp/s) | output rate (samp/s) | output tvalid duty (beat/clk) | sync_top_l2 input valid sample rate | throughput @123 MHz |
|---|---|---|---|---|---|
| 1 (bypass) | 2F = **246 MSPS** | 246 MSPS | **1** (one beat every clock) | 246 MSPS | **246 MSPS — top-level goal** (sim + OOC P&R figure, not a board measurement; AD9361 maximum is 61.44 MSPS) |
| 2 | 246 MSPS | 123 MSPS | 1/2 | 123 MSPS | 246 in / 123 out |
| 4 | 246 MSPS | 61.5 MSPS | 1/4 | 61.5 MSPS | 246 in / 61.5 out |
| 8 | 246 MSPS | 30.75 MSPS | 1/8 | 30.75 MSPS | 246 in / 30.75 out |

Derivation: one output **beat** (2 samples) consumes `2D` input samples = `D` input
beats → beat duty = `1/D`. Per-stage view (halfband ÷2 cascade): stage `k` emits beats
at duty `2^-k`; each stage consumes full-format L=2 beats and emits full-format L=2
beats (principle 2), never a 1-sample stream.

Deployment anchor (unchanged): the ZedBoard radio line rate 30.72 MSPS is far below
every row above; D>1 modes exist for higher-rate capture fronts. `sync_top_l2`
consumes gapped L=2 beats — gapped-valid operation is already proven bit-exact
(`rtl_gapped_gates.py`, L2 included).

## rate_adapter spec deltas (to be folded into `microarch_rate_adapter.md` at stage 2)

1. **Output packing (old: ≤1 samp/clk, duty 2/D → new: L=2 beat, duty 1/D).**
   The output pairing stage collects two consecutive output samples
   (even-index → lane0, odd-index → lane1; lane0 = earlier, same as input) and emits
   one beat. `D=1` becomes a pure beat passthrough (the old spec serialized 2→1;
   that path is deleted — it violated principle 1 and halved D=1 throughput).
2. **Odd-sample boundary.** Beats are always 2 valid samples — the format has no per-lane
   valid. A pending half-pair (lane0 written, lane1 not yet) is held, never emitted
   partially. On reset or D-switch, a pending half-pair is **discarded** and the
   pairing register restarts at lane0; the golden model implements the same rule, so
   discard behavior is bit-exact testable.
3. **Alignment at a D switch.** Existing §4 switch rules (flush, group-delay restart) gain one
   clause: the switch also clears the output pairing register, and the first beat
   after a switch is guaranteed to start at an even output-sample index (lane0).
   Switching remains allowed only in the quiesced window already defined in §4.
4. **Effect on the m_start offset convention.** All §4 offset/group-delay formulas remain in
   **sample** units and are unchanged. New mapping note: output sample index `s`
   lives at beat `s >> 1`, lane `s & 1`; `sync_top_l2` is already parity-agnostic
   (`cfo_cp_autocorr_l2` header: even OR odd fstart verified), so no new constraint
   on m_start parity — but the golden/gates must check an **odd-m_start case through
   the repacked path** explicitly (kept from the existing D2_D137 / D4_D5003 vectors).
5. **Golden vectors.** Regenerated by **repacking the committed `vectors/rate_*.npz`**
   (values identical, packing → L=2 beats) — a pure transformation of committed data,
   so **no PY_OFDM dependency** (`gen_rate_vectors.py` is not re-run); manifest hashes
   updated; `rate_adapter_gates.py` updated to the beat packing.

## Stage breakdown (proposed; each stage stops for review per house rules)

| stage | work | gate to pass | est. |
|---|---|---|---|
| 0 | this plan | review | — |
| 1 | **close `sync_top_l2` @123 MHz** — prerequisite of the 246 MSPS goal. Pipeline the `cfo_cp_autocorr_l2` emit combine (`(a_ri0+a_ri1)−(a_ir0+a_ir1)` fabric CARRY chain → one pairwise-sum register stage; feedforward, accumulate loop untouched), re-prove L2 gates bit-exact, re-run P&R | L2 gates ALL PASS + `timing_syncl2_p8.130` MET | 1–2 days |
| 2 | `rate_adapter` RTL (L param, L=2 built): halfband ÷2 cascade, L=2-in/L=2-out per spec deltas above; vector repack + gates; OOC P&R @123 | repacked-vector gates bit-exact (D=1/2/4/8 + odd-m_start + OOB) + 123 MET | 2–3 days |
| 3 | `axis_async_fifo` at 2-sample width (DATA_W=65): functional suite + soak at that width (both RAM styles; 65×512 still 1 RAMB — RAMB36 this time); **end-to-end simulation** (amendment 1) then integration top `l2_top` = FIFO(streaming) → rate_adapter → sync_top_l2, two-clock P&R with read/processing clock at **123 MHz** (FIFO was closed at 100 — the 123 re-closure is new work, report_cdc re-run included) | FIFO suite PASS @65b; **E2E sim bit-exact first**, then l2_top 2-clock MET + report_cdc clean | 2–3 days |

### Review amendments (approved conditions)

1. **Stage-3 end-to-end simulation is mandatory and gating**: the full path
   FIFO → rate_adapter → sync_top_l2 simulated at D = 1/2/4/8, output bit-exact
   against golden, on **both RAM styles**, including an overflow-drop event
   followed by clean recovery on the next frame. Until this E2E sim passes, the
   integration-top P&R result must **not** be described as "integration-verified"
   anywhere — P&R alone is a timing result only.
2. **Stage-3 clock pair**: the soak's primary case is **write 122.88 MHz /
   read 123 MHz with the writer pushing one 2-sample word every write clock**
   (the D=1 operating point; reader only marginally faster). Record the FIFO
   occupancy distribution and assert **zero overflows** in that condition.
   Separately, combinations where the reader is slower than the writer must be
   tested as the **drop-is-correct-behavior** class (drops expected, counted
   exactly) — the two regimes must not be mixed in one pass/fail criterion.
3. **Stage-1 budget**: hard cap of **2 working days / 3 P&R iterations**. If
   123 MHz is not met within either cap, stop and report: remaining violation
   classes, actions attempted, and what more would be needed.
4. **246 MSPS wording rule (all documents)**: every mention reads
   "figure shown by simulation and OOC P&R, not a board measurement. AD9361 maximum is 61.44 MSPS" —
   i.e. shown in simulation + OOC P&R, not board-measured; the AD9361 itself
   caps at 61.44 MSPS line rate, so 246 MSPS is headroom/architecture proof,
   not a radio operating point.

Risks called out now: (a) stage 1 is the only hard blocker for 246 MSPS — if a second
violation class appears behind the emit path (corrector/detector at 123), closure may
need one more iteration (buffered in the estimate); (b) stage 3 moves the FIFO read
domain from 100→123 MHz — constraints/waiver set re-derived, not assumed; (c) the
`rate_adapter` output pairing adds group delay (≤1 beat) — accounted in the §4 delta,
verified by the odd-boundary vectors.
