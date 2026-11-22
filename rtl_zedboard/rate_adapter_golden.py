"""Bit-accurate INTEGER golden for the rate_adapter: integer decimation D in {1,2,4,8} by a
cascade of halfband ÷2 stages. The DATAPATH is integer-only (numpy int64); float is used ONLY to
DESIGN + quantize the halfband coefficients (config, not signal path — like gen_taps.py).

Halfband (single ÷2 stage, reused): N=35 remez, fp=0.2 (transition 0.2–0.3 of Nyquist), projected
to an exact halfband (even taps 0, center 0.5), quantized to Q15 (16-bit). q16 stopband ≈ 62.9 dB,
passband ripple ≈ 0.012 dB. 18 non-center nonzero taps = 9 symmetric pairs -> 9 multiplies/stage;
center = 0.5 = a right-shift (no multiply). DC gain = Σh = 1 (no scaling).

Cascade: D=1 bypass; D=2 one stage; D=4 two; D=8 three.
Fixed-point: S16 sample × S16 coeff (Q15) -> S31 product; sum over 19 taps -> ~S36; round-half-up
then >>15; saturate to S16.
"""
import numpy as np
import scipy.signal as ss

WD = 16
COEFF_W = 16
SHIFT = COEFF_W - 1            # 15 (Q15 coeffs, DC gain 1)
HB_K, HB_FP = 8, 0.2           # N = 4k+3 = 35


def _design_halfband_q():
    N = 4 * HB_K + 3
    h = ss.remez(N, [0, HB_FP, 0.5 - HB_FP, 0.5], [1, 0], weight=[1, 1])
    c = (N - 1) // 2
    for i in range(N):                         # project to exact halfband
        if (i - c) % 2 == 0 and i != c:
            h[i] = 0.0
    h[c] = 0.5
    q = np.round(h * (1 << SHIFT)).astype(np.int64)   # Q15, stays SYMMETRIC (linear phase)
    # DC gain = Σq/2^15: quantization leaves it at ~1.0007 (sum 32790 vs 32768). We KEEP symmetry
    # (do NOT trim one tap — that breaks linear phase and collapses the stopband) and accept the
    # +0.006 dB DC-gain error: harmless for the amplitude-robust correlator/CFO (peak/median ratio
    # and atan2 angle are gain-invariant). The exact Σ is recorded for the spec.
    return q


HB = _design_halfband_q()
HB_N = HB.size
HB_GRPDLY = (HB_N - 1) // 2    # 17 samples at the stage input rate


def _sat16(v):
    return -32768 if v < -32768 else (32767 if v > 32767 else int(v))


def decimate_by2(xr, xi):
    """Integer causal halfband FIR + ↓2, reflecting the TRUE group delay (no delay compensation —
    the streaming RTL cannot look ahead, so the golden keeps the latency). y[m] = Σ_k h[k]·x[2m−k]
    = (full causal convolution) down-sampled by 2. Returns (yr, yi) int64 at half rate. The frame
    therefore shifts by the filter group delay; the per-D offset is given by group_delay_out()."""
    xr = np.asarray(xr, np.int64); xi = np.asarray(xi, np.int64)
    def conv(x):
        acc = np.zeros(x.size + HB_N - 1, np.int64)        # acc[n] = Σ_k h[k]·x[n-k]  (causal FIR)
        for k in range(HB_N):
            ck = int(HB[k])
            if ck:
                acc[k:k + x.size] += ck * x
        y = (acc + (1 << (SHIFT - 1))) >> SHIFT            # round-half-up, floor shift (Q15 -> S16)
        return np.array([_sat16(v) for v in y], np.int64)
    fr = conv(xr); fi = conv(xi)
    return fr[0::2].copy(), fi[0::2].copy()                # ↓2 (keep even output indices)


def rate_adapter(xr, xi, D):
    """Integer decimation by D in {1,2,4,8}. D=1 = bypass (identity, zero added delay)."""
    assert D in (1, 2, 4, 8)
    yr, yi = np.asarray(xr, np.int64), np.asarray(xi, np.int64)
    stages = {1: 0, 2: 1, 4: 2, 8: 3}[D]
    for _ in range(stages):
        yr, yi = decimate_by2(yr, yi)
    return yr, yi


def group_delay_out(D):
    """Total filter group delay referred to the OUTPUT (sync) rate, in output samples.
    Each ÷2 stage delays HB_GRPDLY at its input rate; referred to output = HB_GRPDLY/2 per stage
    summed over the rate-halving cascade."""
    stages = {1: 0, 2: 1, 4: 2, 8: 3}[D]
    # stage s (1..stages) input rate = D/2^(s-1) * sync... referred to output: delay HB_GRPDLY at a
    # rate 2^(stages-s+1)*sync -> /2^(stages-s+1) output samples. Sum:
    g = 0.0
    for s in range(1, stages + 1):
        g += HB_GRPDLY / (2 ** (stages - s + 1))
    return g


if __name__ == "__main__":
    w, H = ss.freqz(HB / (1 << SHIFT), worN=16384); Hd = 20 * np.log10(np.abs(H) + 1e-12)
    pb = Hd[w < HB_FP * 2 * np.pi]; sb = Hd[w > (0.5 - HB_FP) * 2 * np.pi]
    print(f"== rate_adapter_golden halfband N={HB_N} ==")
    print(f"  coeffs (Q15) = {list(HB)}")
    nz = int(np.sum(HB != 0)); c = (HB_N - 1) // 2
    pairs = sum(1 for i in range(c) if HB[i] != 0)
    print(f"  nonzero={nz} (center 0.5 + {pairs} symmetric pairs -> {pairs} multipliers/stage)")
    print(f"  q16 stopband={-sb.max():.1f}dB passband_ripple={pb.max()-pb.min():.3f}dB grp_delay={HB_GRPDLY} (input samples)")
    for D in (1, 2, 4, 8):
        print(f"  D={D}: stages={ {1:0,2:1,4:2,8:3}[D] }  group_delay_out={group_delay_out(D):.3f} output samples")
