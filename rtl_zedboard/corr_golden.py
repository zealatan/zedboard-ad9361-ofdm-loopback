"""STEP 2 — bit-accurate integer golden for preamble_corr (micro-arch spec section 1-4).

The single source of truth the RTL must match bit-for-bit. INTEGER datapath only
(numpy int64), no float in the signal path:

  S16 I/Q  --(x*c)-->  S33 complex product  --(sum LCORR)-->  S40 accumulator
           --(alpha-max-beta-min, 3/8 = >>2 + >>3)-->  U40 magnitude
           --(>> MAG_SHIFT)-->  metric  --(leaky floor >>K_FLOOR + threshold/debounce)-->
           window peak -> m_start = (peak_index - TAP_OFFSET) mod P.

ACC_W = 2*Wd + 1 + clog2(LCORR) + GUARD  (= 40 for Wd=16, LCORR=64). int64 holds it.

    python rtl_zedboard/corr_golden.py                 # real capture, expect m_start 44097
    python rtl_zedboard/corr_golden.py --synth          # synthetic offset sweep
"""
import argparse
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "rtl_zedboard"))
import gen_taps

P_PERIOD = 258 * 288           # 74304, framed TX period
EXPECT_REAL = 44097            # SW (PC) m_start on the real capture

# --- spec parameters (mirrored in RTL) ---
GUARD = 1
MAG_SHIFT = 16
K_FLOOR = 9
THRESHOLD = 4                  # metric >= THRESHOLD * floor
WINDOW = 288
HIT_COUNT = 10


def clog2(n):
    return int(np.ceil(np.log2(n)))


def correlate_int(xr, xi, tap_re, tap_im):
    """Bit-accurate integer complex matched filter. Returns (acc_re, acc_im) int64."""
    L = tap_re.size
    K = xr.size - L + 1
    acc_re = np.zeros(K, dtype=np.int64)
    acc_im = np.zeros(K, dtype=np.int64)
    for n in range(L):
        xr_s = xr[n:n + K]; xi_s = xi[n:n + K]
        cr = int(tap_re[n]); ci = int(tap_im[n])
        acc_re += xr_s * cr - xi_s * ci          # S33 term, summed -> S40
        acc_im += xr_s * ci + xi_s * cr
    return acc_re, acc_im


def magnitude(acc_re, acc_im):
    """alpha-max-beta-min: |z| ~= max + 3/8*min, integer (3/8 = >>2 + >>3)."""
    a = np.abs(acc_re); b = np.abs(acc_im)
    hi = np.maximum(a, b); lo = np.minimum(a, b)
    return hi + (lo >> 2) + (lo >> 3)            # U40


def run(xr, xi, taps, verbose=True, mag_shift=None):
    tap_re, tap_im = taps["tap_re"], taps["tap_im"]
    L = tap_re.size; off = taps["tap_offset"]
    # ternary taps carry no 16-bit product, so the term width is Wd (not 2*Wd) and the
    # magnitude is ~2^22 -> shifting by 16 would zero it. Pick mag_shift per tap kind
    # (override explicitly, else 0 for ternary / MAG_SHIFT for 16-bit).
    is_tern = bool(taps.get("ternary"))
    if mag_shift is None:
        mag_shift = 0 if is_tern else MAG_SHIFT
    prod_w = 16 if is_tern else 2 * 16            # ternary term = +-x (Wd), else 16x16
    acc_w = prod_w + 1 + clog2(L) + GUARD
    acc_re, acc_im = correlate_int(xr, xi, tap_re, tap_im)
    mag = magnitude(acc_re, acc_im)
    metric = mag >> mag_shift

    # overflow self-check
    need = int(np.abs(np.concatenate([acc_re, acc_im])).max()).bit_length() + 1
    assert need <= acc_w, f"accumulator overflow: need {need} bits, ACC_W={acc_w}"

    # (a) argmax reference m_start
    raw = int(np.argmax(metric))
    m_start_argmax = (raw - off) % P_PERIOD
    pm = metric.max() / np.median(metric[metric > 0]) if np.any(metric > 0) else 0

    # (b) streaming RTL peak_detector model: the MF peak is a sharp spike, and the TX is
    # periodic (period P), so take the STRONGEST peak per period via a max-hold over a
    # mod-P counter (a max register + an index register), validated against a leaky
    # noise-floor estimate. RTL-friendly: counter, two registers, one leaky accumulator.
    floor = int(np.median(metric[:WINDOW])) or 1
    pk_m, pk_idx = -1, -1
    locks = []
    for i in range(metric.size):
        m = int(metric[i])
        if m > pk_m:
            pk_m, pk_idx = m, i
        if (i + 1) % P_PERIOD == 0:                  # period boundary: commit
            if pk_m >= THRESHOLD * floor:
                locks.append((pk_idx - off) % P_PERIOD)
            pk_m, pk_idx = -1, -1
        floor += (m - floor) >> K_FLOOR
    if pk_idx >= 0 and pk_m >= THRESHOLD * floor:    # trailing partial period
        locks.append((pk_idx - off) % P_PERIOD)
    m_start_stream = locks[0] if locks else None

    if verbose:
        print(f"  ACC_W={acc_w} (need {need})  peak/med={pm:.1f}  TAP_OFFSET={off}")
        print(f"  (a) argmax raw={raw} -> m_start={m_start_argmax}")
        print(f"  (b) streaming locks (mod P): {sorted(set(locks))[:6]}  first={m_start_stream}")
    return dict(m_start_argmax=m_start_argmax, m_start_stream=m_start_stream,
                peak_med=pm, locks=locks, metric=metric)


def load_real():
    # Raw .iq (untracked, original host) when present; otherwise reconstruct the
    # identical int16 stream from the committed .npz (values verified integral,
    # within int16 range), so the real-capture gates run from the repo alone.
    raw = os.path.join(REPO, "data/framed_empty_20261121_000753.iq")
    if os.path.exists(raw):
        d = np.fromfile(raw, dtype="<i2").astype(np.int64)
        return d[0::2], d[1::2]
    z = np.load(os.path.join(REPO, "data/framed_empty_20261121_000753.npz"))
    iq = z["iq"]
    return (np.round(iq.real).astype(np.int64),
            np.round(iq.imag).astype(np.int64))


def load_framed_int():
    t = np.fromfile(os.path.join(REPO, "artifacts/isac/tx_radar_framed.bin"), dtype="<i2").astype(np.int64)
    return t[0::2], t[1::2]


def dump_vector(prefix, xr, xi, taps):
    """Write TB reference: <prefix>_in.bin (int16 I,Q interleaved), _metric.bin
    (int64 LE metric stream), _meta.txt (m_start_argmax m_start_stream n_metric)."""
    r = run(xr, xi, taps, verbose=False)
    tb = os.path.join(REPO, "rtl_zedboard", "tb")
    os.makedirs(tb, exist_ok=True)
    inter = np.empty(xr.size * 2, dtype="<i2")
    inter[0::2] = xr.astype("<i2"); inter[1::2] = xi.astype("<i2")
    inter.tofile(os.path.join(tb, f"{prefix}_in.bin"))
    r["metric"].astype("<i8").tofile(os.path.join(tb, f"{prefix}_metric.bin"))
    with open(os.path.join(tb, f"{prefix}_meta.txt"), "w") as f:
        f.write(f"{r['m_start_argmax']} {r['m_start_stream']} {r['metric'].size}\n")
    print(f"  dumped tb/{prefix}_* : m_start(argmax)={r['m_start_argmax']} "
          f"stream={r['m_start_stream']} n_metric={r['metric'].size}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--synth", action="store_true")
    ap.add_argument("--dump", action="store_true", help="write TB reference vectors")
    ap.add_argument("--lcorr", type=int, default=64)
    a = ap.parse_args()

    if a.dump:
        taps = gen_taps.get_taps(lcorr=a.lcorr)
        print("== dumping TB vectors ==")
        xr, xi = load_real(); dump_vector("real", xr, xi, taps)
        xr0, xi0 = load_framed_int()
        xr2, xi2 = np.tile(xr0, 2), np.tile(xi0, 2)   # 2 periods -> a real period boundary
        for D in [0, 137, 5003]:
            dump_vector(f"synth_D{D}", np.roll(xr2, D), np.roll(xi2, D), taps)
        sys.exit(0)
    taps = gen_taps.get_taps(lcorr=a.lcorr)
    print(f"== corr_golden (LCORR={a.lcorr}, cfg_hash={taps['cfg_hash']}) ==")

    if a.synth:
        xr0, xi0 = load_framed_int()
        allpass = True
        for D in [0, 137, 1000, 5003, 37000]:
            xr = np.roll(xr0, D); xi = np.roll(xi0, D)
            r = run(xr, xi, taps, verbose=False)
            ok = r["m_start_argmax"] == D
            allpass &= ok
            print(f"  D={D:6d} -> argmax m_start={r['m_start_argmax']:6d} stream={r['m_start_stream']}  {'PASS' if ok else 'FAIL'}")
        print("SYNTH:", "ALL PASS" if allpass else "FAIL")
        sys.exit(0 if allpass else 1)
    else:
        xr, xi = load_real()
        print(f"  real capture: {xr.size} samples")
        r = run(xr, xi, taps)
        ok_a = r["m_start_argmax"] == EXPECT_REAL
        ok_s = r["m_start_stream"] == EXPECT_REAL
        print("\n" + "=" * 64)
        print(f"GATE: argmax m_start == {EXPECT_REAL}? {ok_a}  |  streaming == {EXPECT_REAL}? {ok_s}")
        print("  -> golden reproduces SW (PC) lock" if ok_a else "  -> MISMATCH, do not proceed to RTL")
        print("=" * 64)
        sys.exit(0 if ok_a else 1)


if __name__ == "__main__":
    main()
