"""Evaluate L=2 correlator tap configurations for xc7z020 (Python only, no RTL).
Reuses corr_golden.py arithmetic (correlate_int + magnitude); only the TAPS change.
Does NOT modify corr_golden.py / gen_taps.py.

Configs:
  A  64-tap, 16-bit taps          (current; L=2 -> 512 DSP, over xc7z020's 220)
  B  64-tap, sign {-1,+1} re/im   (multiplier-free; 0 DSP, adder tree)
  C  64-tap, ternary {-1,0,+1}    (small coeffs -> 0; 0 DSP, smaller tree)
  D  24-tap, 16-bit taps          (L=2 -> 192 DSP, fits)

Reports per config: real m_start + peak/median, 8 vectors m_start/lock, lock-limit SNR
(-3/-6/-9 dB, several seeds), and resource estimates (DSP, ACC_W, adder-tree LUT).
"""
import os, sys, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import gen_taps, corr_golden

P = corr_golden.P_PERIOD; FS_CODE = 2047.0; TARGET_RMS = 508.2
GUARD = 1; K_FLOOR = 9; THRESHOLD = 4; WINDOW = 288; TAP_OFFSET = 41


def clog2(n): return int(np.ceil(np.log2(n)))


def make_taps(cfg):
    """Return (tap_re, tap_im, lcorr, tap_offset, nnz) int arrays."""
    if cfg == "D":
        t = gen_taps.get_taps(lcorr=24)
    else:
        t = gen_taps.get_taps(lcorr=64)
    tr, ti, off = t["tap_re"].astype(np.int64), t["tap_im"].astype(np.int64), t["tap_offset"]
    L = tr.size
    if cfg in ("A", "D"):
        nnz = int(np.count_nonzero(tr) + np.count_nonzero(ti))
        return tr, ti, L, off, nnz
    if cfg == "B":                         # sign -> {-1,+1}
        return np.sign(tr).astype(np.int64), np.sign(ti).astype(np.int64), L, off, 2 * L
    if cfg == "C":                         # ternary -> deadzone 33% of per-set max
        mx = max(np.abs(tr).max(), np.abs(ti).max())
        thr = int(round(0.33 * mx))
        qr = np.where(np.abs(tr) < thr, 0, np.sign(tr)).astype(np.int64)
        qi = np.where(np.abs(ti) < thr, 0, np.sign(ti)).astype(np.int64)
        return qr, qi, L, off, int(np.count_nonzero(qr) + np.count_nonzero(qi))


def acc_w(cfg, lcorr):
    if cfg in ("A", "D"):   # 16x16 product -> 32b, +1 complex, +clog2, +guard
        return 2 * 16 + 1 + clog2(lcorr) + GUARD
    # B/C: no multiply; term is +-x (16b), complex add +1, accumulate clog2, guard
    return 16 + 1 + clog2(lcorr) + GUARD


def metric_stream(xr, xi, tr, ti):
    acc_re, acc_im = corr_golden.correlate_int(xr, xi, tr, ti)
    return corr_golden.magnitude(acc_re, acc_im)          # raw |corr| (scale-invariant ratio)


def detect(metric, off):
    """streaming periodic max-hold (mirrors corr_golden); returns m_start, peak/median."""
    pm = metric.max() / (np.median(metric[metric > 0]) if np.any(metric > 0) else 1)
    floor = int(np.median(metric[:WINDOW])) or 1
    pk_m, pk_idx, locks = -1, -1, []
    for i in range(metric.size):
        m = int(metric[i])
        if m > pk_m: pk_m, pk_idx = m, i
        if (i + 1) % P == 0:
            if pk_m >= THRESHOLD * floor: locks.append((pk_idx - off) % P)
            pk_m, pk_idx = -1, -1
        floor += (m - floor) >> K_FLOOR
    if pk_idx >= 0 and pk_m >= THRESHOLD * floor: locks.append((pk_idx - off) % P)
    return (locks[0] if locks else None), float(pm)


def load_real():
    d = np.fromfile(os.path.join(os.path.dirname(HERE), "data/framed_empty_20261121_000753.iq"),
                    dtype="<i2").astype(np.int64)
    return d[0::2], d[1::2]


def framed_base():
    t = np.fromfile(os.path.join(os.path.dirname(HERE), "artifacts/isac/tx_radar_framed.bin"),
                    dtype="<i2").astype(float)
    base = np.tile(t[0::2], 2) + 1j * np.tile(t[1::2], 2)
    return base * (TARGET_RMS / np.sqrt(np.mean(np.abs(base) ** 2)))


def awgn_vec(base, D, snr, seed):
    sig = np.roll(base, D)
    rng = np.random.default_rng(seed)
    sp = np.mean(np.abs(sig) ** 2); npow = sp / 10 ** (snr / 10)
    sig = sig + np.sqrt(npow / 2) * (rng.standard_normal(sig.size) + 1j * rng.standard_normal(sig.size))
    return np.round(sig.real).astype(np.int64), np.round(sig.imag).astype(np.int64)


def main():
    rxr, rxi = load_real()
    base = framed_base()
    import json
    man = {e["file"][:-4]: e for e in json.load(open(os.path.join(HERE, "vectors/manifest.json")))["vectors"]}
    vnames = list(man.keys())

    rows = {}
    for cfg in ("A", "B", "C", "D"):
        tr, ti, L, off, nnz = make_taps(cfg)
        # real
        mr = metric_stream(rxr, rxi, tr, ti); ms_r, pm_r = detect(mr, off)
        # 8 vectors
        vok = 0
        for v in vnames:
            z = np.load(os.path.join(HERE, "vectors/%s.npz" % v))
            m = metric_stream(z["xr"].astype(np.int64), z["xi"].astype(np.int64), tr, ti)
            ms, _ = detect(m, off)
            if ms == man[v]["expected_m_start"]: vok += 1
        # lock-limit SNR sweep (D=5003)
        limit = None
        for snr in (0, -3, -6, -9):
            fails = 0
            for seed in (11, 22, 33, 44, 55):
                xr, xi = awgn_vec(base, 5003, snr, seed)
                ms, _ = detect(metric_stream(xr, xi, tr, ti), off)
                if ms != 5003: fails += 1
            if fails == 0:
                limit = snr           # still all-lock at this snr; keep going lower
            else:
                break
        rows[cfg] = dict(L=L, nnz=nnz, ms_r=ms_r, pm_r=pm_r, vok=vok,
                         lock_limit=limit, acc_w=acc_w(cfg, L),
                         dsp=(4 * L * 2 if cfg in ("A", "D") else 0))
        print(f"{cfg}: L={L} nnz={nnz} real_m_start={ms_r} peak/med={pm_r:.1f} "
              f"vec_ok={vok}/8 lock_limit_snr={limit} dB ACC_W={rows[cfg]['acc_w']} DSP={rows[cfg]['dsp']}")
    return rows


if __name__ == "__main__":
    main()
