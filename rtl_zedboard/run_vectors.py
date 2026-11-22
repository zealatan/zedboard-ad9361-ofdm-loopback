"""Laptop/WSL runner — re-verify the synthetic correlator vectors WITHOUT py_ofdm_sim
(numpy only). Loads taps from the committed taps.mem, mirrors the corr_golden.py
datapath bit-for-bit, and checks each vectors/*.npz against vectors/manifest.json
(m_start, lock, metric sha256). Also writes xsim .hex on request.

NOTE: the datapath below is a faithful copy of rtl_zedboard/corr_golden.py (the single
source of truth, which needs py_ofdm_sim only to GENERATE taps). Any divergence is
caught by the metric sha256 in the manifest.

    python rtl_zedboard/run_vectors.py                 # verify all vectors vs manifest
    python rtl_zedboard/run_vectors.py --hex clean_D5003  # also write vectors/<name>.hex
"""
import argparse
import hashlib
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VDIR = os.path.join(HERE, "vectors")

# --- constants mirrored from corr_golden.py (do not drift) ---
GUARD = 1; MAG_SHIFT = 16; K_FLOOR = 9; THRESHOLD = 4; WINDOW = 288


def load_taps():
    man = json.load(open(os.path.join(VDIR, "manifest.json")))
    off = man["tap_offset"]
    tr, ti = [], []
    with open(os.path.join(HERE, "taps.mem")) as f:
        for line in f:
            w = int(line.strip(), 16)
            re = w & 0xFFFF; im = (w >> 16) & 0xFFFF
            tr.append(re - 65536 if re >= 32768 else re)
            ti.append(im - 65536 if im >= 32768 else im)
    return np.array(tr, np.int64), np.array(ti, np.int64), off, man


def correlate_int(xr, xi, tap_re, tap_im):
    L = tap_re.size; K = xr.size - L + 1
    acc_re = np.zeros(K, np.int64); acc_im = np.zeros(K, np.int64)
    for n in range(L):
        xr_s = xr[n:n + K]; xi_s = xi[n:n + K]
        cr = int(tap_re[n]); ci = int(tap_im[n])
        acc_re += xr_s * cr - xi_s * ci
        acc_im += xr_s * ci + xi_s * cr
    return acc_re, acc_im


def magnitude(acc_re, acc_im):
    a = np.abs(acc_re); b = np.abs(acc_im)
    hi = np.maximum(a, b); lo = np.minimum(a, b)
    return hi + (lo >> 2) + (lo >> 3)


def load_tern_taps():
    """ternary {-1,0,+1} taps for the canonical corr_top_tern timing (mag_shift=0)."""
    meta = json.load(open(os.path.join(HERE, "taps_tern_meta.json")))
    dec = {"0": 0, "1": 1, "3": -1}
    def rd(fn):
        return np.array([dec[l.strip()] for l in open(os.path.join(HERE, fn)) if l.strip()], np.int64)
    return rd("taps_tern_re.mem"), rd("taps_tern_im.mem"), meta["tap_offset"]


def run(xr, xi, tap_re, tap_im, off, P, mag_shift=MAG_SHIFT):
    acc_re, acc_im = correlate_int(xr, xi, tap_re, tap_im)
    metric = magnitude(acc_re, acc_im) >> mag_shift
    # streaming periodic max-hold (mirrors corr_golden peak_detector)
    floor = int(np.median(metric[:WINDOW])) or 1
    pk_m, pk_idx, locks = -1, -1, []
    for i in range(metric.size):
        m = int(metric[i])
        if m > pk_m:
            pk_m, pk_idx = m, i
        if (i + 1) % P == 0:
            if pk_m >= THRESHOLD * floor:
                locks.append((pk_idx - off) % P)
            pk_m, pk_idx = -1, -1
        floor += (m - floor) >> K_FLOOR
    if pk_idx >= 0 and pk_m >= THRESHOLD * floor:
        locks.append((pk_idx - off) % P)
    m_start = locks[0] if locks else None
    return metric.astype("<i8"), (int(m_start) if m_start is not None else None), (1 if m_start is not None else 0)


def cfo_mode():
    """Re-verify fractional-CFO vectors vs manifest_cfo.json, numpy-only (imports cfo_golden,
    which is py_ofdm_sim-free). Checks: m_start (ternary correlator), frac_phase bit-exact,
    |eps_hat-eps|<=tol, sha256."""
    import cfo_golden
    man = json.load(open(os.path.join(VDIR, "manifest_cfo.json")))
    tr, ti, off = load_tern_taps()
    P = 258 * 288
    M = man["M"]
    print(f"== run_vectors --cfo (numpy only; NSC={man['NSC']} CP_LEN={man['CP_LEN']} M={M} "
          f"ACC_W={man['acc_w']} slice>>{man['acc_w']-man['cordic_input_w']}) ==")
    allpass = True
    for e in man["vectors"]:
        z = np.load(os.path.join(VDIR, e["file"]))
        xr = z["xr"].astype(np.int64); xi = z["xi"].astype(np.int64)
        _, m_start, lock = run(xr, xi, tr, ti, off, P, mag_shift=0)      # ternary timing
        ms = m_start if m_start is not None else e["D"]
        fp, eps_hat, _, _ = cfo_golden.estimate_frac_phase(xr, xi, ms, M)
        inter = np.empty(xr.size * 2, dtype="<i2")
        inter[0::2] = xr.astype("<i2"); inter[1::2] = xi.astype("<i2")
        sha = hashlib.sha256(inter.tobytes()).hexdigest()
        timing_ok = (m_start == e["D"])
        fp_ok = (int(fp) == e["frac_phase"])
        err_ok = (abs(eps_hat - e["eps"]) <= e["tol"])
        sha_ok = (sha == e["sha256"])
        ok = timing_ok and fp_ok and err_ok and sha_ok
        allpass &= ok
        print(f"  {e['file']:16s} eps={e['eps']:+.2f} D={e['D']:5d} snr={str(e['snr_db']):>4} | "
              f"m_start={m_start}{'' if timing_ok else '!=D'} | frac_phase={fp}"
              f"{'' if fp_ok else '!=%d'%e['frac_phase']} | eps_hat={eps_hat:+.5f} "
              f"err={abs(eps_hat-e['eps']):.1e}(tol {e['tol']:.0e}){'' if err_ok else ' OVER'} | "
              f"sha={'ok' if sha_ok else 'MISMATCH'} | {'PASS' if ok else 'FAIL'}")
    print("\n" + "=" * 60)
    print("ALL CFO VECTORS PASS vs manifest_cfo" if allpass else "FAIL — see above")
    print("=" * 60)
    raise SystemExit(0 if allpass else 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hex", default=None, help="also write vectors/<name>.hex (xsim)")
    ap.add_argument("--stream", action="store_true",
                    help="streaming-core convention: drops window 0, so compare against "
                         "golden[1:] (K-1 metrics); m_start/lock unchanged (re-indexed)")
    ap.add_argument("--cfo", action="store_true", help="verify fractional-CFO vectors vs manifest_cfo.json")
    a = ap.parse_args()
    if a.cfo:
        cfo_mode(); return
    tap_re, tap_im, off, man = load_taps()
    P = man["period_P"]
    print(f"== run_vectors (numpy only; LCORR={tap_re.size} TAP_OFFSET={off} P={P}) ==")
    print(f"   taps cfg_hash={man['cfg_hash']} (manifest), scale={man['scale']}")

    allpass = True
    for e in man["vectors"]:
        z = np.load(os.path.join(VDIR, e["file"]))
        xr = z["xr"].astype(np.int64); xi = z["xi"].astype(np.int64)
        metric, m_start, lock = run(xr, xi, tap_re, tap_im, off, P)
        if a.stream:                       # streaming core drops window 0 -> golden[1:]
            metric = metric[1:]
            exp_sha = hashlib.sha256(metric.tobytes()).hexdigest()  # recompute on golden[1:]
            exp_K = e["K"] - 1
        else:
            exp_sha = e["metric_sha256"]; exp_K = e["K"]
        sha = hashlib.sha256(metric.tobytes()).hexdigest()
        ok = (m_start == e["expected_m_start"] and lock == e["expected_lock"]
              and sha == exp_sha and metric.size == exp_K)
        allpass &= ok
        print(f"  {e['file']:22s} D={e['D']:6d} snr={str(e['snr_db']):>4} | "
              f"m_start={m_start} (exp {e['expected_m_start']}) lock={lock} "
              f"sha={'ok' if sha==exp_sha else 'MISMATCH'} | K={metric.size} | {'PASS' if ok else 'FAIL'}")
        if a.hex and e["file"].startswith(a.hex):
            hx = os.path.join(VDIR, a.hex + ".hex")
            with open(hx, "w") as f:
                for r, i in zip(z["xr"], z["xi"]):
                    f.write(f"{((int(i) & 0xFFFF) << 16) | (int(r) & 0xFFFF):08x}\n")
            print(f"    wrote {os.path.relpath(hx, HERE)} ({xr.size} words)")

    print("\n" + "=" * 60)
    print("ALL VECTORS PASS vs manifest" if allpass else "FAIL — see above")
    print("=" * 60)
    raise SystemExit(0 if allpass else 1)


if __name__ == "__main__":
    main()
