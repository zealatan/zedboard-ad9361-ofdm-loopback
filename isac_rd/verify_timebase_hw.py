"""STEP 3 — hardware timebase verification on a real framed empty-room capture.

Reproduces the offline STEP 2 equivalence on measured IQ, and checks the preamble
did not break Range-Doppler.

  1. (PC) preamble correlator on the capture: does it LOCK? m_start, peak/med.
     Multiple preamble occurrences recur every period P=M*sym; check the intra-period
     position is CONSISTENT across them (jitter = preamble-SNR deficit signal).
  2. (A) frame_align (UNMODIFIED) on the same capture, per period -> integer offset.
     PASS if (PC) intra-position == (A) m_start (measured equivalence).
  3. RD intact: slice DATA frames at the (PC) offset -> reciprocal filtering ->
     leakage sigma + 1st-order MTI residual floor; compare to the known empty-room
     (sigma=0.0058 rad, floor=-54.6 dB).

    python isac_rd/verify_timebase_hw.py [data/framed_empty_<ts>.npz]
"""
import glob
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "isac_rd"))
import mti_analysis as mti
import rd_processing as rdp
from analyze_empty_room import frame_align            # UNMODIFIED (A)

PY_OFDM = os.environ.get("PY_OFDM_PATH")
if not PY_OFDM:
    sys.exit('PY_OFDM_PATH not set: point it at a PY_OFDM checkout (external dependency, not in this repo; see README "Reproducibility limits")')
sys.path.insert(0, PY_OFDM)
from py_ofdm_sim.config import OFDMConfig
from py_ofdm_sim.sync import generate_sync_blocks, sync_correlation_metric

C = rdp.C
FC = 2.4e9
KNOWN_SIGMA = 0.0058      # prior empty-room jitter (rad)
KNOWN_FLOOR = -54.6       # prior empty-room MTI residual floor (dB)


def load():
    p = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob(os.path.join(REPO, "data", "framed_empty_*.npz")))[-1]
    z = np.load(p, allow_pickle=True)
    iq = z["iq"].astype(complex); fs = float(z["fs"]); sym = int(z["sym_len"])
    nsc = int(z["nsc"]); cp = int(z["cp"])
    meta = np.load(os.path.join(REPO, "artifacts/isac/tx_meta_framed.npz"), allow_pickle=True)
    M = int(meta["M"]); ds = int(meta["data_start_frame"]); npre = int(meta["n_preamble"])
    grid = np.load(os.path.join(REPO, "artifacts/isac/tx_grid_framed.npy"))
    t = np.fromfile(os.path.join(REPO, "artifacts/isac/tx_radar_framed.bin"), dtype="<i2").astype(float)
    framed = t[0::2] + 1j * t[1::2]
    active = meta["active"]
    return os.path.basename(p), iq, fs, sym, nsc, cp, M, ds, npre, grid, framed, active


def find_recurring_peaks(metric, P, n_expect):
    """Greedy top peaks with >=P/2 separation; return sorted positions."""
    m = metric.copy(); peaks = []
    for _ in range(n_expect):
        k = int(np.argmax(m))
        peaks.append(k)
        lo = max(0, k - P // 2); hi = min(m.size, k + P // 2)
        m[lo:hi] = 0.0
    return sorted(peaks)


def main():
    name, iq, fs, sym, nsc, cp, M, ds, npre, grid, framed, active = load()
    c = OFDMConfig()
    P = M * sym
    n_per = iq.size // P
    print("=" * 84)
    print(f"HW TIMEBASE VERIFY  capture={name}  samples={iq.size} ({iq.size/sym:.0f} frames, "
          f"~{iq.size/P:.2f} TX periods of P={P})  fs={fs/1e6:.2f} MSPS")

    # ---------- 1. (PC) preamble correlator ----------
    m_block = generate_sync_blocks(c)[0]
    metric = sync_correlation_metric(iq, m_block)
    med = np.median(metric)
    g_peak = int(np.argmax(metric)); g_pm = metric.max() / med
    n_expect = max(1, min(n_per, 4))
    peaks = find_recurring_peaks(metric, P, n_expect)
    intra = [pk % P for pk in peaks]
    pm_each = [metric[pk] / med for pk in peaks]
    intra_consistent = (max(intra) - min(intra)) if len(intra) > 1 else 0
    print("\n--- 1. (PC) preamble correlator ---")
    print(f"  global m_start = {g_peak}  (intra-period {g_peak % P})")
    print(f"  peak/med = {g_pm:.1f}   [offline synth ~20; (A) full-buffer ~304-320]")
    print(f"  recurring preamble peaks (abs): {peaks}")
    print(f"  intra-period positions: {intra}  -> spread {intra_consistent} samp")
    print(f"  per-peak peak/med: {[round(x,1) for x in pm_each]}")
    lock = g_pm > 4.0 and intra_consistent <= 2
    print(f"  LOCK: {lock}  ({'stable argmax, consistent across periods' if lock else 'WEAK — preamble SNR deficit'})")

    # ---------- 2. (A) frame_align per period, equivalence ----------
    print("\n--- 2. (A) full-buffer circular xcorr (per period) vs (PC) ---")
    print(f"  {'period':>6} | {'(A) off':>8} | {'(A) m_start':>11} | {'(PC) intra':>10} | match")
    a_intra = []
    allmatch = True
    for k in range(min(n_per, 4)):
        blk = iq[k * P:(k + 1) * P]
        _, _, info = frame_align(blk, framed, grid, sym, M)
        a_ms = (P - info["off"]) % P
        a_intra.append(a_ms)
        gi = g_peak % P
        ok = (a_ms == gi)
        allmatch &= ok
        print(f"  {k:>6} | {info['off']:>8} | {a_ms:>11} | {gi:>10} | {'PASS' if ok else 'off '+str(a_ms-gi)}")
    a_consistent = (max(a_intra) - min(a_intra)) if len(a_intra) > 1 else 0
    print(f"  (A) intra consistent across periods: spread {a_consistent} samp")
    print(f"  (PC)==(A) integer offset: {'ALL PASS' if allmatch else 'MISMATCH'}")

    # ---------- 3. RD intact at the (PC) offset ----------
    print("\n--- 3. RD intact (preamble-driven slice -> data-only reciprocal filter) ---")
    data_grid = grid[:, ds:]; n_data = data_grid.shape[1]
    m0 = g_peak % P
    # pick the first period that has a full data block after its preamble
    data_start = m0 + npre * sym
    while data_start + n_data * sym > iq.size:
        data_start -= P
    if data_start < 0:
        print("  not enough samples for a full data block after the preamble -> cannot RD")
        verdict = False
    else:
        rx_data = iq[data_start: data_start + n_data * sym]
        H = mti.reciprocal_H(rx_data, data_grid, nsc, cp, active)
        rng_prof = np.fft.ifft(H, axis=0)
        pr = np.abs(rng_prof).mean(axis=1); rbin = int(np.argmax(pr))
        leak = rng_prof[rbin, :]; ph = np.unwrap(np.angle(leak)); mfr = np.arange(len(ph))
        slope, b = np.polyfit(mfr, ph, 1)
        t_sym = sym / fs; cfo_hz = slope / (2 * np.pi * t_sym)
        sigma = float(np.std(ph - (slope * mfr + b)))
        rd0, _ = mti.rd_from_H(H); rd1, _ = mti.rd_from_H(mti.mti_1st(H))
        ref = np.abs(rd0).max(); floor_max = 20 * np.log10((np.abs(rd1) / ref).max() + 1e-18)
        print(f"  data_start={data_start} (period {(data_start)//P}), {n_data} data frames")
        print(f"  leakage range bin {rbin} = {rbin*C/(2*fs):.2f} m, CFO {cfo_hz:+.1f} Hz")
        print(f"  leakage jitter sigma = {sigma:.4f} rad   [known empty {KNOWN_SIGMA}]")
        print(f"  1st-order MTI residual floor = {floor_max:.1f} dB   [known empty {KNOWN_FLOOR}]")
        sigma_ok = sigma < 0.02               # same order as known empty
        floor_ok = floor_max < -40            # same detectability regime
        print(f"  RD intact: sigma_ok={sigma_ok} (<0.02), floor_ok={floor_ok} (<-40 dB)")
        verdict = sigma_ok and floor_ok

    # ---------- verdict ----------
    print("\n" + "=" * 84)
    overall = lock and allmatch and verdict
    if overall:
        print("STEP 3 VERDICT: PASS -> timebase unification confirmed ON HARDWARE.")
        print("  (PC) locks on real IQ, (PC)==(A) integer offset, RD not broken. A (crutch) retirable.")
    else:
        why = []
        if not lock: why.append("(PC) weak lock -> boost preamble power/length")
        if not allmatch: why.append("(PC)!=(A) -> investigate index shift")
        if not verdict: why.append("RD degraded -> preamble disturbed leakage/MTI")
        print(f"STEP 3 VERDICT: HOLD -> {'; '.join(why)}. (A) preserved, rollback safe.")
    print("=" * 84)


if __name__ == "__main__":
    main()
