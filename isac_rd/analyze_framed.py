"""MAIN ISAC analysis on the preamble-framed waveform — (PC)-based timebase (default).

Frame alignment uses the (PC) PHY preamble correlator by default; pass
--use-legacy-align to use the (A) full-buffer circular correlator instead. Either way
the OTHER method's offset is also computed and printed, so (PC)==(A) equivalence is
reported every run.

Modes:
  (default) real capture : python isac_rd/analyze_framed.py [data/framed_empty_*.npz]
                           -> leakage sigma, 1st-order MTI residual floor, RD.
  --synth                : synthetic 2-target offset-0 regression through the (PC) path
                           (leakage@0 sets the timebase; targets at 60 m/+120, 120 m/-240).

  flags: --use-legacy-align   align with (A) instead of (PC) (both offsets printed)
"""
import argparse
import glob
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "isac_rd"))
import align
import mti_analysis as mti
import rd_processing as rdp
from chan_sim import simulate_rx, range_to_delay_samples, velocity_to_doppler_hz

C = rdp.C
FC = 2.4e9


def load_framed_artifacts():
    meta = np.load(os.path.join(REPO, "artifacts/isac/tx_meta_framed.npz"), allow_pickle=True)
    grid = np.load(os.path.join(REPO, "artifacts/isac/tx_grid_framed.npy"))
    t = np.fromfile(os.path.join(REPO, "artifacts/isac/tx_radar_framed.bin"), dtype="<i2").astype(float)
    framed = t[0::2] + 1j * t[1::2]
    return dict(M=int(meta["M"]), sym=int(meta["sym_len"]), ds=int(meta["data_start_frame"]),
                nsc=int(meta["nsc"]), cp=int(meta["cp"]), active=meta["active"], grid=grid, framed=framed)


def align_and_slice(rx, art, use_legacy):
    """Find m_start (PC default / A legacy), print BOTH for equivalence, slice data frames."""
    M, sym, ds = art["M"], art["sym"], art["ds"]
    P = M * sym
    n_data = M - ds
    ms_g, pk_g = align.preamble_m_start(rx, M, sym)
    ms_a, pk_a = align.legacy_m_start(rx, art["framed"], art["grid"], M, sym)
    print(f"  (PC) m_start={ms_g} (peak/med {pk_g:.1f})  |  (A) m_start={ms_a} (peak/med {pk_a:.1f})  "
          f"|  equal={ms_g == ms_a}")
    use = ms_a if use_legacy else ms_g
    chosen = "A(legacy)" if use_legacy else "PC(preamble)"
    rx_data, dstart = align.slice_data_frames(rx, use, sym, ds, n_data, P)
    print(f"  aligning with {chosen}: m_start={use} -> data_start={dstart}, {n_data} data frames")
    return rx_data, art["grid"][:, ds:], (ms_g == ms_a)


def rd_metrics(rx_data, data_grid, art, fs):
    nsc, cp, active = art["nsc"], art["cp"], art["active"]
    H = mti.reciprocal_H(rx_data, data_grid, nsc, cp, active)
    rng = np.fft.ifft(H, axis=0)
    rbin = int(np.argmax(np.abs(rng).mean(axis=1)))
    leak = rng[rbin, :]; ph = np.unwrap(np.angle(leak)); m = np.arange(len(ph))
    slope, b = np.polyfit(m, ph, 1); t_sym = (nsc + cp) / fs
    cfo = slope / (2 * np.pi * t_sym); sigma = float(np.std(ph - (slope * m + b)))
    rd0, _ = mti.rd_from_H(H); rd1, _ = mti.rd_from_H(mti.mti_1st(H))
    ref = np.abs(rd0).max(); floor = 20 * np.log10((np.abs(rd1) / ref).max() + 1e-18)
    return dict(rbin=rbin, cfo=cfo, sigma=sigma, floor=floor, rd0=rd0, H=H, t_sym=t_sym)


def run_real(path, art, use_legacy):
    z = np.load(path, allow_pickle=True)
    rx = z["iq"].astype(complex); fs = float(z["fs"])
    print(f"== REAL framed capture: {os.path.basename(path)}  ({rx.size} samp, fs={fs/1e6:.2f} MSPS) ==")
    rx_data, data_grid, equal = align_and_slice(rx, art, use_legacy)
    met = rd_metrics(rx_data, data_grid, art, fs)
    print(f"\n  leakage range bin {met['rbin']} = {met['rbin']*C/(2*fs):.2f} m, CFO {met['cfo']:+.1f} Hz")
    print(f"  leakage jitter sigma      = {met['sigma']:.4f} rad   [prior empty 0.0058]")
    print(f"  1st-order MTI residual floor = {met['floor']:.1f} dB   [prior empty -54.6]")
    sig_ok = met["sigma"] < 0.02; flr_ok = met["floor"] < -40
    ok = equal and sig_ok and flr_ok
    print(f"\n  REGRESSION: (PC)==(A)={equal}, sigma_ok={sig_ok} (<0.02), floor_ok={flr_ok} (<-40 dB)  "
          f"-> {'PASS' if ok else 'FAIL'}")
    return ok


def run_synth(art, use_legacy):
    fs = 30.72e6
    print(f"== SYNTH 2-target offset-0 regression through the {'(A)' if use_legacy else '(PC)'} path ==")
    # leakage@0 sets the timebase; two canonical targets as in run_demo
    tgts = [dict(range_m=0.0, velocity_ms=0.0, atten_db=0.0),
            dict(range_m=60.0, velocity_ms=120.0, atten_db=8.0),
            dict(range_m=120.0, velocity_ms=-240.0, atten_db=8.0)]
    rx, _ = simulate_rx(art["framed"], tgts, fs, FC, snr_db=20.0, seed=5)
    rx_data, data_grid, equal = align_and_slice(rx, art, use_legacy)
    met = rd_metrics(rx_data, data_grid, art, fs)
    rd0 = met["rd0"]; mag = np.abs(rd0)
    r_ax, dR = rdp.range_axis(art["nsc"], fs)
    v_ax, dV, _ = rdp.velocity_axis(rd0.shape[1], met["t_sym"], FC)
    zc = rd0.shape[1] // 2
    mov = mag.copy(); mov[:, zc - 1:zc + 2] = 0.0
    results = []
    print("\n  tgt | injected        | detected                 | dR,dv bin | sign")
    for name, R, V in [("A", 60.0, 120.0), ("B", 120.0, -240.0)]:
        half = (v_ax > 0) if V > 0 else (v_ax < 0)
        reg = np.where(half[None, :], mov, 0.0)
        rb, db = np.unravel_index(np.argmax(reg), reg.shape)
        drb = abs(r_ax[rb] - R) <= dR * 1.5
        dvb = (v_ax[db] > 0) == (V > 0) and abs(abs(v_ax[db]) - abs(V)) <= dV * 1.5
        results.append(drb and dvb)
        print(f"   {name}  | {R:5.0f} m,{V:+5.0f} m/s | {r_ax[rb]:6.2f} m,{v_ax[db]:+7.1f} m/s | "
              f"{'0,0' if drb and dvb else 'OFF'}      | {'OK' if (v_ax[db]>0)==(V>0) else 'X'}")
    leak_ok = tuple(np.unravel_index(np.argmax(mag), mag.shape)) == (0, zc)   # global RD peak at range0/0-Doppler
    ok = equal and all(results) and leak_ok
    print(f"\n  leakage@range0={leak_ok}, both targets offset-0={all(results)}, (PC)==(A)={equal}  "
          f"-> {'PASS' if ok else 'FAIL'}")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture", nargs="?", default=None)
    ap.add_argument("--synth", action="store_true")
    ap.add_argument("--use-legacy-align", action="store_true",
                    help="align with (A) full-buffer xcorr instead of the default (PC) preamble correlator")
    a = ap.parse_args()
    art = load_framed_artifacts()
    if a.synth:
        ok = run_synth(art, a.use_legacy_align)
    else:
        path = a.capture or sorted(glob.glob(os.path.join(REPO, "data", "framed_empty_*.npz")))[-1]
        ok = run_real(path, art, a.use_legacy_align)
    print("=" * 72)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
