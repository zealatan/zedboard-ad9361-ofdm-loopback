"""STEP 2 — offline timebase-equivalence check (NO hardware).

Question: on the SAME framed waveform, does the PHY preamble correlator (PC) and
the ISAC full-buffer circular correlator (A, frame_align, UNMODIFIED) point to the
same integer sample as "frame-0 start"?

Hardware model: the no-OS TX loops tx_radar_framed.bin cyclically and the RX grabs
L contiguous samples at an arbitrary phase D -> rx = np.roll(framed, D) exactly.
So a circular shift is the faithful capture model (no edge effects).

  (PC) detect_sync_start_by_correlation(rx, 'm')  -> m-block start index in rx
  (A)  frame_align(rx, framed, grid, sym, M).off  -> circular lag;
       the m-block (tx sample 0) sits in rx at (L - off) % L.

PASS = for every tested D, both report exactly D.

Also: a small end-to-end RD check proving the preamble does NOT break Range-Doppler
(preamble detected -> data frames sliced -> reciprocal filtering on DATA ONLY -> peak
lands on the injected target bin).

    python isac_rd/verify_timebase.py
"""
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "isac_rd"))
import run_demo
import rd_processing as rdp
from chan_sim import simulate_rx, range_to_delay_samples, velocity_to_doppler_hz
from analyze_empty_room import frame_align            # UNMODIFIED (A)

PY_OFDM = os.environ.get("PY_OFDM_PATH")
if not PY_OFDM:
    sys.exit('PY_OFDM_PATH not set: point it at a PY_OFDM checkout (external dependency, not in this repo; see README "Reproducibility limits")')
sys.path.insert(0, PY_OFDM)
from py_ofdm_sim.config import OFDMConfig
from py_ofdm_sim.sync import detect_sync_start_by_correlation   # (PC), B = port of C golden

FC = 2.4e9


def load_framed():
    meta = np.load(os.path.join(REPO, "artifacts/isac/tx_meta_framed.npz"), allow_pickle=True)
    sym = int(meta["sym_len"]); M = int(meta["M"]); ds = int(meta["data_start_frame"])
    grid = np.load(os.path.join(REPO, "artifacts/isac/tx_grid_framed.npy"))
    d = np.fromfile(os.path.join(REPO, "artifacts/isac/tx_radar_framed.bin"), dtype="<i2").astype(float)
    framed = d[0::2] + 1j * d[1::2]     # what the DAC actually sends (int16-quantized)
    return framed, grid, sym, M, ds, meta


def equivalence_gate(framed, grid, sym, M):
    c = OFDMConfig()
    L = framed.size
    delays = [0, 137, 288, 1000, 5003, 37000]      # frame-aligned + arbitrary phases
    print("=" * 84)
    print(f"EQUIVALENCE GATE  (L={L}, sym={sym}, M={M})")
    print(f"{'D (true)':>9} | {'(PC) m_start':>12} | {'(PC) gold':>10} | {'(A) off':>9} | "
          f"{'(A) m_start':>12} | {'A peak/med':>10} | {'(PC) pk/med':>11} | match")
    allpass = True
    for D in delays:
        rx = np.roll(framed, D)
        m_start, m_pk = detect_sync_start_by_correlation(rx, c, which="m")
        g_start, _ = detect_sync_start_by_correlation(rx, c, which="gold")
        # peak/median for (PC) m-correlation, for a fair sharpness number vs A's 304
        from py_ofdm_sim.sync import sync_correlation_metric, generate_sync_blocks
        mmetric = sync_correlation_metric(rx, generate_sync_blocks(c)[0])
        ga_pm = mmetric.max() / np.median(mmetric)
        _, _, info = frame_align(rx, framed, grid, sym, M)
        off = info["off"]; A_mstart = (L - off) % L
        ok = (m_start == D) and (A_mstart == D) and (g_start == (D + sym) % L)
        allpass &= ok
        print(f"{D:>9} | {m_start:>12} | {g_start:>10} | {off:>9} | {A_mstart:>12} | "
              f"{info['peak']:>10.0f} | {ga_pm:>11.0f} | {'PASS' if ok else 'FAIL'}")
    print("-" * 84)
    print(f"  clean circular-shift gate: {'ALL PASS' if allpass else 'FAIL'}")
    return allpass


def noise_robustness(framed, grid, sym, M):
    c = OFDMConfig(); L = framed.size; D = 5003
    print("\nNOISE ROBUSTNESS  (D=5003 fixed, AWGN added)")
    print(f"{'SNR dB':>7} | {'(PC) m_start':>12} | {'(A) m_start':>12} | match")
    rng = np.random.default_rng(0)
    for snr in (30, 20, 10, 0):
        rx = np.roll(framed, D)
        p = np.mean(np.abs(rx) ** 2); npow = p / 10 ** (snr / 10)
        rx = rx + np.sqrt(npow / 2) * (rng.standard_normal(L) + 1j * rng.standard_normal(L))
        m_start, _ = detect_sync_start_by_correlation(rx, c, which="m")
        _, _, info = frame_align(rx, framed, grid, sym, M)
        A_mstart = (L - info["off"]) % L
        print(f"{snr:>7} | {m_start:>12} | {A_mstart:>12} | "
              f"{'PASS' if (m_start == D and A_mstart == D) else 'off by '+str((m_start-D, A_mstart-D))}")


def rd_still_works(framed, grid, sym, M, ds):
    """Unified flow: (PC) detects preamble -> slice DATA frames -> RD on data only.
    Proves preamble prepend + data-only reciprocal filtering recovers the target."""
    c = OFDMConfig()
    cfg = run_demo.read_ofdm_config()
    nsc, cp, fs = cfg["nsc"], cfg["cp_len"], cfg["fs"]
    data_grid = grid[:, ds:]                     # 256 data columns (preamble excluded)
    n_data = data_grid.shape[1]

    # Physically faithful radar scene: a strong DIRECT leakage path at range 0
    # (the TX->RX coupling that sets the timebase) + a weaker moving target at 60 m.
    # (PC) locks to the leakage preamble (earliest, strongest) -> timebase = reference;
    # the target then appears at its RELATIVE range/Doppler, exactly as on hardware.
    tgt = [dict(range_m=0.0, velocity_ms=0.0, atten_db=0.0),      # direct leakage
           dict(range_m=60.0, velocity_ms=120.0, atten_db=12.0)]  # moving target
    rx, tinfo = simulate_rx(framed, tgt, fs, FC, snr_db=20.0, seed=3)

    # unified timebase: find preamble, data starts NUM_SYN_BLOCKS blocks later
    m_start, _ = detect_sync_start_by_correlation(rx, c, which="m")
    data_start = m_start + c.NUM_SYN_BLOCKS * sym
    rx_data = rx[data_start: data_start + n_data * sym]
    n_use = rx_data.size // sym                   # whole data frames available after the delay
    rx_data = rx_data[: n_use * sym]
    data_grid = data_grid[:, :n_use]              # keep grid aligned to the sliced frames
    print("\nRD-STILL-WORKS  (preamble-driven timebase -> data-only RD)")
    print(f"  (PC) m_start={m_start} (expect 0, leakage sets timebase), "
          f"data_start={data_start}, sliced {n_use} data frames")

    rd = rdp.process_rd(rx_data, data_grid, nsc, cp, active_mask=cfg["active"])
    r_ax, dR = rdp.range_axis(nsc, fs)
    t_sym = sym / fs
    v_ax, dV, v_max = rdp.velocity_axis(rd.shape[1], t_sym, FC)
    mag = np.abs(rd)
    # leakage sits at range0 / 0-Doppler; isolate the MOVING target (as real detection does)
    zc = rd.shape[1] // 2
    mov = mag.copy(); mov[:, zc - 1: zc + 2] = 0.0            # null 0-Doppler column
    r_bin, d_bin = np.unravel_index(np.argmax(mov), mov.shape)
    lk_r, lk_d = np.unravel_index(np.argmax(mag), mag.shape)
    print(f"  leakage peak : range {r_ax[lk_r]:.2f} m, v {v_ax[lk_d]:+.1f} m/s (expect 0, 0)")
    print(f"  target peak  : range {r_ax[r_bin]:.2f} m, v {v_ax[d_bin]:+.1f} m/s "
          f"(dV={dV:.1f})  | injected 60 m, +120 m/s")
    range_ok = abs(r_ax[r_bin] - 60.0) <= dR * 1.5
    v_ok = (v_ax[d_bin] > 0) and abs(abs(v_ax[d_bin]) - 120.0) <= dV * 1.5
    leak_ok = (lk_r == 0) and (abs(v_ax[lk_d]) <= dV)
    print(f"  RD intact: leakage_at_origin={leak_ok}, target_range_ok={range_ok}, target_doppler_ok={v_ok}")
    return range_ok and v_ok and leak_ok


def main():
    framed, grid, sym, M, ds, meta = load_framed()
    print(f"loaded framed TX: {framed.size} samp, {M} frames, data_start_frame={ds}")
    g1 = equivalence_gate(framed, grid, sym, M)
    noise_robustness(framed, grid, sym, M)
    g2 = rd_still_works(framed, grid, sym, M, ds)
    print("\n" + "=" * 84)
    verdict = g1 and g2
    print(f"STEP 2 VERDICT: {'PASS -> timebase equivalent, safe to go to hardware (STEP 3)' if verdict else 'FAIL -> STOP, do not capture'}")
    print("=" * 84)
    sys.exit(0 if verdict else 1)


if __name__ == "__main__":
    main()
