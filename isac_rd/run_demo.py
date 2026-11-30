"""ISAC step 1 — Range-Doppler demo on synthetic IQ (no hardware).

Reuses the repo's OFDM parameters AND active-subcarrier allocation (read from
py_ofdm_sim.config / py_ofdm_sim.subcarrier — the same code the loopback waveform
uses), builds N_frame OFDM frames with those parameters and 16-QAM, pushes them
through the synthetic channel, runs stabilized reciprocal-filtering RD, and
verifies every injected (range, velocity) lands on the correct RD bin.

    python isac_rd/run_demo.py [--fs HZ] [--fc HZ] [--n-frame N]

Judgment is NOT "does the picture look nice" — it is the 3-number table + asserts
(injected vs detected-peak vs theoretical bin, within +/-1 bin, correct sign).
Hardware/IIO, GUI, RTL are out of scope for this step.
"""
import argparse
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(__file__))
import chan_sim
import rd_processing as rdp

C = 299_792_458.0
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY_OFDM = os.environ.get("PY_OFDM_PATH")
if not PY_OFDM:
    sys.exit('PY_OFDM_PATH not set: point it at a PY_OFDM checkout (external dependency, not in this repo; see README "Reproducibility limits")')


def read_ofdm_config():
    """Read NSC/CP_LEN/FS/bits AND the active-subcarrier mask from the repo's
    OFDM config + subcarrier allocation code (no hardcoding). The active set is
    whatever get_pilot_data_indexes() returns (data + pilots); DC/guard stay null.
    tx.py maps the centred spectrum to FFT bins via ifftshift, so the mask is
    returned in the FFT-bin domain (index 0 = DC)."""
    sys.path.insert(0, PY_OFDM)
    from py_ofdm_sim.config import OFDMConfig
    from py_ofdm_sim.subcarrier import get_pilot_data_indexes
    c = OFDMConfig()
    data_idx, pilot_idx = get_pilot_data_indexes(c.NSC, c.NUM_PILOTS, c.guard_edges)
    active_centered = np.zeros(c.NSC, dtype=bool)
    active_centered[data_idx] = True
    active_centered[pilot_idx] = True
    active_fftbin = np.fft.ifftshift(active_centered)   # match tx.py ifftshift
    return dict(nsc=c.NSC, cp_len=c.CP_LEN, fs=float(c.FS),
                bits_per_sym=c.TX_BITS_PER_SYMBOL, active=active_fftbin,
                source="py_ofdm_sim.config.OFDMConfig + py_ofdm_sim.subcarrier.get_pilot_data_indexes")


def gray16():
    g = np.array([-3, -1, 3, 1])
    pts = np.array([complex(i, q) for i in g for q in g])
    return pts / np.sqrt((np.abs(pts) ** 2).mean())


def generate_frames(nsc, cp_len, n_frame, active, seed=1):
    """Return (tx_stream, tx_grid): concatenated OFDM sample stream and the
    transmitted freq-domain grid X[k,m] (nsc, n_frame) with INACTIVE subcarriers
    forced to 0 (DC/guard), exactly as the real waveform occupies the band."""
    rng = np.random.default_rng(seed)
    const = gray16()
    X = np.zeros((nsc, n_frame), dtype=complex)
    na = int(active.sum())
    X[active, :] = const[rng.integers(0, 16, size=(na, n_frame))]
    time_sym = np.fft.ifft(X, axis=0) * np.sqrt(nsc)
    with_cp = np.vstack([time_sym[nsc - cp_len:, :], time_sym])   # prepend CP
    return with_cp.T.reshape(-1), X


def detect_peaks(rd, k, guard=2):
    mag = np.abs(rd).copy()
    out = []
    for _ in range(k):
        r, d = np.unravel_index(np.argmax(mag), mag.shape)
        out.append((int(r), int(d)))
        mag[max(0, r - guard):r + guard + 1, max(0, d - guard):d + guard + 1] = 0
    return out


def sgn_word(v):
    return "approaching(+)" if v > 0 else ("receding(-)" if v < 0 else "static(0)")


def run_once(snr_db, cfg, targets, fs, fc, n_frame, t_sym, dR, dV):
    nsc, cp = cfg["nsc"], cfg["cp_len"]
    tx_stream, tx_grid = generate_frames(nsc, cp, n_frame, cfg["active"], seed=1)
    rx_stream, info = chan_sim.simulate_rx(tx_stream, targets, fs, fc, snr_db, seed=2)
    # ISI-free guard: a target delay beyond CP leaks into the next OFDM symbol
    for i, tg in enumerate(info):
        if tg["delay_samps"] > cp:
            print(f"  WARNING target {i}: delay {tg['delay_samps']:.1f} samp > CP={cp} "
                  f"(range {tg['range_m']} m > ISI-free {cp*rdp.C/(2*fs):.1f} m) -- expect ISI/leakage")
    rd = rdp.process_rd(rx_stream, tx_grid, nsc, cp, active_mask=cfg["active"])
    r_ax, _ = rdp.range_axis(nsc, fs)
    v_ax, _, _ = rdp.velocity_axis(n_frame, t_sym, fc)
    detected = detect_peaks(rd, len(targets))

    print(f"\n----- SNR = {snr_db:.0f} dB : injected vs detected-peak vs theoretical -----")
    hdr = (f"{'tgt':>3} | {'INJECTED  R[m]':>14} {'v[m/s]':>8} {'sign':>15} | "
           f"{'DETECTED  R[m]':>14} {'v[m/s]':>8} | {'THEORY  R[m]':>12} {'v[m/s]':>8} | "
           f"{'dRbin':>5} {'dVbin':>5} {'OK':>3}")
    print(hdr)
    all_ok = True
    for i, tg in enumerate(info):
        th_rbin = int(round(tg["delay_samps"])) % nsc
        th_vbin = int(np.argmin(np.abs(v_ax - tg["velocity_ms"])))
        det = min(detected, key=lambda p: (abs(p[0] - th_rbin), abs(p[1] - th_vbin)))
        dr, dv = det
        inj_R, inj_v = tg["range_m"], tg["velocity_ms"]
        det_R, det_v = r_ax[dr], v_ax[dv]
        th_R, th_v = r_ax[th_rbin], v_ax[th_vbin]
        r_off, v_off = abs(dr - th_rbin), abs(dv - th_vbin)
        sign_ok = (np.sign(det_v) == np.sign(inj_v)) or inj_v == 0
        ok = (r_off <= 1) and (v_off <= 1) and sign_ok
        all_ok &= ok
        print(f"{i:>3} | {inj_R:>14.2f} {inj_v:>8.1f} {sgn_word(inj_v):>15} | "
              f"{det_R:>14.2f} {det_v:>8.1f} | {th_R:>12.2f} {th_v:>8.1f} | "
              f"{r_off:>5} {v_off:>5} {'OK' if ok else 'X':>3}")
    try:
        assert all_ok, "a target is off by >1 bin or has wrong Doppler sign"
        print(f"SNR {snr_db:.0f} dB: ASSERT PASSED (all targets within +/-1 bin, sign correct)")
    except AssertionError as e:
        print(f"SNR {snr_db:.0f} dB: ASSERT FAILED -- {e}")
        print("  HINT: if Doppler bin/sign is wrong, check the max-unambiguous-velocity")
        print("        constant: two-way Doppler => v_max = c/(4*fc*T_sym)  (NOT c/(2*fc*T_sym)).")
        print("        A factor-2 error there aliases/mislocates the Doppler peak.")
        print("        If range bin is wrong, check delay <= CP_LEN (ISI-free) and FS.")
        raise
    return rd, all_ok


def main():
    cfg = read_ofdm_config()
    ap = argparse.ArgumentParser()
    ap.add_argument("--fs", type=float, default=cfg["fs"])
    ap.add_argument("--fc", type=float, default=2.4e9,
                    help="RF carrier [Hz] (NOT in OFDM config; AD9361 default LO)")
    ap.add_argument("--n-frame", type=int, default=256)
    a = ap.parse_args()

    nsc, cp = cfg["nsc"], cfg["cp_len"]
    fs, fc, n_frame = a.fs, a.fc, a.n_frame
    df = fs / nsc
    t_sym = (nsc + cp) / fs                      # CP-INCLUSIVE frame period (Doppler axis)
    B = nsc * df
    dR = C / (2.0 * B)
    _, dV, v_max = rdp.velocity_axis(n_frame, t_sym, fc)
    inactive = np.where(~cfg["active"])[0].tolist()

    print("=" * 78)
    print("OFDM parameters read from:", cfg["source"])
    print(f"  NSC(FFT)={nsc}  CP_LEN={cp}  bits/sym={cfg['bits_per_sym']} (16-QAM)")
    print(f"  active subcarriers={int(cfg['active'].sum())}/{nsc}  inactive(null/DC/guard) FFT-bins={inactive}")
    print(f"  FS={fs/1e6:.4f} MHz  (config default; HW loopback ran 30.72 MSPS -- override --fs)")
    print(f"  fc={fc/1e9:.3f} GHz  (RF carrier, parameterized -- NOT from OFDM config)")
    print(f"  N_frame={n_frame}")
    print("physics (check the numbers):")
    print(f"  df=FS/NSC={df/1e3:.3f} kHz   T_sym=(NSC+CP)/FS={t_sym*1e6:.3f} us (CP incl.)   PRF={1/t_sym/1e3:.2f} kHz")
    print(f"  range res   dR = c/(2*B), B=NSC*df=FS={B/1e6:.2f}MHz -> {dR:.3f} m")
    print(f"  ISI-free max range = CP_LEN*dR = {cp*dR:.1f} m (delay must be <= CP={cp} samp)")
    print(f"  velocity res dV = (1/(N_frame*T_sym))*c/(2*fc) = {dV:.2f} m/s")
    print(f"  max unambiguous velocity = +/- c/(4*fc*T_sym) = +/- {v_max:.1f} m/s")
    print("=" * 78)

    # Test case: A = near + approaching(+Doppler), B = far + receding(-Doppler).
    # Different RD quadrants (A: low range / +v ; B: high range / -v). delay <= CP.
    targets = [
        dict(range_m=60.0,  velocity_ms=+120.0, atten_db=0.0),  # A: near, approaching
        dict(range_m=120.0, velocity_ms=-240.0, atten_db=6.0),  # B: far, receding
    ]
    # B at 120 m keeps delay <= CP at BOTH 20 MHz and 30.72 MHz (ISI-free limit
    # shrinks to CP*c/(2*FS) = 156 m at 30.72 MSPS).
    print("test targets:  A = near(60m) approaching(+120 m/s) ;  B = far(120m) receding(-240 m/s)")

    rd20, ok20 = run_once(20.0, cfg, targets, fs, fc, n_frame, t_sym, dR, dV)
    rd10, ok10 = run_once(10.0, cfg, targets, fs, fc, n_frame, t_sym, dR, dV)
    print(f"\nSUMMARY: peaks survive at 20 dB: {ok20} ;  at 10 dB: {ok10}")

    # plots (both SNRs). Picture is illustrative only; judgment is the table above.
    os.makedirs(os.path.join(REPO, "results"), exist_ok=True)
    r_ax, _ = rdp.range_axis(nsc, fs)
    v_ax, _, _ = rdp.velocity_axis(n_frame, t_sym, fc)
    rmax_bin = min(nsc, int(cp * 1.5))
    for rd, snr, fn in [(rd20, 20, "rd_map.png"), (rd10, 10, "rd_map_snr10.png")]:
        rdm = rdp.rd_db(rd)
        fig, ax = plt.subplots(figsize=(8.5, 5.5))
        im = ax.pcolormesh(v_ax, r_ax[:rmax_bin], rdm[:rmax_bin, :], shading="nearest",
                           cmap="turbo", vmin=-40, vmax=0)
        for tg in targets:
            ax.plot(tg["velocity_ms"], tg["range_m"], "o", mfc="none", mec="white", mew=1.8, ms=14)
        ax.axvline(0, color="w", lw=0.6, ls=":")
        ax.set_xlabel("radial velocity [m/s]   (+ approaching / - receding)")
        ax.set_ylabel("range [m]")
        ax.set_title(f"OFDM Range-Doppler (synthetic, SNR={snr} dB) — dR={dR:.2f} m, dV={dV:.1f} m/s\n"
                     f"NSC={nsc} CP={cp} FS={fs/1e6:.2f}MHz fc={fc/1e9:.2f}GHz N_frame={n_frame}  (o = injected)")
        fig.colorbar(im, ax=ax, label="|RD|^2 [dB]")
        fig.tight_layout()
        fig.savefig(os.path.join(REPO, "results", fn), dpi=120)
        print("saved", os.path.join("results", fn))


if __name__ == "__main__":
    main()
