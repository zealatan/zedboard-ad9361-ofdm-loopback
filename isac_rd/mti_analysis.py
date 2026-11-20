"""ISAC step 2 (prep) — MTI (Moving Target Indication) residual-floor analysis.

PURPOSE (for REAL empty-room captures, not yet available): when an empty-room IQ
capture (no person) arrives, decide whether **MTI alone erases the direct TX->RX
leakage + static clutter**, and quantify the **MTI residual floor** left behind.
The residual floor is the key number: only targets stronger than it are detectable
by MTI alone.

WHAT THIS SANITY CHECK IS *NOT*:  it does NOT try to prove "MTI works on synthetic
data" -- that is trivial (perfectly static leakage differences to exactly zero).
The point is the MECHANISM: NON-STATIONARY leakage (per-frame phase jitter) leaves
a residual that scales with the jitter. The REAL jitter magnitude (oscillator phase
noise, vibration, thermal drift) is UNKNOWN until we have real capture data -- only
then does this floor become a real number. Case B below is a dress rehearsal for it.

MTI DOMAIN:  differencing is applied at the H_{m,k} stage, i.e. AFTER reciprocal
filtering (data symbols already divided out). This is equivalent to differencing
the range profile, since the subcarrier-axis IFFT commutes with the frame-axis
difference.  (Config/params and existing chan_sim / rd_processing / run_demo are
reused unchanged.)

    python isac_rd/mti_analysis.py [--fs HZ] [--fc HZ] [--n-frame N] [--snr DB]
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
import run_demo                      # reuse read_ofdm_config() + generate_frames()

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
C = rdp.C


# ---------------------------------------------------------------- MTI filters
def mti_1st(H):
    """1st-order pulse canceller (simplest):  d_m = H_m - H_{m-1}  (frame axis)."""
    return H[:, 1:] - H[:, :-1]


def mti_3pulse(H):
    """3-pulse canceller:  H_m - 2 H_{m-1} + H_{m-2}  (sharper static null)."""
    return H[:, 2:] - 2.0 * H[:, 1:-1] + H[:, :-2]


# ------------------------------------------------- reciprocal filter -> H, RD
def reciprocal_H(rx_stream, tx_grid, nsc, cp_len, active_mask, eps_rel=1e-3):
    """Same stabilized reciprocal filter as rd_processing.process_rd, but return
    the per-frame freq-domain channel H_{m,k} (nsc, n_frame) so MTI can act on it."""
    sym_len = nsc + cp_len
    n_frame = tx_grid.shape[1]
    rx = rx_stream[: n_frame * sym_len].reshape(n_frame, sym_len)
    Y = np.fft.fft(rx[:, cp_len:cp_len + nsc], axis=1).T          # (nsc, n_frame)
    px = np.abs(tx_grid) ** 2
    eps = eps_rel * px[active_mask].mean()
    H = Y * np.conj(tx_grid) / (px + eps)
    H[~active_mask, :] = 0.0
    return H


def rd_from_H(H):
    """H_{m,k} -> RD map: IFFT over subcarriers (range), FFT over frames (Doppler)."""
    rng_prof = np.fft.ifft(H, axis=0)
    return np.fft.fftshift(np.fft.fft(rng_prof, axis=1), axes=1), rng_prof


# --------------------------------------------- synthetic leakage-only RX build
def build_leakage_rx(tx_stream, nsc, cp_len, n_frame, fs, snr_db,
                     leak_amp=1.0, leak_delay_samp=0.0, phase_jitter_std=0.0,
                     clutter=None, seed=0):
    """Build an RX stream containing ONLY static-ish components (no moving target):
        - direct TX->RX LEAKAGE: delay leak_delay_samp, amplitude leak_amp, and a
          per-frame phase phi_m ~ N(0, phase_jitter_std^2)  [rad].
          phase_jitter_std = 0  -> perfectly static leakage (case A).
          phase_jitter_std > 0  -> non-stationary leakage (case B).
        - optional static CLUTTER paths: list of (delay_samp, amp) at Doppler 0.
        - complex AWGN at snr_db (relative to total received power).
    Per-frame phase jitter is modelled as i.i.d. N(0,sigma^2) (a simple
    non-stationarity proxy; real oscillator phase noise is closer to a random walk).
    """
    rng = np.random.default_rng(seed)
    sym_len = nsc + cp_len
    # leakage: static delay, then per-frame phase
    leak = chan_sim._fractional_delay(tx_stream, leak_delay_samp) * leak_amp
    leak_f = leak.reshape(n_frame, sym_len)
    phi = rng.normal(0.0, phase_jitter_std, size=n_frame) if phase_jitter_std > 0 else np.zeros(n_frame)
    leak_f = leak_f * np.exp(1j * phi)[:, None]
    rx = leak_f.reshape(-1)
    # static clutter (also Doppler 0 -> MTI should remove it too)
    for d, a in (clutter or []):
        rx = rx + chan_sim._fractional_delay(tx_stream, d) * a
    # AWGN
    sig_p = np.mean(np.abs(rx) ** 2)
    noise_p = sig_p / (10.0 ** (snr_db / 10.0))
    n = rx.size
    rx = rx + np.sqrt(noise_p / 2.0) * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    return rx, phi


# ------------------------------------------------------------- analysis of one case
def analyze_case(name, phase_jitter_std, cfg, fs, n_frame, snr_db,
                 leak_delay_samp=0.0, clutter=None, seed=0):
    nsc, cp = cfg["nsc"], cfg["cp_len"]
    tx_stream, tx_grid = run_demo.generate_frames(nsc, cp, n_frame, cfg["active"], seed=1)
    rx, phi = build_leakage_rx(tx_stream, nsc, cp, n_frame, fs, snr_db,
                               leak_delay_samp=leak_delay_samp,
                               phase_jitter_std=phase_jitter_std,
                               clutter=clutter, seed=seed)
    H = reciprocal_H(rx, tx_grid, nsc, cp, cfg["active"])
    rd0, rng_prof = rd_from_H(H)                       # before MTI
    rd1, _ = rd_from_H(mti_1st(H))                     # after 1st-order MTI

    ref = np.abs(rd0).max()                            # leakage peak = 0 dB reference
    rd1n = np.abs(rd1) / ref
    # residual-floor metrics (dB relative to the pre-MTI leakage peak)
    floor_max = 20 * np.log10(rd1n.max() + 1e-18)
    floor_mean = 10 * np.log10((rd1n ** 2).mean() + 1e-36)
    # split: 0-Doppler column (leakage sits here) vs the rest (phase-noise smear)
    zcol = rd1.shape[1] // 2                            # center = 0 Doppler (fftshifted)
    zero_dop = 20 * np.log10(rd1n[:, zcol].max() + 1e-18)
    off = rd1n.copy(); off[:, zcol] = 0
    offzero = 20 * np.log10(off.max() + 1e-18)

    # leakage stationarity at its range bin (feature 3)
    rbin = int(round(leak_delay_samp)) % nsc
    leak_series = rng_prof[rbin, :]
    amp = np.abs(leak_series)
    amp_var_db = 20 * np.log10(amp.max() / (amp.min() + 1e-18))
    phase_std = float(np.std(np.unwrap(np.angle(leak_series))))

    print(f"\n--- case {name}: per-frame leakage phase jitter sigma = {phase_jitter_std:.3f} rad ---")
    print(f"  leakage stationarity (range bin {rbin}): amp spread {amp_var_db:.2f} dB, "
          f"phase std {phase_std:.4f} rad  (lower = more static = better MTI)")
    print(f"  MTI residual floor (rel. leakage peak):  max {floor_max:6.1f} dB | mean {floor_mean:6.1f} dB")
    print(f"     0-Doppler column residual {zero_dop:6.1f} dB   off-0-Doppler smear {offzero:6.1f} dB")
    return dict(name=name, sigma=phase_jitter_std, rd0=rd0, rd1=rd1, ref=ref,
                floor_max=floor_max, floor_mean=floor_mean, zero_dop=zero_dop,
                offzero=offzero, phase_std=phase_std, amp_var_db=amp_var_db,
                rbin=rbin, n_frame=n_frame)


def main():
    cfg = run_demo.read_ofdm_config()
    ap = argparse.ArgumentParser()
    ap.add_argument("--fs", type=float, default=cfg["fs"])
    ap.add_argument("--fc", type=float, default=2.4e9)
    ap.add_argument("--n-frame", type=int, default=256)
    ap.add_argument("--snr", type=float, default=40.0,
                    help="AWGN SNR [dB] (sets the case-A/noise-limited floor)")
    a = ap.parse_args()
    nsc, cp, fs, n_frame = cfg["nsc"], cfg["cp_len"], a.fs, a.n_frame
    t_sym = (nsc + cp) / fs

    print("=" * 76)
    print("MTI residual-floor sanity check (SYNTHETIC leakage, no moving target)")
    print("params read from:", cfg["source"])
    print(f"  NSC={nsc} CP={cp} FS={fs/1e6:.4f} MHz fc={a.fc/1e9:.2f} GHz N_frame={n_frame} SNR={a.snr} dB")
    print(f"  T_sym={(t_sym)*1e6:.3f} us ; MTI differences H_m - H_(m-1) at the H_m,k stage")
    print("  NOTE: synthetic. Goal = show non-stationarity (phase jitter) -> residual.")
    print("        Real jitter magnitude is only known from real empty-room capture.")
    print("=" * 76)

    # one weak static clutter path too (Doppler 0) -> MTI should also remove it
    clutter = [(8.0, 0.3)]      # (delay samples, amplitude)

    cases = []
    # case A: perfectly static leakage (phase fixed) -> MTI should drop to noise
    cases.append(analyze_case("A (static leakage)", 0.0, cfg, fs, n_frame, a.snr,
                              leak_delay_samp=0.0, clutter=clutter, seed=7))
    # case B: non-stationary leakage (per-frame phase jitter)
    cases.append(analyze_case("B (jittered leakage)", 0.05, cfg, fs, n_frame, a.snr,
                              leak_delay_samp=0.0, clutter=clutter, seed=7))

    # small jitter sweep to show the floor scales with sigma
    print("\n--- jitter sweep (residual floor vs per-frame phase jitter) ---")
    print(f"  {'sigma[rad]':>10} | {'floor_max[dB]':>13} | approx 20log10(sigma*sqrt2) [dB]")
    for s in (0.01, 0.02, 0.05, 0.1):
        c = analyze_case(f"sweep s={s}", s, cfg, fs, n_frame, a.snr,
                         leak_delay_samp=0.0, clutter=clutter, seed=7)
        approx = 20 * np.log10(s * np.sqrt(2))
        print(f"  {s:>10.3f} | {c['floor_max']:>13.1f} | {approx:>8.1f}")

    A, B = cases[0], cases[1]
    print("\n" + "=" * 76)
    print("VERDICT (residual floor = detectability threshold for MTI alone):")
    print(f"  case A static leakage  -> residual floor {A['floor_max']:.1f} dB "
          f"(== noise floor; MTI erased leakage+clutter)")
    print(f"  case B jittered (0.05) -> residual floor {B['floor_max']:.1f} dB "
          f"(jitter-limited; leakage NOT fully erased)")
    print(f"  => Only a moving target stronger than ~{B['floor_max']:.0f} dB below the leakage")
    print("     peak would be detectable by MTI in the jittered case. In REAL data the")
    print("     empty-room residual floor sets this threshold -- measure it, don't assume.")
    print("=" * 76)

    # plot: Doppler cut at the leakage range bin, before vs after MTI, case A vs B
    os.makedirs(os.path.join(REPO, "results"), exist_ok=True)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6), sharey=True)
    for ax, cse in zip(axes, (A, B)):
        rbin = cse["rbin"]; ref = cse["ref"]
        v0, _, _ = rdp.velocity_axis(n_frame, t_sym, a.fc)
        v1, _, _ = rdp.velocity_axis(n_frame - 1, t_sym, a.fc)
        p0 = 20 * np.log10(np.abs(cse["rd0"][rbin, :]) / ref + 1e-18)
        p1 = 20 * np.log10(np.abs(cse["rd1"][rbin, :]) / ref + 1e-18)
        ax.plot(v0, p0, color="C7", lw=1.0, label="before MTI")
        ax.plot(v1, p1, color="C3", lw=1.2, label="after MTI (1st-order)")
        ax.axhline(cse["floor_max"], color="C3", ls=":", lw=1,
                   label=f"residual floor {cse['floor_max']:.1f} dB")
        ax.set_title(f"case {cse['name']}\nphase std {cse['phase_std']:.3f} rad")
        ax.set_xlabel("radial velocity [m/s]"); ax.grid(alpha=.3); ax.set_ylim(-90, 3)
        ax.legend(fontsize=8, loc="upper right")
    axes[0].set_ylabel("power at leakage range bin [dB rel. leakage peak]")
    fig.suptitle("MTI residual floor — static (A) vs jittered (B) leakage, synthetic sanity check")
    fig.tight_layout()
    out = os.path.join(REPO, "results", "mti_sanity.png")
    fig.savefig(out, dpi=120)
    print("saved", os.path.relpath(out, REPO))


if __name__ == "__main__":
    main()
