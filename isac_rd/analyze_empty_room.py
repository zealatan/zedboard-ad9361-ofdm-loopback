"""ISAC measurement STEP 1-3 — analyze an empty-room capture.

Loads a capture (from capture.py) + the known radar TX grid, frame-aligns the RX
to the TX (FFT circular correlation -> TX-frame-boundary slice), reciprocal-filters
to H_{m,k}, then:
  STEP 1  leakage stationarity  (per-frame amp/phase of the 0-range bin; the leakage
          Doppler/CFO is separated from the residual phase jitter -- CFO != 0 shifts
          leakage off the 0-Doppler null that a 1st-order MTI relies on)
  STEP 2  MTI residual floor    (1st-order MTI at the H stage; floor in dB rel. the
          leakage peak, split 0-Doppler column vs off-Doppler smear)
  STEP 3  verdict               (MTI alone enough -> proceed to walking; else -> SIC)

Reuses config + mti_analysis (6c53eb6). Real captures carry sync error, SFO,
multipath -- if nothing shows that is RF/leakage/sync, not the (offset-0 verified)
algorithm; STEP 1 quantifies the leakage non-stationarity that causes it.

    python isac_rd/analyze_empty_room.py [data/empty_room_*.npz]
"""
import glob
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "isac_rd"))
import mti_analysis as mti
import rd_processing as rdp

C = rdp.C


def frame_align(rx, txbuf, tx_grid, sym, M):
    """FFT circular-correlate rx against the known cyclic TX buffer, slice rx on TX
    frame boundaries, and return (H-ready rx, matched X grid, info)."""
    L = txbuf.size
    txn = txbuf / np.sqrt((np.abs(txbuf) ** 2).mean())
    rxn = rx / np.sqrt((np.abs(rx) ** 2).mean())
    rxp = np.zeros(L, complex); rxp[: min(rx.size, L)] = rxn[: min(rx.size, L)]
    corr = np.abs(np.fft.ifft(np.fft.fft(txn) * np.conj(np.fft.fft(rxp))))
    off = int(np.argmax(corr)); pk = corr.max() / np.median(corr)   # rx[n]=txbuf[(n+off)%L]
    intra = off % sym
    s0 = (sym - intra) % sym
    first = ((off + s0) // sym) % M
    rxa = rx[s0:]; nfr = rxa.size // sym; rxa = rxa[: nfr * sym]
    cols = [(first + f) % M for f in range(nfr)]
    Xg = np.stack([tx_grid[:, c] for c in cols], axis=1)
    return rxa, Xg, dict(off=off, peak=pk, s0=s0, nfr=nfr)


def main():
    paths = sys.argv[1:] or sorted(glob.glob(os.path.join(REPO, "data", "empty_room_*.npz")))
    if not paths:
        print("no capture found (data/empty_room_*.npz)"); return
    cap = paths[-1]
    z = np.load(cap, allow_pickle=True)
    iq = z["iq"]; fs = float(z["fs"]); nsc = int(z["nsc"]); cp = int(z["cp"]); sym = int(z["sym_len"])
    tm = np.load(os.path.join(REPO, "artifacts/isac/tx_meta.npz"), allow_pickle=True)
    M = int(tm["M"]); active = tm["active"]
    tx_grid = np.load(os.path.join(REPO, "artifacts/isac/tx_grid.npy"))
    t = np.fromfile(os.path.join(REPO, "artifacts/isac/tx_radar.bin"), dtype="<i2").astype(float)
    txbuf = t[0::2] + 1j * t[1::2]
    fc = 2.4e9; t_sym = sym / fs

    print("=" * 76)
    print(f"EMPTY-ROOM analysis: {os.path.relpath(cap, REPO)}  ({iq.size} samp, {iq.size//sym} frames)")
    print(f"  FS={fs/1e6:.2f} MSPS NSC={nsc} CP={cp} fc={fc/1e9:.2f} GHz T_sym={t_sym*1e6:.3f} us")

    rxa, Xg, info = frame_align(iq.astype(complex), txbuf, tx_grid, sym, M)
    print(f"  frame-align: xcorr peak/med={info['peak']:.0f}, {info['nfr']} aligned frames")
    H = mti.reciprocal_H(rxa, Xg, nsc, cp, active)
    rng_prof = np.fft.ifft(H, axis=0)

    # dominant (leakage) range bin
    pr = np.abs(rng_prof).mean(axis=1)
    rbin = int(np.argmax(pr))
    print(f"  dominant range bin {rbin} = {rbin*C/(2*fs):.2f} m (leakage/direct path)")

    # ---------- STEP 1: leakage stationarity ----------
    leak = rng_prof[rbin, :]
    amp = np.abs(leak); amp_var_db = 20*np.log10(amp.max()/(amp.min()+1e-18))
    ph = np.unwrap(np.angle(leak))
    mfr = np.arange(len(ph))
    slope, b = np.polyfit(mfr, ph, 1)             # linear trend = CFO/Doppler
    cfo_hz = slope / (2*np.pi*t_sym)
    resid = ph - (slope*mfr + b)
    jitter_std = float(np.std(resid))             # residual phase jitter (rad)
    dphi_std = float(np.std(np.diff(ph)))         # frame-to-frame phase step (what MTI sees)
    print("\n--- STEP 1: leakage stationarity (0-range bin) ---")
    print(f"  amplitude variation : {amp_var_db:.2f} dB")
    print(f"  leakage Doppler/CFO : {cfo_hz:+.1f} Hz  (leakage sits at this Doppler; 1st-order MTI")
    print(f"                        nulls ONLY 0-Doppler, so CFO!=0 leaves leakage unless compensated)")
    print(f"  residual phase jitter: sigma = {jitter_std:.4f} rad  (after removing CFO trend)")
    print(f"  frame-to-frame phase step std: {dphi_std:.4f} rad")
    print("  synthetic reference (per-frame jitter -> MTI floor): "
          "0.01->-52dB, 0.05->-38dB, 0.1->-32dB")
    bracket = ("< 0.01 (better than sweep)" if jitter_std < 0.01 else
               "~0.01-0.05" if jitter_std < 0.05 else "~0.05-0.1" if jitter_std < 0.1 else "> 0.1 (worse than sweep)")
    print(f"  => measured jitter sits {bracket} of the synthetic sweep")

    # ---------- STEP 2: MTI residual floor ----------
    rd0, _ = mti.rd_from_H(H)
    rd1, _ = mti.rd_from_H(mti.mti_1st(H))
    ref = np.abs(rd0).max()
    rd1n = np.abs(rd1) / ref
    floor_max = 20*np.log10(rd1n.max()+1e-18)
    floor_mean = 10*np.log10((rd1n**2).mean()+1e-36)
    zc = rd1.shape[1]//2
    zero_dop = 20*np.log10(rd1n[:, zc].max()+1e-18)
    off = rd1n.copy(); off[:, zc] = 0
    offz = 20*np.log10(off.max()+1e-18)
    print("\n--- STEP 2: MTI residual floor (1st-order, rel. leakage peak) ---")
    print(f"  residual floor: max {floor_max:.1f} dB | mean {floor_mean:.1f} dB")
    print(f"     0-Doppler column {zero_dop:.1f} dB | off-0-Doppler smear {offz:.1f} dB")
    print(f"  => only Doppler targets stronger than ~{floor_max:.0f} dB (rel. leakage) detectable by MTI alone")

    # ---------- STEP 3: verdict ----------
    print("\n" + "=" * 76)
    if floor_max < -40:
        verdict = f"PASS: MTI residual floor {floor_max:.1f} dB < -40 dB -> MTI ALONE SUFFICES. Proceed to walking capture."
    else:
        verdict = (f"FAIL: MTI residual floor {floor_max:.1f} dB >= -40 dB -> MTI alone NOT enough. "
                   f"Next step = reference-based digital SIC (use this empty-room capture as the leakage reference).")
    print("STEP 3 VERDICT:", verdict)
    if cfo_hz != 0 and abs(cfo_hz) > 1.0/(info['nfr']*t_sym):
        print(f"  note: leakage Doppler/CFO {cfo_hz:+.1f} Hz is non-zero -> a CFO-compensated or")
        print("        notch MTI (null at the leakage Doppler, not 0) would lower the floor.")
    print("=" * 76)

    # ---------- plot ----------
    os.makedirs(os.path.join(REPO, "results"), exist_ok=True)
    v0, _, _ = rdp.velocity_axis(rd0.shape[1], t_sym, fc)
    v1, _, _ = rdp.velocity_axis(rd1.shape[1], t_sym, fc)
    r_ax = np.arange(nsc) * C/(2*fs)
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.4))
    ax[0].plot(r_ax, 20*np.log10(pr/pr.max()+1e-12)); ax[0].set_title("range profile (mean)")
    ax[0].set_xlabel("range [m]"); ax[0].set_ylabel("dB"); ax[0].grid(alpha=.3); ax[0].set_xlim(0, r_ax[min(nsc,64)])
    ax[1].plot(mfr, np.rad2deg(resid)); ax[1].set_title(f"leakage phase jitter (CFO removed)\nsigma={jitter_std:.4f} rad, CFO={cfo_hz:+.1f} Hz")
    ax[1].set_xlabel("frame"); ax[1].set_ylabel("residual phase [deg]"); ax[1].grid(alpha=.3)
    ax[2].plot(v0, 20*np.log10(np.abs(rd0[rbin, :])/ref+1e-18), color="C7", label="before MTI")
    ax[2].plot(v1, 20*np.log10(np.abs(rd1[rbin, :])/ref+1e-18), color="C3", label="after MTI")
    ax[2].axhline(floor_max, color="C3", ls=":", lw=1, label=f"floor {floor_max:.1f} dB")
    ax[2].set_title("Doppler cut at leakage range bin"); ax[2].set_xlabel("velocity [m/s]")
    ax[2].set_ylabel("dB rel. leakage"); ax[2].grid(alpha=.3); ax[2].legend(fontsize=8); ax[2].set_ylim(-90, 3)
    fig.suptitle(f"Empty-room MTI analysis — floor {floor_max:.1f} dB, leakage jitter {jitter_std:.4f} rad, CFO {cfo_hz:+.1f} Hz")
    fig.tight_layout(); out = os.path.join(REPO, "results", "empty_room_mti.png")
    fig.savefig(out, dpi=120); print("saved", os.path.relpath(out, REPO))


if __name__ == "__main__":
    main()
