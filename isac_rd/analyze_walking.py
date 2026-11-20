"""ISAC measurement STEP 4 — human (walking) detection.

Same chain as the empty-room analysis (FFT frame-align -> reciprocal filter -> RD
-> 1st-order MTI), run on a walking capture, compared against the empty-room MTI
residual floor. Detection = does moving-person Doppler rise above that floor?

    python isac_rd/analyze_walking.py [walking.npz] [empty.npz]

Range resolution here (dR=4.9 m) is coarser than a person's standoff, so a person
at a few m sits in range bin ~0 together with the leakage -- only DOPPLER separates
them. Velocity resolution dV = c/(2 fc N T_sym) sets whether slow walking clears
the 0-Doppler MTI null; reported so a deficit can be read directly.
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
from analyze_empty_room import frame_align

C = rdp.C
FC = 2.4e9


def load_and_process(npz_path):
    z = np.load(npz_path, allow_pickle=True)
    iq = z["iq"].astype(complex); fs = float(z["fs"]); nsc = int(z["nsc"]); cp = int(z["cp"]); sym = int(z["sym_len"])
    tm = np.load(os.path.join(REPO, "artifacts/isac/tx_meta.npz"), allow_pickle=True)
    M = int(tm["M"]); active = tm["active"]
    tx_grid = np.load(os.path.join(REPO, "artifacts/isac/tx_grid.npy"))
    t = np.fromfile(os.path.join(REPO, "artifacts/isac/tx_radar.bin"), dtype="<i2").astype(float)
    txbuf = t[0::2] + 1j * t[1::2]
    rxa, Xg, info = frame_align(iq, txbuf, tx_grid, sym, M)
    H = mti.reciprocal_H(rxa, Xg, nsc, cp, active)
    rd_nomti, _ = mti.rd_from_H(H)
    rd_mti, _ = mti.rd_from_H(mti.mti_1st(H))
    return dict(rd_nomti=rd_nomti, rd_mti=rd_mti, H=H, fs=fs, nsc=nsc, cp=cp, sym=sym,
                t_sym=sym / fs, nfr=info["nfr"], ref=np.abs(rd_nomti).max())


def main():
    wk = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob(os.path.join(REPO, "data", "walking_*.npz")))[-1]
    em = sys.argv[2] if len(sys.argv) > 2 else sorted(glob.glob(os.path.join(REPO, "data", "empty_room_*.npz")))[-1]
    W = load_and_process(wk); E = load_and_process(em)
    nsc = W["nsc"]; t_sym = W["t_sym"]; fs = W["fs"]
    nfr_mti = W["rd_mti"].shape[1]
    v, dV, v_max = rdp.velocity_axis(nfr_mti, t_sym, FC)
    r_ax = np.arange(nsc) * C / (2 * fs)
    zc = nfr_mti // 2                                  # 0-Doppler column (fftshifted)

    print("=" * 76)
    print(f"WALKING detection: {os.path.basename(wk)}  vs empty {os.path.basename(em)}")
    print(f"  FS={fs/1e6:.2f} MSPS NSC={nsc} fc={FC/1e9:.2f} GHz N_frame={W['nfr']} "
          f"dV={dV:.2f} m/s v_max=+/-{v_max:.0f} m/s")
    walk_v_bin = 2.0 * 1.0 * FC / C / (1.0 / (nfr_mti * t_sym))   # ~1 m/s walker Doppler in bins
    print(f"  NOTE: a 1 m/s walker = {walk_v_bin:.2f} Doppler bins "
          f"({'resolvable' if walk_v_bin >= 1 else 'SUB-RESOLUTION -> sits in the 0-Doppler MTI null'})")

    # Both normalized to their own leakage peak (same physical coupling).
    Wn = np.abs(W["rd_mti"]) / W["ref"]
    En = np.abs(E["rd_mti"]) / E["ref"]

    # Exclude the 0-Doppler null region (+/-1 bin) where residual leakage lives;
    # detection looks at the MOVING-target Doppler region.
    guard = 1
    mov = np.ones(nfr_mti, bool); mov[zc - guard: zc + guard + 1] = False

    emp_floor = 20 * np.log10(En[:, mov].max() + 1e-18)          # empty-room moving-region floor
    walk_peak_db = 20 * np.log10(Wn[:, mov].max() + 1e-18)
    pr, pd = np.unravel_index(np.argmax(np.where(mov[None, :], Wn, 0)), Wn.shape)
    margin = walk_peak_db - emp_floor

    # separate +Doppler (approaching) / -Doppler (receding) peaks
    appr = mov & (v > 0); recd = mov & (v < 0)
    appr_db = 20 * np.log10(Wn[:, appr].max() + 1e-18); appr_v = v[appr][np.argmax(Wn[:, appr].max(0))]
    recd_db = 20 * np.log10(Wn[:, recd].max() + 1e-18); recd_v = v[recd][np.argmax(Wn[:, recd].max(0))]

    print(f"\n  empty-room MTI floor (moving region)   : {emp_floor:6.1f} dB rel. leakage")
    print(f"  walking MTI peak   (moving region)     : {walk_peak_db:6.1f} dB  @ range {r_ax[pr]:.1f} m, v {v[pd]:+.1f} m/s")
    print(f"    approaching(+) peak {appr_db:6.1f} dB @ {appr_v:+.0f} m/s | receding(-) peak {recd_db:6.1f} dB @ {recd_v:+.0f} m/s")
    print(f"  SNR margin (walking peak over empty floor): {margin:+.1f} dB")

    print("\n" + "=" * 76)
    if margin >= 3.0:
        print(f"(A) ACHIEVED -- walking Doppler rises {margin:.1f} dB above the empty-room MTI floor.")
        print(f"    moving target seen at v={v[pd]:+.1f} m/s (approaching & receding both present"
              f" if |{appr_db:.0f}| and |{recd_db:.0f}| dB are above floor).")
    else:
        print(f"(A) NOT YET -- walking peak is only {margin:+.1f} dB over the empty-room floor (need >= ~3 dB).")
        if walk_v_bin < 1:
            need = int(np.ceil(W["nfr"] / walk_v_bin))
            print(f"    CAUSE = aperture: a slow walker is {walk_v_bin:.2f} Doppler bins, inside the MTI null.")
            print(f"    FIX  = longer coherent aperture (~{need} frames for 1-bin) or higher fc "
                  f"(fc=5.8 GHz gives {2.0*5.8e9/C/(1.0/(nfr_mti*t_sym)):.2f} bins at this N),")
            print("           or walk faster / swing limbs (micro-Doppler) during the grab.")
        else:
            print("    walker Doppler is resolvable; deficit is amplitude (reflection weak vs leakage).")
    print("=" * 76)

    # plot: empty vs walking RD (after MTI), same color scale
    fig, ax = plt.subplots(1, 2, figsize=(14, 5), sharex=True, sharey=True)
    rmax = min(nsc, 16)
    for a, (RD, ttl) in zip(ax, [(En, "empty-room (MTI)"), (Wn, "walking (MTI)")]):
        im = a.pcolormesh(v, r_ax[:rmax], 20 * np.log10(RD[:rmax, :] + 1e-18),
                          shading="nearest", cmap="turbo", vmin=-80, vmax=0)
        a.set_title(ttl); a.set_xlabel("radial velocity [m/s]  (+approach / -recede)")
        a.axvline(0, color="w", lw=0.5, ls=":")
    ax[0].set_ylabel("range [m]")
    fig.colorbar(im, ax=ax, label="dB rel. leakage peak")
    fig.suptitle(f"STEP 4 human detection — margin {margin:+.1f} dB over empty floor "
                 f"(dV={dV:.1f} m/s, {'(A) ACHIEVED' if margin>=3 else 'not yet'})")
    out = os.path.join(REPO, "results", "walking_rd.png")
    fig.savefig(out, dpi=120, bbox_inches="tight"); print("saved", os.path.relpath(out, REPO))


if __name__ == "__main__":
    main()
