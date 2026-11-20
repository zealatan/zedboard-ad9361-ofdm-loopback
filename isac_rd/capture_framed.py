"""STEP 3 — RX-only empty-room capture while the FRAMED radar TX loops.

Prereq: tools/isac_setup_tx_framed.sh has fresh-loaded the no-OS app at 30.72 MSPS,
widened RF BW, and started the PREAMBLE-FRAMED cyclic TX (tx_radar_framed.bin).

Countdown so the operator leaves the room, one contiguous DMA grab, IQ sanity
(clipping / dBFS; STOP on saturation), then saves data/framed_empty_<ts>.iq (raw
int16 interleaved) plus a sidecar .npz (fs + meta) for the analysis step.

    python isac_rd/capture_framed.py [--frames 1024] [--settle 6] [--fs 30.72e6]
"""
import argparse
import os
import subprocess
import sys
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "isac_rd"))
import run_demo

FS_CODE = 2047.0  # 12-bit ADC full scale in the S16 container


def main():
    cfg = run_demo.read_ofdm_config()
    nsc, cp = cfg["nsc"], cfg["cp_len"]
    sym = nsc + cp

    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=1024, help=">=1024 like empty_room")
    ap.add_argument("--settle", type=int, default=6, help="countdown seconds to leave the room")
    ap.add_argument("--fs", type=float, default=30.72e6)
    a = ap.parse_args()
    fs = a.fs
    nsamp = a.frames * sym
    grab_ms = nsamp / fs * 1e3

    print(f"== FRAMED empty-room capture: {a.frames} frames ({nsamp} samp, {sym} samp/frame) "
          f"at {fs/1e6:.2f} MSPS ==")
    print(f"   RF grab window = {grab_ms:.2f} ms (keep the room empty/static for this).")
    for s in range(a.settle, 0, -1):
        print(f"   3,2,1 ... leave the room: {s}", flush=True); time.sleep(1)
    ts = time.strftime("%Y%m%d_%H%M%S")
    print(f"   CAPTURING now (start {time.strftime('%H:%M:%S')}) -- serial transfer takes a while...",
          flush=True)

    raw = os.path.join(REPO, "logs", f"rx_framed_empty.bin")
    t0 = time.time()
    subprocess.run(["bash", os.path.join(REPO, "tools", "zed_capture.sh"), raw, str(nsamp)], check=False)
    dt = time.time() - t0
    end = time.strftime("%H:%M:%S")

    d = np.fromfile(raw, dtype="<i2")
    got = d.size // 2
    iq = d[0::2].astype(np.float64) + 1j * d[1::2].astype(np.float64)

    clip = np.mean((np.abs(d[0::2]) >= FS_CODE) | (np.abs(d[1::2]) >= FS_CODE))
    rms = np.sqrt(np.mean(np.abs(iq) ** 2)); peak = np.max(np.abs(iq))
    rms_dbfs = 20 * np.log10(rms / FS_CODE + 1e-12); peak_dbfs = 20 * np.log10(peak / FS_CODE + 1e-12)

    print("\n--- capture log ---")
    print(f"  start..end {ts.split('_')[1]}..{end} (transfer {dt:.0f}s)")
    print(f"  GOT {got} samples ({got//sym} frames) at {fs/1e6:.2f} MSPS")
    print(f"  RX level: rms {rms_dbfs:.1f} dBFS, peak {peak_dbfs:.1f} dBFS ; clipping {clip*100:.3f}%")

    saturated = clip > 1e-3 or peak_dbfs > -0.5
    if saturated:
        print("  *** SATURATION: leakage too strong for the ADC. STOPPING (per STEP 3 rule).")
        print("      Lower RX hardwaregain / separate antennas, then re-capture.")

    out_iq = os.path.join(REPO, "data", f"framed_empty_{ts}.iq")
    os.makedirs(os.path.dirname(out_iq), exist_ok=True)
    d.tofile(out_iq)                                   # raw int16 interleaved, as captured
    out_npz = os.path.join(REPO, "data", f"framed_empty_{ts}.npz")
    np.savez(out_npz, iq=iq.astype(np.complex64), fs=fs, nsc=nsc, cp=cp, sym_len=sym,
             got_frames=got // sym, label="framed_empty", ts=ts, clip=clip,
             rms_dbfs=rms_dbfs, peak_dbfs=peak_dbfs,
             tx_framed="artifacts/isac/tx_radar_framed.bin", source=cfg["source"])
    print(f"  saved {os.path.relpath(out_iq, REPO)} ({d.size} int16) + {os.path.relpath(out_npz, REPO)}")
    if saturated:
        sys.exit(2)
    print(f"  OK: no ADC saturation. Proceed to verify_timebase_hw.py {os.path.relpath(out_npz, REPO)}")
    return out_npz


if __name__ == "__main__":
    main()
