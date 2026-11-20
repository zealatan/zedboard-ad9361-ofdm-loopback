"""ISAC measurement STEP 0 — capture RX IQ while the radar OFDM TX is looping.

Prereq: tools/isac_setup_tx.sh has fresh-loaded the no-OS app at 30.72 MSPS,
widened RF bandwidth, and started the radar cyclic TX (it keeps looping on the
hardware). This script then captures an RX-only buffer (one contiguous DMA grab),
runs basic IQ sanity (clipping / level), and saves data/<label>_<ts>.npz.

The RF snapshot is one DMA grab (N/FS seconds, ~ms); the serial transfer that
follows is slow but the room only has to be empty for the grab itself. Countdown
is printed so the operator can leave the room before the grab starts.

    python isac_rd/capture.py [--label empty_room] [--frames 1024] [--settle 6]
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


def capture_raw(nsamp, outfile):
    """RX-only grab via the staged iio_readdev (docker, serial)."""
    t0 = time.time()
    subprocess.run(["bash", os.path.join(REPO, "tools", "zed_capture.sh"), outfile, str(nsamp)],
                   check=False)
    return time.time() - t0


def main():
    cfg = run_demo.read_ofdm_config()
    nsc, cp = cfg["nsc"], cfg["cp_len"]
    sym_len = nsc + cp

    ap = argparse.ArgumentParser()
    ap.add_argument("--label", default="empty_room")
    ap.add_argument("--frames", type=int, default=1024, help=">=1000 recommended")
    ap.add_argument("--settle", type=int, default=6, help="countdown seconds to leave the room")
    ap.add_argument("--fs", type=float, default=30.72e6, help="actual AD9361 sampling_frequency [Hz]")
    a = ap.parse_args()
    fs = a.fs
    nsamp = a.frames * sym_len
    grab_ms = nsamp / fs * 1e3

    print(f"== ISAC capture: label='{a.label}', target {a.frames} frames "
          f"({nsamp} samples, {sym_len} samp/frame) at {fs/1e6:.2f} MSPS ==")
    print(f"   RF grab window = {grab_ms:.2f} ms (keep the room empty/static for this).")
    for s in range(a.settle, 0, -1):
        print(f"   leave the room... {s}", flush=True); time.sleep(1)
    ts = time.strftime("%Y%m%d_%H%M%S")
    print(f"   CAPTURING now  (start {time.strftime('%H:%M:%S')})  -- serial transfer takes a while...", flush=True)

    raw = os.path.join(REPO, "logs", f"rx_{a.label}.bin")
    dt = capture_raw(nsamp, raw)
    end = time.strftime("%H:%M:%S")

    d = np.fromfile(raw, dtype="<i2")
    got = d.size // 2
    iq = (d[0::2].astype(np.float64) + 1j * d[1::2].astype(np.float64))
    got_frames = got // sym_len

    # --- sanity ---
    FS_CODE = 2047.0  # 12-bit ADC full scale in the S16 container (observed)
    clip = np.mean((np.abs(d[0::2]) >= FS_CODE) | (np.abs(d[1::2]) >= FS_CODE))
    rms = np.sqrt(np.mean(np.abs(iq) ** 2))
    peak = np.max(np.abs(iq))
    rms_dbfs = 20 * np.log10(rms / FS_CODE + 1e-12)
    peak_dbfs = 20 * np.log10(peak / FS_CODE + 1e-12)

    print("\n--- capture log ---")
    print(f"  start .. end : {ts.split('_')[1] if '_' in ts else ts} .. {end}  (transfer {dt:.0f}s)")
    print(f"  requested {a.frames} frames / {nsamp} samples ; GOT {got_frames} frames / {got} samples"
          + ("" if got >= nsamp else "   <-- no-OS buffer capped the request"))
    print(f"  sample rate (HW) = {fs/1e6:.2f} MSPS")
    print(f"  RX level: rms {rms_dbfs:.1f} dBFS, peak {peak_dbfs:.1f} dBFS ; clipping {clip*100:.3f}%")
    if clip > 1e-3 or peak_dbfs > -0.5:
        print("  *** WARNING: ADC near/at saturation -- direct leakage is too strong.")
        print("      Lower RX hardwaregain (or set gain_control_mode=manual) or separate the")
        print("      TX/RX antennas further, then re-capture. (leakage must not clip the ADC)")
    else:
        print("  OK: no ADC saturation; leakage within ADC range.")

    out = os.path.join(REPO, "data", f"{a.label}_{ts}.npz")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    np.savez(out, iq=iq.astype(np.complex64), fs=fs, nsc=nsc, cp=cp, sym_len=sym_len,
             got_frames=got_frames, label=a.label, ts=ts,
             tx_grid_path="artifacts/isac/tx_grid.npy", source=cfg["source"])
    print(f"  saved {os.path.relpath(out, REPO)}")
    return out


if __name__ == "__main__":
    main()
