"""Diagnostic dumper for the off-by-one cross-check (TB-side only; no RTL/golden edit).
Writes small deterministic vectors + the golden reference for Verilator to compare.

  tb/n70_in.bin     : framed-TX first 70 samples, int16 I,Q interleaved (K = 70-64+1 = 7)
  tb/n70_metric.bin : golden metric stream (int64) for N=70
  tb/real_locks.txt : corr_golden per-period streaming locks on the real capture
Also (re)writes the real + synth vectors via corr_golden --dump convention.
"""
import os, sys, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import gen_taps, corr_golden
TB = os.path.join(HERE, "tb"); os.makedirs(TB, exist_ok=True)
taps = gen_taps.get_taps()

# --- N=70 deterministic (framed TX first 70 samples) ---
xr0, xi0 = corr_golden.load_framed_int()
xr, xi = xr0[:70].copy(), xi0[:70].copy()
r = corr_golden.run(xr, xi, taps, verbose=False)
inter = np.empty(70*2, "<i2"); inter[0::2] = xr.astype("<i2"); inter[1::2] = xi.astype("<i2")
inter.tofile(os.path.join(TB, "n70_in.bin"))
r["metric"].astype("<i8").tofile(os.path.join(TB, "n70_metric.bin"))
print("N=70 golden metric (K=%d):" % r["metric"].size, list(map(int, r["metric"])))

# --- real capture: streaming per-period locks + argmax ---
rxr, rxi = corr_golden.load_real()
rr = corr_golden.run(rxr, rxi, taps, verbose=False)
with open(os.path.join(TB, "real_locks.txt"), "w") as f:
    f.write(" ".join(map(str, rr["locks"])) + "\n")
print("real: argmax m_start=%d, streaming locks=%s, K=%d" %
      (rr["m_start_argmax"], rr["locks"], rr["metric"].size))
# ensure real_in / real_metric present
inter = np.empty(rxr.size*2, "<i2"); inter[0::2] = rxr.astype("<i2"); inter[1::2] = rxi.astype("<i2")
inter.tofile(os.path.join(TB, "real_in.bin"))
rr["metric"].astype("<i8").tofile(os.path.join(TB, "real_metric.bin"))
with open(os.path.join(TB, "real_meta.txt"), "w") as f:
    f.write(f"{rr['m_start_argmax']} {rr['m_start_stream']} {rr['metric'].size}\n")
print("wrote tb/n70_*, tb/real_* , tb/real_locks.txt")
