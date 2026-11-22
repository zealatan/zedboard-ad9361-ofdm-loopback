"""Ternary (config C) golden: expected values + metric dumps for the RTL gates.
Uses gen_taps.get_taps(ternary=True) + corr_golden.run(mag_shift=0). No RTL.
Writes manifest_tern.json + tb/tern_*.bin (int64 golden metric streams).
"""
import os, sys, json, hashlib, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import gen_taps, corr_golden
REPO = os.path.dirname(HERE); TB = os.path.join(HERE, "tb"); os.makedirs(TB, exist_ok=True)

taps = gen_taps.get_taps(ternary=True)
off = taps["tap_offset"]


def goldrun(xr, xi):
    r = corr_golden.run(xr.astype(np.int64), xi.astype(np.int64), taps, verbose=False, mag_shift=0)
    m = r["metric"].astype("<i8")
    return dict(m_start=r["m_start_stream"], lock=1 if r["m_start_stream"] is not None else 0,
                peak_med=round(float(r["peak_med"]), 2), K=int(m.size),
                sha256=hashlib.sha256(m.tobytes()).hexdigest()), m


def dump(name, xr, xi):
    e, m = goldrun(xr, xi); m.tofile(os.path.join(TB, f"tern_{name}.bin")); return e


# N=70
xr0, xi0 = corr_golden.load_framed_int()
dump("n70", xr0[:70], xi0[:70])
# real
rxr, rxi = corr_golden.load_real(); er = dump("real", rxr, rxi)
# vectors
man_v = { e["file"][:-4]: e for e in json.load(open(os.path.join(HERE, "vectors/manifest.json")))["vectors"]}
vrows = []
for v in man_v:
    z = np.load(os.path.join(HERE, "vectors", v + ".npz"))
    e = dump(v, z["xr"], z["xi"])
    e.update(file=v + ".npz", D=man_v[v]["D"], snr_db=man_v[v]["snr_db"])
    vrows.append(e)

manifest = dict(mode="ternary config C", tern_frac=taps["tern_frac"], tern_thr=taps["tern_thr"],
                nnz=taps["nnz"], lcorr=taps["lcorr"], tap_offset=off, cfg_hash=taps["cfg_hash"],
                mag_shift=0, acc_w=16 + 1 + int(np.ceil(np.log2(taps["lcorr"]))) + 1,
                real=er, vectors=vrows)
json.dump(manifest, open(os.path.join(HERE, "manifest_tern.json"), "w"), indent=2)

print("== ternary golden ==")
print(f"  nnz={taps['nnz']}/{2*taps['lcorr']} thr={taps['tern_thr']} ACC_W={manifest['acc_w']} mag_shift=0")
print(f"  real: m_start={er['m_start']} lock={er['lock']} peak/med={er['peak_med']} K={er['K']} sha={er['sha256'][:12]}")
for e in vrows:
    print(f"  {e['file']:20s} D={e['D']:6d} snr={str(e['snr_db']):>4} m_start={e['m_start']} "
          f"lock={e['lock']} peak/med={e['peak_med']} {'OK' if e['m_start']==e['D'] else 'FAIL'}")
