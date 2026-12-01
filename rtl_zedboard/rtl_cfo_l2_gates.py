"""Verilator gates for the L=2 CFO sync chain (sync_top_l2 + submodules), output-ports only,
full length. De-interleaved corrected output must equal the L=1 cfo_golden stream sample-for-
sample. Run from rtl_zedboard/. Mirrors rtl_cfo_gates.py (L=1)."""
import hashlib, json, os, re, subprocess, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import cfo_golden, corr_golden
VERI = os.environ.get("VERILATOR") or (
    os.path.expanduser("~/miniconda3/bin/verilator")
    if os.path.exists(os.path.expanduser("~/miniconda3/bin/verilator"))
    else "verilator")
P = 258*288; M = 4
WARN = "-Wno-WIDTH -Wno-UNOPTFLAT -Wno-CASEINCOMPLETE -Wno-CMPCONST -Wno-TIMESCALEMOD -Wno-fatal".split()
SRC = ["sync_top_l2.v","corr_top_tern.v","preamble_corr_tern.v","peak_detector.v","peak_detect_l2.v",
       "cfo_estimator_l2.v","cfo_cp_autocorr_l2.v","cfo_corrector_l2.v","rtl_src/cordic_atan2.v"]



def _verilate(cmd_no_build, mdir, top, exe):
    """Run Verilator; use --build when supported (>=4.1xx), else fall back to
    --cc --exe + make -C Mdir (works on distro 4.0xx packages too)."""
    import re as _re
    cmd = list(cmd_no_build)
    for _ in range(6):  # drop warning flags this Verilator version doesn't know
        r = subprocess.run(cmd[:3] + ["--build"] + cmd[3:],
                           cwd=HERE, capture_output=True, text=True)
        err = r.stderr + r.stdout
        if r.returncode and "Invalid Option: --build" in err:
            r = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True)
            err = r.stderr + r.stdout
            if r.returncode == 0:
                return subprocess.run(["make", "-s", "-j", "-C", mdir, "-f", f"V{top}.mk", exe],
                                      cwd=HERE, capture_output=True, text=True)
        m = _re.search(r"Unknown warning specified: (-Wno-\w+)", err)
        if r.returncode and m and m.group(1) in cmd:
            cmd.remove(m.group(1)); continue
        return r
    return r

def build(top,mdir,exe,extra=None,tb="tb/tb_sync2.cpp",src=None):
    cmd=[VERI,"--cc","--exe","--top-module",top,"--Mdir",mdir,"-o",exe,
        *WARN,"-I."]+(extra or [])+(src or SRC)+[tb]
    r=_verilate(cmd,mdir,top,exe)
    if r.returncode: print("BUILD FAIL",r.stderr[-1500:]); sys.exit(1)

def run2(exe,inb,D,outb,seed=None,reset_at=-1):
    a=[f"./{exe}",inb,str(D),outb,"0",str(reset_at)]
    if seed is not None: a+=["+verilator+rand+reset+2",f"+verilator+seed+{seed}"]
    return subprocess.run(a,cwd=HERE,capture_output=True,text=True).stdout

def parse(o):
    g=lambda k:int(re.search(k+r"=(-?\d+)",o).group(1)); return g("m_start"),g("lock"),g("frac_phase"),g("trdy_low")

def check(exe,name,xr,xi,D):
    fstart=P+D; fp,_,_,_=cfo_golden.estimate_frac_phase(xr,xi,fstart,M); yr,yi=cfo_golden.correct_frame(xr,xi,fstart,fp)
    inter=np.empty(xr.size*2,dtype="<i2"); inter[0::2]=xr.astype("<i2"); inter[1::2]=xi.astype("<i2"); inter.tofile("/tmp/l2_in.bin")
    o=run2(exe,"/tmp/l2_in.bin",D,"/tmp/l2_out.bin"); ms,lk,rfp,trdy=parse(o); spc=float(re.search(r"spc=([0-9.]+)",o).group(1))
    oo=np.fromfile("/tmp/l2_out.bin",dtype="<i2"); oi=oo[0::2].astype(np.int64)[:xr.size]; oq=oo[1::2].astype(np.int64)[:xr.size]
    samp=(oi.size==xr.size) and np.array_equal(oi,yr) and np.array_equal(oq,yi)
    ok=(ms==D)and lk==1 and rfp==int(fp) and samp and trdy==0 and abs(spc-2.0)<1e-6;
    print(f"    {name:20s} m_start={ms}{'=D'if ms==D else'!'} lock={lk} eps={fp/65536:+.5f} "
          f"samp={'exact'if samp else 'MISMATCH'} spc={spc:.3f} trdy_low={trdy} {'PASS'if ok else'FAIL'}")
    return ok

def main():
    print("== building ==")
    build("sync_top_l2","obj_sync2","Vsync2")
    build("sync_top_l2","obj_sync2r","Vsync2r",extra=["--x-initial","unique"])
    build("cfo_corrector_l2","obj_corr2","Vcorr2",tb="tb/tb_corr2.cpp",src=["cfo_corrector_l2.v"])
    allok=True

    print("\n(1) CFO vectors (11) — de-interleaved samples == L=1 golden:")
    for e in json.load(open(HERE+"/vectors/manifest_cfo.json"))["vectors"]:
        z=np.load(HERE+"/vectors/"+e["file"]); allok&=check("obj_sync2/Vsync2",e["file"],z["xr"].astype(np.int64),z["xi"].astype(np.int64),e["D"])
    print("\n(2) existing (8) + real capture:")
    for e in json.load(open(HERE+"/vectors/manifest.json"))["vectors"]:
        z=np.load(HERE+"/vectors/"+e["file"]); allok&=check("obj_sync2/Vsync2",e["file"],z["xr"].astype(np.int64),z["xi"].astype(np.int64),e["D"])
    rr,ri=corr_golden.load_real(); allok&=check("obj_sync2/Vsync2","real_capture",rr,ri,corr_golden.EXPECT_REAL)

    print("\n(3) forced full-scale saturation (both lanes, no wrap):")
    NB=1024+80; xr=np.full(2*NB,-32768,np.int64); xi=np.full(2*NB,-32768,np.int64); step=1<<24
    inter=np.empty(xr.size*2,dtype="<i2"); inter[0::2]=xr.astype("<i2"); inter[1::2]=xi.astype("<i2"); inter.tofile("/tmp/l2_sat.bin")
    subprocess.run(["./obj_corr2/Vcorr2","/tmp/l2_sat.bin","0",str(step),"/tmp/l2_sat_o.bin"],cwd=HERE,capture_output=True,text=True)
    oo=np.fromfile("/tmp/l2_sat_o.bin",dtype="<i2"); oi=oo[0::2].astype(np.int64); oq=oo[1::2].astype(np.int64)
    def gold(nn):
        idx=((nn*step)&0xffffffff)>>24; c=cfo_golden.COS_ROM[idx]; s=cfo_golden.SIN_ROM[idx]
        return cfo_golden._sat16((-32768*c+-32768*s)>>15)
    nmin=min(oi.size,2*NB); g=np.array([gold(nn) for nn in range(nmin)])
    rail=int(np.sum((oi[:nmin]==-32768)|(oi[:nmin]==32767)))
    sat_ok=np.array_equal(oi[:nmin],g) and rail>0; allok&=sat_ok
    print(f"    both-lane de-interleaved == saturating golden: {np.array_equal(oi[:nmin],g)}, rail={rail} -> {'PASS'if sat_ok else'FAIL'}")

    print("\n(4) 6 random-init seeds invariant (cfo_ep20_D0):")
    z=np.load(HERE+"/vectors/cfo_ep20_D0.npz"); inter=np.empty(z["xr"].size*2,dtype="<i2"); inter[0::2]=z["xr"]; inter[1::2]=z["xi"]; inter.tofile("/tmp/l2_sd.bin")
    sset=set()
    for s in [1,2,7,42,1234,99999]:
        o=run2("obj_sync2r/Vsync2r","/tmp/l2_sd.bin",0,f"/tmp/l2_sd_{s}.bin",seed=s); ms,lk,fp,_=parse(o)
        sha=hashlib.sha256(open(f"/tmp/l2_sd_{s}.bin","rb").read()).hexdigest()[:12]; sset.add((ms,fp,sha))
    seed_ok=len(sset)==1; allok&=seed_ok
    print(f"    {len(sset)} distinct over 6 seeds -> {'PASS'if seed_ok else'FAIL'}  {sset}")

    print("\n(5) mid-stream reset -> re-lock + re-estimate (real capture):")
    inter=np.empty(rr.size*2,dtype="<i2"); inter[0::2]=rr.astype("<i2"); inter[1::2]=ri.astype("<i2"); inter.tofile("/tmp/l2_rst.bin")
    o=run2("obj_sync2/Vsync2","/tmp/l2_rst.bin",corr_golden.EXPECT_REAL,"/tmp/l2_rst_o.bin",reset_at=5000)
    ms,lk,fp,_=parse(o); eps=fp/65536; rst_ok=(lk==1)and abs(eps)<0.02; allok&=rst_ok
    print(f"    after reset@5000: lock={lk} m_start={ms} eps={eps:+.5f} -> {'PASS'if rst_ok else'FAIL'}")

    print("\n"+"="*60); print("CFO L=2 GATES:","ALL PASS" if allok else "FAIL"); print("="*60)
    sys.exit(0 if allok else 1)

if __name__=="__main__": main()
