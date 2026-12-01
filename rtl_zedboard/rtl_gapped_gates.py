"""Gapped-valid gates for sync_top_l1 / sync_top_l2 (RTL untouched). Drives tvalid with duty
1/2, 1/4, 1/8 and random (several seeds, with multi-thousand-cycle long gaps), checking that
m_start, lock, frac_phase, and the corrected samples are IDENTICAL to the valid-always run
(real capture + CFO vectors + odd-offset vectors). Run from rtl_zedboard/."""
import json, os, re, subprocess, sys
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import cfo_golden, corr_golden
VERI = os.environ.get("VERILATOR") or (
    os.path.expanduser("~/miniconda3/bin/verilator")
    if os.path.exists(os.path.expanduser("~/miniconda3/bin/verilator"))
    else "verilator")
P=258*288; M=4
WARN="-Wno-WIDTH -Wno-UNOPTFLAT -Wno-CASEINCOMPLETE -Wno-CMPCONST -Wno-TIMESCALEMOD -Wno-fatal".split()
L1=["sync_top_l1.v","corr_top_tern.v","preamble_corr_tern.v","peak_detector.v","peak_detect_l2.v",
    "cfo_estimator.v","cfo_cp_autocorr.v","cfo_corrector.v","rtl_src/cordic_atan2.v"]
L2=["sync_top_l2.v","corr_top_tern.v","preamble_corr_tern.v","peak_detector.v","peak_detect_l2.v",
    "cfo_estimator_l2.v","cfo_cp_autocorr_l2.v","cfo_corrector_l2.v","rtl_src/cordic_atan2.v"]

def _verilate(cmd_no_build, mdir, top, exe):
    """--build when supported; else --cc --exe + make -C Mdir (old 4.0xx)."""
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

def build(top,mdir,exe,src,tb):
    cmd=[VERI,"--cc","--exe","--top-module",top,"--Mdir",mdir,"-o",exe,*WARN,"-I."]+src+[tb]
    r=_verilate(cmd,mdir,top,exe)
    if r.returncode: print("BUILD FAIL",r.stderr[-1200:]); sys.exit(1)

def golden(xr,xi,D):
    fs=P+D; fp,_,_,_=cfo_golden.estimate_frac_phase(xr,xi,fs,M); yr,yi=cfo_golden.correct_frame(xr,xi,fs,fp); return int(fp),yr,yi

def one(exe,xr,xi,D,mode,par):
    fp,yr,yi=golden(xr,xi,D)
    inter=np.empty(xr.size*2,dtype="<i2"); inter[0::2]=xr.astype("<i2"); inter[1::2]=xi.astype("<i2"); inter.tofile("/tmp/gp_in.bin")
    o=subprocess.run([f"./{exe}","/tmp/gp_in.bin",str(D),"/tmp/gp_out.bin",mode,str(par)],cwd=HERE,capture_output=True,text=True).stdout
    ms=int(re.search(r"m_start=(-?\d+)",o).group(1)); lk=int(re.search(r"lock=(\d+)",o).group(1)); rfp=int(re.search(r"frac_phase=(-?\d+)",o).group(1))
    oo=np.fromfile("/tmp/gp_out.bin",dtype="<i2"); oi=oo[0::2].astype(np.int64)[:xr.size]; oq=oo[1::2].astype(np.int64)[:xr.size]
    samp=(oi.size==xr.size) and np.array_equal(oi,yr) and np.array_equal(oq,yi)
    return (ms==D and lk==1 and rfp==fp and samp), ms,lk,rfp,fp,samp,oi.size

def suite(exe,tag):
    print(f"\n===== {tag} (vs valid-always golden) =====")
    vz=lambda f: (lambda z:(z["xr"].astype(np.int64),z["xi"].astype(np.int64)))(np.load(HERE+"/vectors/"+f))
    cases=[("cfo_ep20_D0",0),("cfo_em05_D5003",5003),("cfo_ep20_D137",137),("cfo_ep20_snr10",0)]
    rr,ri=corr_golden.load_real()
    modes=[("r2",0),("r4",0),("r8",0),("rand",1),("rand",7),("rand",42)]
    allok=True
    for name,D in cases:
        xr,xi=vz(name+".npz")
        for mode,par in modes:
            ok,ms,lk,rfp,fp,samp,no=one(exe,xr,xi,D,mode,par)
            allok&=ok
            print(f"  {name:16s} {mode}{'/'+str(par) if mode=='rand' else '':<3}: m_start={ms} lock={lk} fp={rfp} samp={'exact' if samp else 'MISMATCH'} {'PASS' if ok else 'FAIL'}")
    for mode,par in [("r2",0),("r4",0),("r8",0),("rand",7)]:
        ok,ms,lk,rfp,fp,samp,no=one(exe,rr,ri,corr_golden.EXPECT_REAL,mode,par)
        allok&=ok
        print(f"  {'real_capture':16s} {mode}{'/'+str(par) if mode=='rand' else '':<3}: m_start={ms} lock={lk} fp={rfp} samp={'exact' if samp else 'MISMATCH'} {'PASS' if ok else 'FAIL'}")
    return allok

def main():
    print("== building gapped TBs ==")
    build("sync_top_l1","obj_syncg","Vsyncg",L1,"tb/tb_sync_gap.cpp")
    build("sync_top_l2","obj_sync2g","Vsync2g",L2,"tb/tb_sync2_gap.cpp")
    a=suite("obj_syncg/Vsyncg","L=1 gapped")
    b=suite("obj_sync2g/Vsync2g","L=2 gapped")
    print("\n"+"="*60); print("GAPPED-VALID GATES:","ALL PASS" if (a and b) else "FAIL"); print("="*60)
    print("NOTE (L=2 interface): one tvalid gates the whole 64-bit beat -> a beat carries 0 or 2"
          " valid samples; '1 valid sample in a beat' is NOT representable (needs tkeep or a"
          " front-end packer). See runtime_reconfig.md.")
    sys.exit(0 if (a and b) else 1)

if __name__=="__main__": main()
