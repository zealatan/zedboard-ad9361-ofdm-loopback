"""Generate SSR (L=2) xsim vectors from the committed taps + a source, numpy-only.
  python tb/gen_ssr.py n70                 # tb/ssr70.hex + tb/ssr70_gold.hex (synthetic)
  python tb/gen_ssr.py vec clean_D5003 8000  # tb/ssr_in.hex + tb/ssr_gold.hex (prefix)
  python tb/gen_ssr.py real 46000            # tb/ssr_in.hex + tb/ssr_gold.hex (prefix)
Golden mirrors corr_golden.py; interleaved SSR output must equal it (metric[k]=corr(x[k..k+63]))."""
import numpy as np, sys, os
HERE=os.path.dirname(os.path.abspath(__file__)); RT=os.path.dirname(HERE)
def taps():
    def lm(p):
        v=[]
        for ln in open(p):
            ln=ln.strip()
            if ln: x=int(ln,16); v.append(x-0x10000 if x>=0x8000 else x)
        return np.array(v,np.int64)
    return lm(os.path.join(RT,"tap_re.mem")), lm(os.path.join(RT,"tap_im.mem"))
def golden(xr,xi,tr,ti):
    L=tr.size; K=xr.size-L+1; ar=np.zeros(K,np.int64); ai=np.zeros(K,np.int64)
    for t in range(L): ar+=xr[t:t+K]*int(tr[t])-xi[t:t+K]*int(ti[t]); ai+=xr[t:t+K]*int(ti[t])+xi[t:t+K]*int(tr[t])
    a=np.abs(ar);b=np.abs(ai);hi=np.maximum(a,b);lo=np.minimum(a,b)
    return ((hi+(lo>>2)+(lo>>3))>>16).astype(np.int64)
def beats(xr,xi):
    N=xr.size-(xr.size%2)
    return [((int(xi[2*j+1])&0xFFFF)<<48)|((int(xr[2*j+1])&0xFFFF)<<32)|((int(xi[2*j])&0xFFFF)<<16)|(int(xr[2*j])&0xFFFF) for j in range(N//2)]
def wr(p,vals,w): open(p,"w").write("\n".join(("%0*x"%(w,int(v)&((1<<(4*w))-1))) for v in vals)+"\n")
tr,ti=taps(); mode=sys.argv[1]
if mode=="n70":
    n=np.arange(70); xr=((n*7+3)%101-50).astype(np.int64); xi=((n*13+5)%101-50).astype(np.int64)
    wr(os.path.join(HERE,"ssr70.hex"),beats(xr,xi),16); wr(os.path.join(HERE,"ssr70_gold.hex"),golden(xr,xi,tr,ti),16)
    print("n70:",golden(xr,xi,tr,ti)[:7].tolist())
else:
    if mode=="vec":
        z=np.load(os.path.join(RT,"vectors",sys.argv[2]+".npz")); xr=z["xr"].astype(np.int64); xi=z["xi"].astype(np.int64); Ns=int(sys.argv[3])
    else:
        z=np.load(os.path.join(RT,"..","data","framed_empty_20261121_000753.npz"),allow_pickle=True); iq=z["iq"]
        xr=np.round(iq.real).astype(np.int64); xi=np.round(iq.imag).astype(np.int64); Ns=int(sys.argv[2])
    xr=xr[:Ns]; xi=xi[:Ns]; g=golden(xr,xi,tr,ti)
    wr(os.path.join(HERE,"ssr_in.hex"),beats(xr,xi),16); wr(os.path.join(HERE,"ssr_gold.hex"),g[:8000],16)
    print("beats=%d argmax=%d m_start=%d"%(xr.size//2,int(np.argmax(g)),(int(np.argmax(g))-41)%74304))
