"""Generate ternary-correlator xsim vectors (numpy-only) from taps_tern_*.mem + vectors/.
  python tb/gen_tern.py n70      -> tb/tern_in.hex (L via caller) + tb/tern_gold.hex
  python tb/gen_tern.py d5003 L1 -> tb/tern_in.hex (clean_D5003 trunc, L=1 32b)
Ternary golden mirrors preamble_corr_tern (sign-select, MAG_SHIFT=0, a-max-b-min)."""
import numpy as np, sys, os
HERE=os.path.dirname(os.path.abspath(__file__)); RT=os.path.dirname(HERE)
def lt(p):
    v=[]
    for ln in open(p):
        ln=ln.strip()
        if ln: c=int(ln); v.append(0 if c==0 else (1 if c==1 else -1))
    return np.array(v,np.int64)
tr=lt(os.path.join(RT,"taps_tern_re.mem")); ti=lt(os.path.join(RT,"taps_tern_im.mem")); L=tr.size
def gold(xr,xi):
    K=xr.size-L+1; ar=np.zeros(K,np.int64);ai=np.zeros(K,np.int64)
    for t in range(L): ar+=xr[t:t+K]*int(tr[t])-xi[t:t+K]*int(ti[t]); ai+=xr[t:t+K]*int(ti[t])+xi[t:t+K]*int(tr[t])
    a=np.abs(ar);b=np.abs(ai);hi=np.maximum(a,b);lo=np.minimum(a,b)
    return (hi+(lo>>2)+(lo>>3)).astype(np.int64)
def wr(p,v,w): open(p,"w").write("\n".join("%0*x"%(w,int(x)&((1<<(4*w))-1)) for x in v)+"\n")
def beats(xr,xi,Lw):
    if Lw==1: return [((int(xi[j])&0xFFFF)<<16)|(int(xr[j])&0xFFFF) for j in range(xr.size)],8
    N=xr.size-(xr.size%2)
    return [((int(xi[2*j+1])&0xFFFF)<<48)|((int(xr[2*j+1])&0xFFFF)<<32)|((int(xi[2*j])&0xFFFF)<<16)|(int(xr[2*j])&0xFFFF) for j in range(N//2)],16
mode=sys.argv[1]
if mode=="n70":
    n=np.arange(70); xr=((n*7+3)%101-50).astype(np.int64); xi=((n*13+5)%101-50).astype(np.int64)
    Lw=int(sys.argv[2][1]) if len(sys.argv)>2 else 2
    b,w=beats(xr,xi,Lw); wr(os.path.join(HERE,"tern_in.hex"),b,w); wr(os.path.join(HERE,"tern_gold.hex"),gold(xr,xi),16)
    print("n70 golden:",gold(xr,xi)[:7].tolist())
else:
    Lw=int(sys.argv[2][1]); z=np.load(os.path.join(RT,"vectors","clean_D5003.npz"))
    xr=z["xr"].astype(np.int64)[:8200]; xi=z["xi"].astype(np.int64)[:8200]
    b,w=beats(xr,xi,Lw); wr(os.path.join(HERE,"tern_in.hex"),b,w)
    g=gold(xr,xi); print("d5003 m_start=",(int(np.argmax(g))-41)%74304)
