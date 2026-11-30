import os, sys, numpy as np
PY_OFDM = os.environ.get("PY_OFDM_PATH")
if not PY_OFDM:
    sys.exit('PY_OFDM_PATH not set: point it at a PY_OFDM checkout (external dependency, not in this repo; see README "Reproducibility limits")')
sys.path.insert(0, PY_OFDM)
from py_ofdm_sim.pluto_loopback import decode_loopback_rx_samples
def analyze(path, fs=30.72e6):
    d=np.fromfile(path,dtype='<i2').astype(float); rx=d[0::2]+1j*d[1::2]
    if rx.size < 2048:
        return dict(ok=False, rx=rx, sym=None, ber=None, errbits=0, totbits=0,
                    spec=np.zeros(8), f=np.zeros(8), rx_std=0.0)
    rxn=rx/np.sqrt((np.abs(rx)**2).mean()+1e-12)
    best=None
    for rank in range(4):
        r=decode_loopback_rx_samples(rxn.astype(np.complex64),interpolation='linear',candidate_rank=rank,iq_variant='normal')
        if r.get('ok') and r.get('total_bits'):
            ber=r['errored_bits']/r['total_bits']
            if best is None or ber<best[0]: best=(ber,r)
    sym=None; ber=None; tb=eb=0
    if best: ber,r=best; sym=np.asarray(r.get('equalized_data_symbols',[])).ravel(); tb=r['total_bits']; eb=r['errored_bits']
    N=min(4096,rx.size); sp=20*np.log10(np.abs(np.fft.fftshift(np.fft.fft(rx[:N]*np.hanning(N))))+1e-9)
    f=np.fft.fftshift(np.fft.fftfreq(N,1/fs))/1e6
    # true per-subcarrier EVM via periodic ref if available
    return dict(ok=True, rx=rx, sym=sym, ber=ber, errbits=eb, totbits=tb, spec=sp-sp.max(), f=f,
                rx_std=d[0::2].std())
if __name__=='__main__':
    import json; a=analyze(sys.argv[1]); a.pop('rx'); a.pop('sym'); a.pop('spec'); a.pop('f')
    print(json.dumps({k:(float(v) if v is not None else None) for k,v in a.items()}))
