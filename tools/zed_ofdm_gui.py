import subprocess, time, numpy as np, streamlit as st, matplotlib.pyplot as plt
import sys; sys.path.insert(0,'/home/messi/zedboard-ad9361-bringup/tools')
from zed_decode import analyze
ROOT='/home/messi/zedboard-ad9361-bringup'
st.set_page_config(page_title='ZedBoard AD9361 OFDM loopback', layout='wide')
st.title('ZedBoard + AD9361 — live OFDM RF loopback (UART IIOD)')
st.caption('TX1A → SMA cable → RX1A · 16-QAM OFDM · 30.72 MSPS · serial IIOD @115200')
c1,c2,c3=st.columns(3)
if c1.button('① Start / restart reference TX (fresh-load, ~90s)'):
    with st.spinner('loading app + starting cyclic OFDM TX...'):
        subprocess.run(['bash',f'{ROOT}/tools/start_ref_tx.sh'],capture_output=True,timeout=300)
    st.success('reference TX running')
nsamp=c2.selectbox('RX samples / capture',[4096,8192,16384],index=1)
auto=c3.checkbox('auto-refresh',value=True)
if 'hist' not in st.session_state: st.session_state.hist=[]
ph=st.empty()
def one():
    out=f'{ROOT}/logs/rx_live.bin'
    subprocess.run(['bash',f'{ROOT}/tools/zed_capture.sh',out,str(nsamp)],capture_output=True,timeout=90)
    a=analyze(out)
    if not a.get('ok'):
        with ph.container(): st.warning('capture empty/short — retrying (serial busy)')
        return
    if a['ber'] is not None: st.session_state.hist.append(a['ber'])
    st.session_state.hist=st.session_state.hist[-60:]
    fig,ax=plt.subplots(1,3,figsize=(15,4.2))
    s=a['sym']
    if s is not None and len(s):
        s=s/np.sqrt((np.abs(s)**2).mean())*np.sqrt(10)
        ax[0].scatter(s.real,s.imag,s=6,alpha=.4)
        for u in(-3,-1,1,3):
            for v in(-3,-1,1,3): ax[0].plot(u,v,'r+',ms=9,mew=1.5)
    ax[0].set_title('equalized 16-QAM'); ax[0].grid(alpha=.3); ax[0].set_xlim(-4,4); ax[0].set_ylim(-4,4); ax[0].set_aspect('equal')
    ax[1].plot(a['f'],a['spec']); ax[1].set_title('RX spectrum'); ax[1].set_xlabel('MHz'); ax[1].set_ylim(-70,3); ax[1].grid(alpha=.3)
    ax[2].plot(st.session_state.hist,'o-'); ax[2].set_title('BER history'); ax[2].set_ylim(-0.02,0.5); ax[2].grid(alpha=.3)
    ber=a['ber']; berr=f"{ber:.2e}" if ber is not None else "n/a"
    with ph.container():
        m1,m2,m3=st.columns(3)
        m1.metric('BER',berr, f"{a['errbits']}/{a['totbits']}")
        m2.metric('RX level (I std)', f"{a['rx_std']:.0f}", 'of 2048')
        m3.metric('samples', str(nsamp))
        st.pyplot(fig); plt.close(fig)
if st.button('② capture once') or auto:
    one()
    if auto: time.sleep(3); st.rerun()
