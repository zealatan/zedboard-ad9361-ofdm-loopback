// Verilator cross-check of preamble_corr_ssr (L=2), output-ports only, full length.
// Feeds 2 samples/beat; collects the interleaved per-lane metric stream (lane0 then
// lane1 each beat, per m_valid), dumps it int64 LE to argv[2] for a golden bit-exact
// compare. s_axis_tvalid is held LOW during reset (AXIS-standard; §10 warm-up note).
//   ./Vssr <in.bin(int16 I,Q)> <out_metric.bin>
#include <cstdio>
#include <cstdint>
#include <vector>
#include "Vcorr_ssr_tb.h"
#include "verilated.h"
static const int WD=16, L=2, MET_W=25;
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long NS=n/2, NB=NS/L;                      // samples, beats
  Vcorr_ssr_tb* d=new Vcorr_ssr_tb;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->s_axis_tdata=0;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<8;i++) tk(); d->rst_n=1;      // tvalid stays 0 through reset
  std::vector<int64_t> met;
  long bi=0, guard=NB*20+2000000;
  uint64_t MMASK=((uint64_t)1<<MET_W)-1;
  while(guard-->0){
    bool have=(bi<NB);
    d->s_axis_tvalid = have?1:0;
    if(have){
      uint16_t I0=iq[2*(L*bi)+0], Q0=iq[2*(L*bi)+1];
      uint16_t I1=iq[2*(L*bi+1)+0], Q1=iq[2*(L*bi+1)+1];
      uint64_t s0=((uint64_t)Q0<<16)|I0, s1=((uint64_t)Q1<<16)|I1;
      d->s_axis_tdata = (s1<<32)|s0;          // {sample1, sample0}
    }
    d->clk=0; d->eval(); d->clk=1; d->eval();
    if(have && d->s_axis_tready) bi++;
    uint8_t v=d->m_valid; uint64_t m=d->m_metric;   // lane-packed
    if(v & 1) met.push_back((int64_t)( m        & MMASK));   // lane0 (earlier window)
    if(v & 2) met.push_back((int64_t)((m>>MET_W)& MMASK));   // lane1 (later window)
    if(bi>=NB && (long)met.size()>=NS-64){ for(int i=0;i<40;i++) tk(); break; }
  }
  FILE*o=fopen(argv[2],"wb"); fwrite(met.data(),8,met.size(),o); fclose(o);
  printf("  samples=%ld beats=%ld  interleaved metrics=%zu  (K=%ld)\n", NS,NB,met.size(),NS-64+1);
  delete d; return 0;
}
