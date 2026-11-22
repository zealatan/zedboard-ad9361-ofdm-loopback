// Verilator TB for corr_top_tern (L via -GL=1/-GL=2), output-ports only, full length.
//   ./Vtern <in.bin(int16 I,Q)> <gold_metric.bin> <exp_m_start> <L> [out.bin] [rst_tvalid=0]
// Collects the interleaved per-lane metric (lane0 then lane1 per beat) and reads
// m_start/lock from the detector. Compares interleaved == ternary golden.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vcorr_top_tern.h"
#include "verilated.h"
#include <algorithm>
static const int WD=16, MET_W=25;
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  std::vector<int64_t> gold;
  { FILE*g=fopen(argv[2],"rb"); if(g){ fseek(g,0,SEEK_END); long m=ftell(g)/8; fseek(g,0,SEEK_SET);
      gold.resize(m); if(fread(gold.data(),8,m,g)!=(size_t)m){} fclose(g);} }
  long exp_ms = atol(argv[3]); int L = atoi(argv[4]);
  const char* outf = (argc>=6)? argv[5] : nullptr;
  int rst_tvalid = (argc>=7)? atoi(argv[6]) : 0;
  long NS=n/2, NB=NS/L;
  uint64_t MMASK=((uint64_t)1<<MET_W)-1;

  Vcorr_top_tern* d=new Vcorr_top_tern;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=rst_tvalid; d->s_axis_tdata=0;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<8;i++) tk(); d->rst_n=1;

  std::vector<int64_t> met; long bi=0, guard=NB*20+4000000, last_ms=-1, last_lk=0;
  long trdy_low=0, beats=0;
  while(guard-->0){
    bool have=(bi<NB);
    d->s_axis_tvalid = have?1:0;
    if(have){
      uint64_t beat=0;
      for(int l=0;l<L;l++){ uint16_t I=iq[2*(L*bi+l)], Q=iq[2*(L*bi+l)+1];
                            beat |= ((uint64_t)(((uint32_t)Q<<16)|I)) << (l*2*WD); }
      d->s_axis_tdata = beat;
    }
    d->clk=0; d->eval(); d->clk=1; d->eval();
    if(have){ beats++; if(!d->s_axis_tready) trdy_low++; }
    if(have && d->s_axis_tready) bi++;
    uint64_t mm = d->m_metric; uint8_t v = d->m_valid;
    for(int l=0;l<L;l++) if(v & (1<<l)) met.push_back((int64_t)((mm>>(l*MET_W)) & MMASK));
    if(d->lock){ last_lk=1; last_ms=d->m_start; }
    if(bi>=NB){ for(int i=0;i<200;i++){ d->s_axis_tvalid=0; d->clk=0; d->eval(); d->clk=1; d->eval();
                  uint64_t m2=d->m_metric; uint8_t v2=d->m_valid;
                  for(int l=0;l<L;l++) if(v2&(1<<l)) met.push_back((int64_t)((m2>>(l*MET_W))&MMASK));
                  if(d->lock){ last_lk=1; last_ms=d->m_start; } }
                break; }
  }
  if(outf){ FILE*o=fopen(outf,"wb"); fwrite(met.data(),8,met.size(),o); fclose(o); }

  int rc=0; long K=NS-64+1;
  printf("  L=%d NS=%ld interleaved=%zu (K=%ld) rst_tvalid=%d\n", L,NS,met.size(),K,rst_tvalid);
  if(!gold.empty()){
    long cmp = (long)std::min(met.size(), gold.size()), mism=0, first=-1;
    for(long i=0;i<cmp;i++) if(met[i]!=gold[i]){ if(first<0)first=i; mism++; }
    if((long)met.size()!=(long)gold.size()){ printf("  COUNT MISMATCH %zu vs %zu\n",met.size(),gold.size()); rc=1; }
    if(mism){ printf("  METRIC MISMATCH %ld, first@%ld RTL %lld gold %lld\n",mism,first,(long long)met[first],(long long)gold[first]); rc=1; }
    else if((long)met.size()==(long)gold.size()) printf("  METRIC BIT-EXACT (%ld)\n",cmp);
  }
  if(exp_ms>=0){ printf("  m_start=%ld (exp %ld) lock=%ld  %s\n",last_ms,exp_ms,last_lk,
                        (last_ms==exp_ms&&last_lk)?"OK":"FAIL");
                 if(last_ms!=exp_ms||!last_lk) rc=1; }
  printf("  throughput: beats=%ld (=NS/L=%ld) tready_low=%ld  %.3f samp/clk\n",
         beats,NB,trdy_low,(double)NS/(double)beats);
  if(trdy_low||beats!=NB){ printf("  THROUGHPUT FAIL\n"); rc=1; }
  printf(rc?"  => FAIL\n":"  => PASS\n");
  delete d; return rc;
}
