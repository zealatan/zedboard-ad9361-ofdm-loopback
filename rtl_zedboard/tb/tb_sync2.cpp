// Verilator TB for sync_top_l2 (2 samples/clock). De-interleaves corrected beats -> per-sample
// stream, captures status. ./Vsync2 <in.bin(int16 I,Q)> <exp_m_start> <out.bin> [hold] [reset_at]
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vsync_top_l2.h"
#include "verilated.h"
static const int DEPTH=1024;   // beats
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long NS=n/2, NB=NS/2; long exp_ms=atol(argv[2]);
  int hold=(argc>=5)?atoi(argv[4]):0; long reset_at=(argc>=6)?atol(argv[5]):-1;
  Vsync_top_l2* d=new Vsync_top_l2;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=hold; d->s_axis_tdata=0;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<8;i++) tk(); d->rst_n=1;
  std::vector<int16_t> out; long trdy_low=0, beats=0, last_ms=-1, last_lk=0; int fp=0;
  long total=NB+DEPTH+64;
  for(long b=0;b<total;b++){
    if(reset_at>0 && b>=reset_at && b<reset_at+8) d->rst_n=0; else d->rst_n=1;
    uint64_t beat=0;
    if(b<NB){ uint16_t I0=iq[2*(2*b)],Q0=iq[2*(2*b)+1],I1=iq[2*(2*b+1)],Q1=iq[2*(2*b+1)+1];
              beat=(((uint32_t)Q0<<16)|I0) | ((uint64_t)(((uint32_t)Q1<<16)|I1)<<32); }
    d->s_axis_tdata=beat; d->s_axis_tvalid=1;
    d->clk=0; d->eval(); d->clk=1; d->eval();
    if(b<NB){ beats++; if(!d->s_axis_tready) trdy_low++; }   // throughput over active-input beats
    if(d->m_axis_tvalid){
      uint64_t o=d->m_axis_tdata;
      out.push_back((int16_t)(o&0xFFFF)); out.push_back((int16_t)((o>>16)&0xFFFF));   // lane0
      out.push_back((int16_t)((o>>32)&0xFFFF)); out.push_back((int16_t)((o>>48)&0xFFFF)); // lane1
    }
    if(d->frac_phase_valid) fp=(int16_t)d->frac_phase;
    if(d->lock){ last_lk=1; last_ms=d->m_start; }
  }
  FILE*o=fopen(argv[3],"wb"); fwrite(out.data(),2,out.size(),o); fclose(o);
  printf("  m_start=%ld (exp %ld) lock=%ld frac_phase=%d samples=%zu trdy_low=%ld spc=%.3f\n",
         last_ms,exp_ms,last_lk,fp,out.size()/2,trdy_low,(double)NS/(double)beats);
  delete d; return 0;
}
