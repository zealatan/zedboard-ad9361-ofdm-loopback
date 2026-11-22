// Verilator TB for sync_top_l1: drive vector (+flush), capture corrected stream + status.
//   ./Vsync <in.bin(int16 I,Q)> <exp_m_start> <out.bin> [hold_tvalid_in_reset=0] [reset_at=-1]
// reset_at>0: assert rst_n low for 8 cycles at input index reset_at (mid-stream reset test).
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vsync_top_l1.h"
#include "verilated.h"
static const int DEPTH=2048;
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long NS=n/2; long exp_ms=atol(argv[2]);
  int hold=(argc>=5)?atoi(argv[4]):0; long reset_at=(argc>=6)?atol(argv[5]):-1;
  Vsync_top_l1* d=new Vsync_top_l1;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=hold; d->s_axis_tdata=0;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<8;i++) tk(); d->rst_n=1;
  std::vector<int16_t> out; long trdy_low=0, beats=0, last_ms=-1, last_lk=0; int fp=0, got_fp=0;
  long total=NS+DEPTH+64;
  for(long i=0;i<total;i++){
    if(reset_at>0 && i>=reset_at && i<reset_at+8){ d->rst_n=0; } else d->rst_n=1;
    if(i<NS){ uint16_t I=iq[2*i], Q=iq[2*i+1]; d->s_axis_tdata=((uint32_t)Q<<16)|I; }
    else d->s_axis_tdata=0;
    d->s_axis_tvalid=1;
    d->clk=0; d->eval(); d->clk=1; d->eval();
    beats++; if(!d->s_axis_tready) trdy_low++;
    if(d->m_axis_tvalid){ out.push_back((int16_t)(d->m_axis_tdata&0xFFFF));
                          out.push_back((int16_t)((d->m_axis_tdata>>16)&0xFFFF)); }
    if(d->frac_phase_valid){ fp=(int16_t)d->frac_phase; got_fp=1; }
    if(d->lock){ last_lk=1; last_ms=d->m_start; }
  }
  FILE*o=fopen(argv[3],"wb"); fwrite(out.data(),2,out.size(),o); fclose(o);
  printf("  m_start=%ld (exp %ld) lock=%ld frac_phase=%d(got %d) outputs=%zu trdy_low=%ld\n",
         last_ms,exp_ms,last_lk,fp,got_fp,out.size()/2,trdy_low);
  delete d; return 0;
}
