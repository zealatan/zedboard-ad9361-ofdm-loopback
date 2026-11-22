// Mid-stream reset test for corr_top_stream: feed the real capture, pulse rst_n low
// for 6 cycles near the middle, continue, and report the final m_start/lock.
// Expect: re-lock at 44097 (the preamble is periodic; only the first window after the
// reset is dropped by warm-up, absorbed by IDX_START=1).
#include <cstdio>
#include <cstdint>
#include <vector>
#include "Vcorr_top_stream.h"
#include "verilated.h"
int main(int argc, char** argv){
  Verilated::commandArgs(argc,argv);
  FILE* f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long N=n/2, RST_AT = (argc>=3)? atol(argv[2]) : N/2;
  Vcorr_top_stream* d=new Vcorr_top_stream;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->s_axis_tdata=0;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<8;i++) tk(); d->rst_n=1;
  long si=0, last_ms=-1, last_lock=0, lock_after_reset=0, ms_after_reset=-1; bool did=false;
  long guard=N*10+2000000;
  while(guard-->0){
    bool have=(si<N); d->s_axis_tvalid=have?1:0;
    if(have){ uint16_t I=iq[2*si],Q=iq[2*si+1]; d->s_axis_tdata=((uint32_t)Q<<16)|I; }
    // inject reset for 6 cycles once, around RST_AT accepted samples
    if(!did && si>=RST_AT){ for(int r=0;r<6;r++){ d->rst_n=0; tk(); } d->rst_n=1; did=true;
                            printf("  injected reset at si=%ld\n", si); }
    d->clk=0; d->eval(); d->clk=1; d->eval();
    if(have && d->s_axis_tready) si++;
    if(d->lock){ last_lock=1; last_ms=d->m_start; if(did){ lock_after_reset=1; ms_after_reset=d->m_start; } }
    if(si>=N){ for(int i=0;i<40;i++) tk(); break; }
  }
  printf("  final m_start=%ld lock=%ld | after-reset lock=%ld m_start=%ld\n",
         last_ms, last_lock, lock_after_reset, ms_after_reset);
  printf(ms_after_reset==44097 ? "  RE-LOCK PASS (44097)\n" : "  RE-LOCK FAIL\n");
  delete d; return ms_after_reset==44097 ? 0 : 1;
}
