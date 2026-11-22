// Verilator TB for cfo_cp_autocorr_l2 (2 samples/clock). Checks R_i/R_q vs golden (== L=1).
//   ./Vcpac2 <in.bin(int16 I,Q)> <fstart> <exp_ri> <exp_rq>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vcfo_cp_autocorr_l2.h"
#include "verilated.h"
static const int ACC_W=41;
static int64_t sx(uint64_t v,int w){ uint64_t m=(w>=64)?~0ull:((1ull<<w)-1); v&=m; return (v>>(w-1))&1 ? (int64_t)(v-(1ull<<w)) : (int64_t)v; }
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long NS=n/2; uint32_t fstart=(uint32_t)atol(argv[2]);
  int64_t eri=atoll(argv[3]), erq=atoll(argv[4]);
  Vcfo_cp_autocorr_l2* d=new Vcfo_cp_autocorr_l2;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->arm=0; d->s_axis_tdata=0; d->fstart=fstart;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<4;i++) tk(); d->rst_n=1; d->arm=1;
  int64_t gri=0,grq=0; int got=0; long NB=NS/2;
  for(long b=0;b<NB;b++){
    uint16_t I0=iq[2*(2*b)], Q0=iq[2*(2*b)+1], I1=iq[2*(2*b+1)], Q1=iq[2*(2*b+1)+1];
    uint64_t lane0=((uint32_t)Q0<<16)|I0, lane1=((uint32_t)Q1<<16)|I1;
    d->s_axis_tdata=lane0 | (lane1<<32); d->s_axis_tvalid=1;
    d->clk=0; d->eval(); d->clk=1; d->eval(); d->arm=0;
    if(d->r_valid){ gri=sx(d->r_i,ACC_W); grq=sx(d->r_q,ACC_W); got=1; }
  }
  d->s_axis_tvalid=0; for(int i=0;i<10;i++){ tk(); if(d->r_valid){ gri=sx(d->r_i,ACC_W); grq=sx(d->r_q,ACC_W); got=1; } }
  int rc=(got && gri==eri && grq==erq)?0:1;
  printf("  fstart=%u -> R_i=%lld R_q=%lld (exp %lld / %lld) valid=%d  %s\n",
         fstart,(long long)gri,(long long)grq,(long long)eri,(long long)erq,got,rc?"FAIL":"OK");
  delete d; return rc;
}
