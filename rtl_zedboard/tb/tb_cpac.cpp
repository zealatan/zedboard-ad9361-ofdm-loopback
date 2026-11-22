// Verilator TB for cfo_cp_autocorr: drive a vector, arm with fstart, check R_i/R_q vs golden.
//   ./Vcpac <in.bin(int16 I,Q)> <fstart> <exp_ri> <exp_rq>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vcfo_cp_autocorr.h"
#include "verilated.h"
static const int WD=16, ACC_W=41;
static int64_t sx(uint64_t v,int w){ uint64_t m=(1ull<<w)-1; v&=m; return (v>>(w-1))&1 ? (int64_t)(v-(1ull<<w)) : (int64_t)v; }
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long NS=n/2; uint32_t fstart=(uint32_t)atol(argv[2]);
  int64_t eri=atoll(argv[3]), erq=atoll(argv[4]);
  Vcfo_cp_autocorr* d=new Vcfo_cp_autocorr;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->arm=0; d->s_axis_tdata=0; d->fstart=fstart;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<4;i++) tk(); d->rst_n=1;
  d->arm=1; // pulse arm one cycle
  int64_t gri=0,grq=0; int got=0;
  for(long i=0;i<NS;i++){
    uint16_t I=iq[2*i], Q=iq[2*i+1];
    d->s_axis_tdata=((uint32_t)Q<<16)|I; d->s_axis_tvalid=1;
    d->clk=0; d->eval(); d->clk=1; d->eval();
    d->arm=0;
    if(d->r_valid){ gri=sx(d->r_i,ACC_W); grq=sx(d->r_q,ACC_W); got=1; }
  }
  d->s_axis_tvalid=0; for(int i=0;i<8;i++){ tk(); if(d->r_valid){ gri=sx(d->r_i,ACC_W); grq=sx(d->r_q,ACC_W); got=1; } }
  int rc=(got && gri==eri && grq==erq)?0:1;
  printf("  fstart=%u -> R_i=%lld R_q=%lld (exp %lld / %lld) valid=%d  %s\n",
         fstart,(long long)gri,(long long)grq,(long long)eri,(long long)erq,got,rc?"FAIL":"OK");
  delete d; return rc;
}
