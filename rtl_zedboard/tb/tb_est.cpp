// Verilator TB for cfo_estimator: drive vector, arm with fstart, check frac_phase + step_word.
//   ./Vest <in.bin(int16 I,Q)> <fstart> <exp_frac_phase> <exp_step_word>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vcfo_estimator.h"
#include "verilated.h"
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long NS=n/2; uint32_t fstart=(uint32_t)atol(argv[2]);
  int exp_fp=atoi(argv[3]); int32_t exp_sw=(int32_t)atoll(argv[4]);
  Vcfo_estimator* d=new Vcfo_estimator;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->arm=0; d->s_axis_tdata=0; d->fstart=fstart;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<4;i++) tk(); d->rst_n=1; d->arm=1;
  int fp=0; int32_t sw=0; int got=0;
  for(long i=0;i<NS;i++){
    uint16_t I=iq[2*i], Q=iq[2*i+1];
    d->s_axis_tdata=((uint32_t)Q<<16)|I; d->s_axis_tvalid=1;
    d->clk=0; d->eval(); d->clk=1; d->eval(); d->arm=0;
    if(d->est_valid){ fp=(int16_t)d->frac_phase; sw=(int32_t)d->step_word; got=1; }
  }
  d->s_axis_tvalid=0; for(int i=0;i<40;i++){ tk(); if(d->est_valid){ fp=(int16_t)d->frac_phase; sw=(int32_t)d->step_word; got=1; } }
  int rc=(got && fp==exp_fp && sw==exp_sw)?0:1;
  printf("  fstart=%u -> frac_phase=%d (exp %d) step_word=%d (exp %d) valid=%d  %s\n",
         fstart,fp,exp_fp,sw,exp_sw,got,rc?"FAIL":"OK");
  delete d; return rc;
}
