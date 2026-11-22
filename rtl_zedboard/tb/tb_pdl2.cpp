// Direct TB for peak_detect_l2 (top-module peak_detect_l2, P/TAP_OFFSET via -G...).
// Drives m_metric/m_valid from a beat file and reads final m_start/lock. Used to verify the
// pipelined detector is bit-exact to the chained-scalar oracle for even AND odd P (so both
// the b0 = lane0-boundary and b1 = lane1-boundary paths are exercised).
//   ./Vpdl2 <beats.bin> <exp_m_start> <exp_lock>
// beats.bin: int32 quads {v0,m0,v1,m1} per beat.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vpeak_detect_l2.h"
#include "verilated.h"
static const int MET_W=25;
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long nq=ftell(f)/4; fseek(f,0,SEEK_SET);
  std::vector<int32_t> q(nq); if(fread(q.data(),4,nq,f)!=(size_t)nq){} fclose(f);
  long NB=nq/4; long exp_ms=atol(argv[2]); int exp_lk=atoi(argv[3]);
  uint64_t MM=((uint64_t)1<<MET_W)-1;

  Vpeak_detect_l2* d=new Vpeak_detect_l2;
  d->clk=0; d->rst_n=0; d->m_valid=0; d->m_metric=0;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<6;i++) tk(); d->rst_n=1;

  long last_ms=-1,last_lk=0;
  for(long b=0;b<NB;b++){
    int v0=q[4*b],v1=q[4*b+2]; uint64_t m0=q[4*b+1]&MM, m1=q[4*b+3]&MM;
    d->m_valid=(v0?1:0)|(v1?2:0);
    d->m_metric=(m0)|(m1<<MET_W);
    d->clk=0; d->eval(); d->clk=1; d->eval();
    if(d->lock){last_lk=1; last_ms=d->m_start;}
  }
  d->m_valid=0;
  for(int i=0;i<12;i++){ tk(); if(d->lock){last_lk=1; last_ms=d->m_start;} }

  int rc=(last_ms==exp_ms && last_lk==exp_lk)?0:1;
  printf("  m_start=%ld lock=%ld  (exp %ld/%d)  %s\n",last_ms,last_lk,exp_ms,exp_lk,rc?"FAIL":"OK");
  delete d; return rc;
}
