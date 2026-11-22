// Gapped-valid TB for sync_top_l1. tvalid is driven by a pattern; the sample pointer advances
// only on accepted beats (tvalid && tready). Output must equal the valid-always run.
//   ./Vsyncg <in.bin(int16 I,Q)> <exp_D> <out.bin> <mode> <param>
//   mode: r<N> (duty 1/N: valid 1 cycle every N) | rand (random ~50% + long gaps, param=seed)
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vsync_top_l1.h"
#include "verilated.h"
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long NS=n/2; long exp_D=atol(argv[2]); const char*mode=argv[4]; uint32_t seed=atol(argv[5]);
  int N=1; if(mode[0]=='r'&&mode[1]>='0'&&mode[1]<='9') N=atoi(mode+1);
  uint64_t lcg=seed?seed:12345;
  auto rnd=[&](){ lcg=lcg*6364136223846793005ULL+1442695040888963407ULL; return (uint32_t)(lcg>>33); };
  Vsync_top_l1* d=new Vsync_top_l1; d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->s_axis_tdata=0;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<8;i++) tk(); d->rst_n=1;
  std::vector<int16_t> out; long si=0, c=0, last_ms=-1,last_lk=0; int fp=0;
  long gap_until=-1, pad=0; const long PAD=2048+64;   // flush the corrector FIFO after the stream
  long guard = (long)NS*(N>0?N:2)*2 + 4000000;
  while(guard-->0){
    int v;
    if(si>=NS){ if(pad<PAD){ v=1; pad++; } else v=0; }   // flush: keep accepting zero beats
    else if(strncmp(mode,"rand",4)==0){
      if(c>=gap_until && gap_until>0){ gap_until=-1; }
      if(gap_until>0) v=0;                   // in a long gap
      else { uint32_t r=rnd(); if((r&0x3FFF)==0){ gap_until=c+1000+(r%4000); v=0; }  // start long gap
             else v=(r&1); }
    } else v=((c%N)==0)?1:0;                 // duty 1/N
    d->s_axis_tvalid=v;
    d->s_axis_tdata = (v&&si<NS)? (((uint32_t)(uint16_t)iq[2*si+1]<<16)|(uint16_t)iq[2*si]) : 0;
    d->clk=0; d->eval(); d->clk=1; d->eval(); c++;
    if(v && d->s_axis_tready) si++;
    if(d->m_axis_tvalid){ out.push_back((int16_t)(d->m_axis_tdata&0xFFFF)); out.push_back((int16_t)((d->m_axis_tdata>>16)&0xFFFF)); }
    if(d->frac_phase_valid) fp=(int16_t)d->frac_phase;
    if(d->lock){ last_lk=1; last_ms=d->m_start; }
    if(si>=NS && pad>=PAD) break;
  }
  // drain tail
  d->s_axis_tvalid=0; for(int i=0;i<64;i++){ tk(); if(d->m_axis_tvalid){ out.push_back((int16_t)(d->m_axis_tdata&0xFFFF)); out.push_back((int16_t)((d->m_axis_tdata>>16)&0xFFFF)); } if(d->lock){last_lk=1;last_ms=d->m_start;} if(d->frac_phase_valid) fp=(int16_t)d->frac_phase; }
  FILE*o=fopen(argv[3],"wb"); fwrite(out.data(),2,out.size(),o); fclose(o);
  printf("  mode=%s si=%ld m_start=%ld(exp %ld) lock=%ld frac_phase=%d outputs=%zu\n",
         mode,si,last_ms,exp_D,last_lk,fp,out.size()/2);
  delete d; return 0;
}
