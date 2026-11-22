// Direct TB for cfo_corrector_l2 — forced full-scale saturation (both lanes).
//   ./Vcorr2 <in.bin(int16 I,Q)> <fstart> <step_word> <out.bin>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vcfo_corrector_l2.h"
#include "verilated.h"
static const int DEPTH=1024;   // beats
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long NS=n/2, NB=NS/2; uint32_t fstart=(uint32_t)atol(argv[2]); int32_t step=(int32_t)atoll(argv[3]);
  Vcfo_corrector_l2* d=new Vcfo_corrector_l2;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->s_axis_tdata=0; d->est_valid=0; d->step_word=0; d->fstart=fstart;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<4;i++) tk(); d->rst_n=1; d->est_valid=1; d->step_word=step;
  std::vector<int16_t> out;
  for(long b=0;b<NB+DEPTH+16;b++){
    uint64_t beat=0;
    if(b<NB){ uint16_t I0=iq[2*(2*b)],Q0=iq[2*(2*b)+1],I1=iq[2*(2*b+1)],Q1=iq[2*(2*b+1)+1];
              beat=(((uint32_t)Q0<<16)|I0) | ((uint64_t)(((uint32_t)Q1<<16)|I1)<<32); }
    d->s_axis_tdata=beat; d->s_axis_tvalid=1;
    d->clk=0; d->eval(); d->clk=1; d->eval(); d->est_valid=0;
    if(d->m_axis_tvalid){ uint64_t o=d->m_axis_tdata;
      out.push_back((int16_t)(o&0xFFFF)); out.push_back((int16_t)((o>>16)&0xFFFF));
      out.push_back((int16_t)((o>>32)&0xFFFF)); out.push_back((int16_t)((o>>48)&0xFFFF)); }
  }
  FILE*o=fopen(argv[4],"wb"); fwrite(out.data(),2,out.size(),o); fclose(o);
  printf("  outputs=%zu\n",out.size()/2);
  delete d; return 0;
}
