// Verilator TB for cfo_corrector: feed stream + (step_word,fstart), pulse est_valid, dump the
// corrected output stream. Python compares to cfo_golden.correct_frame.
//   ./Vcorr <in.bin(int16 I,Q)> <fstart> <step_word> <out.bin> [trdy_check]
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vcfo_corrector.h"
#include "verilated.h"
static const int DEPTH=2048;
int main(int argc,char**argv){
  Verilated::commandArgs(argc,argv);
  FILE*f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long NS=n/2; uint32_t fstart=(uint32_t)atol(argv[2]); int32_t step=(int32_t)atoll(argv[3]);
  Vcfo_corrector* d=new Vcfo_corrector;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->s_axis_tdata=0; d->est_valid=0; d->step_word=0; d->fstart=fstart;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<4;i++) tk(); d->rst_n=1;
  d->est_valid=1; d->step_word=step;              // pulse est_valid once (early)
  std::vector<int16_t> out; long trdy_low=0, beats=0;
  long total=NS+DEPTH+16;                          // pad to flush the FIFO
  for(long i=0;i<total;i++){
    if(i<NS){ uint16_t I=iq[2*i], Q=iq[2*i+1]; d->s_axis_tdata=((uint32_t)Q<<16)|I; }
    else d->s_axis_tdata=0;
    d->s_axis_tvalid=1;
    d->clk=0; d->eval(); d->clk=1; d->eval();
    d->est_valid=0;
    beats++; if(!d->s_axis_tready) trdy_low++;
    if(d->m_axis_tvalid){ out.push_back((int16_t)(d->m_axis_tdata & 0xFFFF));
                          out.push_back((int16_t)((d->m_axis_tdata>>16)&0xFFFF)); }
  }
  FILE*o=fopen(argv[4],"wb"); fwrite(out.data(),2,out.size(),o); fclose(o);
  printf("  fstart=%u step=%d outputs=%zu trdy_low=%ld beats=%ld\n",
         fstart,step,out.size()/2,trdy_low,beats);
  delete d; return 0;
}
