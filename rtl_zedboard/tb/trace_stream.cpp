// Trace the stream core on a tiny input to locate the dropped first metric.
#include <cstdio>
#include <cstdint>
#include <vector>
#include "Vcorr_top_stream.h"
#include "verilated.h"
#include "verilated_vcd_c.h"
int main(int argc, char** argv){
  Verilated::commandArgs(argc,argv); Verilated::traceEverOn(true);
  FILE* f=fopen(argv[1],"rb"); fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> iq(n); if(fread(iq.data(),2,n,f)!=(size_t)n){} fclose(f);
  long N=n/2;
  Vcorr_top_stream* d=new Vcorr_top_stream; VerilatedVcdC* tf=new VerilatedVcdC;
  d->trace(tf,99); tf->open(argv[2]);
  vluint64_t t=0; auto ev=[&](){ d->eval(); tf->dump(t++); };
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->s_axis_tdata=0; ev();
  for(int i=0;i<8;i++){ d->clk=0; ev(); d->clk=1; ev(); } d->rst_n=1;
  long si=0, nv=0;
  for(long c=0;c<N*8+400;c++){
    bool have=(si<N); d->s_axis_tvalid=have?1:0;
    if(have){ uint16_t I=iq[2*si],Q=iq[2*si+1]; d->s_axis_tdata=((uint32_t)Q<<16)|I; }
    d->clk=0; ev(); d->clk=1; ev();
    if(have&&d->s_axis_tready) si++;
    if(d->m_valid){ if(nv<6) printf("  m_valid #%ld @cyc~%lld metric=%u\n",nv,(long long)t/2,(unsigned)d->m_metric); nv++; }
    if(si>=N && nv>=10) break;
  }
  printf("  total m_valid = %ld\n", nv);
  tf->close(); delete d; return 0;
}
