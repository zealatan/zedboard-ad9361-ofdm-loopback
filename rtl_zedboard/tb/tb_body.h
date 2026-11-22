// Generic diagnostic TB (output-port only) for corr_top / corr_top_stream.
// Build with -DVTOP=<class> -DVTOPH='"<class>.h"'.
//   ./Vx <in.bin> [gold_metric.bin]
// Reports: N, metric count, K=N-LCORR+1, first metrics, argmax-based m_start,
// port m_start/lock, and the m_start sampled at each period boundary.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include VTOPH
#include "verilated.h"

static const long LCORR = 64, TAP_OFFSET = 41, P = 74304;

static std::vector<int16_t> rd16(const char* p){ FILE*f=fopen(p,"rb"); if(!f){perror(p);exit(2);}
  fseek(f,0,SEEK_END); long n=ftell(f)/2; fseek(f,0,SEEK_SET);
  std::vector<int16_t> v(n); if(fread(v.data(),2,n,f)!=(size_t)n){} fclose(f); return v; }
static std::vector<int64_t> rd64(const char* p){ FILE*f=fopen(p,"rb"); if(!f) return {};
  fseek(f,0,SEEK_END); long n=ftell(f)/8; fseek(f,0,SEEK_SET);
  std::vector<int64_t> v(n); if(fread(v.data(),8,n,f)!=(size_t)n){} fclose(f); return v; }

int main(int argc, char** argv){
  Verilated::commandArgs(argc,argv);
  if(argc<2){ fprintf(stderr,"usage: Vx in.bin [gold.bin]\n"); return 2; }
  auto iq = rd16(argv[1]);
  std::vector<int64_t> gold = (argc>=3)? rd64(argv[2]) : std::vector<int64_t>();
  const long N = iq.size()/2;

  VTOP* d = new VTOP;
  d->clk=0; d->rst_n=0; d->s_axis_tvalid=0; d->s_axis_tdata=0;
  auto tk=[&](){ d->clk=0; d->eval(); d->clk=1; d->eval(); };
  for(int i=0;i<8;i++) tk();
  d->rst_n=1;

  std::vector<int64_t> met;
  std::vector<long> boundary_mstart;   // m_start sampled right after each period boundary
  long si=0, last_mstart=-1, last_lock=0;
  long guard = N*10 + 2000000;
  long next_boundary = P;
  while(guard-- > 0){
    bool have = (si<N);
    d->s_axis_tvalid = have?1:0;
    if(have){ uint16_t I=(uint16_t)iq[2*si], Q=(uint16_t)iq[2*si+1];
              d->s_axis_tdata = ((uint32_t)Q<<16)|I; }
    d->clk=0; d->eval(); d->clk=1; d->eval();
    if(have && d->s_axis_tready) si++;
    if(d->m_valid){
      met.push_back((int64_t)d->m_metric);
      if((long)met.size()==next_boundary+16){ boundary_mstart.push_back(d->m_start); next_boundary+=P; }
    }
    if(d->lock){ last_lock=1; last_mstart=d->m_start; }
    if(si>=N && (gold.empty() || (long)met.size()>= (long)gold.size()) && (long)met.size()>=1){
      // drain a bit for last outputs
      static int drain=0; if(++drain>50) break;
    }
  }

  long K = N - LCORR + 1;
  printf("  N=%ld  metric_count=%ld  K(=N-L+1)=%ld  %s\n", N, (long)met.size(), K,
         (long)met.size()==K ? "[count==K]" : ((long)met.size()==K+1 ? "[count==K+1 !!]" : "[count != K]"));
  printf("  first metrics:");
  for(int i=0;i<8 && i<(int)met.size();i++) printf(" %lld",(long long)met[i]);
  printf("\n");
  // argmax-based m_start (xsim convention: directly on the metric stream)
  long am=0; int64_t mx=-1; for(long i=0;i<(long)met.size();i++) if(met[i]>mx){mx=met[i];am=i;}
  long am_mstart = ((am - TAP_OFFSET)%P + P)%P;
  printf("  argmax@%ld -> (argmax-TAP_OFFSET) mod P = %ld\n", am, am_mstart);
  printf("  PORT m_start=%ld lock=%ld\n", last_mstart, last_lock);
  printf("  per-period-boundary m_start:");
  for(auto v:boundary_mstart) printf(" %ld", v);
  printf("\n");
  int rc=0;
  if(!gold.empty()){
    long c = std::min(met.size(), gold.size()), mm=0, first=-1;
    for(long i=0;i<c;i++) if(met[i]!=gold[i]){ if(first<0)first=i; mm++; }
    if(met.size()!=gold.size()){ printf("  METRIC COUNT MISMATCH (RTL %zu vs gold %zu)\n",met.size(),gold.size()); rc=1; }
    if(mm){ printf("  METRIC MISMATCH %ld diffs, first@%ld RTL %lld gold %lld\n",mm,first,(long long)met[first],(long long)gold[first]); rc=1; }
    else if(met.size()==gold.size()) printf("  METRIC BIT-EXACT (%ld)\n", c);
  }
  if (argc >= 4) {   // argv[3] = dump file for the full RTL metric stream (int64 LE)
    FILE* o = fopen(argv[3], "wb");
    if (o) { fwrite(met.data(), 8, met.size(), o); fclose(o);
             printf("  dumped %zu metrics to %s\n", met.size(), argv[3]); }
  }
  delete d; return rc;
}
