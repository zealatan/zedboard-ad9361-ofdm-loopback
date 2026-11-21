// Verilator TB for corr_top: feed a dumped input vector, collect the metric stream +
// m_start/lock, and bit-exactly compare to the corr_golden.py reference.
//   ./Vcorr_top <prefix_in.bin> <prefix_metric.bin> <prefix_meta.txt>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <vector>
#include "Vcorr_top.h"
#include "verilated.h"

static std::vector<int16_t> read_i16(const char* path) {
    FILE* f = fopen(path, "rb"); if (!f) { fprintf(stderr, "open %s\n", path); exit(2); }
    fseek(f, 0, SEEK_END); long n = ftell(f) / 2; fseek(f, 0, SEEK_SET);
    std::vector<int16_t> v(n); size_t got = fread(v.data(), 2, n, f); (void)got; fclose(f);
    return v;
}
static std::vector<int64_t> read_i64(const char* path) {
    FILE* f = fopen(path, "rb"); if (!f) { fprintf(stderr, "open %s\n", path); exit(2); }
    fseek(f, 0, SEEK_END); long n = ftell(f) / 8; fseek(f, 0, SEEK_SET);
    std::vector<int64_t> v(n); size_t got = fread(v.data(), 8, n, f); (void)got; fclose(f);
    return v;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 4) { fprintf(stderr, "usage: Vcorr_top in.bin metric.bin meta.txt\n"); return 2; }
    auto iq = read_i16(argv[1]);          // interleaved I,Q
    auto gmetric = read_i64(argv[2]);
    long g_argmax, g_stream, g_nmetric;
    { FILE* f = fopen(argv[3], "r"); if (!f) { perror("meta"); return 2; }
      char tok[64];
      if (fscanf(f, "%ld", &g_argmax) != 1) return 2;      // m_start argmax
      if (fscanf(f, "%63s", tok) != 1) return 2;           // stream (may be 'None')
      g_stream = (tok[0] == 'N') ? -1 : atol(tok);
      if (fscanf(f, "%ld", &g_nmetric) != 1) return 2;     // n_metric
      fclose(f); }

    const long N = iq.size() / 2;
    Vcorr_top* dut = new Vcorr_top;
    dut->clk = 0; dut->rst_n = 0; dut->s_axis_tvalid = 0; dut->s_axis_tdata = 0;
    auto tick = [&](){ dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); };
    for (int i = 0; i < 8; i++) tick();        // reset
    dut->rst_n = 1;

    std::vector<int64_t> rtl_metric;
    long si = 0;
    long last_mstart = -1, last_lock = 0;
    long guard = N * 8 + 1000000;              // plenty of cycles for the 6-cyc/sample FSM
    while (guard-- > 0) {
        bool have = (si < N);
        dut->s_axis_tvalid = have ? 1 : 0;
        if (have) {
            uint16_t I = (uint16_t)iq[2*si], Q = (uint16_t)iq[2*si+1];
            dut->s_axis_tdata = ((uint32_t)Q << 16) | I;
        }
        // posedge
        dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval();
        if (have && dut->s_axis_tready) si++;  // accepted this cycle
        if (dut->m_valid) rtl_metric.push_back((int64_t)dut->m_metric);
        if (dut->lock) { last_lock = 1; last_mstart = dut->m_start; }
        if (si >= N && (long)rtl_metric.size() >= g_nmetric) {
            for (int i = 0; i < 20; i++) tick();   // drain
            break;
        }
    }

    // ---- compare ----
    int rc = 0;
    long nr = rtl_metric.size(), ng = gmetric.size();
    printf("  metrics: RTL %ld, golden %ld (expect %ld)\n", nr, ng, g_nmetric);
    long cmp = nr < ng ? nr : ng, mism = 0, first = -1;
    for (long i = 0; i < cmp; i++) {
        if (rtl_metric[i] != gmetric[i]) { if (first < 0) first = i; mism++; }
    }
    if (nr != ng) { printf("  COUNT MISMATCH\n"); rc = 1; }
    if (mism) { printf("  METRIC MISMATCH: %ld diffs, first @k=%ld (RTL %lld != golden %lld)\n",
                       mism, first, (long long)rtl_metric[first], (long long)gmetric[first]); rc = 1; }
    else printf("  METRIC BIT-EXACT (0 LSB over %ld samples)\n", cmp);
    printf("  m_start: RTL %ld (lock=%ld), golden stream %ld, argmax %ld\n",
           last_mstart, last_lock, g_stream, g_argmax);
    if (!last_lock || last_mstart != g_argmax) { printf("  M_START MISMATCH\n"); rc = 1; }
    printf(rc ? "  => FAIL\n" : "  => PASS\n");
    delete dut;
    return rc;
}
