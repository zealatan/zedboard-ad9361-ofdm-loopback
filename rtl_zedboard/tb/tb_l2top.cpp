// tb_l2top.cpp — two-clock Verilator driver for l2_top (FIFO -> rate_adapter
// -> sync_top_l2). Write clock 8138 ps (122.88 MHz), proc clock 8130 ps
// (123 MHz), ps-resolution event loop — the real stage-3 ratio.
//
// argv: in.bin d_sel out.bin drops.bin [dropA dropB]
//   in.bin  : int16 I,Q interleaved, even sample count (2 samples/beat)
//   d_sel   : 0..3 (D = 1,2,4,8)
//   drops.bin: dropped WRITE-beat indices (int64), written by this driver
//   dropA/B : while beat index in [dropA,dropB) the write clock runs at
//             3000 ps (~333 MHz) to force FIFO overflow drops (recovery test)
//
// The writer pushes one beat EVERY write clock (streaming source, never
// stalls). overflow = wr_en & full is combinational, so sampling it just
// before the write rising edge classifies that exact beat accept/drop.
#include "Vl2_top.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <vector>

static const long long WR_HP = 4069;   // ps, half of 8138
static const long long RD_HP = 4065;   // ps, half of 8130
static const long long WR_HP_FAST = 1500; // drop-window write half period

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 5) { fprintf(stderr, "usage: in d_sel out drops [dropA dropB]\n"); return 2; }
    FILE* f = fopen(argv[1], "rb");
    if (!f) { fprintf(stderr, "no input\n"); return 2; }
    fseek(f, 0, SEEK_END); long n = ftell(f) / 2; fseek(f, 0, SEEK_SET);
    std::vector<int16_t> iq(n);
    if (fread(iq.data(), 2, n, f) != (size_t)n) {}
    fclose(f);
    const long NS = n / 2, NB = NS / 2;
    const int dsel = atoi(argv[2]);
    const int dfac = 1 << dsel;
    const long dropA = (argc > 6) ? atol(argv[5]) : -1;
    const long dropB = (argc > 6) ? atol(argv[6]) : -1;
    const long EXTRA = (long)dfac * 1152;      // zero-beat flush of the chain
    const long TOTB  = NB + EXTRA;

    Vl2_top* d = new Vl2_top;
    d->arst_n = 0; d->s_axis_aclk = 0; d->proc_clk = 0;
    d->s_axis_tvalid = 0; d->s_axis_tdata = 0; d->d_sel = dsel; d->stat_clear = 0;
    d->eval();

    long long t = 0, tw = WR_HP, tr = RD_HP;   // next toggle times
    int wl = 0, rl = 0;                        // clock levels
    long b = 0;                                // write-beat index
    long drops = 0;
    std::vector<int64_t> dropped;
    std::vector<int16_t> out;
    long arm_ms = -1, last_ms = -1, last_lk = 0, lk_prev = 0;
    int fp = 0; long rd_done = 0; long rst_edges = 0;
    int warm = 0;                 // wr edges after reset release; the source
                                  // must not stream until the FIFO's internal
                                  // wr-domain reset sync has deasserted
                                  // (mirrors do_reset() in tb_async_fifo.sv)
    uint16_t dc_rd = 0; int dc_v = 0;

    auto present = [&](long beat) {            // drive beat data (level phase)
        uint64_t w = 0;
        if (beat < NB) {
            const long s0 = 2 * beat, s1 = 2 * beat + 1;
            w  =  (uint64_t)(uint16_t)iq[2 * s0];
            w |= ((uint64_t)(uint16_t)iq[2 * s0 + 1]) << 16;
            w |= ((uint64_t)(uint16_t)iq[2 * s1]) << 32;
            w |= ((uint64_t)(uint16_t)iq[2 * s1 + 1]) << 48;
        }
        d->s_axis_tdata = w; d->s_axis_tvalid = 1;
    };

    bool writing = true;
    long settle = 0;                            // post-stream reader cycles
    while (writing || settle < 4000) {
        if (tw <= tr) {
            t = tw;
            long long hp = (b >= dropA && b < dropB) ? WR_HP_FAST : WR_HP;
            if (!wl) {                          // -> rising edge
                bool live = d->arst_n && warm >= 8;
                int ovf = (live && b < TOTB) ? d->overflow : 0;
                wl = 1; d->s_axis_aclk = 1; d->eval();
                if (live && b < TOTB && d->s_axis_tvalid) {
                    if (ovf) { drops++; if (b < NB) dropped.push_back(b); }
                    b++;
                    if (b >= TOTB) { d->s_axis_tvalid = 0; writing = false; }
                }
                rst_edges++;
                if (!d->arst_n && rst_edges >= 20) { d->arst_n = 1; }
                else if (d->arst_n && warm < 8) warm++;
            } else {                            // -> falling edge
                wl = 0; d->s_axis_aclk = 0; d->eval();
                if (d->arst_n && warm >= 8 && writing) present(b);
            }
            tw = t + hp;
        } else {
            t = tr;
            if (!rl) {                          // proc rising edge
                rl = 1; d->proc_clk = 1; d->eval();
                if (d->arst_n) {
                    if (d->m_axis_tvalid) {
                        uint64_t o = d->m_axis_tdata;
                        out.push_back((int16_t)(o & 0xFFFF));
                        out.push_back((int16_t)((o >> 16) & 0xFFFF));
                        out.push_back((int16_t)((o >> 32) & 0xFFFF));
                        out.push_back((int16_t)((o >> 48) & 0xFFFF));
                    }
                    if (d->frac_phase_valid) fp = (int16_t)d->frac_phase;
                    if (d->lock) {
                        if (!lk_prev && arm_ms < 0) arm_ms = d->m_start;
                        last_lk = 1; last_ms = d->m_start;
                    }
                    lk_prev = d->lock;
                    if (d->drop_count_rd_valid) { dc_rd = d->drop_count_rd; dc_v = 1; }
                    if (!writing) settle++;
                }
            } else { rl = 0; d->proc_clk = 0; d->eval(); }
            tr = t + RD_HP;
        }
    }

    FILE* fo = fopen(argv[3], "wb");
    fwrite(out.data(), 2, out.size(), fo); fclose(fo);
    FILE* fd = fopen(argv[4], "wb");
    fwrite(dropped.data(), 8, dropped.size(), fd); fclose(fd);
    printf("arm_ms=%ld m_start=%ld lock=%ld frac_phase=%d out_samples=%zu "
           "drops_drv=%ld dc_rd=%u dc_valid=%d\n",
           arm_ms, last_ms, last_lk, fp, out.size() / 2, drops, dc_rd, dc_v);
    delete d;
    return 0;
}
