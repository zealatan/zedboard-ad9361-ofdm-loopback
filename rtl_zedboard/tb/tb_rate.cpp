// tb_rate.cpp — Verilator driver for rate_adapter (L=2 beats).
// argv: in.bin d_sel out.bin [gap_mode] [switch_beat new_d]
//   in.bin : int16 interleaved i,q per sample (even sample count)
//   d_sel  : 0..3  (D = 1,2,4,8)
//   gap_mode: 0=always-valid, 2/4/8 = duty 1/2,1/4,1/8, 1=prng gaps
//   switch_beat new_d: after driving this many beats, change d_sel (flush test)
// Output: int16 i,q per sample, in emitted-beat order (lane0 then lane1).
#include "Vrate_adapter.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <cstdint>

static uint32_t prng = 0xC0FFEE11u;
static int rnd() { prng ^= prng << 13; prng ^= prng >> 17; prng ^= prng << 5; return prng & 7; }

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 4) { fprintf(stderr, "usage: in.bin d_sel out.bin [gap] [swbeat swd]\n"); return 2; }
    FILE* fi = fopen(argv[1], "rb");
    if (!fi) { fprintf(stderr, "no input\n"); return 2; }
    std::vector<int16_t> in;
    int16_t v;
    while (fread(&v, 2, 1, fi) == 1) in.push_back(v);
    fclose(fi);
    const long nsamp = (long)in.size() / 2;            // i,q pairs
    const long nbeat = nsamp / 2;
    int dsel = atoi(argv[2]);
    const int gap = (argc > 4) ? atoi(argv[4]) : 0;
    const long swbeat = (argc > 6) ? atol(argv[5]) : -1;
    const int swd = (argc > 6) ? atoi(argv[6]) : dsel;

    Vrate_adapter* dut = new Vrate_adapter;
    std::vector<int16_t> out;
    auto tick = [&]() {
        dut->clk = 0; dut->eval();
        dut->clk = 1; dut->eval();
        if (dut->m_axis_tvalid) {
            uint64_t d = dut->m_axis_tdata;
            out.push_back((int16_t)(d & 0xFFFF));          // i0
            out.push_back((int16_t)((d >> 16) & 0xFFFF));  // q0
            out.push_back((int16_t)((d >> 32) & 0xFFFF));  // i1
            out.push_back((int16_t)((d >> 48) & 0xFFFF));  // q1
        }
    };

    dut->rst_n = 0; dut->d_sel = dsel; dut->s_axis_tvalid = 0; dut->s_axis_tdata = 0;
    for (int i = 0; i < 8; i++) tick();
    dut->rst_n = 1;
    for (int i = 0; i < 4; i++) tick();

    long b = 0, slot = 0;
    bool switched = false;
    while (b < nbeat) {
        if (swbeat >= 0 && b == swbeat && !switched) {
            // spec §4: D switches only in a quiesced window — idle, switch, idle
            dut->s_axis_tvalid = 0;
            tick(); tick();
            dut->d_sel = swd;
            for (int i = 0; i < 4; i++) tick();
            switched = true;
        }
        int go = 1;                                   // gap==0: every clock
        if (gap == 1) go = (rnd() < 4);               // ~50% random
        else if (gap > 1) go = (slot % gap) == 0;     // duty 1/gap
        slot++;
        if (!go) { dut->s_axis_tvalid = 0; tick(); continue; }
        const long s0 = 2 * b, s1 = 2 * b + 1;
        uint64_t w = 0;
        w |= (uint64_t)(uint16_t)in[2 * s0];           // i0
        w |= ((uint64_t)(uint16_t)in[2 * s0 + 1]) << 16; // q0
        w |= ((uint64_t)(uint16_t)in[2 * s1]) << 32;     // i1
        w |= ((uint64_t)(uint16_t)in[2 * s1 + 1]) << 48; // q1
        dut->s_axis_tdata = w; dut->s_axis_tvalid = 1;
        tick();
        b++;
    }
    // drain: push zero beats so the filter tails flush exactly like the
    // golden's zero-padded causal convolution, then idle out the pipelines.
    dut->s_axis_tdata = 0; dut->s_axis_tvalid = 1;
    for (int i = 0; i < 256; i++) tick();
    dut->s_axis_tvalid = 0;
    for (int i = 0; i < 200; i++) tick();

    FILE* fo = fopen(argv[3], "wb");
    fwrite(out.data(), 2, out.size(), fo);
    fclose(fo);
    printf("beats=%ld out_samples=%ld\n", nbeat, (long)out.size() / 2);
    delete dut;
    return 0;
}
