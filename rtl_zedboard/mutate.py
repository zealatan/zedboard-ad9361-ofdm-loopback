#!/usr/bin/env python3
"""Mutation testing for the async-FIFO gates. For each injected bug: copy the
golden rtl_src to a temp dir, apply one patch, run cdc_fifo_gates.py against it
(ratio R1a, all functional tests), and record which tests FAIL and which SVA
properties fire a violation. The golden RTL is never modified.

Run AFTER the functional gate, source vivado_env.sh first.
Writes a table to stdout and to results/cdc_mutation.txt.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "rtl_src")
GATE = os.path.join(HERE, "cdc_fifo_gates.py")
RATIO = "R1a_122.88x100"
TESTS = "T1,T3,T4,T5,T6,T7,T8,T9,T10"

MUTANTS = [
    dict(name="M1_full_minus1_safe", file="async_fifo.v",
         old="assign full = (wr_gray_next ==",
         new="assign full = (wr_gray ==",
         desc="full compares wr_gray not wr_gray_next (early full -> capacity DEPTH-1, SAFE direction)"),
    dict(name="M1b_full_1bit_wrap", file="async_fifo.v",
         old="                   {~rd_gray_wr2[ADDR_W:ADDR_W-1], rd_gray_wr2[ADDR_W-2:0]});",
         new="                   {~rd_gray_wr2[ADDR_W], rd_gray_wr2[ADDR_W-1:0]});",
         desc="full wrap inverts only the top bit (classic broken full detection)"),
    dict(name="M2_empty_optimistic", file="async_fifo.v",
         old="assign empty = (rd_gray == wr_gray_rd2);",
         new="assign empty = (rd_gray == wr_gray);",
         desc="empty uses pre-sync wr_gray (optimistic CDC read)"),
    dict(name="M3_no_full_gate", file="async_fifo.v",
         old="wire do_write = wr_en & ~full;",
         new="wire do_write = wr_en;",
         desc="RAM write not gated by full"),
    dict(name="M4_gray_omitted", file="async_fifo.v",
         old="            bin2gray = b ^ (b >> 1);",
         new="            bin2gray = b;",
         desc="gray conversion omitted (binary pointer crosses domains)"),
    dict(name="M5_drop_miss_one", file="async_fifo.v",
         old="""        end else if (overflow) begin
            sticky     <= 1'b1;
            if (drop_count != {CNT_W{1'b1}})   // saturate
                drop_count <= drop_count + 1'b1;
        end""",
         new="""        end else if (overflow) begin
            sticky     <= 1'b1;
            if (drop_count != {CNT_W{1'b1}} && mut_seen_first)   // MUTANT: miss first drop
                drop_count <= drop_count + 1'b1;
            mut_seen_first <= 1'b1;
        end""",
         desc="drop_count misses the first drop"),
    dict(name="M6_reset_ptr_nonzero", file="async_fifo.v",
         old="""        if (!wr_rst_n) begin
            wr_bin  <= {(ADDR_W+1){1'b0}};
            wr_gray <= {(ADDR_W+1){1'b0}};
        end else if (do_write) begin""",
         new="""        if (!wr_rst_n) begin
            wr_bin  <= {{ADDR_W{1'b0}}, 1'b1};
            wr_gray <= {(ADDR_W+1){1'b0}};
        end else if (do_write) begin""",
         desc="write pointer not zero after reset release"),
    dict(name="M7_fwft_dup_near_empty", file="async_fifo.v",
         old="""        end else if (do_read) begin
            rd_bin  <= rd_bin_next;
            rd_gray <= rd_gray_next;
        end""",
         new="""        end else if (do_read && ((gray2bin(wr_gray_rd2) - rd_bin) != 1)) begin
            rd_bin  <= rd_bin_next;
            rd_gray <= rd_gray_next;
        end""",
         desc="read pointer stalls at occupancy 1 -> last word duplicated (inline occ, no fwd ref)"),
]

# M5 needs a declaration for mut_seen_first.
M5_DECL_OLD = "    reg              sticky;"
M5_DECL_NEW = "    reg              sticky;\n    reg              mut_seen_first = 1'b0;"


def apply_mutant(mut, dst):
    shutil.copytree(SRC, dst)
    fp = os.path.join(dst, mut["file"])
    with open(fp) as f:
        txt = f.read()
    if mut["old"] not in txt:
        raise SystemExit(f"{mut['name']}: patch target not found")
    txt = txt.replace(mut["old"], mut["new"], 1)
    if mut["name"] == "M5_drop_miss_one":
        txt = txt.replace(M5_DECL_OLD, M5_DECL_NEW, 1)
    with open(fp, "w") as f:
        f.write(txt)


def run_gate(rtl_dir):
    r = subprocess.run(
        [sys.executable, GATE, "--rtl", rtl_dir, "--ratio", RATIO,
         "--tests", TESTS, "--nwords", "4096"],
        capture_output=True, text=True)
    return r.stdout


def parse(out):
    if ("xvlog failed" in out or "xelab failed" in out
            or "patch target not found" in out):
        return [], [], "BUILD_FAIL"
    failed = sorted(set(re.findall(r"\[FAIL\] (\w+) ", out)))
    # violation lines look like "  T9 R1a_122.88x100: drop_accounting"
    sva_props = sorted(set(re.findall(r"^\s+T\d+\s+\S+:\s+(\w+)\s*$", out, re.M)))
    detected = bool(failed) or bool(sva_props)
    return failed, sva_props, detected


def main():
    results = []
    for mut in MUTANTS:
        dst = tempfile.mkdtemp(prefix=f"mut_{mut['name']}_")
        shutil.rmtree(dst)  # copytree needs non-existent dst
        try:
            apply_mutant(mut, dst)
            out = run_gate(dst)
            failed, sva_props, detected = parse(out)
            results.append((mut, failed, sva_props, detected, out))
            print(f"{mut['name']}: detected={detected!r} "
                  f"tests_failed={failed} sva={sva_props}", flush=True)
        finally:
            shutil.rmtree(dst, ignore_errors=True)

    # table
    lines = ["mutation testing — golden RTL untouched; ratio R1a, tests " + TESTS, ""]
    lines.append(f"{'mutant':26s} {'detected':9s} {'failing tests':28s} {'SVA violations'}")
    lines.append("-" * 100)
    def detstr(d):
        return "BUILD_FAIL" if d == "BUILD_FAIL" else ("YES" if d else "NO ")
    for mut, failed, sva, det, _ in results:
        lines.append(f"{mut['name']:26s} {detstr(det):11s} "
                     f"{(','.join(sorted(set(failed))) or '-'):28s} "
                     f"{(','.join(sva) or '-')}")
    lines.append("")
    for mut, failed, sva, det, _ in results:
        lines.append(f"  {mut['name']}: {mut['desc']}")
    table = "\n".join(lines)
    print("\n" + table)
    outdir = os.path.join(HERE, "..", "ntn_prach")  # placeholder; write local results
    rp = os.path.join(HERE, "out_corr", "cdc_mutation.txt")
    with open(rp, "w") as f:
        f.write(table + "\n")
    print(f"\nwrote {rp}")


if __name__ == "__main__":
    main()
