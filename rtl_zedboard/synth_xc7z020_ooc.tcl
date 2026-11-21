# =============================================================================
# synth_xc7z020_ooc.tcl — STEP 1/2: out-of-context synth of the MEYR correlator
# on the ZedBoard part (xc7z020clg484-1) to get REAL utilization + timing.
#
# PORTING RULE: the ZCU216 tree (RTL_SYNC_PHASE5/rtl/*.v) is READ-ONLY. This
# script only READS those sources; it writes nothing back there. All outputs
# land under this rtl_zedboard/ directory.
#
# The 3 Xilinx FFT IPs are RE-GENERATED fresh for xc7z020 (the committed .xci
# are part-locked to xczu9eg / ZCU216 and will NOT open on a 7-series part).
# xfft 9.1 supports 7-series, so this should succeed; if an IP errors, the
# message identifies the real porting blocker (that is the point of this run).
#
# RUN (on an x86 machine with Vivado 2021.1 / 2022.2 — NOT this aarch64 host):
#   cd rtl_zedboard
#   vivado -mode batch -source synth_xc7z020_ooc.tcl
# Outputs: out/util_xc7z020.rpt, out/util_hier_xc7z020.rpt, out/timing_xc7z020.rpt
# =============================================================================

set PART   xc7z020clg484-1
set TOP    phase3_sync_axis_dma_wrapper
set HERE    [file normalize [file dirname [info script]]]
# Self-contained: RTL is vendored next to this script (rtl_src/), so a bare laptop
# clone needs nothing from the DGX / ZCU216 tree. See rtl_src/PROVENANCE.md.
set SRC     $HERE/rtl_src
set OUT     $HERE/out
file mkdir  $OUT

# bk_conj_fft512 ROM ($readmemh in meyr_Rm_dut.v) is committed next to this script;
# Vivado resolves the bare filename relative to the launch dir, so run from here.

create_project -in_memory -part $PART

# --- 1. re-generate the three xfft IPs for xc7z020 (faithful to the .xci cfg) ---
proc mk_xfft {name len width} {
    # try the pinned version first; fall back to whatever xfft your Vivado ships
    if {[catch {create_ip -name xfft -vendor xilinx.com -library ip -version 9.1 -module_name $name}]} {
        puts "NOTE: xfft 9.1 not found; using default xfft version in this Vivado"
        create_ip -name xfft -vendor xilinx.com -library ip -module_name $name
    }
    set_property -dict [list \
        CONFIG.transform_length           $len \
        CONFIG.implementation_options     pipelined_streaming_io \
        CONFIG.data_format                fixed_point \
        CONFIG.input_width                $width \
        CONFIG.phase_factor_width         24 \
        CONFIG.scaling_options            block_floating_point \
        CONFIG.rounding_modes             truncation \
        CONFIG.aclken                     false \
        CONFIG.aresetn                    true \
        CONFIG.output_ordering            natural_order \
        CONFIG.cyclic_prefix_insertion    false \
        CONFIG.throttle_scheme            nonrealtime \
        CONFIG.complex_mult_type          use_mults_resources \
        CONFIG.butterfly_type             use_xtremedsp_slices \
        CONFIG.channels                   1 \
    ] [get_ips $name]
}
# names MUST match the RTL instantiations (xfft_N / xfft_2N / xfft_IFFT)
mk_xfft xfft_N    256 16
mk_xfft xfft_2N   512 32
mk_xfft xfft_IFFT 512 32

generate_target synthesis [get_ips {xfft_N xfft_2N xfft_IFFT}]
synth_ip [get_ips {xfft_N xfft_2N xfft_IFFT}]

# --- 2. read the correlator RTL (READ-ONLY glob; top-level rtl/, skip backups) ---
set vfiles {}
foreach f [glob -nocomplain $SRC/*.v] { lappend vfiles $f }
puts "== reading [llength $vfiles] RTL files from $SRC (read-only) =="
read_verilog $vfiles

# --- 3. constraints: 100 MHz on aclk (30.72 MSPS @1 spc -> ~3.3x headroom) ---
read_xdc $HERE/clk100.xdc

# --- 4. OOC synthesis on the ZedBoard part ---
synth_design -top $TOP -mode out_of_context -part $PART

# --- 5. REAL utilization + timing reports (this replaces the estimate) ---
report_utilization            -file $OUT/util_xc7z020.rpt
report_utilization -hierarchical -file $OUT/util_hier_xc7z020.rpt
report_timing_summary -delay_type max -max_paths 10 -file $OUT/timing_xc7z020.rpt

# --- 6. quick summary to stdout (DSP/BRAM/LUT/FF table + WNS) ---
puts "============================================================"
puts [report_utilization -return_string]
puts "---- timing ----"
puts [report_timing_summary -delay_type max -return_string]
puts "============================================================"
puts " OOC synth done. Full reports in out/."
puts "   compare vs estimate: DSP ~90-135 / 220, BRAM ~15-25 / 140,"
puts "   LUT ~25-40k / 53.2k, FF ~30-50k / 106.4k; WNS must be >= 0 @100MHz"
puts "============================================================"
