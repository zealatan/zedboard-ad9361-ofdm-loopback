# impl_l2top.tcl — stage-3 two-clock OOC synth + P&R + CDC reports for l2_top
# (axis_async_fifo -> rate_adapter -> sync_top_l2).
#   vivado -mode batch -source impl_l2top.tcl -tclargs <P_WR_ns> <P_RD_ns> <TAG> [RSTYLE]
# Clock pair for stage 3: write 8.138 (122.88 MHz) / proc 8.130 (123 MHz).
# Constraint + waiver set mirrors impl_cdc.tcl (Phase 2), re-derived for the
# new read-domain period — nothing is assumed carried over.
set PART xc7z020clg484-1
set HERE [file normalize [file dirname [info script]]]
set P_WR  [lindex $argv 0]
set P_RD  [lindex $argv 1]
set TAG   [lindex $argv 2]
set RSTYLE [expr {[llength $argv] > 3 ? [lindex $argv 3] : "distributed"}]
set PDIR   [expr {[llength $argv] > 4 ? [lindex $argv 4] : "ExtraTimingOpt"}]
set OUT $HERE/out_corr
file mkdir $OUT

create_project -in_memory -part $PART
read_verilog [list \
  $HERE/l2_top.v $HERE/rate_adapter.v \
  $HERE/preamble_corr_tern.v $HERE/peak_detector.v $HERE/peak_detect_l2.v $HERE/corr_top_tern.v \
  $HERE/cfo_cp_autocorr_l2.v $HERE/rtl_src/cordic_atan2.v $HERE/cfo_estimator_l2.v \
  $HERE/complex_mult_iq_sat.v $HERE/cfo_corrector_l2.v $HERE/sync_top_l2.v \
  $HERE/rtl_src/reset_sync.v $HERE/rtl_src/status_cdc.v $HERE/rtl_src/async_fifo.v \
  $HERE/rtl_src/axis_async_fifo.v]
synth_design -top l2_top -mode out_of_context -part $PART -include_dirs $HERE \
  -generic RAM_STYLE=$RSTYLE
foreach c [get_cells -quiet -hier -filter {REF_NAME =~ RAMB*}] {
    puts "ZZZ_DOREG $c DOA_REG=[get_property DOA_REG $c] DOB_REG=[get_property DOB_REG $c]"
}

create_clock -name wclk -period $P_WR [get_ports s_axis_aclk]
create_clock -name pclk -period $P_RD [get_ports proc_clk]

# gray pointer crossings (see impl_cdc.tcl for the derivation notes)
set rdsrc [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/rd_gray_reg[*] || NAME =~ *u_fifo/u_fifo/rd_bin_reg[*]}]
set wrsrc [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/wr_gray_reg[*] || NAME =~ *u_fifo/u_fifo/wr_bin_reg[*]}]
set rdw [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/rd_gray_wr1_reg[*]}]
set wrr [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/wr_gray_rd1_reg[*]}]
puts "CDC_CELLS rdsrc=[llength $rdsrc] rdw=[llength $rdw] wrsrc=[llength $wrsrc] wrr=[llength $wrr]"
if {[llength $rdw]} { set_max_delay -datapath_only -from [get_clocks pclk] -to $rdw $P_WR; set_bus_skew -from $rdsrc -to $rdw $P_WR }
if {[llength $wrr]} { set_max_delay -datapath_only -from [get_clocks wclk] -to $wrr $P_RD; set_bus_skew -from $wrsrc -to $wrr $P_RD }
# status_cdc single-bit crossings
foreach {srcpat dstpat per} [list \
        *u_fifo/u_fifo/sticky_reg      *u_status/sticky_sync_reg\[0\] $P_RD \
        *u_status/clear_tog_rd_reg     *u_status/clr_sync_reg\[0\]    $P_WR \
        *u_status/req_tog_rd_reg       *u_status/req_sync_reg\[0\]    $P_WR \
        *u_status/ack_tog_wr_reg       *u_status/ack_sync_reg\[0\]    $P_RD] {
    set s [get_cells -quiet -hier -filter "NAME =~ $srcpat"]
    set d [get_cells -quiet -hier -filter "NAME =~ $dstpat"]
    if {[llength $s] && [llength $d]} { set_max_delay -datapath_only -from $s -to $d $per } \
    else { puts "WARN empty crossing src=$srcpat([llength $s]) dst=$dstpat([llength $d])" }
}
# FIFO RAM data crossing (FWFT read -> first pclk capture)
set mem [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/mem_reg*}]
puts "CDC_MEM cells=[llength $mem]"
if {[llength $mem]} { set_max_delay -datapath_only -from $mem -to [get_clocks pclk] $P_RD }
# drop_count snapshot bus
set snf [get_cells -quiet -hier -filter {NAME =~ *u_status/snap_wr_reg[*]}]
set dcr [get_cells -quiet -hier -filter {NAME =~ *u_status/drop_count_rd_reg[*]}]
if {[llength $dcr]} { set_max_delay -datapath_only -from $snf -to $dcr $P_RD; set_bus_skew -from $snf -to $dcr $P_RD }
# ASYNC_REG on all sync flops
set_property ASYNC_REG TRUE [get_cells -quiet -hier -filter {NAME =~ *rd_gray_wr1_reg[*] || NAME =~ *rd_gray_wr2_reg[*] || NAME =~ *wr_gray_rd1_reg[*] || NAME =~ *wr_gray_rd2_reg[*] || NAME =~ *_sync_reg[*] || NAME =~ *sync_ff_reg[*]}]
# FWFT RAM data-path waiver, source-only (same rationale/record as
# impl_cdc.tcl). In cdc_top the first capture reg was a BRAM/DSP input pin ->
# report_cdc rated it CDC-13; in l2_top the capture is rate_adapter's plain
# FDRE input regs -> the SAME physical path is rated CDC-1 ("unknown CDC
# circuitry"). Both ids are waived with the identical source scope and
# justification: safety is the gray-pointer handshake (the read pointer only
# reaches a cell after the synchronized write pointer passed it), bounded by
# set_max_delay -datapath_only, Phase-1 SVA no_overtake/occ_bound + mutation
# verified. Not an FF synchronizer by design.
set wf [get_pins -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/mem_reg*/CLK}]
puts "WAIVER from=[llength $wf] (source-only)"
foreach wid {CDC-13 CDC-1} {
    if {[catch {create_waiver -type CDC -id $wid -from $wf -user "portfolio" \
        -description "Async-FIFO FWFT RAM data path (async read -> first pclk capture reg): safe by gray-pointer handshake, bounded by set_max_delay -datapath_only; Phase-1 SVA no_overtake/occ_bound + mutation verified. Not an FF synchronizer by design. (CDC-13 when the capture is a BRAM/DSP input pin, CDC-1 when it is a plain FDRE - same path, same rationale.)"} werr]} {
        puts "WAIVER_FAILED($wid): $werr"
    } else { puts "WAIVER_OK($wid)" }
}
write_xdc -quiet -force $OUT/l2top_applied_${TAG}.xdc

opt_design
# iteration 3: the worst path is the PD2 leaky-floor single-cycle recurrence
# (2-step EMA, ~19 logic levels of carry) — structural, so no phys_opt gain
# (iteration 2, plain phys_opt: WNS unchanged at -0.013). Recover the 13 ps
# from placement/routing margin instead; the RTL recurrence stays untouched
# because splitting the EMA would break golden bit-exactness.
place_design -directive $PDIR
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
set wns0 [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]
if {$wns0 < 0} { phys_opt_design -directive AggressiveExplore; puts "ZZZ_POSTROUTE_PHYSOPT ran (pre=$wns0)" }

report_timing_summary -delay_type max -max_paths 10 -file $OUT/l2top_timing_${TAG}.rpt
report_cdc -details -file $OUT/l2top_cdc_${TAG}.rpt
report_bus_skew -file $OUT/l2top_busskew_${TAG}.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $OUT/l2top_util_${TAG}.rpt

set rambs [get_cells -quiet -hier -filter {PRIMITIVE_GROUP == BMEM || REF_NAME =~ RAMB*}]
set luts  [get_cells -quiet -hier -filter {REF_NAME =~ RAM32* || REF_NAME =~ RAM64* || REF_NAME =~ RAM128* || REF_NAME =~ RAM256*}]
puts "ZZZ_MEM tag=$TAG RAMB=[llength $rambs] LUTRAM=[llength $luts]"
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]
puts "ZZZ_L2TOP tag=$TAG P_WR=$P_WR P_RD=$P_RD style=$RSTYLE pdir=$PDIR post_route_wns_ns=$wns"
