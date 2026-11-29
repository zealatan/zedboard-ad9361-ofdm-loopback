# impl_cdc.tcl — Phase 2 two-clock OOC synth + P&R + CDC reports for cdc_top.
#   vivado -mode batch -source impl_cdc.tcl -tclargs <P_WR_ns> <P_RD_ns> <TAG> <MODE> [RTLDIR]
# MODE: base | noconstr   (noconstr = skip CDC constraints + ASYNC_REG=false)
# RTLDIR overrides the directory for the FIFO RTL (for mutant runs); default rtl_src.
set PART xc7z020clg484-1
set HERE /home/zealatan/zed-isac-portfolio/rtl_zedboard
set P_WR  [lindex $argv 0]
set P_RD  [lindex $argv 1]
set TAG   [lindex $argv 2]
set MODE  [lindex $argv 3]
set RTLD  [expr {[llength $argv] > 4 ? [lindex $argv 4] : "$HERE/rtl_src"}]
set RSTYLE [expr {[llength $argv] > 5 ? [lindex $argv 5] : "distributed"}]
set OUT $HERE/out_corr
file mkdir $OUT

create_project -in_memory -part $PART
read_verilog [list \
  $HERE/preamble_corr_tern.v $HERE/peak_detector.v $HERE/peak_detect_l2.v $HERE/corr_top_tern.v \
  $HERE/cfo_cp_autocorr.v $HERE/rtl_src/cordic_atan2.v $HERE/cfo_estimator.v \
  $HERE/complex_mult_iq_sat.v $HERE/cfo_corrector.v $HERE/sync_top_l1.v \
  $RTLD/reset_sync.v $RTLD/status_cdc.v $RTLD/async_fifo.v $RTLD/axis_async_fifo.v \
  $HERE/rtl_src/phase3_axi_lite_regs.v $HERE/cdc_top.v]
if {$RSTYLE eq "block"} {
    synth_design -top cdc_top -mode out_of_context -part $PART -include_dirs $HERE -verilog_define RAMSTYLE_BLOCK
} else {
    synth_design -top cdc_top -mode out_of_context -part $PART -include_dirs $HERE
}
# BRAM output-register check: DOA_REG/DOB_REG must be 0 (1-cycle read latency,
# as the prefetch FSM assumes). Any =1 means a 2-cycle latency was inferred.
foreach c [get_cells -quiet -hier -filter {REF_NAME =~ RAMB*}] {
    puts "ZZZ_DOREG $c DOA_REG=[get_property DOA_REG $c] DOB_REG=[get_property DOB_REG $c]"
}

create_clock -name l_clk -period $P_WR [get_ports l_clk]
create_clock -name aclk  -period $P_RD [get_ports aclk]

proc cdc_md {args} {
    # set_max_delay -datapath_only with empty-set guard
    set per [lindex $args end]
    set opts [lrange $args 0 end-1]
    set to_cells [eval get_cells -quiet [lindex $opts [expr {[lsearch $opts -to]+1}]]]
    if {[llength $to_cells] == 0} { puts "WARN cdc_md empty -to: $opts"; return }
    eval set_max_delay -datapath_only $opts $per
}

if {$MODE eq "base"} {
    # gray pointer crossings (dest period). The gray MSB equals the binary MSB,
    # so synthesis can launch a gray-sync flop from wr_bin/rd_bin instead of
    # wr_gray/rd_gray. Use -from [get_clocks <src>] for max_delay (covers any
    # launch reg) and the gray UNION bin reg set for bus_skew.
    set rdsrc [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/rd_gray_reg[*] || NAME =~ *u_fifo/u_fifo/rd_bin_reg[*]}]
    set wrsrc [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/wr_gray_reg[*] || NAME =~ *u_fifo/u_fifo/wr_bin_reg[*]}]
    set rdw [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/rd_gray_wr1_reg[*]}]
    set wrr [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/wr_gray_rd1_reg[*]}]
    puts "CDC_CELLS rdsrc=[llength $rdsrc] rdw=[llength $rdw] wrsrc=[llength $wrsrc] wrr=[llength $wrr]"
    if {[llength $rdw]} { set_max_delay -datapath_only -from [get_clocks aclk]  -to $rdw $P_WR; set_bus_skew -from $rdsrc -to $rdw $P_WR }
    if {[llength $wrr]} { set_max_delay -datapath_only -from [get_clocks l_clk] -to $wrr $P_RD; set_bus_skew -from $wrsrc -to $wrr $P_RD }
    # status_cdc single-bit crossings: explicit src->dst (datapath_only needs -from).
    # (reset_sync is async-CLR with no cross-domain D-path; ASYNC_REG + default
    #  recovery/removal analysis cover it, so no max_delay there.)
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
    # FIFO RAM data crossing (FWFT: combinational mem read, written in l_clk,
    # captured in aclk downstream). Safe by the gray-pointer handshake (data is
    # stable long before the read pointer reaches it), so bound it as a CDC
    # datapath rather than leaving it as a default inter-clock setup path.
    set mem [get_cells -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/mem_reg*}]
    puts "CDC_MEM cells=[llength $mem]"
    if {[llength $mem]} { set_max_delay -datapath_only -from $mem -to [get_clocks aclk] $P_RD }
    # drop_count snapshot bus (dest aclk)
    set snf [get_cells -quiet -hier -filter {NAME =~ *u_status/snap_wr_reg[*]}]
    set dcr [get_cells -quiet -hier -filter {NAME =~ *u_status/drop_count_rd_reg[*]}]
    if {[llength $dcr]} { set_max_delay -datapath_only -from $snf -to $dcr $P_RD; set_bus_skew -from $snf -to $dcr $P_RD }
    # ASYNC_REG on all sync flops
    set_property ASYNC_REG TRUE [get_cells -quiet -hier -filter {NAME =~ *rd_gray_wr1_reg[*] || NAME =~ *rd_gray_wr2_reg[*] || NAME =~ *wr_gray_rd1_reg[*] || NAME =~ *wr_gray_rd2_reg[*] || NAME =~ *_sync_reg[*] || NAME =~ *sync_ff_reg[*]}]
    # Waive CDC-13 on the FIFO RAM data path: the destination is a RAM (non-FD),
    # so report_cdc rates it Critical, but the data is NOT meant to be FF-
    # synchronized — its safety is the gray-pointer handshake (the read pointer
    # only reaches a cell after the synchronized write pointer has passed it),
    # which report_cdc cannot see. Bounded by set_max_delay -datapath_only and
    # verified in Phase 1 (SVA occ_bound/no_overtake + mutation). This is the
    # same pattern any RAM-based async FIFO (incl. ADI util_wfifo) exhibits.
    # CDC waivers take PINS (not cells) and require -user; the first attempt used
    # cells + -quiet, which failed silently and left CDC-13 x104 unwaived.
    # Waive by SOURCE only: every CDC-13 here launches from the FIFO's FWFT
    # LUTRAM (async read) and lands on the first aclk capture register, which is
    # a non-FD primitive (BRAM DIADI/DIPADIP pins, DSP48 A/B input registers) —
    # that is precisely why report_cdc rates it Critical. The path is safe by the
    # gray-pointer handshake and bounded by set_max_delay -datapath_only.
    set wf [get_pins -quiet -hier -filter {NAME =~ *u_fifo/u_fifo/mem_reg*/CLK}]
    puts "WAIVER from=[llength $wf] (source-only)"
    if {[catch {create_waiver -type CDC -id {CDC-13} -from $wf -user "portfolio" \
        -description "Async-FIFO RAM data path (FWFT async read -> first aclk capture reg incl. BRAM/DSP input registers): safe by gray-pointer handshake, bounded by set_max_delay -datapath_only; Phase-1 SVA no_overtake/occ_bound + mutation verified. Not an FF synchronizer by design."} werr]} {
        puts "WAIVER_FAILED: $werr"
    } else { puts "WAIVER_OK" }
    write_xdc -quiet -force $OUT/p2_applied_${TAG}.xdc
} else {
    # noconstr: strip ASYNC_REG, no CDC constraints
    set_property ASYNC_REG FALSE [get_cells -quiet -hier -filter {NAME =~ *_sync_reg[*] || NAME =~ *sync_ff_reg[*] || NAME =~ *rd_gray_wr1_reg[*] || NAME =~ *wr_gray_rd1_reg[*]}]
    puts "MODE noconstr: no CDC constraints applied"
}

opt_design
place_design
route_design

report_timing_summary -delay_type max -max_paths 10 -file $OUT/p2_timing_${TAG}.rpt
report_cdc -details -file $OUT/p2_cdc_${TAG}.rpt
report_bus_skew -file $OUT/p2_busskew_${TAG}.rpt
report_methodology -file $OUT/p2_method_${TAG}.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $OUT/p2_util_${TAG}.rpt

# memory inference of the FIFO array
set rambs [get_cells -quiet -hier -filter {PRIMITIVE_GROUP == BMEM || REF_NAME =~ RAMB*}]
set luts  [get_cells -quiet -hier -filter {REF_NAME =~ RAM32* || REF_NAME =~ RAM64* || REF_NAME =~ RAM128* || REF_NAME =~ RAM256*}]
puts "ZZZ_MEM tag=$TAG RAMB=[llength $rambs] LUTRAM=[llength $luts]"
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]
puts "ZZZ_CDC tag=$TAG P_WR=$P_WR P_RD=$P_RD mode=$MODE post_route_wns_ns=$wns"
