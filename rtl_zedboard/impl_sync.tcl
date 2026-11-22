# OOC synth+P&R of sync_top_l1 (timing + fractional-CFO). Run from rtl_zedboard/ so
# $readmemh("nco_*.mem") + `include "taps_tern.vh" resolve.
#   vivado -mode batch -source impl_sync.tcl -tclargs <PERIOD_ns> <TAG>
set PART xc7z020clg484-1
set HERE [file normalize [file dirname [info script]]]
set PERIOD [lindex $argv 0]
set TAG    [lindex $argv 1]
set OUT $HERE/out_corr
file mkdir $OUT
create_project -in_memory -part $PART
read_verilog [list \
  $HERE/preamble_corr_tern.v $HERE/peak_detector.v $HERE/peak_detect_l2.v $HERE/corr_top_tern.v \
  $HERE/cfo_cp_autocorr.v $HERE/rtl_src/cordic_atan2.v $HERE/cfo_estimator.v \
  $HERE/complex_mult_iq_sat.v $HERE/cfo_corrector.v $HERE/sync_top_l1.v]
synth_design -top sync_top_l1 -mode out_of_context -part $PART -include_dirs $HERE
create_clock -name clk -period $PERIOD [get_ports clk]
opt_design
place_design
route_design
report_utilization              -file $OUT/util_sync_${TAG}.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $OUT/util_sync_hier_${TAG}.rpt
report_timing_summary -delay_type max -max_paths 8 -file $OUT/timing_sync_${TAG}.rpt
# --- DSP48 pipeline-register attributes (MREG/PREG/AREG/BREG) ---
foreach c [get_cells -hier -filter {REF_NAME =~ DSP48* || PRIMITIVE_TYPE =~ *DSP*}] {
    puts "ZZZ_DSP $c AREG=[get_property AREG $c] BREG=[get_property BREG $c] MREG=[get_property MREG $c] PREG=[get_property PREG $c]"
}
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]
puts "ZZZ_SYNC tag=$TAG period=$PERIOD post_route_wns_ns=$wns"
