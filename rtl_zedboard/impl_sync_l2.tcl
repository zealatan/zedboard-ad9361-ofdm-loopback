set PART xc7z020clg484-1
set HERE [file normalize [file dirname [info script]]]
set PERIOD [lindex $argv 0]
set TAG    [lindex $argv 1]
set OUT $HERE/out_corr
file mkdir $OUT
create_project -in_memory -part $PART
read_verilog [list \
  $HERE/preamble_corr_tern.v $HERE/peak_detector.v $HERE/peak_detect_l2.v $HERE/corr_top_tern.v \
  $HERE/cfo_cp_autocorr_l2.v $HERE/rtl_src/cordic_atan2.v $HERE/cfo_estimator_l2.v \
  $HERE/complex_mult_iq_sat.v $HERE/cfo_corrector_l2.v $HERE/sync_top_l2.v]
synth_design -top sync_top_l2 -mode out_of_context -part $PART -include_dirs $HERE
create_clock -name clk -period $PERIOD [get_ports clk]
opt_design
place_design
route_design
report_utilization              -file $OUT/util_syncl2_${TAG}.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $OUT/util_syncl2_hier_${TAG}.rpt
report_timing_summary -delay_type max -max_paths 8 -file $OUT/timing_syncl2_${TAG}.rpt
foreach c [get_cells -hier -filter {PRIMITIVE_TYPE =~ *DSP*}] {
    puts "ZZZ_DSP $c AREG=[get_property AREG $c] BREG=[get_property BREG $c] MREG=[get_property MREG $c] PREG=[get_property PREG $c]"
}
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]
puts "ZZZ_SYNCL2 tag=$TAG period=$PERIOD post_route_wns_ns=$wns"
