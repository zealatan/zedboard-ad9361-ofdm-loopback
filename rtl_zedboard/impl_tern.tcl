# OOC synth+P&R of corr_top_tern (ternary, 0 DSP), L-parameterized.
#   vivado -mode batch -source impl_tern.tcl -tclargs <L> <PERIOD_ns> <TAG>
set PART xc7z020clg484-1
set HERE [file normalize [file dirname [info script]]]
set Lp     [lindex $argv 0]
set PERIOD [lindex $argv 1]
set TAG    [lindex $argv 2]
set OUT $HERE/out_corr
file mkdir $OUT
create_project -in_memory -part $PART
read_verilog [list $HERE/preamble_corr_tern.v $HERE/peak_detector.v $HERE/peak_detect_l2.v $HERE/corr_top_tern.v]
synth_design -top corr_top_tern -mode out_of_context -part $PART -include_dirs $HERE -generic L=$Lp
create_clock -name clk -period $PERIOD [get_ports clk]
opt_design
place_design
route_design
report_utilization        -file $OUT/util_tern_${TAG}.rpt
report_timing_summary -delay_type max -max_paths 6 -file $OUT/timing_tern_${TAG}.rpt
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]
puts "ZZZ_TERN tag=$TAG L=$Lp period=$PERIOD post_route_wns_ns=$wns"
