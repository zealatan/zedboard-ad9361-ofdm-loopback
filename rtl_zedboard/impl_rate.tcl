set PART xc7z020clg484-1
set HERE [file normalize [file dirname [info script]]]
set PERIOD [lindex $argv 0]
set TAG    [lindex $argv 1]
set OUT $HERE/out_corr
file mkdir $OUT
create_project -in_memory -part $PART
read_verilog [list $HERE/rate_adapter.v]
synth_design -top rate_adapter -mode out_of_context -part $PART -include_dirs $HERE
create_clock -name clk -period $PERIOD [get_ports clk]
opt_design
place_design
route_design
report_utilization              -file $OUT/util_rate_${TAG}.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $OUT/util_rate_hier_${TAG}.rpt
report_timing_summary -delay_type max -max_paths 8 -file $OUT/timing_rate_${TAG}.rpt
foreach c [get_cells -hier -filter {PRIMITIVE_TYPE =~ *DSP*}] {
    puts "ZZZ_DSP $c AREG=[get_property AREG $c] BREG=[get_property BREG $c] MREG=[get_property MREG $c] PREG=[get_property PREG $c]"
}
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]
puts "ZZZ_RATE tag=$TAG period=$PERIOD post_route_wns_ns=$wns"
