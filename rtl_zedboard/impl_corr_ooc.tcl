# Full OOC implementation (synth -> opt -> place -> route) for a TRUSTWORTHY post-route
# fmax, not a synth estimate. Same args as synth_corr_ooc.tcl.
#   vivado -mode batch -source impl_corr_ooc.tcl -tclargs <TOP> <PERIOD> <LCORR> <F_FOLD> <TAG> [TAP_RE TAP_IM]
set PART xc7z020clg484-1
set HERE [file normalize [file dirname [info script]]]
set TOP    [lindex $argv 0]
set PERIOD [lindex $argv 1]
set LCORR  [lindex $argv 2]
set FFOLD  [lindex $argv 3]
set TAG    [lindex $argv 4]
set OUT $HERE/out_corr
file mkdir $OUT

create_project -in_memory -part $PART
read_verilog [list $HERE/preamble_corr.v $HERE/preamble_corr_pipe.v $HERE/preamble_corr_stream.v $HERE/peak_detector.v $HERE/corr_top.v $HERE/corr_top_stream.v]
set gens [list LCORR=$LCORR F_FOLD=$FFOLD]
set TAPRE [lindex $argv 5]; set TAPIM [lindex $argv 6]
if {$TAPRE ne ""} { lappend gens TAP_RE_MEM=$TAPRE TAP_IM_MEM=$TAPIM }
set gargs {}; foreach g $gens { lappend gargs -generic $g }
synth_design -top $TOP -mode out_of_context -part $PART {*}$gargs
create_clock -name clk -period $PERIOD [get_ports clk]
opt_design
place_design
route_design
report_utilization        -file $OUT/impl_util_${TAG}.rpt
report_timing_summary -delay_type max -max_paths 5 -file $OUT/impl_timing_${TAG}.rpt
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]
puts "ZZZ_IMPL tag=$TAG period=$PERIOD lcorr=$LCORR ffold=$FFOLD post_route_wns_ns=$wns"
