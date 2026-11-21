# OOC synth of corr_top (preamble_corr + peak_detector) on xc7z020clg484-1.
# Pure RTL, no IP. Run FROM rtl_zedboard/ so $readmemh("tap_re.mem"/"tap_im.mem") resolves.
#   vivado -mode batch -source synth_corr_ooc.tcl -tclargs <TOP> <PERIOD_ns> <LCORR> <F_FOLD> <TAG>
set PART xc7z020clg484-1
set HERE [file normalize [file dirname [info script]]]

set TOP    [lindex $argv 0]
set PERIOD [lindex $argv 1]
set LCORR  [lindex $argv 2]
set FFOLD  [lindex $argv 3]
set TAG    [lindex $argv 4]
set OUT $HERE/out_corr
file mkdir $OUT

puts "== OOC synth: top=$TOP part=$PART period=${PERIOD}ns LCORR=$LCORR F_FOLD=$FFOLD tag=$TAG =="

create_project -in_memory -part $PART
read_verilog [list $HERE/preamble_corr.v $HERE/peak_detector.v $HERE/corr_top.v]

# Override design size via top generics (propagate to preamble_corr).
set gens [list LCORR=$LCORR F_FOLD=$FFOLD]
set TAPRE [lindex $argv 5]
set TAPIM [lindex $argv 6]
if {$TAPRE ne ""} { lappend gens TAP_RE_MEM=$TAPRE TAP_IM_MEM=$TAPIM }
set gargs {}
foreach g $gens { lappend gargs -generic $g }
synth_design -top $TOP -mode out_of_context -part $PART {*}$gargs

# Timing probe: single clock on the only clock port 'clk'. OOC -> reg-to-reg WNS = real fmax.
create_clock -name clk -period $PERIOD [get_ports clk]

report_utilization               -file $OUT/util_${TAG}.rpt
report_utilization -hierarchical -file $OUT/util_hier_${TAG}.rpt
report_timing_summary -delay_type max -max_paths 5 -file $OUT/timing_${TAG}.rpt

# --- machine-readable summary to stdout ---
set luts [get_property STAT.LUT   [get_cells -hier -quiet]]  ;# fallback below if unsupported
puts "ZZZ_SUMMARY_BEGIN tag=$TAG top=$TOP period=$PERIOD lcorr=$LCORR ffold=$FFOLD"
# resource counts straight from the design
set rut [report_utilization -return_string]
foreach line [split $rut "\n"] {
    if {[regexp {Slice LUTs|LUT as Logic|Slice Registers|Register as Flip Flop|Block RAM Tile|RAMB36|RAMB18|DSPs|DSP48} $line]} {
        puts "ZZZ_UTIL $line"
    }
}
# WNS / timing met
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1 -nworst 1]]
puts "ZZZ_WNS tag=$TAG wns_ns=$wns"
set tsum [report_timing_summary -delay_type max -no_header -return_string]
foreach line [split $tsum "\n"] {
    if {[regexp {WNS|TNS|Timing constraints are|All user specified timing} $line]} { puts "ZZZ_TIM $line" }
}
puts "ZZZ_SUMMARY_END tag=$TAG"
