# 100 MHz target on the correlator clock (aclk).
# Sample rate is 30.72 MSPS at 1 sample/clock, so 100 MHz gives ~3.3x headroom;
# this is an OOC timing probe, not the final board clock.
create_clock -name aclk -period 10.000 [get_ports aclk]

# OOC: do not flag unconstrained input/output delays as failures for this probe.
set_false_path -from [get_ports aresetn]
