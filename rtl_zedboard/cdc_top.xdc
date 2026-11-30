# cdc_top.xdc — two-clock CDC constraints for the Phase 2 OOC top.
#
# NO board pinout: this is an out-of-context top. There are NO I/O pin (PACKAGE_PIN)
# or I/O-delay constraints; only the two clocks and the clock-domain-crossing
# constraints are set. I/O timing is therefore UNVERIFIED here (needs a board/BD).
#
# Run A uses l_clk = 122.88 MHz (8.138 ns, 2R2T); Run B uses 61.44 MHz
# (16.276 ns, 1R1T). aclk = 100 MHz (10.0 ns) both runs. impl_cdc.tcl applies the
# crossing constraints programmatically with the per-run periods (and writes the
# resolved set back out as out_corr/p2_applied_<tag>.xdc); the values below are
# the Run-A reference.
#
# Constraint rationale:
#  - Two independent create_clock, NOT set_clock_groups -asynchronous: clock_groups
#    would false-path the crossings and suppress set_bus_skew/max_delay, hiding the
#    very checks we want. Instead each crossing is bounded explicitly.
#  - set_max_delay -datapath_only = 1 destination period: exempts the crossing from
#    setup/hold (clocks are async) while capping datapath delay so a synced value is
#    captured within one destination cycle. Datapath-only ignores clock edges.
#  - set_bus_skew = 1 destination period on each gray bus: bounds inter-bit skew so
#    the one-bit-change gray coding still holds at the 2FF capture flop.
#  - ASYNC_REG TRUE on all synchronizer flops (also set in RTL): keeps the 2FF pairs
#    packed and marks them to the tools / report_cdc.

create_clock -name l_clk -period 8.138 [get_ports l_clk]
create_clock -name aclk  -period 10.000 [get_ports aclk]

# ---- gray pointer crossings (destination period) ----
# read pointer -> write domain (dest l_clk)
set_max_delay -datapath_only -from [get_cells -hier -filter {NAME =~ *u_fifo/u_fifo/rd_gray_reg[*]}] \
                             -to   [get_cells -hier -filter {NAME =~ *u_fifo/u_fifo/rd_gray_wr1_reg[*]}] 8.138
set_bus_skew  -from [get_cells -hier -filter {NAME =~ *u_fifo/u_fifo/rd_gray_reg[*]}] \
              -to   [get_cells -hier -filter {NAME =~ *u_fifo/u_fifo/rd_gray_wr1_reg[*]}] 8.138
# write pointer -> read domain (dest aclk)
set_max_delay -datapath_only -from [get_cells -hier -filter {NAME =~ *u_fifo/u_fifo/wr_gray_reg[*]}] \
                             -to   [get_cells -hier -filter {NAME =~ *u_fifo/u_fifo/wr_gray_rd1_reg[*]}] 10.000
set_bus_skew  -from [get_cells -hier -filter {NAME =~ *u_fifo/u_fifo/wr_gray_reg[*]}] \
              -to   [get_cells -hier -filter {NAME =~ *u_fifo/u_fifo/wr_gray_rd1_reg[*]}] 10.000

# ---- status_cdc single-bit crossings ----
set_max_delay -datapath_only -from [get_cells -hier -filter {NAME =~ *u_status/*}] \
                             -to   [get_cells -hier -filter {NAME =~ *u_status/sticky_sync_reg[0]}] 10.000
set_max_delay -datapath_only -to   [get_cells -hier -filter {NAME =~ *u_status/clr_sync_reg[0]}] 8.138
set_max_delay -datapath_only -to   [get_cells -hier -filter {NAME =~ *u_status/req_sync_reg[0]}] 8.138
set_max_delay -datapath_only -to   [get_cells -hier -filter {NAME =~ *u_status/ack_sync_reg[0]}] 10.000

# ---- drop_count snapshot bus (handshake-gated, dest aclk) ----
set_max_delay -datapath_only -from [get_cells -hier -filter {NAME =~ *u_status/snap_wr_reg[*]}] \
                             -to   [get_cells -hier -filter {NAME =~ *u_status/drop_count_rd_reg[*]}] 10.000
set_bus_skew  -from [get_cells -hier -filter {NAME =~ *u_status/snap_wr_reg[*]}] \
              -to   [get_cells -hier -filter {NAME =~ *u_status/drop_count_rd_reg[*]}] 10.000

# ---- reset-release synchronizers ----
set_max_delay -datapath_only -to [get_cells -hier -filter {NAME =~ *u_wr_rst/sync_ff_reg[0]}] 8.138
set_max_delay -datapath_only -to [get_cells -hier -filter {NAME =~ *u_rd_rst/sync_ff_reg[0]}] 10.000

# ASYNC_REG on all synchronizer first/second stages (also in RTL)
set_property ASYNC_REG TRUE [get_cells -hier -filter {NAME =~ *rd_gray_wr1_reg[*] || NAME =~ *rd_gray_wr2_reg[*] || NAME =~ *wr_gray_rd1_reg[*] || NAME =~ *wr_gray_rd2_reg[*] || NAME =~ *_sync_reg[*] || NAME =~ *sync_ff_reg[*]}]
