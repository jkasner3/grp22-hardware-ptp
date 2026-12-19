# CDC constraints for the PTP kernel: hw/ptp_cmac_cdc.xdc with hierarchical net
# lookups, so they hold whether Vivado applies them scoped to the kernel or to the
# whole Vitis design. See that file for the reasoning (tx_clk = gt_txusrclk2,
# rx_serdes_clk0 = gt_rxusrclk2, every crossing synchronized or handshaken).
set tx_clk [get_clocks -quiet -of_objects [get_nets -quiet -hierarchical -filter {NAME =~ "*subsys/tx_clk"}]]
set rx_clk [get_clocks -quiet -of_objects [get_nets -quiet -hierarchical -filter {NAME =~ "*subsys/rx_serdes_clk0"}]]
if {[llength $tx_clk] == 1 && [llength $rx_clk] == 1} {
    set_max_delay -datapath_only -from $tx_clk -to $rx_clk [get_property PERIOD $tx_clk]
    set_max_delay -datapath_only -from $rx_clk -to $tx_clk [get_property PERIOD $rx_clk]
} else {
    puts "CRITICAL WARNING: ptp_krnl.xdc: CMAC clocks not found (tx '$tx_clk', rx '$rx_clk')"
}
