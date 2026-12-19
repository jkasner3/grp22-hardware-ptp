# CDC constraints for ptp_cmac_subsystem: the same rule as sim/ptp_clock_cdc.xdc,
# applied to the clocks the CMAC's GTs generate.
#   tx_clk          gt_txusrclk2 (CMAC TX user clock; also the CMAC rx_clk)
#   rx_serdes_clk0  gt_rxusrclk2 (RX recovered clock; ctl_rx_systemtimerin only)
# The two are asynchronous. Every crossing between them is a 2-flop synchronizer
# or a bus held stable by a req/ack handshake (rtl/ptp_cmac_clock.sv), so bound
# each crossing to one period, datapath only. The AXI4-Lite clock converter IP
# carries its own constraints.
set tx_clk [get_clocks -of_objects [get_nets tx_clk]]
set rx_clk [get_clocks -of_objects [get_nets rx_serdes_clk0]]
set_max_delay -datapath_only -from $tx_clk -to $rx_clk [get_property PERIOD $tx_clk]
set_max_delay -datapath_only -from $rx_clk -to $tx_clk [get_property PERIOD $rx_clk]
