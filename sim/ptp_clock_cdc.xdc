# Clock-domain-crossing constraints for ptp_servo_clock_top / ptp_cmac_clock.
#
# Crossings between the CMAC TX clock and the RX recovered clock:
#   tx->rx  req toggle (2-flop sync), {epoch, rate, ToD} payload bus (held stable
#           by the req/ack handshake; sampled >= 2 RX cycles after req toggles)
#   rx->tx  ack toggle (2-flop sync), rx_time_valid_q -> servo rx_valid_sync (2-flop)
# The clocks are asynchronous (independent oscillators). Timing them as synchronous
# ("Timed (unsafe)") is meaningless, and set_clock_groups would leave the bus
# unbounded, so bound every crossing to one period, datapath only: the synchronizer
# inputs get a short route and the payload bus settles well inside its 2-cycle window.
#
# The clock names match sim/synth_integrated.tcl (out-of-context). In the full
# design the clocks come from the CMAC/GT: replace the get_clocks arguments with
#   [get_clocks -of_objects [get_pins <cmac_inst>/gt_txusrclk2]]   (tx_clk)
#   [get_clocks -of_objects [get_pins <cmac_inst>/gt_rxrecclkout]] (rx_serdes_clk0)
# or whatever the CMAC example design names them.

set tx_clk [get_clocks tx_clk]
set rx_clk [get_clocks rx_clk]

set_max_delay -datapath_only -from $tx_clk -to $rx_clk [get_property PERIOD $tx_clk]
set_max_delay -datapath_only -from $rx_clk -to $tx_clk [get_property PERIOD $rx_clk]
