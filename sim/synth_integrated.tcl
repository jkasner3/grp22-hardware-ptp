set here [file dirname [file normalize [info script]]]
read_verilog -sv [glob $here/../rtl/*.sv]
synth_design -top ptp_servo_clock_top -part xcu55c-fsvh2892-2L-e -mode out_of_context
create_clock -name tx_clk -period 3.103030 [get_ports tx_clk]
create_clock -name rx_clk -period 3.103030 [get_ports rx_serdes_clk0]
opt_design
place_design
route_design
report_utilization -file integrated_util.rpt
report_timing_summary -file integrated_timing.rpt
report_cdc -details -file integrated_cdc.rpt
report_clock_interaction -file integrated_clock_interaction.rpt
