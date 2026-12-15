# Out-of-context synth + place & route of ptp_servo_clock_top (servo + adjustable clock)
# on the U55C part, with the CDC constraints in ptp_clock_cdc.xdc.
# Usage (from an empty build dir, e.g. sim/build/synth_integrated):
#   vivado -mode batch -nojournal -source ../../synth_integrated.tcl
set here [file dirname [file normalize [info script]]]
read_verilog -sv [glob $here/../rtl/*.sv]
synth_design -top ptp_servo_clock_top -part xcu55c-fsvh2892-2L-e -mode out_of_context
create_clock -name tx_clk -period 3.103030 [get_ports tx_clk]
create_clock -name rx_clk -period 3.103030 [get_ports rx_serdes_clk0]
source $here/ptp_clock_cdc.xdc
opt_design
place_design
route_design
report_utilization -file integrated_util.rpt
report_timing_summary -file integrated_timing.rpt
report_cdc -details -file integrated_cdc.rpt
report_clock_interaction -file integrated_clock_interaction.rpt
foreach g {tx_clk rx_clk} {
    set p [get_timing_paths -max_paths 1 -setup -group $g]
    puts "RESULT: $g WNS=[get_property SLACK $p]ns"
}
puts "RESULT: overall WNS=[get_property SLACK [get_timing_paths -max_paths 1 -setup]]ns"
