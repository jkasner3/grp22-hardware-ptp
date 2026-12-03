# Out-of-context synthesis + timing check of the servo for the Alveo U55C part.
# Usage (from sim/build):  vivado -mode batch -source ../synth_check.tcl
# Optional: -tclargs <clock_period_ns>   (default 3.103 ns = 322.265625 MHz CMAC user clock)
set period 3.103
if {[llength $argv] > 0} { set period [lindex $argv 0] }
set part xcu55c-fsvh2892-2L-e
set here [file dirname [file normalize [info script]]]

read_verilog -sv [glob $here/../rtl/*.sv]
synth_design -top ptp_servo_axil -part $part -mode out_of_context
create_clock -name clk -period $period [get_ports clk]
opt_design
place_design
route_design
report_utilization -file synth_util.rpt
report_timing_summary -file synth_timing.rpt
set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
puts "RESULT: period=${period}ns WNS=${wns}ns"
