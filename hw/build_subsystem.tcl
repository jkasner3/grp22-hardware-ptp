# Out-of-context synth + place & route of ptp_cmac_subsystem (CMAC + PTP core +
# AXI4-Lite clock converter) on the U55C part, to check timing and resources with
# the real CMAC before a board-level build. No pins or bitstream: the board
# wrapper (Vivado block design or Vitis RTL kernel) adds those.
#
# Usage (from an empty directory, e.g. hw/build):
#   vivado -mode batch -nojournal -source ../build_subsystem.tcl [-tclargs <qsfp 0|1>]
set here [file dirname [file normalize [info script]]]
set part xcu55c-fsvh2892-2L-e
# This Vivado 2022.2 install is missing scripts/rt/data/lib_core.tcl, which the
# multithreaded synthesis helper needs once IP is synthesized inline: run single-threaded.
set_param general.maxThreads 1

create_project -in_memory -part $part
source $here/ip.tcl
set qsfp [expr {$argc > 0 ? [lindex $argv 0] : 0}]
create_ptp_ips ./ip $qsfp
foreach ip [get_ips] {   ;# synthesize the IP inline with the design (in-memory flow)
    set_property GENERATE_SYNTH_CHECKPOINT false [get_files [get_property IP_FILE $ip]]
}

read_verilog -sv [glob $here/../rtl/*.sv]
read_verilog -sv $here/ptp_cmac_subsystem.sv
read_xdc -mode out_of_context $here/ptp_cmac_ooc.xdc
read_xdc $here/ptp_cmac_cdc.xdc
set_property PROCESSING_ORDER LATE [get_files $here/ptp_cmac_cdc.xdc]

synth_design -top ptp_cmac_subsystem -part $part -mode out_of_context
report_utilization -file subsystem_synth_util.rpt
opt_design
place_design
phys_opt_design
route_design
report_utilization -file subsystem_util.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file subsystem_util_hier.rpt
report_timing_summary -max_paths 20 -file subsystem_timing.rpt
report_clocks -file subsystem_clocks.rpt
report_clock_interaction -file subsystem_clock_interaction.rpt
report_cdc -details -file subsystem_cdc.rpt
report_exceptions -file subsystem_exceptions.rpt
write_checkpoint -force subsystem_routed.dcp

foreach c [get_clocks] {
    set p [get_timing_paths -max_paths 1 -setup -to $c]
    if {[llength $p]} { puts "RESULT: clock [get_property NAME $c] WNS=[get_property SLACK $p]ns" }
}
puts "RESULT: overall WNS=[get_property SLACK [get_timing_paths -max_paths 1 -setup]]ns"
puts "RESULT: overall WHS=[get_property SLACK [get_timing_paths -max_paths 1 -hold]]ns"
