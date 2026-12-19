# Package hw/vitis/ptp_krnl.v (+ the CMAC subsystem, the PTP RTL and the IP) as a
# user-managed Vitis RTL kernel (.xo) for the U55C.
#   vivado -mode batch -nojournal -source package_kernel.tcl -tclargs <qsfp 0|1> <out.xo> [loopback]
# Run from an empty build directory (hw/vitis/build.sh does this).
set here [file dirname [file normalize [info script]]]
set qsfp     [expr {$argc > 0 ? [lindex $argv 0] : 1}]
set xo       [file normalize [expr {$argc > 1 ? [lindex $argv 1] : "ptp_krnl.xo"}]]
set loopback [expr {$argc > 2 && [lindex $argv 2] eq "loopback"}]
set part xcu55c-fsvh2892-2L-e
set pkg [file normalize ./ptp_krnl_ip]

create_project -force krnl_pkg ./krnl_pkg -part $part
source $here/../ip.tcl
create_ptp_ips [file normalize ./krnl_pkg/ip] $qsfp
add_files -norecurse [glob $here/../../rtl/*.sv]
add_files -norecurse [list $here/../ptp_cmac_subsystem.sv $here/ptp_krnl.v]
add_files -fileset constrs_1 -norecurse $here/ptp_krnl.xdc
set_property PROCESSING_ORDER LATE [get_files ptp_krnl.xdc]
set_property top ptp_krnl [current_fileset]
if {$loopback} {
    set_property generic {GT_LOOPBACK=3'b010} [current_fileset]
    puts "ptp_krnl: near-end PMA loopback build"
}
update_compile_order -fileset sources_1

ipx::package_project -root_dir $pkg -vendor grp22.ie421 -library kernel -taxonomy /KernelIP \
    -import_files -set_current false
ipx::unload_core $pkg/component.xml
ipx::edit_ip_in_project -upgrade true -name tmp_edit_project -directory $pkg $pkg/component.xml
set core [ipx::current_core]
set_property core_revision 1 $core
if {$loopback} {   ;# the packaged default is what Vitis builds
    set_property value 0x2 [ipx::get_user_parameters GT_LOOPBACK -of_objects $core]
    set_property value 0x2 [ipx::get_hdl_parameters GT_LOOPBACK -of_objects $core]
}

# Interfaces Vitis connects. Remove whatever the packager inferred on these ports first.
foreach name {gt_serial_port gt_ref_clk gt_rxp_in gt_rxn_in gt_txp_out gt_txn_out gt_ref_clk_p gt_ref_clk_n} {
    set bi [ipx::get_bus_interfaces -quiet $name -of_objects $core]
    if {[llength $bi]} { ipx::remove_bus_interface $name $core }
}
foreach bi [ipx::get_bus_interfaces -of_objects $core] {   ;# any other inference that grabbed a GT port
    foreach pm [ipx::get_port_maps -quiet -of_objects $bi] {
        if {[string match gt_* [get_property PHYSICAL_NAME $pm]]} {
            ipx::remove_bus_interface [get_property NAME $bi] $core
            break
        }
    }
}
set bi [ipx::add_bus_interface gt_serial_port $core]
set_property abstraction_type_vlnv xilinx.com:interface:gt_rtl:1.0 $bi
set_property bus_type_vlnv xilinx.com:interface:gt:1.0 $bi
set_property interface_mode master $bi
foreach {logical physical} {GRX_P gt_rxp_in GRX_N gt_rxn_in GTX_P gt_txp_out GTX_N gt_txn_out} {
    set_property physical_name $physical [ipx::add_port_map $logical $bi]
}
set bi [ipx::add_bus_interface gt_ref_clk $core]
set_property abstraction_type_vlnv xilinx.com:interface:diff_clock_rtl:1.0 $bi
set_property bus_type_vlnv xilinx.com:interface:diff_clock:1.0 $bi
set_property interface_mode slave $bi
foreach {logical physical} {CLK_P gt_ref_clk_p CLK_N gt_ref_clk_n} {
    set_property physical_name $physical [ipx::add_port_map $logical $bi]
}
# No FREQ_HZ: the platform's QSFP clock interfaces carry the 100 MHz default, and a
# fixed 161132812 here can fail v++'s frequency check. ptp_krnl.xdc sets the real period.

if {![llength [ipx::get_bus_interfaces -quiet clk_gt_freerun -of_objects $core]]} {
    ipx::infer_bus_interface clk_gt_freerun xilinx.com:signal:clock_rtl:1.0 $core
}
ipx::associate_bus_interfaces -busif s_axi_control -clock ap_clk $core
ipx::associate_bus_interfaces -clock ap_clk -reset ap_rst_n $core

# Register window: 4 KB (the core decodes 1 KB and aliases).
set mm [ipx::add_memory_map -quiet s_axi_control $core]
set ab [ipx::add_address_block -quiet reg0 $mm]
set_property range 0x1000 $ab
set_property width 32 $ab
# package_xo needs at least one register as a kernel argument. XRT never writes it
# (user-managed kernel); the host program does all register access with xrt::ip.
set reg [ipx::add_register reg_window $ab]   ;# offsets < 0x10 are reserved for kernel control
set_property address_offset 0x010 $reg
set_property size 32 $reg
set_property slave_memory_map_ref s_axi_control [ipx::get_bus_interfaces s_axi_control -of_objects $core]

set_property xpm_libraries {XPM_CDC XPM_MEMORY XPM_FIFO} $core
set_property sdx_kernel true $core
set_property sdx_kernel_type rtl $core
set_property supported_families {} $core
set_property auto_family_support_level level_2 $core
ipx::create_xgui_files $core
ipx::update_checksums $core
ipx::check_integrity -kernel $core
ipx::save_core $core
close_project -delete

puts "RESULT: interfaces [lsort [get_property NAME [ipx::get_bus_interfaces -of_objects [ipx::open_core $pkg/component.xml]]]]"
file delete -force $xo
package_xo -xo_path $xo -kernel_name ptp_krnl -ip_directory $pkg -ctrl_protocol user_managed
puts "RESULT: wrote $xo"
