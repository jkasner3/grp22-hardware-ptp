# Create the Xilinx IP used by hw/ptp_cmac_subsystem.sv in the current project.
#   source hw/ip.tcl ; create_ptp_ips <ip output dir> ?qsfp?
#
# cmac_ptp   UltraScale+ Integrated 100G Ethernet (cmac_usplus), one U55C QSFP28 port:
#              qsfp 0: CMACE4_X0Y3 on GT quad X0Y24-X0Y27
#              qsfp 1: CMACE4_X0Y4 on GT quad X0Y28-X0Y31
#            (the usual U55C pairing in AMD's networking examples; the IP accepts
#            either quad on either core, so CONFIRM against the U55C board XDC or a
#            working U55C CMAC design before building a bitstream).
#            CAUI-4 (4x25G), 161.1328125 MHz reference clock, AXI4-Stream user
#            interface, 1588 time stamping, RS-FEC (enabled at run time by the
#            subsystem), no pause frames, FCS insertion/stripping. The "cmac_usplus"
#            license is needed only for bitstream generation (the lab license
#            server has it: XILINXD_LICENSE_FILE=2100@<server>).
# axil_cc    AXI4-Lite clock converter: firmware's bus clock -> CMAC TX clock.
#
# No IP versions are pinned, so this runs on 2022.2 and on the lab's 2024.2.

proc create_ptp_ips {dir {qsfp 0}} {
    switch -- $qsfp {
        0 { set core CMACE4_X0Y3; set group {X0Y24~X0Y27} }
        1 { set core CMACE4_X0Y4; set group {X0Y28~X0Y31} }
        default { error "qsfp must be 0 or 1" }
    }
    file mkdir $dir
    create_ip -name cmac_usplus -vendor xilinx.com -library ip -module_name cmac_ptp -dir $dir
    set_property -dict [list \
        CONFIG.CMAC_CAUI4_MODE      {1} \
        CONFIG.NUM_LANES            {4x25} \
        CONFIG.GT_REF_CLK_FREQ      {161.1328125} \
        CONFIG.CMAC_CORE_SELECT     $core \
        CONFIG.GT_GROUP_SELECT      $group \
        CONFIG.USER_INTERFACE       {AXIS} \
        CONFIG.ENABLE_TIME_STAMPING {1} \
        CONFIG.INCLUDE_RS_FEC       {1} \
        CONFIG.RX_FLOW_CONTROL      {0} \
        CONFIG.TX_FLOW_CONTROL      {0} \
        CONFIG.INCLUDE_SHARED_LOGIC {2} \
        CONFIG.RX_FRAME_CRC_CHECKING {Enable FCS Stripping} \
        CONFIG.TX_FRAME_CRC_CHECKING {Enable FCS Insertion} \
    ] [get_ips cmac_ptp]
    puts "cmac_ptp: QSFP$qsfp = [get_property CONFIG.CMAC_CORE_SELECT [get_ips cmac_ptp]] on [get_property CONFIG.GT_GROUP_SELECT [get_ips cmac_ptp]]"

    create_ip -name axi_clock_converter -vendor xilinx.com -library ip \
        -module_name axil_cc -dir $dir
    set_property -dict [list \
        CONFIG.PROTOCOL   {AXI4LITE} \
        CONFIG.ADDR_WIDTH {10} \
        CONFIG.DATA_WIDTH {32} \
        CONFIG.ACLK_ASYNC {1} \
    ] [get_ips axil_cc]

    generate_target {synthesis instantiation_template} [get_ips {cmac_ptp axil_cc}]
}
