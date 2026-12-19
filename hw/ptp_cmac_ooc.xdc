# Out-of-context clocks for ptp_cmac_subsystem (hw/build_subsystem.tcl).
# In a board design these come from the board XDC / the shell instead.
create_clock -name gt_ref_clk -period 6.206 [get_ports gt_ref_clk_p]   ;# 161.1328125 MHz
create_clock -name init_clk   -period 10.000 [get_ports init_clk]      ;# 100 MHz
create_clock -name axil_clk   -period 3.333 [get_ports s_axil_aclk]    ;# 300 MHz (XRT ap_clk worst case)
