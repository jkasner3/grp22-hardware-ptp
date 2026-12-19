// =============================================================================
// ptp_krnl.v
// IE 421 Group 22 - Hardware PTP
//
// Vitis RTL kernel for the U55C XRT shell (xilinx_u55c_gen3x16_xdma_base_3):
// ptp_cmac_subsystem with the ports Vitis expects. The host reaches the core's
// registers through s_axi_control (user-managed kernel: xrt::ip read/write_register,
// servo at 0x000, frame mailbox at 0x100; the 4 KB window aliases every 1 KB).
//
//   ap_clk / ap_rst_n   kernel clock (300 MHz) and reset: the register port
//   clk_gt_freerun      platform free-running 100 MHz clock: CMAC init_clk
//   gt_ref_clk          QSFP 161.1328125 MHz reference clock (diff_clock interface)
//   gt_serial_port      QSFP lanes (gt interface)
// The connection to a QSFP cage is made by hw/vitis/connectivity_qsfp<N>.cfg; the
// CMAC core/GT quad must match that cage (hw/ip.tcl, set by the build's QSFP).
// Plain Verilog on purpose: it is the packaged top level.
// =============================================================================
`timescale 1ns/1ps

module ptp_krnl #(
    parameter RSFEC       = 1,       // must match the link partner (ethtool --set-fec)
    parameter [2:0] GT_LOOPBACK = 3'd0 // 2 = near-end PMA loopback (bring-up without the cable)
)(
    input  wire        ap_clk,
    input  wire        ap_rst_n,
    input  wire        clk_gt_freerun,

    input  wire        gt_ref_clk_p,
    input  wire        gt_ref_clk_n,
    input  wire [3:0]  gt_rxp_in,
    input  wire [3:0]  gt_rxn_in,
    output wire [3:0]  gt_txp_out,
    output wire [3:0]  gt_txn_out,

    input  wire [11:0] s_axi_control_AWADDR,
    input  wire        s_axi_control_AWVALID,
    output wire        s_axi_control_AWREADY,
    input  wire [31:0] s_axi_control_WDATA,
    input  wire [3:0]  s_axi_control_WSTRB,
    input  wire        s_axi_control_WVALID,
    output wire        s_axi_control_WREADY,
    output wire [1:0]  s_axi_control_BRESP,
    output wire        s_axi_control_BVALID,
    input  wire        s_axi_control_BREADY,
    input  wire [11:0] s_axi_control_ARADDR,
    input  wire        s_axi_control_ARVALID,
    output wire        s_axi_control_ARREADY,
    output wire [31:0] s_axi_control_RDATA,
    output wire [1:0]  s_axi_control_RRESP,
    output wire        s_axi_control_RVALID,
    input  wire        s_axi_control_RREADY
);
    // Kernel reset into the init_clk domain (async assert, sync release).
    (* ASYNC_REG = "TRUE" *) reg [3:0] init_rst_sync = 4'hF;
    always @(posedge clk_gt_freerun or negedge ap_rst_n)
        if (!ap_rst_n) init_rst_sync <= 4'hF;
        else           init_rst_sync <= {init_rst_sync[2:0], 1'b0};

    wire       link_up, tx_time_valid;
    wire [3:0] gt_powergood;

    ptp_cmac_subsystem #(.RSFEC(RSFEC != 0)) subsys (
        .gt_ref_clk_p(gt_ref_clk_p), .gt_ref_clk_n(gt_ref_clk_n),
        .gt_rxp_in(gt_rxp_in), .gt_rxn_in(gt_rxn_in),
        .gt_txp_out(gt_txp_out), .gt_txn_out(gt_txn_out),
        .init_clk(clk_gt_freerun), .sys_reset(init_rst_sync[3]),
        .gt_loopback(GT_LOOPBACK),
        .s_axil_aclk(ap_clk), .s_axil_aresetn(ap_rst_n),
        .s_axil_awaddr(s_axi_control_AWADDR[9:0]), .s_axil_awvalid(s_axi_control_AWVALID),
        .s_axil_awready(s_axi_control_AWREADY),
        .s_axil_wdata(s_axi_control_WDATA), .s_axil_wstrb(s_axi_control_WSTRB),
        .s_axil_wvalid(s_axi_control_WVALID), .s_axil_wready(s_axi_control_WREADY),
        .s_axil_bresp(s_axi_control_BRESP), .s_axil_bvalid(s_axi_control_BVALID),
        .s_axil_bready(s_axi_control_BREADY),
        .s_axil_araddr(s_axi_control_ARADDR[9:0]), .s_axil_arvalid(s_axi_control_ARVALID),
        .s_axil_arready(s_axi_control_ARREADY),
        .s_axil_rdata(s_axi_control_RDATA), .s_axil_rresp(s_axi_control_RRESP),
        .s_axil_rvalid(s_axi_control_RVALID), .s_axil_rready(s_axi_control_RREADY),
        .link_up(link_up), .tx_time_valid(tx_time_valid), .gt_powergood(gt_powergood)
    );
endmodule
