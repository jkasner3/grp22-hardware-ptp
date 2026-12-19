// =============================================================================
// ptp_nic_core.sv
// IE 421 Group 22 - Hardware PTP
//
// Everything between the CMAC's user-side ports and the PTP firmware:
//   ptp_servo_clock_top (servo + adjustable clock + TX->RX time-of-day copy)
//   ptp_mac_mailbox     (PTP frames and their CMAC timestamps)
// behind ONE AXI4-Lite slave, so wherever the firmware runs (soft CPU, or the
// host over PCIe/XRT) only the wrapper that drives this port changes.
//
//   0x000-0x0FF  servo / clock registers (rtl/ptp_servo_axil.sv)
//   0x100-0x3FF  frame mailbox           (rtl/ptp_mac_mailbox.sv)
//
// Clocks (as in AMD's CMAC example design):
//   tx_clk          gt_txusrclk2; also drives the CMAC's rx_clk input, so the
//                   AXI4-Stream RX/TX, the timestamps and this AXI4-Lite port
//                   all live here (322.27 MHz)
//   rx_serdes_clk0  gt_rxusrclk2: only ctl_rx_systemtimerin lives here
// =============================================================================
`timescale 1ns/1ps

module ptp_nic_core #(
    parameter logic [63:0] NOMINAL_INC_Q32 = 64'd13327413670,   // 3.10303 ns per tx_clk
    parameter integer RX_DEPTH = 4,
    parameter integer TXTS_DEPTH = 4
)(
    input  logic         tx_clk,
    input  logic         rx_serdes_clk0,
    input  logic         arst,

    // AXI4-Lite slave (tx_clk)
    input  logic [9:0]   s_axil_awaddr,
    input  logic         s_axil_awvalid,
    output logic         s_axil_awready,
    input  logic [31:0]  s_axil_wdata,
    input  logic [3:0]   s_axil_wstrb,
    input  logic         s_axil_wvalid,
    output logic         s_axil_wready,
    output logic [1:0]   s_axil_bresp,
    output logic         s_axil_bvalid,
    input  logic         s_axil_bready,
    input  logic [9:0]   s_axil_araddr,
    input  logic         s_axil_arvalid,
    output logic         s_axil_arready,
    output logic [31:0]  s_axil_rdata,
    output logic [1:0]   s_axil_rresp,
    output logic         s_axil_rvalid,
    input  logic         s_axil_rready,

    // CMAC user side
    input  logic         rx_axis_tvalid,
    input  logic [511:0] rx_axis_tdata,
    input  logic [63:0]  rx_axis_tkeep,
    input  logic         rx_axis_tlast,
    input  logic         rx_axis_tuser,
    input  logic [79:0]  rx_ptp_tstamp_out,
    input  logic         stat_rx_aligned,
    output logic         tx_axis_tvalid,
    input  logic         tx_axis_tready,
    output logic [511:0] tx_axis_tdata,
    output logic [63:0]  tx_axis_tkeep,
    output logic         tx_axis_tlast,
    output logic         tx_axis_tuser,
    output logic [1:0]   tx_ptp_1588op_in,
    output logic [15:0]  tx_ptp_tag_field_in,
    input  logic         tx_ptp_tstamp_valid_out,
    input  logic [15:0]  tx_ptp_tstamp_tag_out,
    input  logic [79:0]  tx_ptp_tstamp_out,
    output logic [79:0]  ctl_tx_systemtimerin,    // tx_clk
    output logic [79:0]  ctl_rx_systemtimerin,    // rx_serdes_clk0

    // status (tx_clk unless noted)
    output logic         tx_rst,
    output logic         tx_time_valid,
    output logic         rx_time_valid,          // rx_serdes_clk0
    output logic         clock_cmd_error
);
    // servo / clock
    logic [7:0]  s0_awaddr, s0_araddr;
    logic        s0_awvalid, s0_awready, s0_wvalid, s0_wready, s0_bvalid, s0_bready;
    logic        s0_arvalid, s0_arready, s0_rvalid, s0_rready;
    logic [1:0]  s0_bresp, s0_rresp;
    logic [31:0] s0_rdata;
    // mailbox
    logic [9:0]  s1_awaddr, s1_araddr;
    logic        s1_awvalid, s1_awready, s1_wvalid, s1_wready, s1_bvalid, s1_bready;
    logic        s1_arvalid, s1_arready, s1_rvalid, s1_rready;
    logic [1:0]  s1_bresp, s1_rresp;
    logic [31:0] s1_rdata;
    logic [31:0] m_wdata;
    logic [3:0]  m_wstrb;

    ptp_axil_split split (
        .clk(tx_clk), .rst(tx_rst),
        .s_awaddr(s_axil_awaddr), .s_awvalid(s_axil_awvalid), .s_awready(s_axil_awready),
        .s_wdata(s_axil_wdata), .s_wstrb(s_axil_wstrb), .s_wvalid(s_axil_wvalid),
        .s_wready(s_axil_wready), .s_bresp(s_axil_bresp), .s_bvalid(s_axil_bvalid),
        .s_bready(s_axil_bready), .s_araddr(s_axil_araddr), .s_arvalid(s_axil_arvalid),
        .s_arready(s_axil_arready), .s_rdata(s_axil_rdata), .s_rresp(s_axil_rresp),
        .s_rvalid(s_axil_rvalid), .s_rready(s_axil_rready),
        .m0_awaddr(s0_awaddr), .m0_awvalid(s0_awvalid), .m0_awready(s0_awready),
        .m0_wvalid(s0_wvalid), .m0_wready(s0_wready), .m0_bresp(s0_bresp),
        .m0_bvalid(s0_bvalid), .m0_bready(s0_bready), .m0_araddr(s0_araddr),
        .m0_arvalid(s0_arvalid), .m0_arready(s0_arready), .m0_rdata(s0_rdata),
        .m0_rresp(s0_rresp), .m0_rvalid(s0_rvalid), .m0_rready(s0_rready),
        .m1_awaddr(s1_awaddr), .m1_awvalid(s1_awvalid), .m1_awready(s1_awready),
        .m1_wvalid(s1_wvalid), .m1_wready(s1_wready), .m1_bresp(s1_bresp),
        .m1_bvalid(s1_bvalid), .m1_bready(s1_bready), .m1_araddr(s1_araddr),
        .m1_arvalid(s1_arvalid), .m1_arready(s1_arready), .m1_rdata(s1_rdata),
        .m1_rresp(s1_rresp), .m1_rvalid(s1_rvalid), .m1_rready(s1_rready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb)
    );

    logic [31:0] tx_phase_epoch, rx_phase_epoch;
    logic        sample_done, step_busy, step_overrun;
    ptp_servo_clock_top #(.NOMINAL_INC_Q32(NOMINAL_INC_Q32)) servo_clock (
        .tx_clk(tx_clk), .rx_serdes_clk0(rx_serdes_clk0), .arst(arst),
        .s_axil_awaddr(s0_awaddr), .s_axil_awvalid(s0_awvalid), .s_axil_awready(s0_awready),
        .s_axil_wdata(m_wdata), .s_axil_wstrb(m_wstrb), .s_axil_wvalid(s0_wvalid),
        .s_axil_wready(s0_wready), .s_axil_bresp(s0_bresp), .s_axil_bvalid(s0_bvalid),
        .s_axil_bready(s0_bready), .s_axil_araddr(s0_araddr), .s_axil_arvalid(s0_arvalid),
        .s_axil_arready(s0_arready), .s_axil_rdata(s0_rdata), .s_axil_rresp(s0_rresp),
        .s_axil_rvalid(s0_rvalid), .s_axil_rready(s0_rready),
        .ctl_tx_systemtimerin(ctl_tx_systemtimerin), .ctl_rx_systemtimerin(ctl_rx_systemtimerin),
        .tx_time_valid(tx_time_valid), .rx_time_valid(rx_time_valid),
        .tx_phase_epoch(tx_phase_epoch), .rx_phase_epoch(rx_phase_epoch),
        .sample_done(sample_done), .step_busy(step_busy), .step_overrun(step_overrun),
        .clock_cmd_error(clock_cmd_error), .tx_rst(tx_rst)
    );

    ptp_mac_mailbox #(.RX_DEPTH(RX_DEPTH), .TXTS_DEPTH(TXTS_DEPTH)) mailbox (
        .clk(tx_clk), .rst(tx_rst),
        .s_axil_awaddr(s1_awaddr), .s_axil_awvalid(s1_awvalid), .s_axil_awready(s1_awready),
        .s_axil_wdata(m_wdata), .s_axil_wstrb(m_wstrb), .s_axil_wvalid(s1_wvalid),
        .s_axil_wready(s1_wready), .s_axil_bresp(s1_bresp), .s_axil_bvalid(s1_bvalid),
        .s_axil_bready(s1_bready), .s_axil_araddr(s1_araddr), .s_axil_arvalid(s1_arvalid),
        .s_axil_arready(s1_arready), .s_axil_rdata(s1_rdata), .s_axil_rresp(s1_rresp),
        .s_axil_rvalid(s1_rvalid), .s_axil_rready(s1_rready),
        .rx_axis_tvalid(rx_axis_tvalid), .rx_axis_tdata(rx_axis_tdata),
        .rx_axis_tkeep(rx_axis_tkeep), .rx_axis_tlast(rx_axis_tlast),
        .rx_axis_tuser(rx_axis_tuser), .rx_ptp_tstamp_out(rx_ptp_tstamp_out),
        .stat_rx_aligned(stat_rx_aligned),
        .tx_axis_tvalid(tx_axis_tvalid), .tx_axis_tready(tx_axis_tready),
        .tx_axis_tdata(tx_axis_tdata), .tx_axis_tkeep(tx_axis_tkeep),
        .tx_axis_tlast(tx_axis_tlast), .tx_axis_tuser(tx_axis_tuser),
        .tx_ptp_1588op_in(tx_ptp_1588op_in), .tx_ptp_tag_field_in(tx_ptp_tag_field_in),
        .tx_ptp_tstamp_valid_out(tx_ptp_tstamp_valid_out),
        .tx_ptp_tstamp_tag_out(tx_ptp_tstamp_tag_out), .tx_ptp_tstamp_out(tx_ptp_tstamp_out),
        .clk_epoch(tx_phase_epoch)
    );
endmodule
