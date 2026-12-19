// =============================================================================
// ptp_cmac_subsystem.sv
// IE 421 Group 22 - Hardware PTP
//
// The whole PTP datapath for one U55C QSFP28 port, ready to drop into either
// firmware host:
//   - a Vivado block design with a soft processor (MicroBlaze) or a PCIe bridge, or
//   - a Vitis RTL kernel on the U55C XRT shell (s_axil = s_axi_control)
//
//   QSFP28 <-> cmac_ptp (100G CMAC, CAUI-4, RS-FEC, 1588 two-step)
//               <-> ptp_nic_core (servo + adjustable clock + frame mailbox)
//                    <-> axil_cc (AXI4-Lite clock converter) <-> s_axil (firmware)
//
// The firmware sees one AXI4-Lite slave (10-bit byte addresses): the servo at
// 0x000-0x0FF (docs/servo.md) and the frame mailbox at 0x100-0x3FF
// (rtl/ptp_mac_mailbox.sv). The IP comes from hw/ip.tcl.
//
// Link bring-up follows AMD's CMAC example design: RX enabled once out of
// reset; while RX is not aligned, TX sends remote fault only; once aligned,
// TX is enabled.
// =============================================================================
`timescale 1ns/1ps

module ptp_cmac_subsystem #(
    parameter bit RSFEC = 1'b1      // must match the link partner (ethtool --set-fec)
)(
    // QSFP28 (U55C QSFP0)
    input  logic        gt_ref_clk_p,      // 161.1328125 MHz
    input  logic        gt_ref_clk_n,
    input  logic [3:0]  gt_rxp_in,
    input  logic [3:0]  gt_rxn_in,
    output logic [3:0]  gt_txp_out,
    output logic [3:0]  gt_txn_out,

    input  logic        init_clk,          // free-running 100 MHz (CMAC init / DRP)
    input  logic        sys_reset,         // active high, init_clk domain
    input  logic [2:0]  gt_loopback,       // per-lane GT loopback (3'b010 = near-end PMA), 0 for the cable

    // Firmware AXI4-Lite slave
    input  logic        s_axil_aclk,
    input  logic        s_axil_aresetn,
    input  logic [9:0]  s_axil_awaddr,
    input  logic        s_axil_awvalid,
    output logic        s_axil_awready,
    input  logic [31:0] s_axil_wdata,
    input  logic [3:0]  s_axil_wstrb,
    input  logic        s_axil_wvalid,
    output logic        s_axil_wready,
    output logic [1:0]  s_axil_bresp,
    output logic        s_axil_bvalid,
    input  logic        s_axil_bready,
    input  logic [9:0]  s_axil_araddr,
    input  logic        s_axil_arvalid,
    output logic        s_axil_arready,
    output logic [31:0] s_axil_rdata,
    output logic [1:0]  s_axil_rresp,
    output logic        s_axil_rvalid,
    input  logic        s_axil_rready,

    // Status (tx_clk domain except gt_powergood)
    output logic        link_up,
    output logic        tx_time_valid,
    output logic [3:0]  gt_powergood
);
    logic tx_clk, rx_serdes_clk0, usr_tx_reset, usr_rx_reset;

    // CMAC user side
    logic         rx_axis_tvalid, rx_axis_tlast, rx_axis_tuser;
    logic [511:0] rx_axis_tdata;
    logic [63:0]  rx_axis_tkeep;
    logic [79:0]  rx_ptp_tstamp_out;
    logic         tx_axis_tvalid, tx_axis_tready, tx_axis_tlast, tx_axis_tuser;
    logic [511:0] tx_axis_tdata;
    logic [63:0]  tx_axis_tkeep;
    logic [1:0]   tx_ptp_1588op_in;
    logic [15:0]  tx_ptp_tag_field_in, tx_ptp_tstamp_tag_out;
    logic         tx_ptp_tstamp_valid_out;
    logic [79:0]  tx_ptp_tstamp_out;
    logic [79:0]  ctl_tx_systemtimerin, ctl_rx_systemtimerin;
    logic         stat_rx_aligned;

    // ------------------------------------------------------------ link control
    (* ASYNC_REG = "TRUE" *) logic [1:0] aligned_sync;
    logic ctl_tx_enable, ctl_tx_send_rfi;
    always_ff @(posedge tx_clk) begin
        if (usr_tx_reset) begin
            aligned_sync    <= 2'b00;
            ctl_tx_enable   <= 1'b0;
            ctl_tx_send_rfi <= 1'b0;
        end else begin
            aligned_sync    <= {aligned_sync[0], stat_rx_aligned};
            ctl_tx_enable   <= aligned_sync[1];
            ctl_tx_send_rfi <= !aligned_sync[1];   // remote fault only while RX is down (IEEE)
        end
    end
    assign link_up = aligned_sync[1];

    // ------------------------------------------------------------ CMAC
    cmac_ptp cmac (
        .gt_rxp_in(gt_rxp_in), .gt_rxn_in(gt_rxn_in),
        .gt_txp_out(gt_txp_out), .gt_txn_out(gt_txn_out),
        .gt_txusrclk2(tx_clk), .gt_rxusrclk2(rx_serdes_clk0),
        .gt_loopback_in({4{gt_loopback}}),
        .gt_ref_clk_out(), .gt_rxrecclkout(), .gt_powergoodout(gt_powergood),
        .gtwiz_reset_tx_datapath(1'b0), .gtwiz_reset_rx_datapath(1'b0),
        .sys_reset(sys_reset),
        .gt_ref_clk_p(gt_ref_clk_p), .gt_ref_clk_n(gt_ref_clk_n),
        .init_clk(init_clk),

        .ctl_tx_rsfec_enable(RSFEC), .ctl_rx_rsfec_enable(RSFEC),
        .ctl_rsfec_ieee_error_indication_mode(RSFEC),
        .ctl_rx_rsfec_enable_correction(RSFEC), .ctl_rx_rsfec_enable_indication(RSFEC),
        .stat_rx_rsfec_am_lock0(), .stat_rx_rsfec_am_lock1(), .stat_rx_rsfec_am_lock2(),
        .stat_rx_rsfec_am_lock3(), .stat_rx_rsfec_corrected_cw_inc(), .stat_rx_rsfec_cw_inc(),
        .stat_rx_rsfec_err_count0_inc(), .stat_rx_rsfec_err_count1_inc(),
        .stat_rx_rsfec_err_count2_inc(), .stat_rx_rsfec_err_count3_inc(),
        .stat_rx_rsfec_hi_ser(), .stat_rx_rsfec_lane_alignment_status(),
        .stat_rx_rsfec_lane_fill_0(), .stat_rx_rsfec_lane_fill_1(),
        .stat_rx_rsfec_lane_fill_2(), .stat_rx_rsfec_lane_fill_3(),
        .stat_rx_rsfec_lane_mapping(), .stat_rx_rsfec_uncorrected_cw_inc(),

        // RX user interface: rx_clk = TX user clock, as in AMD's example design
        .rx_clk(tx_clk), .core_rx_reset(1'b0), .usr_rx_reset(usr_rx_reset),
        .rx_axis_tvalid(rx_axis_tvalid), .rx_axis_tdata(rx_axis_tdata),
        .rx_axis_tlast(rx_axis_tlast), .rx_axis_tkeep(rx_axis_tkeep),
        .rx_axis_tuser(rx_axis_tuser), .rx_preambleout(),
        .ctl_rx_systemtimerin(ctl_rx_systemtimerin),
        .rx_ptp_tstamp_out(rx_ptp_tstamp_out), .rx_ptp_pcslane_out(),
        .ctl_rx_enable(1'b1), .ctl_rx_force_resync(1'b0), .ctl_rx_test_pattern(1'b0),
        .stat_rx_aligned(stat_rx_aligned),

        // TX user interface
        .core_tx_reset(1'b0), .usr_tx_reset(usr_tx_reset),
        .tx_axis_tready(tx_axis_tready), .tx_axis_tvalid(tx_axis_tvalid),
        .tx_axis_tdata(tx_axis_tdata), .tx_axis_tlast(tx_axis_tlast),
        .tx_axis_tkeep(tx_axis_tkeep), .tx_axis_tuser(tx_axis_tuser),
        .tx_ovfout(), .tx_unfout(), .tx_preamblein(56'd0),
        .ctl_tx_systemtimerin(ctl_tx_systemtimerin),
        .tx_ptp_1588op_in(tx_ptp_1588op_in), .tx_ptp_tag_field_in(tx_ptp_tag_field_in),
        .tx_ptp_tstamp_valid_out(tx_ptp_tstamp_valid_out), .tx_ptp_pcslane_out(),
        .tx_ptp_tstamp_tag_out(tx_ptp_tstamp_tag_out), .tx_ptp_tstamp_out(tx_ptp_tstamp_out),
        .ctl_tx_enable(ctl_tx_enable), .ctl_tx_send_idle(1'b0),
        .ctl_tx_send_rfi(ctl_tx_send_rfi), .ctl_tx_send_lfi(1'b0), .ctl_tx_test_pattern(1'b0),

        .core_drp_reset(1'b0), .drp_clk(init_clk), .drp_addr(10'd0), .drp_di(16'd0),
        .drp_en(1'b0), .drp_we(1'b0), .drp_do(), .drp_rdy()
        // Every input is driven above; unused status/statistics outputs are left
        // unconnected (omitted).
    );

    // ------------------------------------------------------------ firmware bus CDC
    logic        tx_rst;
    logic [9:0]  c_awaddr, c_araddr;
    logic        c_awvalid, c_awready, c_wvalid, c_wready, c_bvalid, c_bready;
    logic        c_arvalid, c_arready, c_rvalid, c_rready;
    logic [31:0] c_wdata, c_rdata;
    logic [3:0]  c_wstrb;
    logic [1:0]  c_bresp, c_rresp;
    axil_cc bus_cc (
        .s_axi_aclk(s_axil_aclk), .s_axi_aresetn(s_axil_aresetn),
        .s_axi_awaddr(s_axil_awaddr), .s_axi_awprot(3'b000), .s_axi_awvalid(s_axil_awvalid),
        .s_axi_awready(s_axil_awready), .s_axi_wdata(s_axil_wdata), .s_axi_wstrb(s_axil_wstrb),
        .s_axi_wvalid(s_axil_wvalid), .s_axi_wready(s_axil_wready), .s_axi_bresp(s_axil_bresp),
        .s_axi_bvalid(s_axil_bvalid), .s_axi_bready(s_axil_bready), .s_axi_araddr(s_axil_araddr),
        .s_axi_arprot(3'b000), .s_axi_arvalid(s_axil_arvalid), .s_axi_arready(s_axil_arready),
        .s_axi_rdata(s_axil_rdata), .s_axi_rresp(s_axil_rresp), .s_axi_rvalid(s_axil_rvalid),
        .s_axi_rready(s_axil_rready),
        .m_axi_aclk(tx_clk), .m_axi_aresetn(!tx_rst),
        .m_axi_awaddr(c_awaddr), .m_axi_awprot(), .m_axi_awvalid(c_awvalid),
        .m_axi_awready(c_awready), .m_axi_wdata(c_wdata), .m_axi_wstrb(c_wstrb),
        .m_axi_wvalid(c_wvalid), .m_axi_wready(c_wready), .m_axi_bresp(c_bresp),
        .m_axi_bvalid(c_bvalid), .m_axi_bready(c_bready), .m_axi_araddr(c_araddr),
        .m_axi_arprot(), .m_axi_arvalid(c_arvalid), .m_axi_arready(c_arready),
        .m_axi_rdata(c_rdata), .m_axi_rresp(c_rresp), .m_axi_rvalid(c_rvalid),
        .m_axi_rready(c_rready)
    );

    // ------------------------------------------------------------ PTP core
    // Reset only with the board or the GT TX path: the time of day must survive
    // the cable being unplugged (usr_rx_reset).
    ptp_nic_core core (
        .tx_clk(tx_clk), .rx_serdes_clk0(rx_serdes_clk0), .arst(usr_tx_reset),
        .s_axil_awaddr(c_awaddr), .s_axil_awvalid(c_awvalid), .s_axil_awready(c_awready),
        .s_axil_wdata(c_wdata), .s_axil_wstrb(c_wstrb), .s_axil_wvalid(c_wvalid),
        .s_axil_wready(c_wready), .s_axil_bresp(c_bresp), .s_axil_bvalid(c_bvalid),
        .s_axil_bready(c_bready), .s_axil_araddr(c_araddr), .s_axil_arvalid(c_arvalid),
        .s_axil_arready(c_arready), .s_axil_rdata(c_rdata), .s_axil_rresp(c_rresp),
        .s_axil_rvalid(c_rvalid), .s_axil_rready(c_rready),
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
        .ctl_tx_systemtimerin(ctl_tx_systemtimerin), .ctl_rx_systemtimerin(ctl_rx_systemtimerin),
        .tx_rst(tx_rst), .tx_time_valid(tx_time_valid), .rx_time_valid(),
        .clock_cmd_error()
    );
endmodule
