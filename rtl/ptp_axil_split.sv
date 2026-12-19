// =============================================================================
// ptp_axil_split.sv
// IE 421 Group 22 - Hardware PTP
//
// One AXI4-Lite slave port in, two out, by address: 0x000-0x0FF -> m0 (servo),
// 0x100-0x3FF -> m1 (mailbox). One read and one write may be outstanding at a
// time, so responses can never come back out of order or collide, whatever the
// slaves' latencies. Both slaves must accept AW and W together (as
// ptp_servo_axil and ptp_mac_mailbox do).
// =============================================================================
`timescale 1ns/1ps

module ptp_axil_split (
    input  logic        clk,
    input  logic        rst,
    // from the master
    input  logic [9:0]  s_awaddr,
    input  logic        s_awvalid,
    output logic        s_awready,
    input  logic [31:0] s_wdata,
    input  logic [3:0]  s_wstrb,
    input  logic        s_wvalid,
    output logic        s_wready,
    output logic [1:0]  s_bresp,
    output logic        s_bvalid,
    input  logic        s_bready,
    input  logic [9:0]  s_araddr,
    input  logic        s_arvalid,
    output logic        s_arready,
    output logic [31:0] s_rdata,
    output logic [1:0]  s_rresp,
    output logic        s_rvalid,
    input  logic        s_rready,
    // m0: servo (8-bit addresses)
    output logic [7:0]  m0_awaddr,
    output logic        m0_awvalid,
    input  logic        m0_awready,
    output logic        m0_wvalid,
    input  logic        m0_wready,
    input  logic [1:0]  m0_bresp,
    input  logic        m0_bvalid,
    output logic        m0_bready,
    output logic [7:0]  m0_araddr,
    output logic        m0_arvalid,
    input  logic        m0_arready,
    input  logic [31:0] m0_rdata,
    input  logic [1:0]  m0_rresp,
    input  logic        m0_rvalid,
    output logic        m0_rready,
    // m1: mailbox (full 10-bit addresses)
    output logic [9:0]  m1_awaddr,
    output logic        m1_awvalid,
    input  logic        m1_awready,
    output logic        m1_wvalid,
    input  logic        m1_wready,
    input  logic [1:0]  m1_bresp,
    input  logic        m1_bvalid,
    output logic        m1_bready,
    output logic [9:0]  m1_araddr,
    output logic        m1_arvalid,
    input  logic        m1_arready,
    input  logic [31:0] m1_rdata,
    input  logic [1:0]  m1_rresp,
    input  logic        m1_rvalid,
    output logic        m1_rready,
    // shared write data
    output logic [31:0] m_wdata,
    output logic [3:0]  m_wstrb
);
    logic w_pend, r_pend;
    wire wsel = (s_awaddr[9:8] != 2'b00);
    wire rsel = (s_araddr[9:8] != 2'b00);

    assign m_wdata = s_wdata;
    assign m_wstrb = s_wstrb;
    assign m0_awaddr = s_awaddr[7:0];
    assign m1_awaddr = s_awaddr;
    assign m0_araddr = s_araddr[7:0];
    assign m1_araddr = s_araddr;

    assign m0_awvalid = s_awvalid && !wsel && !w_pend;
    assign m0_wvalid  = s_wvalid  && !wsel && !w_pend;
    assign m1_awvalid = s_awvalid &&  wsel && !w_pend;
    assign m1_wvalid  = s_wvalid  &&  wsel && !w_pend;
    assign s_awready  = !w_pend && (wsel ? m1_awready : m0_awready);
    assign s_wready   = !w_pend && (wsel ? m1_wready  : m0_wready);
    assign s_bvalid   = m0_bvalid || m1_bvalid;
    assign s_bresp    = m1_bvalid ? m1_bresp : m0_bresp;
    assign m0_bready  = s_bready;
    assign m1_bready  = s_bready;

    assign m0_arvalid = s_arvalid && !rsel && !r_pend;
    assign m1_arvalid = s_arvalid &&  rsel && !r_pend;
    assign s_arready  = !r_pend && (rsel ? m1_arready : m0_arready);
    assign s_rvalid   = m0_rvalid || m1_rvalid;
    assign s_rdata    = m1_rvalid ? m1_rdata : m0_rdata;
    assign s_rresp    = m1_rvalid ? m1_rresp : m0_rresp;
    assign m0_rready  = s_rready;
    assign m1_rready  = s_rready;

    always_ff @(posedge clk) begin
        if (rst) begin
            w_pend <= 1'b0;
            r_pend <= 1'b0;
        end else begin
            if (s_awvalid && s_awready && s_wvalid && s_wready) w_pend <= 1'b1;
            else if (s_bvalid && s_bready) w_pend <= 1'b0;
            if (s_arvalid && s_arready) r_pend <= 1'b1;
            else if (s_rvalid && s_rready) r_pend <= 1'b0;
        end
    end
endmodule
