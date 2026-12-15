`timescale 1ns/1ps
module ptp_servo_clock_top #(
    parameter logic [63:0] NOMINAL_INC_Q32 = 64'd13327413670,
    parameter logic [63:0] RATE_COEFF_Q32 = (NOMINAL_INC_Q32 * 64'd1024 + 64'd7812) / 64'd15625,
    parameter integer SYNC_INTERVAL = 1024,
    parameter integer RX_TIMEOUT_CYCLES = 8192,
    parameter logic [63:0] CDC_COMP_Q32 = (NOMINAL_INC_Q32 * 64'd11) / 64'd2   // see ptp_cmac_clock
)(
    input logic         tx_clk, rx_serdes_clk0,arst,
    input  logic [7:0]  s_axil_awaddr,
    input  logic        s_axil_awvalid,
    output logic        s_axil_awready,
    input  logic [31:0] s_axil_wdata,
    input  logic [3:0]  s_axil_wstrb,
    input  logic        s_axil_wvalid,
    output logic        s_axil_wready,
    output logic [1:0]  s_axil_bresp,
    output logic        s_axil_bvalid,
    input  logic        s_axil_bready,
    input  logic [7:0]  s_axil_araddr,
    input  logic        s_axil_arvalid,
    output logic        s_axil_arready,
    output logic [31:0] s_axil_rdata,
    output logic [1:0]  s_axil_rresp,
    output logic        s_axil_rvalid,
    input  logic        s_axil_rready,
    output logic [79:0] ctl_tx_systemtimerin, ctl_rx_systemtimerin,
    output logic        tx_time_valid, rx_time_valid,
    output logic [31:0] tx_phase_epoch, rx_phase_epoch,
    output logic        sample_done,step_busy, step_overrun,clock_cmd_error,
    output logic        tx_rst
);
    logic freq_valid,step_valid;
    logic signed [31:0] freq_scaled_ppm;
    logic signed [63:0] step_ns;
    // rx_time_valid is combinational in the RX domain: register it there so only a
    // flop output reaches the servo's 2-flop synchronizer (no glitches across the CDC).
    logic rx_time_valid_q;
    always_ff @(posedge rx_serdes_clk0) rx_time_valid_q <= rx_time_valid;
    ptp_servo_axil servo (
        .clk(tx_clk),.rst_n(!tx_rst),
        .s_axil_awaddr(s_axil_awaddr),
        .s_axil_awvalid(s_axil_awvalid),
        .s_axil_awready(s_axil_awready),
        .s_axil_wdata(s_axil_wdata),
        .s_axil_wstrb(s_axil_wstrb),
        .s_axil_wvalid(s_axil_wvalid),
        .s_axil_wready(s_axil_wready),
        .s_axil_bresp(s_axil_bresp),
        .s_axil_bvalid(s_axil_bvalid),
        .s_axil_bready(s_axil_bready),
        .s_axil_araddr(s_axil_araddr),
        .s_axil_arvalid(s_axil_arvalid),
        .s_axil_arready(s_axil_arready),
        .s_axil_rdata(s_axil_rdata),
        .s_axil_rresp(s_axil_rresp),
        .s_axil_rvalid(s_axil_rvalid),
        .s_axil_rready(s_axil_rready),
        .freq_valid(freq_valid), .freq_scaled_ppm(freq_scaled_ppm),
        .step_valid(step_valid), .step_ns(step_ns), .sample_done(sample_done),
        .clk_epoch(tx_phase_epoch), .clk_tx_time_valid(tx_time_valid),
        .clk_rx_time_valid(rx_time_valid_q), .clk_step_busy(step_busy),
        .clk_step_overrun(step_overrun), .clk_cmd_error(clock_cmd_error)
    );
    ptp_cmac_clock #(.NOMINAL_INC_Q32(NOMINAL_INC_Q32),.RATE_COEFF_Q32(RATE_COEFF_Q32),
        .SYNC_INTERVAL(SYNC_INTERVAL),.RX_TIMEOUT_CYCLES(RX_TIMEOUT_CYCLES),.CDC_COMP_Q32(CDC_COMP_Q32)) clock_unit (
            .tx_clk(tx_clk),.rx_serdes_clk0(rx_serdes_clk0),.arst(arst),
            .set_valid(1'b0),.set_tod(80'd0),
            .step_valid(step_valid),.step_ns(step_ns),.freq_valid(freq_valid),.freq_scaled_ppm(freq_scaled_ppm),
            .ctl_tx_systemtimerin(ctl_tx_systemtimerin),.ctl_rx_systemtimerin(ctl_rx_systemtimerin),
            .tx_time_valid(tx_time_valid),.rx_time_valid(rx_time_valid),.tx_phase_epoch(tx_phase_epoch),
            .rx_phase_epoch(rx_phase_epoch),.cmd_error(clock_cmd_error),.step_busy(step_busy),
            .step_overrun(step_overrun),.tx_rst(tx_rst)
    );
endmodule
