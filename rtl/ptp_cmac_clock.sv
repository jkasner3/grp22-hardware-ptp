`timescale 1ns/1ps
module ptp_cmac_clock #(
    parameter logic [63:0] NOMINAL_INC_Q32 = 64'd13327413670,
    parameter logic signed [31:0] MAX_RATE_ADJ_Q32 = 32'sd500000000,
    parameter logic [63:0] RATE_COEFF_Q32 = (NOMINAL_INC_Q32 * 64'd1024 + 64'd7812) / 64'd15625,
    parameter integer SYNC_INTERVAL = 1024,
    parameter integer RX_TIMEOUT_CYCLES = 8192,
    // TX sample -> RX counter latency: 2-flop req sync + capture + compensation register
    // + apply = 5.5 cycles on average (was 4.5 before the compensation was registered).
    parameter logic [63:0] CDC_COMP_Q32 = (NOMINAL_INC_Q32 * 64'd11) / 64'd2
)(
    input logic tx_clk,
    input logic rx_serdes_clk0,
    input logic arst,
    input logic set_valid,
    input logic [79:0] set_tod,
    input logic step_valid,
    input logic signed [63:0] step_ns,
    input logic freq_valid,
    input logic signed [31:0] freq_scaled_ppm,
    output logic [79:0] ctl_tx_systemtimerin,
    output logic [79:0] ctl_rx_systemtimerin,
    output logic tx_time_valid,
    output logic rx_time_valid,
    output logic [31:0] tx_phase_epoch,
    output logic [31:0] rx_phase_epoch,
    output logic cmd_error,
    output logic step_busy,step_overrun,tx_rst
);
    localparam integer SYNC_W = $clog2(SYNC_INTERVAL+1);
    localparam integer TIMEOUT_W = $clog2(RX_TIMEOUT_CYCLES+1);
    localparam logic [SYNC_W-1:0] SYNC_LAST = SYNC_W'(SYNC_INTERVAL-1);
    localparam logic [TIMEOUT_W-1:0] TIMEOUT_LIMIT = TIMEOUT_W'(RX_TIMEOUT_CYCLES);
    localparam logic [64:0] SECOND_Q32 = {1'b0,32'd1000000000,32'd0};

    (* ASYNC_REG = "TRUE" *) logic [1:0] tx_reset_sync, rx_reset_sync;
    logic rx_rst;
    always_ff @(posedge tx_clk or posedge arst) begin
        if (arst) tx_reset_sync <= 2'b11;
        else tx_reset_sync <= {tx_reset_sync[0],1'b0};
    end
    always_ff @(posedge rx_serdes_clk0 or posedge arst) begin
        if (arst) rx_reset_sync <= 2'b11;
        else rx_reset_sync <= {rx_reset_sync[0],1'b0};
    end
    assign tx_rst = tx_reset_sync[1];
    assign rx_rst = rx_reset_sync[1];

    logic [111:0] tx_q32;
    logic tx_clock_valid;
    assign tx_time_valid = tx_clock_valid && !tx_rst;
    logic rate_valid,step_apply;
    logic signed [31:0] rate_adj_q32,step_remainder;
    logic signed [47:0] step_seconds;
    ptp_clock_commands #(.NOMINAL_INC_Q32(NOMINAL_INC_Q32),.RATE_COEFF_Q32(RATE_COEFF_Q32)) commands (
        .clk(tx_clk),.rst(tx_rst),.freq_valid(freq_valid),.freq_scaled_ppm(freq_scaled_ppm),
        .step_valid(step_valid),.step_ns(step_ns),.rate_valid(rate_valid),
        .rate_adj_q32(rate_adj_q32),.step_apply(step_apply),.step_busy(step_busy),
        .overrun(step_overrun),.step_seconds(step_seconds),.step_remainder(step_remainder)
    );
    logic signed [31:0] tx_rate;
    logic [31:0] tx_epoch;
    assign tx_phase_epoch = tx_epoch;
    ptp_clock #(.NOMINAL_INC_Q32(NOMINAL_INC_Q32),
                .MAX_RATE_ADJ_Q32(MAX_RATE_ADJ_Q32),.START_VALID(1'b1)) tx_clock_inst (
                    .clk(tx_clk),.rst(tx_rst),.set_valid(set_valid),
                    .set_time_q32({set_tod,32'd0}),.set_monotonic(1'b0),
                    .step_valid(step_apply),.step_seconds(step_seconds),.step_ns(step_remainder),.rate_valid(rate_valid),
                    .rate_adj_q32(rate_adj_q32),.time_q32(tx_q32),
                    .time_tod(ctl_tx_systemtimerin),.time_valid(tx_clock_valid),
                    .active_rate_q32(tx_rate),.phase_epoch(tx_epoch),.cmd_error(cmd_error)
    );

    logic [175:0] tx_payload, rx_payload;
    logic req, ack;
    (* ASYNC_REG = "TRUE" *) logic [1:0] req_sync, ack_sync;
    logic [SYNC_W-1:0] sync_count;
    logic [31:0] sent_epoch;
    logic signed [31:0] sent_rate;
    logic rx_pending;

    always_ff @(posedge tx_clk) begin
        if (tx_rst) begin
            tx_payload <= '0;
            req <= 1'b0;
            ack_sync <= '0;
            sync_count <= SYNC_LAST;
            sent_epoch <= '0;
            sent_rate <= '0;
        end else begin
            ack_sync <= {ack_sync[0],ack};
            if (sync_count < SYNC_LAST) sync_count <= sync_count + 1'b1;
            if (tx_time_valid && (req == ack_sync[1]) && ((sync_count == SYNC_LAST) || (sent_epoch != tx_epoch) || (sent_rate != tx_rate))) begin
                tx_payload <= {tx_epoch,tx_rate,tx_q32};
                req <= !req;
                sync_count <= '0;
                sent_epoch <= tx_epoch;
                sent_rate <= tx_rate;
            end
        end
    end

    logic [31:0] rx_last_epoch;
    assign rx_phase_epoch = rx_last_epoch;
    logic [TIMEOUT_W-1:0] rx_age;
    logic rx_clock_valid;
    logic [47:0] compensated_seconds;
    logic [111:0] compensated_time;
    logic [111:0] rx_q32_unused;
    logic signed [31:0] rx_rate_unused;
    logic [31:0] rx_epoch_unused;
    logic rx_error_unused;
    logic rx_apply, rx_mono;            // registered set (see below)
    logic [31:0] rx_set_epoch;
    logic [111:0] rx_set_time;
    logic signed [31:0] rx_set_rate;
    assign rx_time_valid = rx_clock_valid && (rx_age < TIMEOUT_LIMIT) && !rx_rst;

    always_ff @(posedge rx_serdes_clk0) begin
        if (rx_rst) begin
            req_sync <= '0;
            ack <= 1'b0;
            rx_payload <= '0;
            rx_pending <= 1'b0;
            rx_last_epoch <= '0;
            rx_age <= TIMEOUT_LIMIT;
        end else begin
            req_sync <= {req_sync[0],req};
            rx_pending <= 1'b0;
            if (req_sync[1] != ack) begin
                rx_payload <= tx_payload;
                rx_pending <= 1'b1;
                ack <= req_sync[1];
            end
            // Epoch and validity change on the edge the new time is applied, so
            // rx_phase_epoch / rx_time_valid always describe ctl_rx_systemtimerin.
            if (rx_apply) begin
                rx_last_epoch <= rx_set_epoch;
                rx_age <= '0;
            end else if (rx_age < TIMEOUT_LIMIT) begin
                rx_age <= rx_age + 1'b1;
            end
        end
    end

    // Latency compensation, registered (timing): sub + COMP and sub + COMP - 1 s are
    // computed in parallel and the sign picks one. The monotonic flag, rate and epoch
    // are captured in the same cycle; rx_last_epoch only moves when the set is applied.
    localparam logic signed [65:0] COMP0 = $signed({2'b00,CDC_COMP_Q32});
    localparam logic signed [65:0] COMP1 = COMP0 - $signed({1'b0,SECOND_Q32});
    logic signed [65:0] comp0, comp1;
    always_comb begin
        comp0 = $signed({2'b00,rx_payload[63:0]}) + COMP0;   // two independent adders
        comp1 = $signed({2'b00,rx_payload[63:0]}) + COMP1;
        compensated_seconds = comp1[65] ? rx_payload[111:64] : rx_payload[111:64] + 48'd1;
        compensated_time = {compensated_seconds, comp1[65] ? comp0[63:0] : comp1[63:0]};
    end

    always_ff @(posedge rx_serdes_clk0) begin
        if (rx_rst) begin
            rx_apply <= 1'b0;
            rx_mono <= 1'b0;
            rx_set_epoch <= '0;
            rx_set_time <= '0;
            rx_set_rate <= '0;
        end else begin
            rx_apply <= rx_pending;
            if (rx_pending) begin
                rx_mono <= rx_time_valid && (rx_last_epoch == rx_payload[175:144]);
                rx_set_epoch <= rx_payload[175:144];
                rx_set_time <= compensated_time;
                rx_set_rate <= $signed(rx_payload[143:112]);
            end
        end
    end

    ptp_clock #(.NOMINAL_INC_Q32(NOMINAL_INC_Q32),
                .MAX_RATE_ADJ_Q32(MAX_RATE_ADJ_Q32)) rx_clock_inst (
                    .clk(rx_serdes_clk0),.rst(rx_rst),.set_valid(rx_apply),
                    .set_time_q32(rx_set_time),
                    .set_monotonic(rx_mono),
                    .step_valid(1'b0),.step_seconds(48'sd0),.step_ns(32'sd0),.rate_valid(rx_apply),
                    .rate_adj_q32(rx_set_rate),.time_q32(rx_q32_unused),
                    .time_tod(ctl_rx_systemtimerin),.time_valid(rx_clock_valid),
                    .active_rate_q32(rx_rate_unused),.phase_epoch(rx_epoch_unused),
                    .cmd_error(rx_error_unused)
    );
endmodule
