`timescale 1ns/1ps
module ptp_clock #(
    parameter logic [63:0] NOMINAL_INC_Q32 = 64'd13327413670,
    parameter logic signed [31:0] MAX_RATE_ADJ_Q32 = 32'sd500000000,
    parameter bit START_VALID = 1'b0
)(
    input logic clk,
    input logic rst,
    input logic set_valid,
    input logic [111:0] set_time_q32,
    input logic set_monotonic,
    input logic step_valid,
    input logic signed [47:0] step_seconds,
    input logic signed [31:0] step_ns,
    input logic rate_valid,
    input logic signed [31:0] rate_adj_q32,
    output logic [111:0] time_q32,
    output logic [79:0] time_tod,
    output logic time_valid,
    output logic signed [31:0] active_rate_q32,
    output logic [31:0] phase_epoch,
    output logic cmd_error
);
    localparam logic [64:0] SECOND_Q32 = {1'b0,32'd1000000000,32'd0};
    logic [47:0] seconds, seconds_next;
    logic [63:0] subsecond, subsecond_next;
    logic [63:0] increment;
    logic [64:0] tick_sum, tick_normalized;
    logic [47:0] tick_seconds;
    logic signed [33:0] step_sum, step_normalized;
    logic phase_change, valid_next, phase_error, rate_error;
    logic signed [49:0] step_sec_sum;

    assign time_q32 = {seconds,subsecond};
    assign time_tod = {seconds,subsecond[63:32]};
    assign increment = NOMINAL_INC_Q32 + {{32{active_rate_q32[31]}},active_rate_q32};
    assign rate_error = rate_valid && ((rate_adj_q32 > MAX_RATE_ADJ_Q32) || (rate_adj_q32 < -MAX_RATE_ADJ_Q32));

    always_comb begin
        tick_sum = {1'b0,subsecond} + {1'b0,increment};
        tick_seconds = seconds;
        tick_normalized = tick_sum;
        if (tick_sum >= SECOND_Q32) begin
            tick_normalized = tick_sum - SECOND_Q32;
            tick_seconds = seconds + 48'd1;
        end
        seconds_next = tick_seconds;
        subsecond_next = tick_normalized[63:0];
        valid_next = time_valid;
        phase_change = 1'b0;
        phase_error = 1'b0;
        step_sum = $signed({2'b00,tick_normalized[63:32]}) + $signed({{2{step_ns[31]}},step_ns});
        step_normalized = step_sum;
        step_sec_sum = $signed({2'b00,tick_seconds}) + $signed({{2{step_seconds[47]}},step_seconds});
        if (step_sum < 0) step_sec_sum = step_sec_sum - 50'sd1;
        else if (step_sum >= 34'sd1000000000) step_sec_sum = step_sec_sum + 50'sd1;

        if (set_valid) begin
            if (set_time_q32[63:32] >= 32'd1000000000) begin
                phase_error = 1'b1;
            end else begin
                valid_next = 1'b1;
                if (set_monotonic && time_valid && (set_time_q32 < time_q32)) begin
                    seconds_next = seconds;
                    subsecond_next = subsecond;
                end else begin
                    seconds_next = set_time_q32[111:64];
                    subsecond_next = set_time_q32[63:0];
                end
                phase_change = !set_monotonic;
            end
        end else if (step_valid) begin
            if (!time_valid || (step_ns > 32'sd999999999) || (step_ns < -32'sd999999999) || (step_sec_sum < 0) || (step_sec_sum > 50'sd281474976710655)) begin
                phase_error = 1'b1;
            end else begin
                if (step_sum < 0) begin
                    step_normalized = step_sum + 34'sd1000000000;
                end else if (step_sum >= 34'sd1000000000) begin
                    step_normalized = step_sum - 34'sd1000000000;
                end
                seconds_next = step_sec_sum[47:0];
                subsecond_next = {step_normalized[31:0],tick_normalized[31:0]};
                phase_change = 1'b1;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            seconds <= '0;
            subsecond <= '0;
            time_valid <= START_VALID;
            active_rate_q32 <= '0;
            phase_epoch <= '0;
            cmd_error <= 1'b0;
        end else begin
            seconds <= seconds_next;
            subsecond <= subsecond_next;
            time_valid <= valid_next;
            cmd_error <= phase_error || rate_error;
            if (phase_change) phase_epoch <= phase_epoch + 32'd1;
            if (rate_valid && !rate_error) active_rate_q32 <= rate_adj_q32;
        end
    end
endmodule
