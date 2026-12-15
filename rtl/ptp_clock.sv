`timescale 1ns/1ps
// Adjustable PTP time-of-day counter: {seconds[47:0], subsecond ns Q32.32}.
// Every cycle adds NOMINAL_INC_Q32 + active rate; set/step/rate commands take
// effect on the clock edge they are presented (set > step > tick).
//
// Timing structure (322 MHz on the U55C): no long add -> compare -> subtract chains.
//  * increment (= nominal + rate) and increment - k s for k in {-1,1,2} are registers,
//    updated on the same edge as active_rate_q32, so behavior is unchanged.
//  * tick: sub + inc and sub + inc - 1 s are computed in parallel; the sign picks one.
//  * step: V = sub + inc + step_ns*2^32 normalizes to V - m s with m = floor(V / 1 s),
//    m in {-1,0,1,2}. All four candidates (and seconds + step_seconds + m) are computed
//    in parallel and the signs pick m. This equals the two-stage normalization
//    (tick rollover, then ns-field carry/borrow) of the original implementation.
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
    localparam logic signed [67:0] SECOND = 68'sd4294967296000000000;   // 1e9 * 2^32
    localparam logic signed [49:0] SEC_MAX = 50'sd281474976710655;      // 2^48 - 1
    localparam logic signed [67:0] NOM = $signed({4'd0, NOMINAL_INC_Q32});

    logic [47:0] seconds, seconds_next;
    logic [63:0] subsecond, subsecond_next;
    logic phase_change, valid_next, phase_error, rate_error;

    // increment - k*SECOND, k = -1, 0, 1, 2 (registered with active_rate_q32)
    logic signed [67:0] inc_k [4];      // index: 0 -> k=-1, 1 -> k=0, 2 -> k=1, 3 -> k=2
    logic signed [67:0] new_inc;

    assign time_q32 = {seconds,subsecond};
    assign time_tod = {seconds,subsecond[63:32]};
    assign rate_error = rate_valid && ((rate_adj_q32 > MAX_RATE_ADJ_Q32) || (rate_adj_q32 < -MAX_RATE_ADJ_Q32));
    assign new_inc = NOM + 68'(rate_adj_q32);

    // ---- tick: sub + inc, rolled over if >= 1 s
    logic signed [67:0] tick0, tick1;
    logic [63:0] tick_sub;
    logic [47:0] tick_sec;
    always_comb begin
        tick0 = $signed({4'd0, subsecond}) + inc_k[1];
        tick1 = $signed({4'd0, subsecond}) + inc_k[2];
        tick_sub = tick1[67] ? tick0[63:0] : tick1[63:0];
        tick_sec = tick1[67] ? seconds : seconds + 48'd1;
    end

    // ---- step: V - m*SECOND for m = -1..2, seconds + step_seconds + m
    logic signed [67:0] step_v [4];
    logic signed [49:0] step_s [4];
    logic [1:0] m_idx;
    logic signed [67:0] step_sub;
    logic signed [49:0] step_sec;
    logic signed [67:0] step_q32;
    logic signed [49:0] sec_plus_step;
    always_comb begin
        step_q32 = $signed(68'(step_ns)) <<< 32;
        sec_plus_step = $signed({2'd0, seconds}) + 50'(step_seconds);
        step_v[0] = $signed({4'd0, subsecond}) + inc_k[0] + step_q32;
        step_v[1] = $signed({4'd0, subsecond}) + inc_k[1] + step_q32;
        step_v[2] = $signed({4'd0, subsecond}) + inc_k[2] + step_q32;
        step_v[3] = $signed({4'd0, subsecond}) + inc_k[3] + step_q32;
        step_s[0] = sec_plus_step - 50'sd1;
        step_s[1] = sec_plus_step;
        step_s[2] = sec_plus_step + 50'sd1;
        step_s[3] = sec_plus_step + 50'sd2;
        // m = floor(V / 1 s): first candidate (m = -1, 0, 1) whose successor is negative
        if (step_v[1][67])      m_idx = 2'd0;   // V < 0        -> m = -1
        else if (step_v[2][67]) m_idx = 2'd1;   // 0 <= V < 1 s -> m = 0
        else if (step_v[3][67]) m_idx = 2'd2;   // 1 s <= V < 2 s
        else                    m_idx = 2'd3;
        step_sub = step_v[m_idx];
        // Match the original exactly at the 48-bit seconds limit: there the tick's
        // seconds+1 wrapped to 0 before the step was added.
        step_sec = step_s[m_idx] - ((!tick1[67] && (&seconds)) ? 50'sd281474976710656 : 50'sd0);
    end

    always_comb begin
        seconds_next = tick_sec;
        subsecond_next = tick_sub;
        valid_next = time_valid;
        phase_change = 1'b0;
        phase_error = 1'b0;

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
            if (!time_valid || (step_ns > 32'sd999999999) || (step_ns < -32'sd999999999) ||
                (step_sec < 0) || (step_sec > SEC_MAX)) begin
                phase_error = 1'b1;
            end else begin
                seconds_next = step_sec[47:0];
                subsecond_next = step_sub[63:0];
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
            inc_k[0] <= NOM + SECOND;
            inc_k[1] <= NOM;
            inc_k[2] <= NOM - SECOND;
            inc_k[3] <= NOM - 2 * SECOND;
        end else begin
            seconds <= seconds_next;
            subsecond <= subsecond_next;
            time_valid <= valid_next;
            cmd_error <= phase_error || rate_error;
            if (phase_change) phase_epoch <= phase_epoch + 32'd1;
            if (rate_valid && !rate_error) begin
                active_rate_q32 <= rate_adj_q32;
                inc_k[0] <= new_inc + SECOND;
                inc_k[1] <= new_inc;
                inc_k[2] <= new_inc - SECOND;
                inc_k[3] <= new_inc - 2 * SECOND;
            end
        end
    end
endmodule
