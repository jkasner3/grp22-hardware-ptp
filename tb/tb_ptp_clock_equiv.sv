// =============================================================================
// tb_ptp_clock_equiv.sv
// IE 421 Group 22 - Hardware PTP
//
// rtl/ptp_clock.sv was restructured for timing (parallel candidates instead of
// add -> compare -> subtract chains). This testbench proves the new version is
// cycle-for-cycle identical to the original, kept below as ptp_clock_ref (a
// verbatim copy of Sathya's ptp_clock as of 906114e, renamed). Random sets, steps,
// rate commands and resets, including out-of-range values, seconds at 0 and
// 2^48-1 and ns fields at the rollover, drive both; every output is compared on
// every cycle, for two nominal increments (3.103 ns and 4 ns).
// =============================================================================
`timescale 1ns/1ps

module tb_ptp_clock_equiv;
    localparam int CYCLES = 300000;
    logic clk = 0;
    always #2 clk = ~clk;

    logic rst = 1, set_valid = 0, set_monotonic = 0, step_valid = 0, rate_valid = 0;
    logic [111:0] set_time_q32 = 0;
    logic signed [47:0] step_seconds = 0;
    logic signed [31:0] step_ns = 0, rate_adj_q32 = 0;

    // Two DUT/reference pairs: a = 3.103 ns nominal increment, b = 4 ns
    logic [111:0] ta_n, ta_r, tb_n, tb_r;
    logic [79:0]  da_n, da_r, db_n, db_r;
    logic         va_n, va_r, vb_n, vb_r, ea_n, ea_r, eb_n, eb_r;
    logic signed [31:0] ra_n, ra_r, rb_n, rb_r;
    logic [31:0]  pa_n, pa_r, pb_n, pb_r;

    ptp_clock     #(.NOMINAL_INC_Q32(64'd13327413670)) dut_a (.clk, .rst, .set_valid, .set_time_q32,
        .set_monotonic, .step_valid, .step_seconds, .step_ns, .rate_valid, .rate_adj_q32,
        .time_q32(ta_n), .time_tod(da_n), .time_valid(va_n), .active_rate_q32(ra_n),
        .phase_epoch(pa_n), .cmd_error(ea_n));
    ptp_clock_ref #(.NOMINAL_INC_Q32(64'd13327413670)) ref_a (.clk, .rst, .set_valid, .set_time_q32,
        .set_monotonic, .step_valid, .step_seconds, .step_ns, .rate_valid, .rate_adj_q32,
        .time_q32(ta_r), .time_tod(da_r), .time_valid(va_r), .active_rate_q32(ra_r),
        .phase_epoch(pa_r), .cmd_error(ea_r));
    ptp_clock     #(.NOMINAL_INC_Q32(64'h0000000400000000)) dut_b (.clk, .rst, .set_valid, .set_time_q32,
        .set_monotonic, .step_valid, .step_seconds, .step_ns, .rate_valid, .rate_adj_q32,
        .time_q32(tb_n), .time_tod(db_n), .time_valid(vb_n), .active_rate_q32(rb_n),
        .phase_epoch(pb_n), .cmd_error(eb_n));
    ptp_clock_ref #(.NOMINAL_INC_Q32(64'h0000000400000000)) ref_b (.clk, .rst, .set_valid, .set_time_q32,
        .set_monotonic, .step_valid, .step_seconds, .step_ns, .rate_valid, .rate_adj_q32,
        .time_q32(tb_r), .time_tod(db_r), .time_valid(vb_r), .active_rate_q32(rb_r),
        .phase_epoch(pb_r), .cmd_error(eb_r));
    int errors = 0, n_steps = 0, n_sets = 0, n_rates = 0, n_rejected = 0;
    always @(posedge clk) begin
        #0.1;
        if ({ta_n, da_n, va_n, ra_n, pa_n, ea_n} !== {ta_r, da_r, va_r, ra_r, pa_r, ea_r} ||
            {tb_n, db_n, vb_n, rb_n, pb_n, eb_n} !== {tb_r, db_r, vb_r, rb_r, pb_r, eb_r}) begin
            errors++;
            if (errors <= 10)
                $display("  MISMATCH t=%0t 3.1ns: new %h ref %h | 4ns: new %h ref %h",
                         $time, ta_n, ta_r, tb_n, tb_r);
        end
        if (ea_r) n_rejected++;
    end

    function automatic logic [31:0] rand_ns();
        case ($urandom_range(5))
            0: return 32'd999999999 - $urandom_range(20);
            1: return $urandom_range(20);
            2: return $urandom_range(30) == 0 ? 32'd1000000000 + $urandom_range(5) : $urandom_range(999999999);
            default: return $urandom_range(999999999);
        endcase
    endfunction

    initial begin
        repeat (3) @(negedge clk);
        rst = 0;
        for (int i = 0; i < CYCLES; i++) begin
            @(negedge clk);
            rst = ($urandom_range(20000) == 0);
            set_valid = ($urandom_range(40) == 0);
            set_monotonic = $urandom_range(1);
            set_time_q32 = {($urandom_range(3) == 0) ? 48'(64'hFFFF_FFFF_FFFF - $urandom_range(3))
                                                      : 48'($urandom_range(1000)),
                            rand_ns(), 32'($urandom())};
            step_valid = ($urandom_range(6) == 0);
            step_seconds = ($urandom_range(10) == 0) ? 48'sh7FFF_FFFF_FFFF - 48'($urandom_range(2))
                         : ($urandom_range(10) == 0) ? -48'sd5000
                         : 48'($signed($urandom_range(6)) - 3);
            case ($urandom_range(5))
                0: step_ns = 32'sd999999999 - $signed($urandom_range(3));
                1: step_ns = -32'sd999999999 + $signed($urandom_range(3));
                2: step_ns = ($urandom_range(1) ? 32'sd1000000000 : -32'sd1000000000);
                default: step_ns = $signed($urandom_range(1999999998)) - 32'sd999999999;
            endcase
            rate_valid = ($urandom_range(30) == 0);
            rate_adj_q32 = $signed($urandom_range(1200000000)) - 32'sd600000000;
            if (rate_valid) n_rates++;
            if (step_valid && !set_valid) n_steps++;
            if (set_valid) n_sets++;
        end
        $display("  %0d cycles x 2 increments: %0d steps, %0d sets, %0d rate commands, %0d rejected",
                 CYCLES, n_steps, n_sets, n_rates, n_rejected);
        if (errors) $fatal(1, "%0d mismatching cycles", errors);
        $display("*** tb_ptp_clock_equiv: ALL TESTS PASSED ***");
        $finish;
    end
endmodule

// ---------------------------------------------------------------------------
// Reference: original ptp_clock (906114e), renamed. Do not edit.
// ---------------------------------------------------------------------------
module ptp_clock_ref #(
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
