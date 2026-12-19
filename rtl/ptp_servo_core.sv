// =============================================================================
// ptp_servo_core.sv
// IE 421 Group 22 - Hardware PTP
//
// PTP clock servo. Takes the four timestamps of one PTP exchange
//   t1 = master sends Sync          (from Follow_Up, master clock)
//   t2 = slave receives Sync        (CMAC RX hardware timestamp, slave clock)
//   t3 = slave sends Delay_Req      (CMAC TX hardware timestamp, slave clock)
//   t4 = master receives Delay_Req  (from Delay_Resp, master clock)
// and computes
//   offset = ((t2 - t1) - (t4 - t3)) / 2    (slave minus master, ns)
//   delay  = ((t2 - t1) + (t4 - t3)) / 2    (one-way path delay, ns)
// then corrects the slave clock by either
//   * stepping it  (step_valid pulse, step_ns = -offset), or
//   * steering its frequency with a PI controller
//     (freq_valid pulse, freq_scaled_ppm = new absolute frequency offset).
//
// Timestamp format: 80-bit PTP time of day, {seconds[47:0], nanoseconds[31:0]},
// the same format the Xilinx CMAC uses for its PTP timestamps / system timer.
// Any PTP correctionField values must be folded into t1/t4 by firmware.
//
// Frequency units: "scaled ppm" = ppm * 2^16 (the same unit Linux adjfine()
// uses). 1 ppb = 65.536 scaled_ppm. Positive = run faster.
//
// Gains kp/ki are signed Q16.16, in scaled_ppm per ns of offset, per sample.
// linuxptp defaults for HW timestamping at 1 Sync/s are kp=0.7, ki=0.3 ppb/ns,
// i.e. kp ~= 0.7*65.536*65536 and ki ~= 0.3*65.536*65536. The reset values used
// (3006493 / 1288497) are within 6 ppm of the exact 3006477 / 1288490: no practical effect.
//
// Step thresholds (ns, 0 = disabled), mirroring linuxptp:
//   first_step_thresh: before lock, step if |offset| exceeds this.
//   step_thresh:       after lock, step if |offset| exceeds this.
//
// The servo processes one sample at a time (about 9 clock cycles); PTP sends
// a few samples per second, so throughput is not a concern.
// =============================================================================
`timescale 1ns/1ps

module ptp_servo_core (
    input  logic               clk,
    input  logic               rst_n,

    // ---------------- configuration ----------------
    input  logic               servo_en,          // 0: only measure, never touch the clock
    input  logic               servo_reset,       // pulse: unlock + clear integrator
    input  logic signed [31:0] kp,                // Q16.16 scaled_ppm per ns
    input  logic signed [31:0] ki,                // Q16.16 scaled_ppm per ns
    input  logic        [31:0] max_freq,          // |freq| limit, scaled_ppm, must be < 2^31
    input  logic        [31:0] first_step_thresh, // ns, 0 = never step before lock
    input  logic        [31:0] step_thresh,       // ns, 0 = never step after lock

    // ---------------- sample input (valid/ready) ----------------
    input  logic               sample_valid,
    output logic               sample_ready,
    input  logic        [79:0] t1,
    input  logic        [79:0] t2,
    input  logic        [79:0] t3,
    input  logic        [79:0] t4,

    // ---------------- to the adjustable clock ----------------
    output logic               freq_valid,        // 1-cycle pulse
    output logic signed [31:0] freq_scaled_ppm,   // absolute frequency offset to apply
    output logic               step_valid,        // 1-cycle pulse
    output logic signed [63:0] step_ns,           // add this to the clock's time

    // ---------------- status ----------------
    output logic               result_valid,      // 1-cycle pulse, same cycle as freq/step pulse
    output logic signed [63:0] offset_ns,         // last measured offset (slave - master)
    output logic signed [63:0] delay_ns,          // last measured path delay
    output logic               locked,
    output logic               neg_delay,         // last sample had negative path delay
    output logic               last_was_step,
    output logic        [31:0] sample_count
);

    // -------------------------------------------------------------------------
    // Helpers
    // -------------------------------------------------------------------------
    // Seconds differences are saturated to 34 bits (+/- 272 years) so that
    // sec_diff * 1e9 always fits in a signed 64-bit nanosecond value.
    localparam logic signed [48:0] SEC_MAX = 49'sd8589934591;   //  2^33 - 1
    localparam logic signed [48:0] SEC_MIN = -49'sd8589934592;  // -2^33

    function automatic logic signed [33:0] sat_sec(input logic signed [48:0] x);
        if (x > SEC_MAX)      return 34'sh1_FFFF_FFFF;
        else if (x < SEC_MIN) return 34'sh2_0000_0000;
        else                  return x[33:0];
    endfunction

    function automatic logic signed [31:0] sat32(input logic signed [63:0] x);
        if (x > 64'sd2147483647)       return 32'sh7FFF_FFFF;
        else if (x < -64'sd2147483648) return 32'sh8000_0000;
        else                           return x[31:0];
    endfunction

    function automatic logic signed [63:0] clamp64(input logic signed [63:0] x,
                                                   input logic signed [63:0] lim);
        if (x > lim)       return lim;
        else if (x < -lim) return -lim;
        else               return x;
    endfunction

    // -------------------------------------------------------------------------
    // State machine
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        S_IDLE,
        S_DIFF,     // seconds / nanoseconds differences
        S_SCALE,    // seconds difference * 1e9
        S_SUM,      // full ns differences d21, d43
        S_OFFSET,   // offset and delay
        S_ABS,      // |offset| (registered for timing)
        S_DECIDE,   // report / step / go to PI
        S_PI_MUL,   // kp*offset, ki*offset
        S_PI_ACC,   // integrator update with anti-windup clamp
        S_PI_SUM,   // P + I
        S_PI_OUT    // output frequency
    } state_t;

    state_t state;

    logic [79:0]        t1_r, t2_r, t3_r, t4_r;
    logic signed [33:0] ds21, ds43;      // seconds differences
    logic signed [32:0] dn21, dn43;      // nanoseconds-field differences
    logic signed [63:0] ps21, ps43;      // seconds differences in ns
    logic signed [63:0] d21, d43;        // t2-t1, t4-t3 in ns
    logic signed [63:0] off_r, dly_r;
    logic        [63:0] abs_off_r;
    logic signed [31:0] off32;
    logic signed [63:0] pterm, iinc, iacc, pi_sum;

    // offset / delay, computed 65 bits wide then halved (floor)
    wire signed [64:0] off_x2 = $signed({d21[63], d21}) - $signed({d43[63], d43});
    wire signed [64:0] dly_x2 = $signed({d21[63], d21}) + $signed({d43[63], d43});

    wire        [63:0] abs_off = off_r[63] ? 64'(-off_r) : 64'(off_r);

    // Limits in internal units
    wire signed [63:0] imax = $signed({16'd0, max_freq, 16'd0}); // max_freq in Q.16
    wire signed [63:0] fmax = $signed({32'd0, max_freq});

    wire signed [63:0] iacc_sum = iacc + iinc;
    wire signed [63:0] adj_full = -(pi_sum >>> 16);
    wire signed [63:0] adj_clmp = clamp64(adj_full, fmax);

    wire step_now = (!locked && first_step_thresh != 32'd0 && abs_off_r > {32'd0, first_step_thresh}) ||
                    ( locked && step_thresh       != 32'd0 && abs_off_r > {32'd0, step_thresh});

    assign sample_ready = (state == S_IDLE);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state           <= S_IDLE;
            t1_r            <= '0;
            t2_r            <= '0;
            t3_r            <= '0;
            t4_r            <= '0;
            ds21            <= '0;
            ds43            <= '0;
            dn21            <= '0;
            dn43            <= '0;
            ps21            <= '0;
            ps43            <= '0;
            d21             <= '0;
            d43             <= '0;
            off_r           <= '0;
            dly_r           <= '0;
            abs_off_r       <= '0;
            off32           <= '0;
            pterm           <= '0;
            iinc            <= '0;
            iacc            <= '0;
            pi_sum          <= '0;
            freq_valid      <= 1'b0;
            freq_scaled_ppm <= '0;
            step_valid      <= 1'b0;
            step_ns         <= '0;
            result_valid    <= 1'b0;
            offset_ns       <= '0;
            delay_ns        <= '0;
            locked          <= 1'b0;
            neg_delay       <= 1'b0;
            last_was_step   <= 1'b0;
            sample_count    <= '0;
        end else begin
            // default: pulses low
            freq_valid   <= 1'b0;
            step_valid   <= 1'b0;
            result_valid <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (sample_valid) begin
                        t1_r  <= t1;
                        t2_r  <= t2;
                        t3_r  <= t3;
                        t4_r  <= t4;
                        state <= S_DIFF;
                    end
                end

                S_DIFF: begin
                    ds21  <= sat_sec($signed({1'b0, t2_r[79:32]}) - $signed({1'b0, t1_r[79:32]}));
                    ds43  <= sat_sec($signed({1'b0, t4_r[79:32]}) - $signed({1'b0, t3_r[79:32]}));
                    dn21  <= $signed({1'b0, t2_r[31:0]}) - $signed({1'b0, t1_r[31:0]});
                    dn43  <= $signed({1'b0, t4_r[31:0]}) - $signed({1'b0, t3_r[31:0]});
                    state <= S_SCALE;
                end

                S_SCALE: begin
                    ps21  <= ds21 * 64'sd1000000000;
                    ps43  <= ds43 * 64'sd1000000000;
                    state <= S_SUM;
                end

                S_SUM: begin
                    d21   <= ps21 + dn21;
                    d43   <= ps43 + dn43;
                    state <= S_OFFSET;
                end

                S_OFFSET: begin
                    off_r <= off_x2[64:1];
                    dly_r <= dly_x2[64:1];
                    state <= S_ABS;
                end

                S_ABS: begin
                    abs_off_r <= abs_off;
                    state     <= S_DECIDE;
                end

                S_DECIDE: begin
                    offset_ns <= off_r;
                    delay_ns  <= dly_r;
                    neg_delay <= dly_r[63];

                    if (!servo_en) begin
                        // measure only
                        last_was_step <= 1'b0;
                        result_valid  <= 1'b1;
                        sample_count  <= sample_count + 1;
                        state         <= S_IDLE;
                    end else if (step_now) begin
                        // Jump the clock by -offset. The integrator (learned
                        // frequency) is kept, as linuxptp does: it is already 0
                        // before the first lock (reset / servo_reset clear it),
                        // and a re-step after lock (e.g. the master's time
                        // jumped) should not throw away the oscillator estimate.
                        step_valid    <= 1'b1;
                        step_ns       <= -off_r;
                        locked        <= 1'b1;
                        last_was_step <= 1'b1;
                        result_valid  <= 1'b1;
                        sample_count  <= sample_count + 1;
                        state         <= S_IDLE;
                    end else begin
                        locked <= 1'b1;
                        off32  <= sat32(off_r);
                        state  <= S_PI_MUL;
                    end
                end

                S_PI_MUL: begin
                    pterm <= kp * off32;   // Q.16 scaled_ppm
                    iinc  <= ki * off32;   // Q.16 scaled_ppm
                    state <= S_PI_ACC;
                end

                S_PI_ACC: begin
                    iacc  <= clamp64(iacc_sum, imax);   // anti-windup
                    state <= S_PI_SUM;
                end

                S_PI_SUM: begin
                    pi_sum <= pterm + iacc;
                    state  <= S_PI_OUT;
                end

                S_PI_OUT: begin
                    // slave ahead (offset > 0) -> negative frequency (slow down)
                    freq_scaled_ppm <= adj_clmp[31:0];
                    freq_valid      <= 1'b1;
                    last_was_step   <= 1'b0;
                    result_valid    <= 1'b1;
                    sample_count    <= sample_count + 1;
                    state           <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase

            // servo_reset wins over everything else
            if (servo_reset) begin
                locked <= 1'b0;
                iacc   <= '0;
            end
        end
    end

endmodule
