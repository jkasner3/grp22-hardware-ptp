// =============================================================================
// tb_ptp_servo_core.sv
// Self-checking testbench for ptp_servo_core.
//
// Part 1: directed vectors, offset/delay math checked against exact answers.
// Part 2: closed loop. A behavioral master clock and a drifting slave clock
//         exchange PTP timestamps (with path delay and timestamp jitter); the
//         servo's step/frequency outputs are applied back to the slave clock
//         and we check that the slave converges onto the master.
//
// Time in the clock model is "true" simulated network time in ns, kept as
// real numbers. Each clock is base_sec*1e9 + rel_ns so that realistic
// (~1.7e9 s) epochs don't lose nanosecond precision.
// =============================================================================
`timescale 1ns/1ps

module tb_ptp_servo_core;

    // ---------------------------------------------------------------------
    // DUT
    // ---------------------------------------------------------------------
    logic               clk = 1'b0;
    logic               rst_n;
    logic               servo_en, servo_reset;
    logic signed [31:0] kp, ki;
    logic        [31:0] max_freq, first_step_thresh, step_thresh;
    logic               sample_valid, sample_ready;
    logic        [79:0] t1, t2, t3, t4;
    logic               freq_valid;
    logic signed [31:0] freq_scaled_ppm;
    logic               step_valid;
    logic signed [63:0] step_ns;
    logic               result_valid;
    logic signed [63:0] offset_ns, delay_ns;
    logic               locked, neg_delay, last_was_step;
    logic        [31:0] sample_count;

    always #2 clk = ~clk;   // 250 MHz

    ptp_servo_core dut (.*);

    // linuxptp default gains (0.7 / 0.3 ppb per ns) in Q16.16 scaled_ppm
    localparam int KP_DEF   = 3006493;
    localparam int KI_DEF   = 1288497;
    localparam int PPM      = 65536;          // 1 ppm in scaled_ppm

    int errors = 0;

    task automatic check(input bit cond, input string msg);
        if (!cond) begin
            errors++;
            $display("  ERROR: %s", msg);
        end
    endtask

    // ---------------------------------------------------------------------
    // Low-level: push one sample and wait for the result
    // ---------------------------------------------------------------------
    bit               got_step, got_freq;
    longint           got_step_ns;
    int               got_freq_val;

    task automatic push_sample(input logic [79:0] a, b, c, d);
        @(negedge clk);
        t1 = a; t2 = b; t3 = c; t4 = d;
        sample_valid = 1'b1;
        while (!sample_ready) @(negedge clk);
        @(negedge clk);                 // accepted on the posedge in between
        sample_valid = 1'b0;
        while (!result_valid) @(negedge clk);
        got_step     = step_valid;
        got_freq     = freq_valid;
        got_step_ns  = step_ns;
        got_freq_val = freq_scaled_ppm;
    endtask

    function automatic logic [79:0] ts(input longint sec, input longint ns);
        return {sec[47:0], ns[31:0]};
    endfunction

    task automatic reset_dut();
        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        @(negedge clk) rst_n = 1'b1;
    endtask

    task automatic default_cfg();
        servo_en          = 1'b1;
        servo_reset       = 1'b0;
        kp                = KP_DEF;
        ki                = KI_DEF;
        max_freq          = 200 * PPM;
        first_step_thresh = 20000;
        step_thresh       = 0;
    endtask

    // ---------------------------------------------------------------------
    // Part 1: directed math checks (servo disabled -> measure only)
    // ---------------------------------------------------------------------
    task automatic directed(input string name,
                            input logic [79:0] a, b, c, d,
                            input longint exp_off, exp_dly);
        push_sample(a, b, c, d);
        $display("  %-34s offset=%0d delay=%0d", name, offset_ns, delay_ns);
        check(offset_ns == exp_off, $sformatf("%s: offset %0d != %0d", name, offset_ns, exp_off));
        check(delay_ns  == exp_dly, $sformatf("%s: delay %0d != %0d",  name, delay_ns,  exp_dly));
        check(!got_step && !got_freq, $sformatf("%s: clock touched while servo disabled", name));
        check(neg_delay == (exp_dly < 0), $sformatf("%s: neg_delay flag wrong", name));
    endtask

    // ---------------------------------------------------------------------
    // Clock model for the closed-loop tests
    // ---------------------------------------------------------------------
    longint m_base;               // master = m_base*1e9 + true_time
    longint s_base;               // slave  = s_base*1e9 + s_rel
    real    s_rel, s_tt;          // s_rel valid at true time s_tt
    real    drift_ppb;            // oscillator error of the slave
    real    adj_ppb;              // servo's current correction
    real    path_ns  = 500.0;     // one-way cable/switch delay
    int     jitter_ns = 4;        // +/- timestamp quantization/jitter

    localparam real T_SYNC = 1.0e9;   // 1 Sync per second
    localparam real GAP    = 1.0e6;   // Delay_Req 1 ms after Sync
    localparam real APPLY  = 2.0e6;   // correction applied 2 ms after Sync

    function automatic real slave_rel_at(input real t);
        return s_rel + (t - s_tt) * (1.0 + (drift_ppb + adj_ppb) * 1.0e-9);
    endfunction

    task automatic slave_advance(input real t);
        s_rel = slave_rel_at(t);
        s_tt  = t;
    endtask

    function automatic real jit();
        return real'($urandom_range(2 * jitter_ns)) - real'(jitter_ns);
    endfunction

    // Convert base + rel into an 80-bit timestamp (truncate to whole ns)
    function automatic logic [79:0] to_ts(input longint base, input real rel);
        real    fl;
        longint sec, ns;
        fl  = $floor(rel / 1.0e9);
        sec = base + longint'(fl);
        ns  = longint'($floor(rel - fl * 1.0e9));
        if (ns >= 1000000000) begin ns -= 1000000000; sec++; end
        if (ns < 0)           begin ns += 1000000000; sec--; end
        return {sec[47:0], ns[31:0]};
    endfunction

    // True offset (slave - master) at true time t, in ns
    function automatic real true_offset(input real t);
        return real'(s_base - m_base) * 1.0e9 + (slave_rel_at(t) - t);
    endfunction

    real s_tt_next;               // true time of the next Sync
    int  n_steps;
    real worst_tail;     // worst |true offset| over the tail of the run

    // Run n samples. Samples with index >= tail_from count toward worst_tail.
    task automatic run_loop(input int n, input int tail_from, input bit verbose);
        real tau, o;
        for (int i = 0; i < n; i++) begin
            tau = s_tt_next;
            o   = true_offset(tau);
            push_sample(to_ts(m_base, tau + jit()),
                        to_ts(s_base, slave_rel_at(tau + path_ns) + jit()),
                        to_ts(s_base, slave_rel_at(tau + GAP) + jit()),
                        to_ts(m_base, tau + GAP + path_ns + jit()));

            // apply the servo's correction to the slave clock
            slave_advance(tau + APPLY);
            if (got_step) begin
                n_steps++;
                s_base += got_step_ns / 1000000000;
                s_rel  += real'(got_step_ns % 1000000000);
            end
            if (got_freq) adj_ppb = real'(got_freq_val) / 65.536;

            if (i >= tail_from && (o < 0 ? -o : o) > worst_tail)
                worst_tail = (o < 0 ? -o : o);

            if (verbose && (i < 12 || i % 20 == 0 || i == n - 1))
                $display("    sample %3d  true_off=%12.1f ns  meas_off=%0d  freq=%0d (%.1f ppb)%s",
                         i, o, offset_ns, freq_scaled_ppm, adj_ppb, got_step ? "  STEP" : "");
            s_tt_next = tau + T_SYNC;
        end
    endtask

    task automatic start_clocks(input longint mb, input longint sb, input real srel0,
                                input real drift);
        m_base     = mb;
        s_base     = sb;
        s_rel      = srel0;
        s_tt       = 0.0;
        s_tt_next  = 0.0;
        drift_ppb  = drift;
        adj_ppb    = 0.0;
        n_steps    = 0;
        worst_tail = 0.0;
    endtask

    // ---------------------------------------------------------------------
    // Tests
    // ---------------------------------------------------------------------
    initial begin
        sample_valid = 1'b0;
        t1 = '0; t2 = '0; t3 = '0; t4 = '0;
        default_cfg();
        reset_dut();

        // ---------------- Part 1 ----------------
        $display("\n[TEST 1] directed offset/delay math (servo disabled)");
        servo_en = 1'b0;
        directed("simple",
                 ts(100, 0), ts(100, 1500), ts(100, 5000), ts(100, 5600),
                 450, 1050);
        directed("slave behind (negative offset)",
                 ts(100, 0), ts(100, 200), ts(100, 5000), ts(100, 6800),
                 -800, 1000);
        directed("second rollover on t1->t2",
                 ts(99, 999_999_900), ts(100, 100), ts(100, 1000), ts(100, 1200),
                 0, 200);
        directed("large epoch (TAI ~1.7e9 s)",
                 ts(64'd1_700_000_000, 10), ts(64'd1_700_000_001, 10),
                 ts(64'd1_700_000_001, 50), ts(64'd1_700_000_000, 50),
                 1_000_000_000, 0);
        directed("slave epoch 0 vs master 1.7e9 s",
                 ts(64'd1_700_000_000, 0), ts(0, 1000), ts(0, 2000), ts(64'd1_700_000_000, 3000),
                 -64'sd1_700_000_000_000_000_000, 1000);
        directed("negative path delay flag",
                 ts(100, 1000), ts(100, 900), ts(100, 2000), ts(100, 1900),
                 0, -100);
        check(sample_count == 6, "sample_count should be 6");

        // ---------------- Part 2 ----------------
        $display("\n[TEST 2] +50 ppm drift, 5 us initial offset (below first-step threshold)");
        default_cfg(); reset_dut();
        start_clocks(1_700_000_000, 1_700_000_000, 5000.0, 50_000.0);
        run_loop(120, 60, 1'b1);
        $display("  steps=%0d worst |offset| over last 60 samples = %.1f ns", n_steps, worst_tail);
        check(n_steps == 0, "no step expected");
        check(locked, "should be locked");
        check(worst_tail < 25.0, $sformatf("did not converge: %.1f ns", worst_tail));

        $display("\n[TEST 3] -30 ppm drift, slave starts at epoch 0 (first sample must step)");
        default_cfg(); reset_dut();
        start_clocks(1_700_000_000, 0, 123_456_789.0, -30_000.0);
        run_loop(120, 60, 1'b1);
        $display("  steps=%0d worst |offset| over last 60 samples = %.1f ns", n_steps, worst_tail);
        check(n_steps == 1, "exactly one step expected");
        check(worst_tail < 25.0, $sformatf("did not converge: %.1f ns", worst_tail));

        $display("\n[TEST 4] +150 ppm drift, perfect timestamps (no jitter)");
        default_cfg(); reset_dut();
        jitter_ns = 0;
        start_clocks(1_700_000_000, 1_700_000_000, -15000.0, 150_000.0);
        run_loop(120, 60, 1'b0);
        $display("  steps=%0d worst |offset| over last 60 samples = %.1f ns", n_steps, worst_tail);
        check(worst_tail < 5.0, $sformatf("did not converge: %.1f ns", worst_tail));
        jitter_ns = 4;

        $display("\n[TEST 5] frequency limit: +50 ppm drift but max_freq = 10 ppm");
        default_cfg(); reset_dut();
        max_freq = 10 * PPM;
        start_clocks(1_700_000_000, 1_700_000_000, 0.0, 50_000.0);
        run_loop(40, 40, 1'b0);
        $display("  final freq_scaled_ppm=%0d (limit -%0d)", freq_scaled_ppm, 10 * PPM);
        check(freq_scaled_ppm == -10 * PPM, "frequency should saturate at -max_freq");

        $display("\n[TEST 6] 1 ms time jump after lock, step_thresh = 100 us");
        default_cfg(); reset_dut();
        step_thresh = 100_000;
        start_clocks(1_700_000_000, 1_700_000_000, 0.0, 20_000.0);
        run_loop(60, 60, 1'b0);
        check(n_steps == 0, "no step expected before the jump");
        s_rel += 1.0e6;                         // slave jumps 1 ms ahead
        run_loop(1, 1, 1'b0);                   // the sample that steps
        check(n_steps == 1, "the jump should cause exactly one step");
        // The re-step must keep the learned frequency (integrator), as linuxptp does.
        // Clearing it would let the 20 ppm error run free: ~20 us after one sample.
        worst_tail = 0.0;
        run_loop(10, 0, 1'b0);
        $display("  worst |offset| over the 10 samples after the step = %.1f ns", worst_tail);
        check(worst_tail < 100.0, $sformatf("frequency lost on the re-step: %.1f ns", worst_tail));
        worst_tail = 0.0;
        run_loop(70, 30, 1'b0);
        $display("  steps=%0d worst |offset| over last 40 samples = %.1f ns", n_steps, worst_tail);
        check(n_steps == 1, "the jump should cause exactly one step");
        check(worst_tail < 25.0, $sformatf("did not re-converge: %.1f ns", worst_tail));

        $display("\n[TEST 7] servo_reset clears lock");
        check(locked, "locked before reset");
        @(negedge clk) servo_reset = 1'b1;
        @(negedge clk) servo_reset = 1'b0;
        check(!locked, "unlocked after servo_reset");

        // ---------------- Summary ----------------
        if (errors == 0) $display("\n*** tb_ptp_servo_core: ALL TESTS PASSED ***\n");
        else             $display("\n*** tb_ptp_servo_core: %0d ERROR(S) ***\n", errors);
        $finish;
    end

    // safety net
    initial begin
        #50ms;
        $display("*** TIMEOUT ***");
        $finish;
    end

endmodule
