// =============================================================================
// tb_ptp_servo_vectors.sv
// IE 421 Group 22 - Hardware PTP
//
// RTL vs. bit-accurate Python model (model/ptp_servo_ref.py).
// Replays tb/vectors/servo_core_vectors.hex (written by model/gen_servo_vectors.py)
// through ptp_servo_core and checks every output against the model, bit for bit:
// offset, delay, lock, flags, frequency, step, sample count, and that exactly the
// expected freq/step pulses fire. Vectors cover the TB's directed math, closed-loop
// lock-in / step / saturation / wander runs, and random fuzz of config and timestamps
// (full-range gains, max_freq >= 2^31, seconds saturation, ns fields >= 1e9, resets).
//
// The vector file path defaults to the one seen from sim/build. To override it,
// put "-testplusarg VECTORS=<path>" in an options file and run "xsim ... -f <file>"
// (on Windows, xsim.bat splits command-line arguments at '=').
// =============================================================================
`timescale 1ns/1ps

module tb_ptp_servo_vectors;

    localparam int MIN_VECTORS = 1000;   // guard against an empty / truncated file

    logic clk = 1'b0;
    logic rst_n = 1'b0;
    always #1.5 clk = ~clk;

    logic               servo_en = 1'b0, servo_reset = 1'b0;
    logic signed [31:0] kp = '0, ki = '0;
    logic        [31:0] max_freq = '0, first_step_thresh = '0, step_thresh = '0;
    logic               sample_valid = 1'b0, sample_ready;
    logic        [79:0] t1 = '0, t2 = '0, t3 = '0, t4 = '0;
    logic               freq_valid, step_valid, result_valid;
    logic signed [31:0] freq_scaled_ppm;
    logic signed [63:0] step_ns, offset_ns, delay_ns;
    logic               locked, neg_delay, last_was_step;
    logic        [31:0] sample_count;

    ptp_servo_core dut (.*);

    // count freq/step pulses so stray pulses between samples are caught too
    int n_freq_pulses = 0, n_step_pulses = 0;
    always @(posedge clk) begin
        if (freq_valid) n_freq_pulses++;
        if (step_valid) n_step_pulses++;
    end

    int errors = 0;
    task automatic expect64(input int line, input string what,
                            input logic [63:0] got, input logic [63:0] exp);
        if (got !== exp) begin
            errors++;
            if (errors <= 20)
                $display("  MISMATCH line %0d %s: rtl=%0d model=%0d",
                         line, what, $signed(got), $signed(exp));
        end
    endtask

    initial begin
        string path;
        int fd, n, line;
        int op, en;
        logic [31:0] v_kp, v_ki, v_mf, v_fs, v_st;
        logic [47:0] s1, s2, s3, s4;
        logic [31:0] n1, n2, n3, n4;
        logic [63:0] e_off, e_dly, e_step;
        logic [31:0] e_lock, e_neg, e_lws, e_fv, e_freq, e_sv, e_cnt;
        int f0, s0;
        int n_samples = 0, n_resets = 0, n_steps = 0, n_freqs = 0;

        if (!$value$plusargs("VECTORS=%s", path))
            path = "../../tb/vectors/servo_core_vectors.hex";
        fd = $fopen(path, "r");
        if (fd == 0) $fatal(1, "cannot open vector file %s", path);

        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        line = 0;
        while (!$feof(fd)) begin
            n = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h\n",
                        op, en, v_kp, v_ki, v_mf, v_fs, v_st,
                        s1, n1, s2, n2, s3, n3, s4, n4,
                        e_off, e_dly, e_lock, e_neg, e_lws, e_fv, e_freq, e_sv, e_step, e_cnt);
            if (n <= 0) break;
            line++;
            if (n != 25) $fatal(1, "line %0d: parsed %0d fields, expected 25", line, n);

            @(negedge clk);
            servo_en          = en[0];
            kp                = v_kp;
            ki                = v_ki;
            max_freq          = v_mf;
            first_step_thresh = v_fs;
            step_thresh       = v_st;

            if (op == 1) begin
                servo_reset = 1'b1;
                @(negedge clk);
                servo_reset = 1'b0;
                @(negedge clk);
                expect64(line, "locked after reset", 64'(locked), 64'(e_lock));
                expect64(line, "sample_count after reset", 64'(sample_count), 64'(e_cnt));
                n_resets++;
                continue;
            end

            f0 = n_freq_pulses;
            s0 = n_step_pulses;
            t1 = {s1, n1}; t2 = {s2, n2}; t3 = {s3, n3}; t4 = {s4, n4};
            if (!sample_ready) $fatal(1, "line %0d: core not ready", line);
            sample_valid = 1'b1;
            @(negedge clk);
            sample_valid = 1'b0;
            while (!result_valid) @(negedge clk);
            @(negedge clk);   // let the pulse counters see the result-cycle edge

            expect64(line, "offset",        offset_ns,           e_off);
            expect64(line, "delay",         delay_ns,            e_dly);
            expect64(line, "locked",        64'(locked),         64'(e_lock));
            expect64(line, "neg_delay",     64'(neg_delay),      64'(e_neg));
            expect64(line, "last_was_step", 64'(last_was_step),  64'(e_lws));
            expect64(line, "freq pulses",   64'(n_freq_pulses - f0), 64'(e_fv));
            expect64(line, "freq",          64'($signed(freq_scaled_ppm)), 64'($signed(e_freq)));
            expect64(line, "step pulses",   64'(n_step_pulses - s0), 64'(e_sv));
            expect64(line, "step",          step_ns,             e_step);
            expect64(line, "sample_count",  64'(sample_count),   64'(e_cnt));
            n_samples++;
            n_steps += e_sv;
            n_freqs += e_fv;
        end
        $fclose(fd);

        $display("  %0d lines: %0d samples (%0d steps, %0d PI updates), %0d resets",
                 line, n_samples, n_steps, n_freqs, n_resets);
        if (line < MIN_VECTORS) $fatal(1, "only %0d vectors read from %s", line, path);
        if (errors != 0) $fatal(1, "%0d mismatches between RTL and model", errors);
        $display("*** tb_ptp_servo_vectors: ALL TESTS PASSED ***");
        $finish;
    end

endmodule
