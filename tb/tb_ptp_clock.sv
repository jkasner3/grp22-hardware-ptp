`timescale 1ns/1ps
module tb_ptp_clock;

    logic clk = 0;
    always #2 clk = ~clk;

    logic rst = 1;
    logic set_valid = 0;
    logic [111:0] set_time_q32 = 0;
    logic set_monotonic = 0;
    logic step_valid = 0;
    logic signed [47:0] step_seconds = 0;
    logic signed [31:0] step_ns = 0;
    logic rate_valid = 0;
    logic signed [31:0] rate_adj_q32 = 0;

    logic [111:0] time_q32;
    logic [79:0] time_tod;
    logic time_valid;
    logic signed [31:0] active_rate_q32;
    logic [31:0] phase_epoch;
    logic cmd_error;

    ptp_clock #(
        .NOMINAL_INC_Q32(64'h0000000400000000)
    ) dut (.*);

    task automatic prepare;
        @(negedge clk);
        set_valid = 0;
        set_monotonic = 0;
        step_valid = 0;
        rate_valid = 0;
    endtask

    task automatic sample;
        @(posedge clk);
        #1ps;
    endtask

    task automatic expect_time(
        input logic [47:0] sec,
        input logic [31:0] ns,
        input logic [31:0] frac
    );
        if (time_q32 !== {sec,ns,frac})
            $fatal(1,"Time mismatch: got %h expected %h",
                   time_q32,{sec,ns,frac});

        if (time_tod !== {sec,ns})
            $fatal(1,"CMAC timestamp mismatch");
    endtask

    task automatic load_time(
        input logic [47:0] sec,
        input logic [31:0] ns,
        input logic [31:0] frac
    );
        prepare();
        set_valid = 1;
        set_time_q32 = {sec,ns,frac};
        sample();
        expect_time(sec,ns,frac);

        if (!time_valid || cmd_error)
            $fatal(1,"Absolute time load failed");
    endtask

    initial begin
        repeat (3) sample();

        $display("[TEST 1] Reset");
        expect_time(0,0,0);
        if (time_valid || active_rate_q32!=0 ||
            phase_epoch!=0 || cmd_error)
            $fatal(1,"Reset failed");

        $display("[TEST 2] Step before initialization");
        prepare();
        rst = 0;
        step_valid = 1;
        step_seconds = 1;
        step_ns = 0;
        sample();

        if (!cmd_error || time_valid)
            $fatal(1,"Invalid step accepted");

        $display("[TEST 3] Fractional timestamp and rollover");
        load_time(10,999999998,32'h80000000);
        prepare();
        sample();
        expect_time(11,2,32'h80000000);

        $display("[TEST 4] Positive phase correction");
        prepare();
        step_valid = 1;
        step_seconds = 1;
        step_ns = 999999999;
        sample();
        expect_time(13,5,32'h80000000);

        if (cmd_error)
            $fatal(1,"Positive step rejected");

        $display("[TEST 5] Negative phase correction");
        load_time(10,2,32'h40000000);
        prepare();
        step_valid = 1;
        step_seconds = -48'sd1;
        step_ns = -32'sd10;
        sample();
        expect_time(8,999999996,32'h40000000);

        if (cmd_error)
            $fatal(1,"Negative step rejected");

        $display("[TEST 6] Epoch-zero underflow");
        load_time(0,0,0);
        prepare();
        step_valid = 1;
        step_seconds = -48'sd1;
        step_ns = 0;
        sample();
        expect_time(0,4,0);

        if (!cmd_error)
            $fatal(1,"Underflow not rejected");

        $display("[TEST 7] Positive rate adjustment");
        load_time(20,0,0);
        prepare();
        rate_valid = 1;
        rate_adj_q32 = 32'sd268435456;
        sample();
        expect_time(20,4,0);

        prepare();
        sample();
        expect_time(20,8,32'h10000000);

        $display("[TEST 8] Negative rate adjustment");
        prepare();
        rate_valid = 1;
        rate_adj_q32 = -32'sd268435456;
        sample();
        expect_time(20,12,32'h20000000);

        prepare();
        sample();
        expect_time(20,16,32'h10000000);

        $display("[TEST 9] Rate limit rejection");
        prepare();
        rate_valid = 1;
        rate_adj_q32 = 32'sd500000001;
        sample();

        if (!cmd_error || active_rate_q32!= -32'sd268435456) $fatal(1,"Rate limit failed");

        $display("[TEST 10] Invalid absolute timestamp");
        prepare();
        set_valid = 1;
        set_time_q32 = {48'd20,32'd1000000000,32'd0};
        sample();

        if (!cmd_error)
            $fatal(1,"Invalid timestamp accepted");

        $display("[TEST 11] Invalid phase remainder");
        prepare();
        step_valid = 1;
        step_seconds = 0;
        step_ns = 32'sd1000000000;
        sample();

        if (!cmd_error)
            $fatal(1,"Invalid remainder accepted");

        $display("[TEST 12] Monotonic synchronization");
        load_time(30,100,0);
        prepare();
        set_valid = 1;
        set_monotonic = 1;
        set_time_q32 = {48'd30,32'd50,32'd0};
        sample();
        expect_time(30,100,0);

        $display("[TEST 13] Absolute set priority");
        prepare();
        set_valid = 1;
        set_time_q32 = {48'd40,32'd50,32'd0};
        step_valid = 1;
        step_seconds = 5;
        step_ns = 500;
        sample();
        expect_time(40,50,0);

        $display("[TEST 14] Reset after corrections");
        prepare();
        rst = 1;
        sample();
        expect_time(0,0,0);

        if (time_valid || active_rate_q32!=0 || phase_epoch!=0 || cmd_error) $fatal(1,"Final reset failed");

        $display("*** tb_ptp_clock: ALL TESTS PASSED ***");
        $finish;
    end

    initial begin
        #100000;
        $fatal(1,"Simulation timeout");
    end

endmodule
