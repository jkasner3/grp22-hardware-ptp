`timescale 1ns/1ps
module tb_ptp_clock_commands;
    logic clk = 0,rst = 1,freq_valid = 0,step_valid = 0;
    always #2 clk = ~clk;
    logic signed [31:0] freq_scaled_ppm = 0,rate_adj_q32;
    logic signed [63:0] step_ns = 0;
    logic rate_valid,step_apply,step_busy,overrun;
    logic signed [47:0] step_seconds;
    logic signed [31:0] step_remainder;
    ptp_clock_commands dut(.*);
    task automatic step(input logic signed [63:0] v);
        @(negedge clk); step_ns = v; step_valid = 1;
        @(negedge clk); step_valid = 0;
        wait(step_apply);
        @(negedge clk);
        if (step_seconds !== v/64'sd1000000000 || step_remainder !== v%64'sd1000000000) $fatal(1,"step decomposition failed: %0d",v);
        @(negedge clk);
    endtask
    task automatic rate(input logic signed [31:0] v,exp);
        @(negedge clk); freq_scaled_ppm = v; freq_valid = 1;
        @(negedge clk); freq_valid = 0;
        wait(rate_valid);
        @(negedge clk);
        if (rate_adj_q32 !== exp) $fatal(1,"rate conversion failed");
    endtask
    initial begin
        repeat(4) @(negedge clk); rst = 0;
        step(64'sh8000000000000000); step(64'sh7fffffffffffffff);
        step(64'sd1700000000000000000); step(-64'sd2500000000);
        step(64'sd0); step(-64'sd1); step(64'sd999999999);
        rate(32'sd6553600,32'sd1332741);
        rate(-32'sd6553600,-32'sd1332741);
        rate(32'sd0,32'sd0);
        @(negedge clk); step_valid = 1; step_ns = 1;
        @(negedge clk); step_valid = 0;
        @(negedge clk); step_valid = 1; step_ns = 2;
        @(negedge clk); step_valid = 0;
        if (!overrun) $fatal(1,"overrun not detected");
        wait(step_apply); @(negedge clk);
        if (step_remainder !=  1) $fatal(1,"active command overwritten");
        $display("ALL TESTS PASSED"); $finish;
    end
    initial begin #100000; $fatal(1,"timeout"); end
endmodule
