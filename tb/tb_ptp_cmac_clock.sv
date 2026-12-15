`timescale 1ns/1ps
module tb_ptp_cmac_clock;

    logic tx_clk = 0;
    logic rx_serdes_clk0 = 0;
    logic tx_run = 1;

    always #2 if (tx_run) tx_clk = ~tx_clk;

    initial begin
        #0.7;
        forever #2.001 rx_serdes_clk0 = ~rx_serdes_clk0;
    end

    logic arst = 1;
    logic set_valid = 0;
    logic [79:0] set_tod = 0;
    logic step_valid = 0;
    logic signed [63:0] step_ns = 0;
    logic freq_valid = 0;
    logic signed [31:0] freq_scaled_ppm = 0;

    logic [79:0] ctl_tx_systemtimerin;
    logic [79:0] ctl_rx_systemtimerin;
    logic tx_time_valid,rx_time_valid;
    logic [31:0] tx_phase_epoch,rx_phase_epoch;
    logic cmd_error,step_busy,step_overrun,tx_rst;

    ptp_cmac_clock #(
        .NOMINAL_INC_Q32(64'h0000000400000000),
        .SYNC_INTERVAL(16),
        .RX_TIMEOUT_CYCLES(64)
    ) dut (.*);

    function automatic logic signed [63:0] tod_ns(
        input logic [79:0] tod
    );
        tod_ns = $signed({16'd0,tod[79:32]}) *
                 64'sd1000000000 +
                 $signed({32'd0,tod[31:0]});
    endfunction

    task automatic check_skew;
        logic signed [63:0] skew;

        skew = tod_ns(ctl_rx_systemtimerin)-
             tod_ns(ctl_tx_systemtimerin);

        if (skew>32 || skew< -32)
            $fatal(1,"Excessive TX/RX skew: %0d ns",skew);
    endtask

    task automatic rx_sample;
        @(posedge rx_serdes_clk0);
        #1ps;
    endtask

    task automatic send_rate(
        input logic signed [31:0] rate
    );
        @(negedge tx_clk);
        freq_scaled_ppm = rate;
        freq_valid = 1;
        @(negedge tx_clk);
        freq_valid = 0;
    endtask

    task automatic send_step(
        input logic signed [63:0] value
    );
        wait(!step_busy);
        @(negedge tx_clk);
        step_ns = value;
        step_valid = 1;
        @(negedge tx_clk);
        step_valid = 0;
        wait(!step_busy);
        #1ps;
    endtask

    logic [79:0] previous_rx;
    logic [31:0] previous_epoch;
    logic previous_valid = 0;

    always @(posedge rx_serdes_clk0) begin
        #1ps;

        if (!arst && rx_time_valid && previous_valid && rx_phase_epoch==previous_epoch) begin
            if (ctl_rx_systemtimerin<previous_rx)
                $fatal(1,"Unexpected backward RX timestamp");
        end

        previous_rx = ctl_rx_systemtimerin;
        previous_epoch = rx_phase_epoch;
        previous_valid = rx_time_valid && !arst;
    end

    initial begin
        #25;
        arst = 0;

        $display("[TEST 1] Initial synchronization");

        wait(tx_time_valid && rx_time_valid);
        rx_sample();
        check_skew();

        $display("[TEST 2] Periodic asynchronous synchronization");

        repeat(200) begin
            rx_sample();

            if (!rx_time_valid)
                $fatal(1,"Unexpected RX timeout");

            check_skew();
        end

        $display("[TEST 3] Absolute time and phase epoch");

        @(negedge tx_clk);
        set_tod = {48'd1700000000,32'd123456789};
        set_valid = 1;
        @(negedge tx_clk);
        set_valid = 0;

        wait(tx_phase_epoch==32'd1);
        wait(rx_phase_epoch==32'd1 && rx_time_valid);
        rx_sample();
        check_skew();

        if (ctl_rx_systemtimerin[79:32]!=48'd1700000000)
            $fatal(1,"Epoch propagation failed");

        $display("[TEST 4] Positive frequency correction");

        send_rate(32'sd6553600);
        wait(dut.tx_rate==32'sd1717987);
        wait(dut.rx_rate_unused==32'sd1717987);

        repeat(100) begin
            rx_sample();
            check_skew();
        end

        $display("[TEST 5] Negative frequency correction");

        send_rate(-32'sd6553600);
        wait(dut.tx_rate==-32'sd1717987);
        wait(dut.rx_rate_unused==-32'sd1717987);

        repeat(100) begin
            rx_sample();
            check_skew();
        end

        $display("[TEST 6] Positive phase correction");

        send_step(64'sd1000000123);
        wait(tx_phase_epoch==32'd2);
        wait(rx_phase_epoch==32'd2 && rx_time_valid);
        rx_sample();
        check_skew();

        $display("[TEST 7] Negative phase correction");

        send_step(-64'sd1000000123);
        wait(tx_phase_epoch==32'd3);
        wait(rx_phase_epoch==32'd3 && rx_time_valid);
        rx_sample();
        check_skew();

        $display("[TEST 8] RX synchronization timeout");

        @(negedge tx_clk);
        tx_run = 0;

        repeat(100) rx_sample();

        if (rx_time_valid)
            $fatal(1,"RX timeout failed");

        $display("[TEST 9] Recovery after TX clock restart");

        tx_run = 1;
        wait(rx_time_valid);
        rx_sample();
        check_skew();

        repeat(100) begin
            rx_sample();

            if (!rx_time_valid)
                $fatal(1,"Recovery failed");

            check_skew();
        end

        $display("[TEST 10] Common reset and resynchronization");

        arst = 1;
        #30;

        if (tx_time_valid || rx_time_valid)
            $fatal(1,"Reset validity failed");

        arst = 0;
        wait(tx_time_valid && rx_time_valid);
        rx_sample();
        check_skew();

        if (tx_phase_epoch!=0 || rx_phase_epoch!=0 || step_busy || step_overrun || cmd_error)
            $fatal(1,"Reset state incorrect");

        $display("*** tb_ptp_cmac_clock: ALL TESTS PASSED ***");
        $finish;
    end

    initial begin
        #100000;
        $fatal(1,"CDC simulation timeout");
    end

endmodule
