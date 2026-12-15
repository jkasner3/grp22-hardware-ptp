// =============================================================================
// tb_ptp_cmac_clock_rxfast.sv
// IE 421 Group 22 - Hardware PTP
//
// ptp_cmac_clock with the RX (recovered) clock running FASTER than the TX clock.
// tb_ptp_cmac_clock only covers RX slower than TX, where the RX copy of the time
// of day falls behind and is pulled forward by each resync. When RX is faster, the
// RX copy runs ahead and can only be pulled back by the monotonic resync skipping
// one tick per SYNC_INTERVAL cycles, so the RX/TX frequency difference must stay
// below 1/SYNC_INTERVAL (~977 ppm at the default 1024). Here RX is +500 ppm fast
// with the default SYNC_INTERVAL for ~1.2 ms: with no correction the copies would
// drift ~600 ns apart; the test requires them to stay within +/-32 ns throughout,
// with RX never going backwards, across a frequency change and a clock step.
// =============================================================================
`timescale 1ns/1ps

module tb_ptp_cmac_clock_rxfast;

    parameter  real RX_PPM  = 500.0;                     // RX faster than TX by this much
    localparam real RX_HALF = 2.0 * (1.0 - RX_PPM * 1.0e-6);
    localparam int  RUN_CYCLES = 300_000;                // ~1.2 ms of tx_clk
    localparam int  MAX_SKEW_NS = 32;

    logic tx_clk = 0, rx_serdes_clk0 = 0;
    always #2 tx_clk = ~tx_clk;
    initial begin
        #0.7;
        forever #(RX_HALF) rx_serdes_clk0 = ~rx_serdes_clk0;
    end

    logic arst = 1;
    logic set_valid = 0;
    logic [79:0] set_tod = 0;
    logic step_valid = 0;
    logic signed [63:0] step_ns = 0;
    logic freq_valid = 0;
    logic signed [31:0] freq_scaled_ppm = 0;
    logic [79:0] ctl_tx_systemtimerin, ctl_rx_systemtimerin;
    logic tx_time_valid, rx_time_valid;
    logic [31:0] tx_phase_epoch, rx_phase_epoch;
    logic cmd_error, step_busy, step_overrun, tx_rst;

    // Default SYNC_INTERVAL / RX_TIMEOUT_CYCLES on purpose: that is what ships.
    ptp_cmac_clock #(.NOMINAL_INC_Q32(64'h0000000400000000)) dut (.*);

    function automatic longint tod_ns(input logic [79:0] tod);
        return longint'(tod[79:32]) * 64'sd1000000000 + longint'(tod[31:0]);
    endfunction

    // RX must never go backwards within one phase epoch
    logic [79:0] prev_rx;
    logic [31:0] prev_epoch;
    logic        prev_valid = 0;
    always @(posedge rx_serdes_clk0) begin
        #1ps;
        if (!arst && rx_time_valid && prev_valid && rx_phase_epoch == prev_epoch &&
            ctl_rx_systemtimerin < prev_rx)
            $fatal(1, "RX timestamp went backwards");
        prev_rx    = ctl_rx_systemtimerin;
        prev_epoch = rx_phase_epoch;
        prev_valid = rx_time_valid && !arst;
    end

    longint worst_skew = 0;
    bit     checking = 0;
    always @(negedge tx_clk) begin
        longint skew;
        if (checking && rx_time_valid && rx_phase_epoch == tx_phase_epoch && !step_busy) begin
            skew = tod_ns(ctl_rx_systemtimerin) - tod_ns(ctl_tx_systemtimerin);
            if (skew < 0) skew = -skew;
            if (skew > worst_skew) worst_skew = skew;
            if (skew > MAX_SKEW_NS)
                $fatal(1, "RX copy drifted %0d ns from TX at %t", skew, $time);
        end
    end

    bit error_seen = 0;
    always @(negedge tx_clk) if (!tx_rst && (cmd_error || step_overrun)) error_seen = 1;

    task automatic send_rate(input logic signed [31:0] rate);
        @(negedge tx_clk);
        freq_scaled_ppm = rate;
        freq_valid = 1;
        @(negedge tx_clk);
        freq_valid = 0;
    endtask

    task automatic send_step(input logic signed [63:0] value);
        wait (!step_busy);
        @(negedge tx_clk);
        step_ns = value;
        step_valid = 1;
        @(negedge tx_clk);
        step_valid = 0;
        wait (!step_busy);
    endtask

    initial begin
        logic [31:0] e;
        #25 arst = 0;
        wait (tx_time_valid && rx_time_valid);
        repeat (2048) @(negedge tx_clk);
        checking = 1;

        $display("[1] RX +%0.0f ppm, nominal rate", RX_PPM);
        repeat (RUN_CYCLES / 3) @(negedge tx_clk);
        $display("    worst |RX - TX| so far = %0d ns", worst_skew);

        $display("[2] ToD rate -100 ppm (RX copy must follow the new rate)");
        send_rate(-32'sd6553600);
        repeat (RUN_CYCLES / 3) @(negedge tx_clk);
        $display("    worst |RX - TX| so far = %0d ns", worst_skew);

        $display("[3] step +1.5 s, then keep running");
        e = tx_phase_epoch;
        send_step(64'sd1500000000);
        wait (rx_phase_epoch == e + 1);
        repeat (RUN_CYCLES / 3) @(negedge tx_clk);
        $display("    worst |RX - TX| = %0d ns (limit %0d)", worst_skew, MAX_SKEW_NS);

        if (error_seen) $fatal(1, "unexpected clock error");
        if (!rx_time_valid) $fatal(1, "RX time not valid at end of run");
        $display("*** tb_ptp_cmac_clock_rxfast: ALL TESTS PASSED ***");
        $finish;
    end

    initial begin
        #5ms;
        $fatal(1, "simulation timeout");
    end

endmodule
