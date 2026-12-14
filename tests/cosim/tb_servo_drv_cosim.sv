// =============================================================================
// tb_servo_drv_cosim.sv
// IE 421 Group 22 - Hardware PTP
//
// Runs the real firmware driver (firmware/ptp_servo_drv.c) against the real RTL
// (rtl/ptp_servo_clock_top.sv: servo + adjustable clock) in xsim via DPI-C. Every
// register access the driver makes becomes an AXI-Lite transaction on the DUT.
// The test scenarios are in tests/cosim/servo_drv_cosim.c; run with
// tests/cosim/run_cosim.ps1. Needs rtl/ from joe/servo-rtl (VERSION "PTS2").
// =============================================================================
`timescale 1ns/1ps

module tb_servo_drv_cosim;
    logic tx_clk = 0, rx_serdes_clk0 = 0, arst = 0;
    always #1.552 tx_clk = ~tx_clk;
    initial begin #0.7; forever #1.5515 rx_serdes_clk0 = ~rx_serdes_clk0; end

    logic [7:0]  s_axil_awaddr = 0, s_axil_araddr = 0;
    logic        s_axil_awvalid = 0, s_axil_awready, s_axil_wvalid = 0, s_axil_wready;
    logic [31:0] s_axil_wdata = 0, s_axil_rdata;
    logic [3:0]  s_axil_wstrb = 4'hf;
    logic [1:0]  s_axil_bresp, s_axil_rresp;
    logic        s_axil_bvalid, s_axil_bready = 1, s_axil_arvalid = 0, s_axil_arready;
    logic        s_axil_rvalid, s_axil_rready = 1;
    logic [79:0] ctl_tx_systemtimerin, ctl_rx_systemtimerin;
    logic        tx_time_valid, rx_time_valid;
    logic [31:0] tx_phase_epoch, rx_phase_epoch;
    logic        sample_done, step_busy, step_overrun, clock_cmd_error, tx_rst;

    ptp_servo_clock_top #(.SYNC_INTERVAL(32), .RX_TIMEOUT_CYCLES(256)) dut (.*);

    int n_reads = 0, n_writes = 0;

    export "DPI-C" task sv_axil_write;
    export "DPI-C" task sv_axil_read;
    export "DPI-C" function sv_tod_seconds;
    import "DPI-C" context task c_cosim_main(output int failures);

    task sv_axil_write(input int addr, input int data);
        @(negedge tx_clk);
        s_axil_awaddr = addr[7:0]; s_axil_wdata = data; s_axil_wstrb = 4'hf;
        s_axil_awvalid = 1; s_axil_wvalid = 1;
        do @(posedge tx_clk); while (!(s_axil_awready && s_axil_wready));
        @(negedge tx_clk);
        s_axil_awvalid = 0; s_axil_wvalid = 0;
        while (!s_axil_bvalid) @(negedge tx_clk);
        if (s_axil_bresp != 0) $fatal(1, "AXI write error at 0x%02h", addr);
        n_writes++;
    endtask

    task sv_axil_read(input int addr, output int data);
        @(negedge tx_clk);
        s_axil_araddr = addr[7:0]; s_axil_arvalid = 1;
        do @(posedge tx_clk); while (!s_axil_arready);
        @(negedge tx_clk);
        s_axil_arvalid = 0;
        while (!s_axil_rvalid) @(negedge tx_clk);
        data = s_axil_rdata;
        if (s_axil_rresp != 0) $fatal(1, "AXI read error at 0x%02h", addr);
        n_reads++;
    endtask

    function longint sv_tod_seconds();
        return longint'(ctl_tx_systemtimerin[79:32]);
    endfunction

    initial begin
        int failures;
        #0.1 arst = 1;
        repeat (8) @(negedge tx_clk);
        arst = 0;
        wait (!tx_rst && tx_time_valid && rx_time_valid);
        repeat (8) @(negedge tx_clk);
        c_cosim_main(failures);
        $display("  driver made %0d AXI reads, %0d writes", n_reads, n_writes);
        if (failures != 0) $fatal(1, "%0d driver/RTL check(s) failed", failures);
        $display("*** tb_servo_drv_cosim: ALL TESTS PASSED ***");
        $finish;
    end

    initial begin #2ms; $fatal(1, "cosim timeout"); end
endmodule
