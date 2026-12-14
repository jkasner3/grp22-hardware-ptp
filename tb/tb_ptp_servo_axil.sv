// =============================================================================
// tb_ptp_servo_axil.sv
// Self-checking testbench for the AXI4-Lite register block (ptp_servo_axil).
// Drives the bus the way firmware would and checks the clock-side outputs.
// =============================================================================
`timescale 1ns/1ps

module tb_ptp_servo_axil;

    logic clk = 1'b0;
    logic rst_n;
    always #2 clk = ~clk;

    logic [7:0]  awaddr;  logic awvalid, awready;
    logic [31:0] wdata;   logic [3:0] wstrb; logic wvalid, wready;
    logic [1:0]  bresp;   logic bvalid, bready;
    logic [7:0]  araddr;  logic arvalid, arready;
    logic [31:0] rdata;   logic [1:0] rresp; logic rvalid, rready;

    logic               freq_valid, step_valid, sample_done;
    logic signed [31:0] freq_scaled_ppm;
    logic signed [63:0] step_ns;

    // Clock-status inputs (driven by the test; in the real design, ptp_cmac_clock)
    logic [31:0] clk_epoch = '0;
    logic clk_tx_valid = 0, clk_rx_valid = 0, clk_step_busy = 0, clk_step_overrun = 0;
    logic clk_cmd_error = 0;

    ptp_servo_axil dut (
        .clk(clk), .rst_n(rst_n),
        .s_axil_awaddr(awaddr), .s_axil_awvalid(awvalid), .s_axil_awready(awready),
        .s_axil_wdata(wdata), .s_axil_wstrb(wstrb), .s_axil_wvalid(wvalid), .s_axil_wready(wready),
        .s_axil_bresp(bresp), .s_axil_bvalid(bvalid), .s_axil_bready(bready),
        .s_axil_araddr(araddr), .s_axil_arvalid(arvalid), .s_axil_arready(arready),
        .s_axil_rdata(rdata), .s_axil_rresp(rresp), .s_axil_rvalid(rvalid), .s_axil_rready(rready),
        .freq_valid(freq_valid), .freq_scaled_ppm(freq_scaled_ppm),
        .step_valid(step_valid), .step_ns(step_ns),
        .sample_done(sample_done),
        .clk_epoch(clk_epoch), .clk_tx_time_valid(clk_tx_valid), .clk_rx_time_valid(clk_rx_valid),
        .clk_step_busy(clk_step_busy), .clk_step_overrun(clk_step_overrun),
        .clk_cmd_error(clk_cmd_error)
    );

    task automatic pulse_cmd_error();
        @(negedge clk) clk_cmd_error = 1;
        @(negedge clk) clk_cmd_error = 0;
    endtask

    // Register addresses
    localparam logic [7:0] CTRL = 8'h00, STATUS = 8'h04, KP = 8'h08, KI = 8'h0C,
                           MAX_FREQ = 8'h10, FIRST_STEP = 8'h14, STEP_THRESH = 8'h18,
                           VERSION = 8'h1C, T1 = 8'h20, T2 = 8'h30, T3 = 8'h40, T4 = 8'h50,
                           CMD = 8'h60, SAMPLE_CNT = 8'h64, FREQ_OUT = 8'h68,
                           OFFSET_LO = 8'h70, OFFSET_HI = 8'h74, DELAY_LO = 8'h78, DELAY_HI = 8'h7C,
                           SW_FREQ = 8'h80, SW_STEP_LO = 8'h84, SW_STEP_HI = 8'h88,
                           CLK_EPOCH = 8'h8C, CLK_STATUS = 8'h90, CLK_ERR_CNT = 8'h94;

    int errors = 0;
    task automatic check(input bit cond, input string msg);
        if (!cond) begin errors++; $display("  ERROR: %s", msg); end
    endtask

    // Record clock-side pulses
    int     n_freq, n_step;
    int     last_freq;
    longint last_step;
    always @(posedge clk) begin
        if (freq_valid) begin n_freq++; last_freq = freq_scaled_ppm; end
        if (step_valid) begin n_step++; last_step = step_ns; end
    end

    // ---------------- AXI4-Lite master tasks ----------------
    task automatic axi_write(input logic [7:0] a, input logic [31:0] d,
                             input logic [3:0] be = 4'hF);
        @(negedge clk);
        awaddr = a; awvalid = 1; wdata = d; wstrb = be; wvalid = 1;
        // sample the handshake on the clock edge (awready depends on awvalid)
        do @(posedge clk); while (!(awready && wready));
        @(negedge clk);
        awvalid = 0; wvalid = 0;
        while (!bvalid) @(negedge clk);
        check(bresp == 2'b00, "bresp not OKAY");
        @(negedge clk);
    endtask

    task automatic axi_read(input logic [7:0] a, output logic [31:0] d);
        @(negedge clk);
        araddr = a; arvalid = 1;
        while (!arready) @(negedge clk);
        @(negedge clk);
        arvalid = 0;
        while (!rvalid) @(negedge clk);
        d = rdata;
        check(rresp == 2'b00, "rresp not OKAY");
        @(negedge clk);
    endtask

    task automatic expect_reg(input logic [7:0] a, input logic [31:0] exp, input string name);
        logic [31:0] d;
        axi_read(a, d);
        check(d === exp, $sformatf("%s = 0x%08h, expected 0x%08h", name, d, exp));
    endtask

    task automatic write_ts(input logic [7:0] base, input longint sec, input longint ns);
        axi_write(base + 0, ns[31:0]);
        axi_write(base + 4, sec[31:0]);
        axi_write(base + 8, {16'd0, sec[47:32]});
    endtask

    task automatic wait_done();
        logic [31:0] st;
        do axi_read(STATUS, st); while (!st[4]);
        axi_write(STATUS, 32'h10);   // clear done
    endtask

    logic [31:0] d, lo, hi;

    initial begin
        awvalid = 0; wvalid = 0; arvalid = 0; bready = 1; rready = 1;
        awaddr = 0; wdata = 0; wstrb = 0; araddr = 0;
        rst_n = 0;
        repeat (4) @(posedge clk);
        @(negedge clk) rst_n = 1;

        $display("\n[TEST 1] reset values");
        expect_reg(VERSION,     32'h5054_5332, "VERSION");
        expect_reg(CLK_EPOCH,   32'd0,         "CLK_EPOCH");
        expect_reg(CLK_STATUS,  32'd0,         "CLK_STATUS");
        expect_reg(CLK_ERR_CNT, 32'd0,         "CLK_ERR_CNT");
        expect_reg(CTRL,        32'd0,         "CTRL");
        expect_reg(KP,          32'd3006493,   "KP");
        expect_reg(KI,          32'd1288497,   "KI");
        expect_reg(MAX_FREQ,    32'd13107200,  "MAX_FREQ");
        expect_reg(FIRST_STEP,  32'd20000,     "FIRST_STEP");
        expect_reg(STEP_THRESH, 32'd0,         "STEP_THRESH");
        expect_reg(STATUS,      32'd0,         "STATUS");

        $display("[TEST 2] register read-back and byte strobes");
        axi_write(STEP_THRESH, 32'h1234_5678);
        expect_reg(STEP_THRESH, 32'h1234_5678, "STEP_THRESH");
        axi_write(STEP_THRESH, 32'hAABB_CCDD, 4'b0101);
        expect_reg(STEP_THRESH, 32'h12BB_56DD, "STEP_THRESH (strobed)");
        axi_write(STEP_THRESH, 0);
        write_ts(T3, 64'h0000_ABCD_1234_5678, 32'd999_999_999);
        expect_reg(T3 + 0, 32'd999_999_999, "T3_NS");
        expect_reg(T3 + 4, 32'h1234_5678,   "T3_SEC_LO");
        expect_reg(T3 + 8, 32'h0000_ABCD,   "T3_SEC_HI");

        $display("[TEST 3] measure-only sample through registers");
        write_ts(T1, 64'd1_700_000_000, 0);
        write_ts(T2, 64'd1_700_000_000, 1500);
        write_ts(T3, 64'd1_700_000_000, 5000);
        write_ts(T4, 64'd1_700_000_000, 5600);
        axi_write(CMD, 1);
        wait_done();
        axi_read(OFFSET_LO, lo); axi_read(OFFSET_HI, hi);
        check({hi, lo} == 64'd450, $sformatf("OFFSET = %0d, expected 450", $signed({hi, lo})));
        axi_read(DELAY_LO, lo); axi_read(DELAY_HI, hi);
        check({hi, lo} == 64'd1050, $sformatf("DELAY = %0d, expected 1050", $signed({hi, lo})));
        expect_reg(SAMPLE_CNT, 1, "SAMPLE_CNT");
        check(n_freq == 0 && n_step == 0, "clock must not be touched with servo disabled");

        $display("[TEST 4] negative offset reads back sign-extended");
        write_ts(T2, 64'd1_700_000_000, 200);
        write_ts(T4, 64'd1_700_000_000, 6800);
        axi_write(CMD, 1);
        wait_done();
        axi_read(OFFSET_LO, lo); axi_read(OFFSET_HI, hi);
        check($signed({hi, lo}) == -800, $sformatf("OFFSET = %0d, expected -800", $signed({hi, lo})));

        $display("[TEST 5] software clock control while servo disabled");
        axi_write(SW_FREQ, -32'sd123456);
        repeat (2) @(negedge clk);
        check(n_freq == 1 && last_freq == -123456, "SW_FREQ should drive the clock");
        expect_reg(FREQ_OUT, -32'sd123456, "FREQ_OUT");
        axi_write(SW_STEP_LO, 32'h89AB_CDEF);
        axi_write(SW_STEP_HI, 32'hFFFF_FFFE);
        repeat (2) @(negedge clk);
        check(n_step == 1 && last_step == 64'hFFFF_FFFE_89AB_CDEF, "SW_STEP should drive the clock");

        $display("[TEST 6] servo enabled: step then PI frequency");
        axi_write(CTRL, 1);
        // offset 1.5 ms -> above 20 us first-step threshold -> step
        write_ts(T1, 64'd1_700_000_000, 0);
        write_ts(T2, 64'd1_700_000_000, 1_500_500);
        write_ts(T3, 64'd1_700_000_000, 2_000_000);
        write_ts(T4, 64'd1_700_000_000, 500_500);
        axi_write(CMD, 1);
        wait_done();
        check(n_step == 2 && last_step == -1_500_000, $sformatf("expected step -1500000, got %0d", last_step));
        axi_read(STATUS, d);
        check(d[1] && d[2], "STATUS should show locked + last_step");
        // offset +100 ns -> PI: -(kp+ki)*100 ns = -100 ppb = -6553 scaled_ppm
        write_ts(T2, 64'd1_700_000_000, 600);
        write_ts(T4, 64'd1_700_000_000, 2_000_400);
        axi_write(CMD, 1);
        wait_done();
        check(n_freq == 2, "PI step should send one frequency update");
        check(last_freq >= -6555 && last_freq <= -6552, $sformatf("freq = %0d, expected about -6554", last_freq));
        axi_read(STATUS, d);
        check(d[1] && !d[2], "STATUS should show locked, no step");

        $display("[TEST 7] SW_FREQ ignored while servo enabled");
        axi_write(SW_FREQ, 32'd999);
        repeat (2) @(negedge clk);
        check(n_freq == 2, "SW_FREQ must be ignored when servo_en=1");

        $display("[TEST 8] overrun: CMD while busy");
        axi_write(CMD, 1);
        axi_write(CMD, 1);      // core is still busy with the first one
        wait_done();
        axi_read(STATUS, d);
        check(d[5], "overrun flag should be set");
        axi_write(STATUS, 32'h20);
        axi_read(STATUS, d);
        check(!d[5] && !d[4], "W1C should clear overrun and done");

        $display("[TEST 9] servo_reset via CTRL");
        axi_write(CTRL, 32'h3);
        axi_read(STATUS, d);
        check(!d[1], "servo_reset should clear locked");
        expect_reg(CTRL, 32'd1, "CTRL (reset bit self-clears)");

        $display("[TEST 10] clock status: epoch, valid/busy/overrun bits, error sticky + count");
        clk_epoch = 32'hA5A5_0003;
        expect_reg(CLK_EPOCH, 32'hA5A5_0003, "CLK_EPOCH follows the clock");
        clk_tx_valid = 1; clk_step_busy = 1; clk_step_overrun = 1;
        expect_reg(CLK_STATUS, 32'h0D, "CLK_STATUS tx_valid/busy/overrun");
        // rx_time_valid crosses from the RX clock: the value a read would return
        // (read mux at CLK_STATUS) must lag it by the 2-flop synchronizer.
        @(negedge clk);
        araddr = CLK_STATUS;           // no arvalid: just select the read mux
        clk_rx_valid = 1;
        #0.1 check(dut.rd_mux[1] == 0, "rx_time_valid must not reach the read path combinationally");
        @(negedge clk) check(dut.rd_mux[1] == 0, "rx_time_valid visible after 1 edge: synchronizer missing");
        @(negedge clk) check(dut.rd_mux[1] == 1, "rx_time_valid should be visible after 2 edges");
        clk_step_busy = 0; clk_step_overrun = 0;
        expect_reg(CLK_STATUS, 32'h03, "CLK_STATUS tx_valid + synchronized rx_valid");
        pulse_cmd_error();
        pulse_cmd_error();
        expect_reg(CLK_STATUS, 32'h13, "cmd_error latched");
        expect_reg(CLK_ERR_CNT, 32'd2, "CLK_ERR_CNT counts each rejected command");
        axi_write(CLK_STATUS, 32'h10);
        expect_reg(CLK_STATUS, 32'h03, "W1C clears cmd_error");
        expect_reg(CLK_ERR_CNT, 32'd2, "W1C does not clear the count");
        axi_write(CLK_STATUS, 32'h0F);  // other bits are read-only, bit 4 not written
        expect_reg(CLK_STATUS, 32'h03, "read-only bits ignore writes");
        // A new error on the same edge the W1C write is accepted: the error must win.
        // (wr_en is combinational, so the write is accepted at the first posedge.)
        @(negedge clk);
        awaddr = CLK_STATUS; wdata = 32'h10; wstrb = 4'hF; awvalid = 1; wvalid = 1;
        clk_cmd_error = 1;
        @(posedge clk);
        check(awready && wready, "W1C write should be accepted on this edge");
        @(negedge clk);
        awvalid = 0; wvalid = 0; clk_cmd_error = 0;
        while (bvalid) @(negedge clk);
        expect_reg(CLK_STATUS, 32'h13, "a new error is not lost to a concurrent W1C");
        expect_reg(CLK_ERR_CNT, 32'd3, "CLK_ERR_CNT = 3");
        clk_rx_valid = 0;

        if (errors == 0) $display("\n*** tb_ptp_servo_axil: ALL TESTS PASSED ***\n");
        else             $display("\n*** tb_ptp_servo_axil: %0d ERROR(S) ***\n", errors);
        $finish;
    end

    initial begin
        #1ms;
        $display("*** TIMEOUT ***");
        $finish;
    end

endmodule
