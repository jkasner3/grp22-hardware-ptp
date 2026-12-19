// =============================================================================
// tb_ptp_nic_core.sv
// IE 421 Group 22 - Hardware PTP
//
// Self-checking testbench for ptp_nic_core (servo + clock + frame mailbox behind
// one AXI4-Lite port) against a behavioral model of the CMAC's user side:
//   TX: captures frames from tx_axis (random back-pressure), and for two-step
//       requests returns {tag, ctl_tx_systemtimerin at SOP} ~20 cycles later.
//   RX: drives frames on rx_axis (optional idle gaps), presenting the RX timestamp
//       (ctl_rx_systemtimerin sampled when the frame starts) on the last beat.
// Prints ALL TESTS PASSED on success.
// =============================================================================
`timescale 1ns/1ps

module tb_ptp_nic_core;
    // ------------------------------------------------------------ clocks
    logic tx_clk = 0, rx_clk = 0, arst = 1;
    always #1.5515 tx_clk = ~tx_clk;          // 322.27 MHz
    initial begin #0.7; forever #1.5516 rx_clk = ~rx_clk; end   // recovered clock, ~3 ppm off

    // ------------------------------------------------------------ DUT
    logic [9:0]  awaddr = 0, araddr = 0;
    logic        awvalid = 0, wvalid = 0, bready = 0, arvalid = 0, rready = 0;
    logic [31:0] wdata = 0;
    logic [3:0]  wstrb = 0;
    wire         awready, wready, bvalid, arready, rvalid;
    wire  [1:0]  bresp, rresp;
    wire  [31:0] rdata;

    logic         rx_axis_tvalid = 0, rx_axis_tlast = 0, rx_axis_tuser = 0;
    logic [511:0] rx_axis_tdata = 0;
    logic [63:0]  rx_axis_tkeep = 0;
    logic [79:0]  rx_ptp_tstamp_out = 0;
    logic         stat_rx_aligned = 1;
    wire          tx_axis_tvalid, tx_axis_tlast, tx_axis_tuser;
    logic         tx_axis_tready = 1;
    wire [511:0]  tx_axis_tdata;
    wire [63:0]   tx_axis_tkeep;
    wire [1:0]    tx_ptp_1588op_in;
    wire [15:0]   tx_ptp_tag_field_in;
    logic         tx_ptp_tstamp_valid_out = 0;
    logic [15:0]  tx_ptp_tstamp_tag_out = 0;
    logic [79:0]  tx_ptp_tstamp_out = 0;
    wire [79:0]   ctl_tx_systemtimerin, ctl_rx_systemtimerin;
    wire          tx_rst, tx_time_valid, rx_time_valid, clock_cmd_error;

    ptp_nic_core dut (
        .tx_clk(tx_clk), .rx_serdes_clk0(rx_clk), .arst(arst),
        .s_axil_awaddr(awaddr), .s_axil_awvalid(awvalid), .s_axil_awready(awready),
        .s_axil_wdata(wdata), .s_axil_wstrb(wstrb), .s_axil_wvalid(wvalid),
        .s_axil_wready(wready), .s_axil_bresp(bresp), .s_axil_bvalid(bvalid),
        .s_axil_bready(bready), .s_axil_araddr(araddr), .s_axil_arvalid(arvalid),
        .s_axil_arready(arready), .s_axil_rdata(rdata), .s_axil_rresp(rresp),
        .s_axil_rvalid(rvalid), .s_axil_rready(rready),
        .rx_axis_tvalid(rx_axis_tvalid), .rx_axis_tdata(rx_axis_tdata),
        .rx_axis_tkeep(rx_axis_tkeep), .rx_axis_tlast(rx_axis_tlast),
        .rx_axis_tuser(rx_axis_tuser), .rx_ptp_tstamp_out(rx_ptp_tstamp_out),
        .stat_rx_aligned(stat_rx_aligned),
        .tx_axis_tvalid(tx_axis_tvalid), .tx_axis_tready(tx_axis_tready),
        .tx_axis_tdata(tx_axis_tdata), .tx_axis_tkeep(tx_axis_tkeep),
        .tx_axis_tlast(tx_axis_tlast), .tx_axis_tuser(tx_axis_tuser),
        .tx_ptp_1588op_in(tx_ptp_1588op_in), .tx_ptp_tag_field_in(tx_ptp_tag_field_in),
        .tx_ptp_tstamp_valid_out(tx_ptp_tstamp_valid_out),
        .tx_ptp_tstamp_tag_out(tx_ptp_tstamp_tag_out), .tx_ptp_tstamp_out(tx_ptp_tstamp_out),
        .ctl_tx_systemtimerin(ctl_tx_systemtimerin), .ctl_rx_systemtimerin(ctl_rx_systemtimerin),
        .tx_rst(tx_rst), .tx_time_valid(tx_time_valid), .rx_time_valid(rx_time_valid),
        .clock_cmd_error(clock_cmd_error)
    );

    // ------------------------------------------------------------ bookkeeping
    int errors = 0;
    task automatic check(input bit ok, input string msg);
        if (!ok) begin
            errors++;
            $display("  FAIL: %s", msg);
        end
    endtask

    // ------------------------------------------------------------ CMAC TX model
    int          tready_mode = 0;          // 0 always ready, 1 random, 2 held low
    byte unsigned txcap[$];
    byte unsigned last_tx[$];
    int          tx_frames_seen = 0;
    bit          tx_inframe = 0;
    longint      cyc = 0;
    int          ts_tag_q[$];
    logic [79:0] ts_val_q[$];
    longint      ts_due_q[$];
    logic [79:0] exp_tx_ts [int];
    int          model_errors = 0;

    always @(posedge tx_clk) begin
        cyc <= cyc + 1;
        tx_ptp_tstamp_valid_out <= 1'b0;
        if (ts_due_q.size() != 0 && ts_due_q[0] <= cyc) begin
            tx_ptp_tstamp_valid_out <= 1'b1;
            tx_ptp_tstamp_tag_out   <= 16'(ts_tag_q[0]);
            tx_ptp_tstamp_out       <= ts_val_q[0];
            void'(ts_tag_q.pop_front());
            void'(ts_val_q.pop_front());
            void'(ts_due_q.pop_front());
        end
        case (tready_mode)
            0: tx_axis_tready <= 1'b1;
            1: tx_axis_tready <= ($urandom % 4) != 0;
            default: tx_axis_tready <= 1'b0;
        endcase
        if (tx_axis_tvalid && tx_axis_tready) begin
            if (!tx_inframe) begin
                if (tx_ptp_1588op_in == 2'd2) begin
                    ts_tag_q.push_back(int'(tx_ptp_tag_field_in));
                    ts_val_q.push_back(ctl_tx_systemtimerin);
                    ts_due_q.push_back(cyc + 20);
                    exp_tx_ts[int'(tx_ptp_tag_field_in)] = ctl_tx_systemtimerin;
                end else if (tx_ptp_1588op_in != 2'd0) begin
                    model_errors++;
                    $display("  FAIL: unexpected tx_ptp_1588op_in %0d", tx_ptp_1588op_in);
                end
            end
            for (int i = 0; i < 64; i++) begin
                if (tx_axis_tkeep[i]) txcap.push_back(tx_axis_tdata[8*i +: 8]);
                if (i > 0 && tx_axis_tkeep[i] && !tx_axis_tkeep[i-1]) begin
                    model_errors++;
                    $display("  FAIL: non-contiguous tkeep");
                end
            end
            if (!tx_axis_tlast && tx_axis_tkeep != {64{1'b1}}) begin
                model_errors++;
                $display("  FAIL: partial tkeep before tlast");
            end
            if (tx_axis_tuser) begin
                model_errors++;
                $display("  FAIL: tx_axis_tuser set");
            end
            if (tx_axis_tlast) begin
                last_tx = txcap;
                txcap.delete();
                tx_frames_seen++;
                tx_inframe = 0;
            end else begin
                tx_inframe = 1;
            end
        end
    end

    // RX timestamp source: the RX time-of-day, sampled in its own domain.
    logic [79:0] rx_timer_q = 0;
    always @(posedge rx_clk) rx_timer_q <= ctl_rx_systemtimerin;

    // ------------------------------------------------------------ AXI-Lite master
    task automatic axi_write(input logic [9:0] a, input logic [31:0] d, input logic [3:0] s = 4'hF);
        @(posedge tx_clk);
        awaddr <= a; awvalid <= 1'b1; wdata <= d; wstrb <= s; wvalid <= 1'b1; bready <= 1'b1;
        forever begin
            @(posedge tx_clk);
            if (awready && wready) break;
        end
        awvalid <= 1'b0; wvalid <= 1'b0;
        do @(posedge tx_clk); while (!bvalid);
        if (bresp != 2'b00) begin errors++; $display("  FAIL: bresp %0d at 0x%03h", bresp, a); end
    endtask

    task automatic axi_read(input logic [9:0] a, output logic [31:0] d);
        @(posedge tx_clk);
        araddr <= a; arvalid <= 1'b1; rready <= 1'b1;
        forever begin
            @(posedge tx_clk);
            if (arready) break;
        end
        arvalid <= 1'b0;
        do @(posedge tx_clk); while (!rvalid);
        d = rdata;
    endtask

    // ------------------------------------------------------------ frame helpers
    byte unsigned fb[$];             // frame under construction / expected
    task automatic mk_frame(input int len, input logic [15:0] et, input int seq, input bit vlan = 0);
        int hdr;
        fb.delete();
        fb.push_back(8'h01); fb.push_back(8'h1B); fb.push_back(8'h19);
        fb.push_back(8'h00); fb.push_back(8'h00); fb.push_back(8'h00);
        fb.push_back(8'h02); fb.push_back(8'h00); fb.push_back(8'h00);
        fb.push_back(8'h00); fb.push_back(8'h00); fb.push_back(8'h01);
        if (vlan) begin fb.push_back(8'h81); fb.push_back(8'h00); fb.push_back(8'h00); fb.push_back(8'h05); end
        fb.push_back(et[15:8]); fb.push_back(et[7:0]);
        hdr = fb.size();
        for (int k = hdr; k < len; k++) fb.push_back((k == hdr) ? 8'(seq) : 8'(seq * 7 + k));
    endtask

    task automatic tx_send(input bit with_ts, input logic [15:0] tag);
        int n = fb.size();
        for (int w = 0; w < (n + 3) / 4; w++) begin
            logic [31:0] d = 0;
            logic [3:0]  s = 0;
            for (int j = 0; j < 4; j++)
                if (4*w + j < n) begin d[8*j +: 8] = fb[4*w + j]; s[j] = 1'b1; end
            axi_write(10'h300 + 10'(4*w), d, s);
        end
        axi_write(10'h144, {16'h0, tag});
        axi_write(10'h140, {15'h0, with_ts, 8'h0, 8'(n)});
    endtask

    task automatic wait_tx(input int target);
        int t = 0;
        while (tx_frames_seen < target && t < 2000) begin @(posedge tx_clk); t++; end
        check(tx_frames_seen >= target, $sformatf("TX frame %0d never appeared", target));
    endtask

    // Drive fb on rx_axis. Returns the timestamp the CMAC would report.
    task automatic rx_send(input bit err, input bit gaps, output logic [79:0] ts);
        int n = fb.size();
        int nb = (n + 63) / 64;
        ts = rx_timer_q;
        for (int b = 0; b < nb; b++) begin
            if (gaps && b > 0 && ($urandom % 2)) begin
                @(posedge tx_clk);
                rx_axis_tvalid <= 1'b0;
            end
            @(posedge tx_clk);
            rx_axis_tvalid <= 1'b1;
            rx_axis_tlast  <= (b == nb - 1);
            rx_axis_tuser  <= (b == nb - 1) && err;
            rx_ptp_tstamp_out <= (b == nb - 1) ? ts : 80'hBAD_BAD_BAD;
            for (int i = 0; i < 64; i++) begin
                rx_axis_tdata[8*i +: 8] <= (64*b + i < n) ? fb[64*b + i] : 8'($urandom);
                rx_axis_tkeep[i]        <= (64*b + i < n);
            end
        end
        @(posedge tx_clk);
        rx_axis_tvalid <= 1'b0; rx_axis_tlast <= 1'b0; rx_axis_tuser <= 1'b0;
        repeat (3) @(posedge tx_clk);
    endtask

    // Compare the mailbox head frame against fb (first min(len,128) bytes).
    task automatic check_rx_head(input string what, input logic [79:0] ts, input logic [31:0] gen);
        logic [31:0] v;
        int n = fb.size();
        int m = (n < 128) ? n : 128;
        bit data_ok = 1;
        axi_read(10'h104, v);
        check(v[0], {what, ": rx_avail not set"});
        axi_read(10'h120, v);
        check(v[13:0] == 14'(n), $sformatf("%s: RX_LEN %0d, expected %0d", what, v[13:0], n));
        check(v[16] == (n > 128), {what, ": truncated flag wrong"});
        for (int w = 0; w < (m + 3) / 4; w++) begin
            axi_read(10'h200 + 10'(4*w), v);
            for (int j = 0; j < 4; j++) begin
                // xsim 2022.2 mis-compares a variable part-select against a byte-queue
                // element directly: copy both into plain 8-bit variables first.
                logic [7:0] got, exp;
                if (4*w + j < m) begin
                    got = v >> (8*j);
                    exp = fb[4*w + j];
                    if (got !== exp) begin
                        if (data_ok) $display("  %s: byte %0d = 0x%02h, expected 0x%02h", what, 4*w + j, got, exp);
                        data_ok = 0;
                    end
                end
            end
        end
        check(data_ok, {what, ": RX data mismatch"});
        axi_read(10'h124, v); check(v == ts[31:0],  {what, ": RX_TS_NS wrong"});
        axi_read(10'h128, v); check(v == ts[63:32], {what, ": RX_TS_SEC_LO wrong"});
        axi_read(10'h12C, v); check(v[15:0] == ts[79:64], {what, ": RX_TS_SEC_HI wrong"});
        axi_read(10'h130, v); check(v == gen, $sformatf("%s: RX_GEN 0x%08h, expected 0x%08h", what, v, gen));
    endtask

    task automatic check_tx_wire(input string what);
        int n = fb.size();
        int np = (n < 60) ? 60 : n;
        bit ok = (last_tx.size() == np);
        for (int k = 0; k < np && ok; k++)
            if (last_tx[k] != ((k < n) ? fb[k] : 8'h00)) ok = 0;
        check(ok, $sformatf("%s: wire frame wrong (got %0d bytes, expected %0d)", what, last_tx.size(), np));
    endtask

    // ------------------------------------------------------------ test sequence
    logic [31:0] v, epoch, rx_cnt0;
    logic [79:0] ts;
    int seen;

    initial begin
        repeat (5) @(posedge tx_clk);
        arst = 0;
        repeat (20) @(posedge tx_clk);

        $display("TEST 1: register map");
        axi_read(10'h100, v); check(v == 32'h504D_4231, $sformatf("MB_ID 0x%08h", v));
        axi_read(10'h01C, v); check(v[31:8] == 24'h505453, $sformatf("servo VERSION 0x%08h", v));
        axi_read(10'h108, v); check(v == 32'h3, "MB_FILTER reset value");
        axi_read(10'h104, v); check(v[3:0] == 4'b1000, $sformatf("MB_STATUS 0x%08h (link up, all empty)", v));
        axi_read(10'h08C, epoch);

        $display("TEST 2: 58-byte PTP frame, two-step timestamp, padded to 60");
        mk_frame(58, 16'h88F7, 1);
        seen = tx_frames_seen;
        tx_send(1, 16'h1234);
        wait_tx(seen + 1);
        check_tx_wire("T2");
        repeat (40) @(posedge tx_clk);
        axi_read(10'h104, v); check(v[2], "T2: txts_avail not set");
        axi_read(10'h150, v); check(v[15:0] == 16'h1234, $sformatf("T2: TXTS_TAG 0x%04h", v[15:0]));
        axi_read(10'h154, v); check(v == exp_tx_ts[16'h1234][31:0], "T2: TXTS_NS");
        axi_read(10'h158, v); check(v == exp_tx_ts[16'h1234][63:32], "T2: TXTS_SEC_LO");
        axi_read(10'h15C, v); check(v[15:0] == exp_tx_ts[16'h1234][79:64], "T2: TXTS_SEC_HI");
        axi_read(10'h160, v); check(v == epoch, "T2: TXTS_GEN");
        axi_write(10'h164, 0);
        axi_read(10'h104, v); check(!v[2], "T2: txts_avail after pop");
        axi_read(10'h118, v); check(v == 1, "T2: MB_TX_COUNT");

        $display("TEST 3: loop the frame back through RX");
        fb = last_tx;
        rx_send(0, 0, ts);
        check_rx_head("T3", ts, epoch);
        axi_write(10'h134, 0);
        axi_read(10'h104, v); check(!v[0], "T3: rx_avail after pop");
        axi_read(10'h114, v); check(v == 1, "T3: MB_RX_COUNT");

        $display("TEST 4: 100-byte frame, two beats, no timestamp, random back-pressure");
        tready_mode = 1;
        mk_frame(100, 16'h88B5, 2);
        seen = tx_frames_seen;
        tx_send(0, 16'h5555);
        wait_tx(seen + 1);
        check_tx_wire("T4");
        repeat (40) @(posedge tx_clk);
        axi_read(10'h104, v); check(!v[2], "T4: unexpected TX timestamp");
        tready_mode = 0;
        rx_send(0, 1, ts);
        check_rx_head("T4", ts, epoch);
        axi_write(10'h134, 0);

        $display("TEST 5: EtherType filter, 802.1Q tag");
        axi_read(10'h114, rx_cnt0);
        mk_frame(80, 16'h0800, 3);
        rx_send(0, 0, ts);
        axi_read(10'h114, v); check(v == rx_cnt0, "T5: IPv4 frame accepted with default filter");
        axi_write(10'h108, 32'h7);
        rx_send(0, 0, ts);
        check_rx_head("T5 IPv4", ts, epoch);
        axi_write(10'h134, 0);
        axi_write(10'h108, 32'h3);
        mk_frame(70, 16'h88F7, 4, 1);
        rx_send(0, 0, ts);
        check_rx_head("T5 VLAN", ts, epoch);
        axi_write(10'h134, 0);

        $display("TEST 6: 200-byte frame truncated to 128 stored bytes");
        mk_frame(200, 16'h88F7, 5);
        rx_send(0, 1, ts);
        check_rx_head("T6", ts, epoch);
        axi_write(10'h134, 0);

        $display("TEST 7: bad FCS dropped");
        axi_read(10'h114, rx_cnt0);
        mk_frame(64, 16'h88F7, 6);
        rx_send(1, 0, ts);
        axi_read(10'h114, v); check(v == rx_cnt0, "T7: bad-FCS frame accepted");
        axi_read(10'h10C, v); check(v[3], "T7: rx_fcs flag not set");
        axi_write(10'h10C, 32'h8);
        axi_read(10'h10C, v); check(!v[3], "T7: rx_fcs flag not cleared");

        $display("TEST 8: RX FIFO overflow keeps the oldest 4, counts drops");
        for (int i = 0; i < 6; i++) begin mk_frame(60, 16'h88F7, 10 + i); rx_send(0, 0, ts); end
        axi_read(10'h104, v); check(v[11:8] == 4, $sformatf("T8: %0d frames queued", v[11:8]));
        axi_read(10'h110, v); check(v == 2, $sformatf("T8: MB_RX_DROPS %0d", v));
        axi_read(10'h10C, v); check(v[0], "T8: rx_drop flag");
        for (int i = 0; i < 4; i++) begin
            axi_read(10'h20C, v);          // bytes 12..15: EtherType, then the sequence byte
            check(v[23:16] == 8'(10 + i), $sformatf("T8: frame %0d out of order (seq %0d)", i, v[23:16]));
            axi_write(10'h134, 0);
        end
        axi_read(10'h104, v); check(!v[0], "T8: FIFO not empty");
        axi_write(10'h10C, 32'hF);

        $display("TEST 9: TX rejects while busy and bad lengths");
        tready_mode = 2;
        mk_frame(60, 16'h88F7, 20);
        seen = tx_frames_seen;
        tx_send(0, 16'h0);
        axi_read(10'h104, v); check(v[1], "T9: tx_busy not set");
        axi_write(10'h140, 32'd60);
        axi_read(10'h10C, v); check(v[1], "T9: TX_CTRL while busy not flagged");
        axi_write(10'h10C, 32'h2);
        axi_write(10'h300, 32'hFFFF_FFFF);
        axi_read(10'h10C, v); check(v[1], "T9: TX buffer write while busy not flagged");
        axi_read(10'h300, v); check(v == {fb[3], fb[2], fb[1], fb[0]}, "T9: TX buffer changed while busy");
        axi_write(10'h10C, 32'h2);
        tready_mode = 0;
        wait_tx(seen + 1);
        check_tx_wire("T9");
        repeat (5) @(posedge tx_clk);
        check(tx_frames_seen == seen + 1, "T9: rejected TX_CTRL sent a second frame");
        axi_write(10'h140, 32'd0);
        axi_read(10'h10C, v); check(v[1], "T9: length 0 not rejected");
        axi_write(10'h10C, 32'h2);
        axi_write(10'h140, 32'd129);
        axi_read(10'h10C, v); check(v[1], "T9: length 129 not rejected");
        axi_write(10'h10C, 32'h2);
        repeat (10) @(posedge tx_clk);
        check(tx_frames_seen == seen + 1, "T9: bad length sent a frame");

        $display("TEST 10: TX timestamp FIFO overflow");
        for (int i = 0; i < 5; i++) begin
            mk_frame(60, 16'h88F7, 30 + i);
            seen = tx_frames_seen;
            tx_send(1, 16'h0A00 + 16'(i));
            wait_tx(seen + 1);
        end
        repeat (40) @(posedge tx_clk);
        axi_read(10'h104, v); check(v[19:16] == 4, $sformatf("T10: %0d timestamps queued", v[19:16]));
        axi_read(10'h10C, v); check(v[2], "T10: txts_drop flag");
        for (int i = 0; i < 4; i++) begin
            axi_read(10'h150, v); check(v[15:0] == 16'h0A00 + 16'(i), $sformatf("T10: tag 0x%04h", v[15:0]));
            axi_read(10'h154, v); check(v == exp_tx_ts[int'(16'h0A00) + i][31:0], "T10: ns");
            axi_write(10'h164, 0);
        end
        axi_write(10'h10C, 32'hF);

        $display("TEST 11: generation guard around a clock step");
        axi_write(10'h084, 32'd1000);         // SW_STEP_LO (servo disabled after reset)
        axi_write(10'h088, 32'd0);            // SW_STEP_HI: send the step
        begin
            int t = 0;
            do begin axi_read(10'h08C, v); t++; end while (v == epoch && t < 200);
            check(v != epoch, "T11: clock generation did not change after a step");
        end
        epoch = v;
        mk_frame(60, 16'h88F7, 40);
        rx_send(0, 0, ts);
        check_rx_head("T11 inside guard", ts, 32'hFFFF_FFFF);
        axi_write(10'h134, 0);
        repeat (600) @(posedge tx_clk);
        rx_send(0, 0, ts);
        check_rx_head("T11 after guard", ts, epoch);
        axi_write(10'h134, 0);

        errors += model_errors;
        if (errors == 0) $display("ALL TESTS PASSED");
        else $display("%0d ERRORS", errors);
        $finish;
    end

    initial begin
        #2ms;
        $display("TIMEOUT");
        $finish;
    end
endmodule
