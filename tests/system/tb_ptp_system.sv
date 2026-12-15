// =============================================================================
// tb_ptp_system.sv
// IE 421 Group 22 - Hardware PTP
//
// End-to-end system simulation: a PTP master and a direct link, the CMAC's
// timestamping, the real firmware (ptp_wire / ptp_exchange / ptp_servo_drv /
// sync_probe, in tests/system/ptp_system_fw.c via DPI-C) and the real RTL
// (ptp_servo_clock_top: servo + adjustable clock + TX->RX copy), closed loop.
//
//   master (ideal time = sim time + epoch)     board
//   Sync / Follow_Up / Delay_Resp  --link-->   MAC RX: timestamp = ctl_rx_systemtimerin
//                                              at the rx_serdes_clk0 edge -> firmware
//   t4 = arrival time              <--link--   MAC TX: timestamp = ctl_tx_systemtimerin
//                                              at the tx_clk edge (Delay_Req, probes)
//
// * The board's TX oscillator is off by +PPM; rx_serdes_clk0 is recovered from the
//   master, so it runs at exactly nominal (as on the real link).
// * The link has a delay per direction (D_MS, D_SM), uniform jitter [0, JITTER] ns,
//   and with +TC=1 an E2E transparent clock that adds 0.2-5 us of residence time and
//   reports it in correctionField (Sync / Follow_Up / Delay_Req -> Delay_Resp).
// * +JUMP_AT=n makes the master's time jump by JUMP_NS just before Sync n.
// * After PROBE_FROM, the master also sends verify/ probes; the board echoes them and
//   both sides write the CSVs that verify/score.py scores (run_system.ps1 does).
//
// The testbench knows true time, so it measures the board clock's real error (TX and
// RX ToD minus master time) between Syncs. That is the pass criterion, not the
// servo's own offset estimate.
//
// Time is compressed: Sync every 2 ms instead of 1 s, and the servo gains are 500x
// linuxptp's 0.7 / 0.3 ppb/ns, so the loop gain per sample is the same as at 1 Sync/s.
// =============================================================================
`timescale 1ns/1fs

module tb_ptp_system;
    // ------------------------------------------------------------------ config
    localparam real    NOMINAL_NS = 1000.0 / 322.265625;   // 3.1030303 ns
    localparam longint EPOCH_NS   = 64'd1700000000123456789;
    localparam longint SYNC_NS    = 2000000;                // 2 ms
    localparam int     KP = 32'd1503246500;                 // 500 x 3006493 (0.7 ppb/ns)
    localparam int     KI = 32'd644248500;                  // 500 x 1288497 (0.3 ppb/ns)

    real    PPM = 80.0, D_MS = 50.0, D_SM = 50.0, JITTER = 2.0, LIMIT_NS = 10.0;
    int     N_SYNC = 45, SETTLE = 20, TC = 0, JUMP_AT = 0, STEP_THRESH = 0;
    int     PROBE_FROM = 35, PROBES_PER_SYNC = 3, EXPECT_STEPS = 1;
    longint JUMP_NS = 0;
    string  OUT = ".";

    // ------------------------------------------------------------------ clocks
    logic tx_clk = 0, rx_serdes_clk0 = 0, arst = 0;
    bit   cfg_done = 0;
    real  tx_half, rx_half;

    initial begin : tx_gen     // absolute edge schedule: no accumulated rounding
        automatic longint k = 0;
        wait (cfg_done);
        forever begin
            k++;
            #(k * tx_half - $realtime);
            tx_clk = ~tx_clk;
        end
    end
    initial begin : rx_gen
        automatic longint k = 0;
        wait (cfg_done);
        #0.7;
        forever begin
            k++;
            #(0.7 + k * rx_half - $realtime);
            rx_serdes_clk0 = ~rx_serdes_clk0;
        end
    end

    // ------------------------------------------------------------------ DUT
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

    ptp_servo_clock_top dut (.*);

    // ------------------------------------------------------------------ DPI
    typedef byte unsigned frame_t [128];

    export "DPI-C" task sv_axil_write;
    export "DPI-C" task sv_axil_read;
    export "DPI-C" function sv_mac_send;
    import "DPI-C" context task fw_init(input int kp, input int ki, input int step_thresh,
                                        input string out_dir, output int rc);
    import "DPI-C" context task fw_rx(input frame_t frame, input int len, input longint sec,
                                      input int ns, input int gen, input longint now);
    import "DPI-C" context task fw_tx_done(input int tag, input longint sec, input int ns,
                                           input int gen, input longint now);
    import "DPI-C" function int fw_finish(output int samples, output int steps, output int stale,
                                          output int errors, output int probes, output int locked,
                                          output longint offset, output longint delay,
                                          output int freq);
    import "DPI-C" function int ms_build(input int msg_type, input int seq, input longint sec,
                                         input int ns, input longint correction,
                                         input frame_t requester, output frame_t frame);
    import "DPI-C" function int ms_probe(input frame_t id, output frame_t frame);

    task sv_axil_write(input int addr, input int data);
        @(negedge tx_clk);
        s_axil_awaddr = addr[7:0]; s_axil_wdata = data; s_axil_wstrb = 4'hf;
        s_axil_awvalid = 1; s_axil_wvalid = 1;
        do @(posedge tx_clk); while (!(s_axil_awready && s_axil_wready));
        @(negedge tx_clk);
        s_axil_awvalid = 0; s_axil_wvalid = 0;
        while (!s_axil_bvalid) @(negedge tx_clk);
        if (s_axil_bresp != 0) $fatal(1, "AXI write error at 0x%02h", addr);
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
    endtask

    // ------------------------------------------------------------------ master time
    longint jump_applied = 0;
    function automatic longint master_ns();          // master's timestamp of "now"
        return EPOCH_NS + jump_applied + longint'($floor($realtime));
    endfunction
    function automatic real link_jitter();
        return $urandom_range(0, int'(JITTER * 1000.0)) / 1000.0;
    endfunction
    function automatic longint tod_ns(logic [79:0] tod);
        return longint'(tod[79:32]) * 64'd1000000000 + longint'(tod[31:0]);
    endfunction
    task automatic wait_until_ns(longint t);           // integer-ns instant
        if (real'(t) > $realtime) #(real'(t) - $realtime);
    endtask

    // ------------------------------------------------------------------ firmware CPU
    // One process runs the firmware, one event at a time (it takes sim time for its
    // AXI accesses). The MAC queues events for it.
    typedef struct { bit is_rx; frame_t frame; int len; longint sec; int ns; int gen; int tag; } fw_event_t;
    fw_event_t fw_q[$];

    initial begin : firmware_cpu
        fw_event_t e;
        wait (cfg_done);
        forever begin
            wait (fw_q.size() != 0);
            e = fw_q.pop_front();
            if (e.is_rx) fw_rx(e.frame, e.len, e.sec, e.ns, e.gen, longint'($realtime));
            else         fw_tx_done(e.tag, e.sec, e.ns, e.gen, longint'($realtime));
        end
    end

    // ------------------------------------------------------------------ board MAC
    // RX: timestamp at the first rx_serdes_clk0 edge after the frame arrives.
    task automatic board_receive(frame_t f, int len, real delay);
        fw_event_t e;
        #(delay);
        @(posedge rx_serdes_clk0);
        e.is_rx = 1; e.frame = f; e.len = len;
        e.sec = longint'(ctl_rx_systemtimerin[79:32]); e.ns = ctl_rx_systemtimerin[31:0];
        e.gen = rx_phase_epoch;
        fw_q.push_back(e);
    endtask

    // TX: the firmware queues frames; each leaves on a tx_clk edge, is timestamped
    // there, and its timestamp is reported back to the firmware 500 ns later.
    typedef struct { frame_t frame; int len; int tag; } tx_req_t;
    tx_req_t tx_q[$];
    function void sv_mac_send(input frame_t frame, input int len, input int tag);
        tx_req_t r;
        r.frame = frame; r.len = len; r.tag = tag;
        tx_q.push_back(r);
    endfunction

    task automatic tx_report(fw_event_t e);
        #500;
        fw_q.push_back(e);
    endtask

    // (An automatic task, not code in the always block: xelab 2022.2 crashes when a
    // static process forks task calls on its static struct variables.)
    task automatic board_transmit();
        tx_req_t r;
        fw_event_t e;
        r = tx_q.pop_front();
        e.is_rx = 0; e.tag = r.tag;
        e.sec = longint'(ctl_tx_systemtimerin[79:32]); e.ns = ctl_tx_systemtimerin[31:0];
        e.gen = tx_phase_epoch;
        fork
            master_receive(r.frame, r.len);
            tx_report(e);
        join_none
    endtask

    always @(posedge tx_clk) if (tx_q.size() != 0) board_transmit();

    // ------------------------------------------------------------------ master
    int n_delay_req = 0, n_delay_resp = 0, n_probe_replies = 0;
    longint probe_tx[string], probe_rx[string];
    string  probe_order[$];

    function automatic string id_hex(frame_t f, int at);
        string s = "";
        for (int i = 0; i < 16; i++) s = {s, $sformatf("%02x", f[at + i])};
        return s;
    endfunction

    task automatic master_send_ptp(int msg_type, int seq, longint t, longint corr,
                                   frame_t requester, real extra_delay);
        frame_t f;
        int len;
        real d;
        len = ms_build(msg_type, seq, t / 1000000000, int'(t % 1000000000), corr, requester, f);
        d = D_MS + link_jitter() + extra_delay;
        fork
            board_receive(f, len, d);
        join_none
    endtask

    // A frame from the board reaches the master after D_SM (+ TC residence).
    task automatic master_receive(frame_t f, int len);
        real residence = 0.0;
        string id;    // (xelab 2022.2 crashes on a string initialized in a nested block here)
        longint corr_q = 0, t4;
        bit is_ptp = (f[12] == 8'h88 && f[13] == 8'hf7);
        if (is_ptp && TC) begin
            corr_q = longint'($urandom_range(200 * 65536, 5000 * 65536));
            residence = real'(corr_q) / 65536.0;
        end
        #(D_SM + link_jitter() + residence);
        t4 = master_ns();
        if (is_ptp && (f[14] & 8'h0f) == 1) begin                      // Delay_Req
            frame_t req;
            int seq = {f[14 + 30], f[14 + 31]};
            longint c = 0;
            for (int i = 0; i < 8; i++) c = (c << 8) | f[14 + 8 + i];
            for (int i = 0; i < 10; i++) req[i] = f[14 + 20 + i];
            n_delay_req++;
            #10000;                                                     // master turnaround
            master_send_ptp(9, seq, t4, c + corr_q, req, 0.0);
            n_delay_resp++;
        end else if (f[12] == 8'h88 && f[13] == 8'hb5 && f[17] == 2) begin   // probe reply
            id = id_hex(f, 18);
            if (probe_tx.exists(id) && !probe_rx.exists(id)) begin
                probe_rx[id] = t4;
                n_probe_replies++;
            end
        end
    endtask

    task automatic master_probe();
        frame_t id, f;
        int len;
        string s;
        real d;
        for (int i = 0; i < 16; i++) id[i] = $urandom_range(0, 255);
        len = ms_probe(id, f);
        s = id_hex(f, 18);
        probe_tx[s] = master_ns();
        probe_order.push_back(s);
        d = D_MS + link_jitter();
        fork
            board_receive(f, len, d);
        join_none
    endtask

    // ------------------------------------------------------------------ truth monitor
    // Board ToD minus master time, sampled every 16th edge of each clock.
    bit  mon_en = 0;
    real tx_min, tx_max, tx_sum, rx_min, rx_max, rx_sum;
    int  tx_n, rx_n, tx_cyc = 0, rx_cyc = 0;
    function automatic real fabs(real x); return x < 0 ? -x : x; endfunction
    function automatic real fmax(real a, real b); return a > b ? a : b; endfunction
    function automatic real true_error(logic [79:0] tod);
        return real'(tod_ns(tod) - EPOCH_NS - jump_applied) - $realtime;
    endfunction
    function void mon_reset();
        tx_min = 1e30; tx_max = -1e30; tx_sum = 0; tx_n = 0;
        rx_min = 1e30; rx_max = -1e30; rx_sum = 0; rx_n = 0;
    endfunction
    always @(posedge tx_clk) if (mon_en && tx_time_valid && (tx_cyc++ % 16) == 0) begin
        automatic real e = true_error(ctl_tx_systemtimerin);
        if (e < tx_min) tx_min = e;
        if (e > tx_max) tx_max = e;
        tx_sum += e; tx_n++;
    end
    always @(posedge rx_serdes_clk0) if (mon_en && rx_time_valid && (rx_cyc++ % 16) == 0) begin
        automatic real e = true_error(ctl_rx_systemtimerin);
        if (e < rx_min) rx_min = e;
        if (e > rx_max) rx_max = e;
        rx_sum += e; rx_n++;
    end

    // ------------------------------------------------------------------ main
    initial begin
        automatic int failures = 0, mean_n = 0;
        automatic real worst_tx = 0, worst_rx = 0, mean_acc = 0;
        int rc, fd;
        int samples, steps, stale, errors, probes_seen, locked, freq;
        longint offset, delay;
        real expect_bias;
        frame_t none;

        void'($value$plusargs("PPM=%f", PPM));
        void'($value$plusargs("D_MS=%f", D_MS));
        void'($value$plusargs("D_SM=%f", D_SM));
        void'($value$plusargs("JITTER=%f", JITTER));
        void'($value$plusargs("LIMIT_NS=%f", LIMIT_NS));
        void'($value$plusargs("N_SYNC=%d", N_SYNC));
        void'($value$plusargs("SETTLE=%d", SETTLE));
        void'($value$plusargs("TC=%d", TC));
        void'($value$plusargs("JUMP_AT=%d", JUMP_AT));
        void'($value$plusargs("JUMP_NS=%d", JUMP_NS));
        void'($value$plusargs("STEP_THRESH=%d", STEP_THRESH));
        void'($value$plusargs("PROBE_FROM=%d", PROBE_FROM));
        void'($value$plusargs("PROBES_PER_SYNC=%d", PROBES_PER_SYNC));
        void'($value$plusargs("EXPECT_STEPS=%d", EXPECT_STEPS));
        void'($value$plusargs("OUT=%s", OUT));
        tx_half = NOMINAL_NS / 2.0 / (1.0 + PPM * 1e-6);
        rx_half = NOMINAL_NS / 2.0;
        expect_bias = (D_SM - D_MS) / 2.0;   // asymmetry the protocol cannot see
        $display("[system] board osc %0.1f ppm, link %0.1f / %0.1f ns (+0..%0.1f ns jitter), %0d Syncs every 2 ms",
                 PPM, D_MS, D_SM, JITTER, N_SYNC);
        if (TC) $display("[system] transparent clock in the path: 0.2-5 us residence, reported in correctionField");
        if (JUMP_AT) $display("[system] master time jumps %0d ns before Sync %0d; servo re-step threshold %0d ns",
                              JUMP_NS, JUMP_AT, STEP_THRESH);
        cfg_done = 1;

        #0.1 arst = 1;
        repeat (8) @(negedge tx_clk);
        arst = 0;
        wait (!tx_rst && tx_time_valid && rx_time_valid);
        repeat (8) @(negedge tx_clk);

        fw_init(KP, KI, STEP_THRESH, OUT, rc);
        if (rc != 0) $fatal(1, "firmware init failed (%0d)", rc);

        fd = $fopen({OUT, "/truth.csv"}, "w");
        $fwrite(fd, "sync,time_ms,tx_err_min_ns,tx_err_mean_ns,tx_err_max_ns,rx_err_min_ns,rx_err_mean_ns,rx_err_max_ns\n");
        mon_reset();
        mon_en = 1;

        for (int n = 1; n <= N_SYNC; n++) begin
            automatic longint t0 = longint'(n) * SYNC_NS, t1;
            automatic longint res_q = 0, sync_q = 0;
            automatic real residence = 0.0;
            if (TC) begin
                res_q = longint'($urandom_range(200 * 65536, 5000 * 65536));
                residence = real'(res_q) / 65536.0;
                sync_q = res_q / 3;          // TC splits it between Sync and Follow_Up
            end
            // Probes in the interval before this Sync
            if (n > PROBE_FROM)
                for (int p = 1; p <= PROBES_PER_SYNC; p++) begin
                    wait_until_ns(t0 - SYNC_NS + p * SYNC_NS / (PROBES_PER_SYNC + 1));
                    master_probe();
                end
            wait_until_ns(t0);
            // Truth over the interval that just ended
            if (n > 1) begin
                $fwrite(fd, "%0d,%0.3f,%0.3f,%0.3f,%0.3f,%0.3f,%0.3f,%0.3f\n", n - 1, $realtime / 1e6,
                        tx_min, tx_sum / tx_n, tx_max, rx_min, rx_sum / rx_n, rx_max);
                if (tx_max - tx_min < 1e6)
                    $display("[truth] interval %2d: board TX error %8.2f .. %8.2f ns, RX %8.2f .. %8.2f ns",
                             n - 1, tx_min, tx_max, rx_min, rx_max);
                else
                    $display("[truth] interval %2d: board clock not yet on master time", n - 1);
                if (n - 1 > SETTLE) begin
                    worst_tx = fmax(worst_tx, fmax(fabs(tx_max - expect_bias), fabs(tx_min - expect_bias)));
                    worst_rx = fmax(worst_rx, fmax(fabs(rx_max - expect_bias), fabs(rx_min - expect_bias)));
                    mean_acc += tx_sum / tx_n; mean_n++;
                end
                mon_reset();
            end
            if (n == JUMP_AT) jump_applied = JUMP_NS;
            // Two-step Sync, then Follow_Up carrying the precise t1
            t1 = master_ns();
            master_send_ptp(0, n, 0, sync_q, none, residence);
            #20000;
            master_send_ptp(8, n, t1, res_q - sync_q, none, 0.0);
        end
        wait_until_ns(longint'(N_SYNC) * SYNC_NS + SYNC_NS / 2);   // let the last exchange finish
        mon_en = 0;
        $fclose(fd);

        // Master side of the verification capture (verify/master.py format)
        fd = $fopen({OUT, "/master.csv"}, "w");
        $fwrite(fd, "probe,master_tx_ns,master_rx_ns\n");
        foreach (probe_order[i]) begin
            automatic string s = probe_order[i];
            if (probe_rx.exists(s)) $fwrite(fd, "%s,%0d,%0d\n", s, probe_tx[s], probe_rx[s]);
            else                    $fwrite(fd, "%s,%0d,\n", s, probe_tx[s]);
        end
        $fclose(fd);

        void'(fw_finish(samples, steps, stale, errors, probes_seen, locked, offset, delay, freq));

        $display("[result] %0d samples, %0d steps, %0d stale, %0d errors; final offset %0d ns, delay %0d ns, freq %0.4f ppm",
                 samples, steps, stale, errors, offset, delay, freq / 65536.0);
        $display("[result] after interval %0d: worst |board TX - master - (%0.1f)| = %0.2f ns, RX = %0.2f ns, mean TX error %0.2f ns (limit %0.1f)",
                 SETTLE, expect_bias, worst_tx, worst_rx, mean_acc / mean_n, LIMIT_NS);
        $display("[result] probes: %0d sent, %0d echoed by the board, %0d replies at the master",
                 probe_order.size(), probes_seen, n_probe_replies);

        if (!locked)                       begin failures++; $display("FAIL: servo not locked"); end
        if (errors != 0)                   begin failures++; $display("FAIL: %0d firmware errors", errors); end
        if (steps != EXPECT_STEPS)         begin failures++; $display("FAIL: %0d steps, expected %0d", steps, EXPECT_STEPS); end
        if (samples < N_SYNC - 2 - (JUMP_AT ? 1 : 0))
                                           begin failures++; $display("FAIL: only %0d samples", samples); end
        if (mean_n < 5)                    begin failures++; $display("FAIL: too few settled intervals"); end
        if (worst_tx > LIMIT_NS)           begin failures++; $display("FAIL: TX error %0.2f ns > %0.1f", worst_tx, LIMIT_NS); end
        if (worst_rx > LIMIT_NS)           begin failures++; $display("FAIL: RX error %0.2f ns > %0.1f", worst_rx, LIMIT_NS); end
        if (fabs(real'(delay) - (D_MS + D_SM + JITTER) / 2.0) > LIMIT_NS)
                                           begin failures++; $display("FAIL: measured delay %0d ns", delay); end
        if (probe_order.size() != n_probe_replies || probes_seen != probe_order.size())
                                           begin failures++; $display("FAIL: probes lost"); end
        if (failures) $fatal(1, "%0d check(s) failed", failures);
        $display("*** tb_ptp_system: ALL TESTS PASSED ***");
        $finish;
    end
endmodule
