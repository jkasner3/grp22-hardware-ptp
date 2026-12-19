// =============================================================================
// tb_client_cosim.sv
// IE 421 Group 22 - Hardware PTP
//
// Runs the PTP slave event loop (firmware/ptp_client.c, with the mailbox and servo
// drivers, ptp_exchange, ptp_wire and sync_probe) against the real RTL
// (rtl/ptp_nic_core.sv) in xsim via DPI-C. The CMAC model connects the board to a
// PTP master written in C (tests/cosim/client_cosim.c): the master injects frames
// that arrive LOOP cycles later with a CMAC RX timestamp, and every frame the
// board transmits is handed to the master with its departure time. The master
// keeps its own time (simulation time + an offset); the board's clock starts at 0
// and its oscillator runs 10 ppm fast. Run with tests/cosim/run_cosim.ps1 -Which client.
// =============================================================================
`timescale 1ns/1fs     // fs: a 1 ps grid would round the half periods by ~300 ppm

module tb_client_cosim;
    localparam int LOOP = 100;                 // cycles from TX end to RX start
    logic tx_clk = 0, rx_clk = 0, arst = 1;
    // Board oscillator +10 ppm (tx_clk); recovered RX clock at the master's nominal rate.
    localparam real NOMINAL_NS = 1000.0 / 322.265625;          // 3.1030303 ns
    localparam real TX_HALF = NOMINAL_NS / 2.0 / (1.0 + 10e-6);
    localparam real RX_HALF = NOMINAL_NS / 2.0;
    always #(TX_HALF) tx_clk = ~tx_clk;
    initial begin #0.7; forever #(RX_HALF) rx_clk = ~rx_clk; end

    logic [9:0]  awaddr = 0, araddr = 0;
    logic        awvalid = 0, wvalid = 0, arvalid = 0;
    logic [31:0] wdata = 0;
    wire         awready, wready, bvalid, arready, rvalid;
    wire  [1:0]  bresp, rresp;
    wire  [31:0] rdata;
    logic         rx_axis_tvalid = 0, rx_axis_tlast = 0;
    logic [511:0] rx_axis_tdata = 0;
    logic [63:0]  rx_axis_tkeep = 0;
    logic [79:0]  rx_ptp_tstamp_out = 0;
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
        .s_axil_wdata(wdata), .s_axil_wstrb(4'hF), .s_axil_wvalid(wvalid),
        .s_axil_wready(wready), .s_axil_bresp(bresp), .s_axil_bvalid(bvalid),
        .s_axil_bready(1'b1), .s_axil_araddr(araddr), .s_axil_arvalid(arvalid),
        .s_axil_arready(arready), .s_axil_rdata(rdata), .s_axil_rresp(rresp),
        .s_axil_rvalid(rvalid), .s_axil_rready(1'b1),
        .rx_axis_tvalid(rx_axis_tvalid), .rx_axis_tdata(rx_axis_tdata),
        .rx_axis_tkeep(rx_axis_tkeep), .rx_axis_tlast(rx_axis_tlast),
        .rx_axis_tuser(1'b0), .rx_ptp_tstamp_out(rx_ptp_tstamp_out),
        .stat_rx_aligned(1'b1),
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

    // ------------------------------------------------------------ CMAC + cable
    bit          hold_tready = 0;
    longint      cyc = 0;
    byte unsigned cap[$];
    bit          inframe = 0;
    real         cap_t = 0;
    byte unsigned rx_bytes[$];      // master -> board frames, concatenated
    int          rx_len[$];
    longint      rx_due[$];
    byte unsigned rx_build[$];
    byte unsigned tx_bytes[$];      // board -> master frames, concatenated
    int          tx_len[$];
    real         tx_time[$];        // sim time (ns) of each frame's first beat
    int          ts_tag_q[$];
    logic [79:0] ts_val_q[$];
    longint      ts_due_q[$];

    always @(posedge tx_clk) begin
        cyc <= cyc + 1;
        tx_axis_tready <= !hold_tready;
        tx_ptp_tstamp_valid_out <= 1'b0;
        if (ts_due_q.size() != 0 && ts_due_q[0] <= cyc) begin
            tx_ptp_tstamp_valid_out <= 1'b1;
            tx_ptp_tstamp_tag_out <= 16'(ts_tag_q[0]);
            tx_ptp_tstamp_out <= ts_val_q[0];
            void'(ts_tag_q.pop_front()); void'(ts_val_q.pop_front()); void'(ts_due_q.pop_front());
        end
        if (tx_axis_tvalid && tx_axis_tready) begin
            if (!inframe) begin
                cap_t = $realtime;
                if (tx_ptp_1588op_in == 2'd2) begin
                    ts_tag_q.push_back(int'(tx_ptp_tag_field_in));
                    ts_val_q.push_back(ctl_tx_systemtimerin);
                    ts_due_q.push_back(cyc + 20);
                end
            end
            for (int i = 0; i < 64; i++) if (tx_axis_tkeep[i]) cap.push_back(tx_axis_tdata[8*i +: 8]);
            inframe = !tx_axis_tlast;
            if (tx_axis_tlast) begin
                foreach (cap[k]) tx_bytes.push_back(cap[k]);
                tx_len.push_back(cap.size());
                tx_time.push_back(cap_t);
                cap.delete();
            end
        end
    end

    logic [79:0] rx_timer_q = 0;
    always @(posedge rx_clk) rx_timer_q <= ctl_rx_systemtimerin;

    initial begin : rx_driver
        forever begin
            @(posedge tx_clk);
            if (rx_len.size() != 0 && rx_due[0] <= cyc) begin
                int n = rx_len[0];
                logic [79:0] ts = rx_timer_q;
                for (int b = 0; b < (n + 63) / 64; b++) begin
                    rx_axis_tvalid <= 1'b1;
                    rx_axis_tlast <= (b == (n + 63) / 64 - 1);
                    rx_ptp_tstamp_out <= ts;
                    for (int i = 0; i < 64; i++) begin
                        rx_axis_tdata[8*i +: 8] <= (64*b + i < n) ? rx_bytes[64*b + i] : 8'h00;
                        rx_axis_tkeep[i] <= (64*b + i < n);
                    end
                    @(posedge tx_clk);
                end
                rx_axis_tvalid <= 1'b0; rx_axis_tlast <= 1'b0;
                for (int k = 0; k < n; k++) void'(rx_bytes.pop_front());
                void'(rx_len.pop_front()); void'(rx_due.pop_front());
            end
        end
    end

    // ------------------------------------------------------------ DPI
    int n_reads = 0, n_writes = 0;
    export "DPI-C" task sv_axil_write;
    export "DPI-C" task sv_axil_read;
    export "DPI-C" task sv_wait_cycles;
    export "DPI-C" function sv_now_ns;
    export "DPI-C" function sv_rx_byte;
    export "DPI-C" function sv_rx_send;
    export "DPI-C" function sv_tx_len;
    export "DPI-C" function sv_tx_byte;
    export "DPI-C" function sv_tx_time_ns;
    export "DPI-C" function sv_tx_pop;
    import "DPI-C" context task c_client_cosim_main(input real link_ns, output int failures);

    task sv_axil_write(input int addr, input int data);
        @(negedge tx_clk);
        awaddr = addr[9:0]; wdata = data; awvalid = 1; wvalid = 1;
        do @(posedge tx_clk); while (!(awready && wready));
        @(negedge tx_clk);
        awvalid = 0; wvalid = 0;
        while (!bvalid) @(negedge tx_clk);
        if (bresp != 0) $fatal(1, "AXI write error at 0x%03h", addr);
        n_writes++;
    endtask

    task sv_axil_read(input int addr, output int data);
        @(negedge tx_clk);
        araddr = addr[9:0]; arvalid = 1;
        do @(posedge tx_clk); while (!arready);
        @(negedge tx_clk);
        arvalid = 0;
        while (!rvalid) @(negedge tx_clk);
        data = rdata;
        if (rresp != 0) $fatal(1, "AXI read error at 0x%03h", addr);
        n_reads++;
    endtask

    task sv_wait_cycles(input int n);
        repeat (n) @(posedge tx_clk);
    endtask

    function real sv_now_ns();
        return $realtime;
    endfunction
    // Master -> board: append bytes, then send (arrives LOOP cycles from now).
    function void sv_rx_byte(input int b);
        rx_build.push_back(b[7:0]);
    endfunction
    function void sv_rx_send();
        foreach (rx_build[k]) rx_bytes.push_back(rx_build[k]);
        rx_len.push_back(rx_build.size());
        rx_due.push_back(cyc + LOOP);
        rx_build.delete();
    endfunction
    // Board -> master: oldest transmitted frame (0 = none), its bytes, its departure time.
    function int sv_tx_len();
        return tx_len.size() ? tx_len[0] : 0;
    endfunction
    function int sv_tx_byte(input int i);
        return int'(tx_bytes[i]);
    endfunction
    function real sv_tx_time_ns();
        return tx_time[0];
    endfunction
    function void sv_tx_pop();
        for (int k = 0; k < tx_len[0]; k++) void'(tx_bytes.pop_front());
        void'(tx_len.pop_front()); void'(tx_time.pop_front());
    endfunction

    initial begin
        int failures;
        repeat (8) @(negedge tx_clk);
        arst = 0;
        wait (!tx_rst && tx_time_valid && rx_time_valid);
        repeat (8) @(negedge tx_clk);
        c_client_cosim_main(LOOP * 2.0 * TX_HALF, failures);
        $display("  firmware made %0d AXI reads, %0d writes", n_reads, n_writes);
        if (failures != 0) $fatal(1, "%0d client check(s) failed", failures);
        $display("*** tb_client_cosim: ALL TESTS PASSED ***");
        $finish;
    end

    initial begin #20ms; $fatal(1, "cosim timeout"); end
endmodule
