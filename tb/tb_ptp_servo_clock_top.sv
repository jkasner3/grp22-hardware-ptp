`timescale 1ns/1ps
module tb_ptp_servo_clock_top;
    logic tx_clk = 0, rx_serdes_clk0 = 0, arst = 0;
    always #1.552 tx_clk = ~tx_clk;
    initial begin #0.7; forever #1.552 rx_serdes_clk0 = ~rx_serdes_clk0; end
    logic [7:0] s_axil_awaddr = 0,s_axil_araddr = 0;
    logic s_axil_awvalid = 0, s_axil_awready, s_axil_wvalid = 0, s_axil_wready;
    logic [31:0] s_axil_wdata = 0, s_axil_rdata;
    logic [3:0] s_axil_wstrb = 4'hf;
    logic [1:0] s_axil_bresp, s_axil_rresp;
    logic s_axil_bvalid, s_axil_bready = 1, s_axil_arvalid = 0,s_axil_arready;
    logic s_axil_rvalid, s_axil_rready = 1;
    logic [79:0] ctl_tx_systemtimerin, ctl_rx_systemtimerin;
    logic tx_time_valid, rx_time_valid;
    logic [31:0] tx_phase_epoch, rx_phase_epoch;
    logic sample_done, step_busy, step_overrun, clock_cmd_error, tx_rst;
    ptp_servo_clock_top #(.SYNC_INTERVAL(32),.RX_TIMEOUT_CYCLES(256)) dut(.*);

    task automatic wr(input logic [7:0] addr,input logic [31:0] data);
        @(negedge tx_clk);
        s_axil_awaddr = addr; s_axil_wdata = data;
        s_axil_awvalid = 1; s_axil_wvalid = 1;
        do @(posedge tx_clk); while (!(s_axil_awready && s_axil_wready));
        @(negedge tx_clk);
        s_axil_awvalid = 0; s_axil_wvalid = 0;
        while (!s_axil_bvalid) @(negedge tx_clk);
        if (s_axil_bresp != 0) $fatal(1,"AXI write failed");
        @(negedge tx_clk);
    endtask
    logic [31:0] rdat;
    task automatic rd(input logic [7:0] addr,output logic [31:0] data);
        @(negedge tx_clk);
        s_axil_araddr = addr; s_axil_arvalid = 1;
        do @(posedge tx_clk); while (!s_axil_arready);
        @(negedge tx_clk);
        s_axil_arvalid = 0;
        while (!s_axil_rvalid) @(negedge tx_clk);
        data = s_axil_rdata;
        if (s_axil_rresp != 0) $fatal(1,"AXI read failed");
        @(negedge tx_clk);
    endtask
    task automatic ts(input logic [7:0] addr,input logic [47:0] sec,input logic [31:0] ns);
        wr(addr,ns); wr(addr+4,sec[31:0]); wr(addr+8,{16'b0,sec[47:32]});
    endtask
    function automatic logic [95:0] ns(input logic [79:0] t);
        return 96'(t[79:32])*96'd1000000000 + 96'(t[31:0]);
    endfunction
    task automatic wait_epoch(input logic [31:0] e);
        wait(tx_phase_epoch == e);
        wait(rx_time_valid && rx_phase_epoch == e);
        repeat(4) @(negedge tx_clk);
        if (step_busy || step_overrun || clock_cmd_error) $fatal(1,"clock command failed");
    endtask
    logic [95:0] before_step,after_step;
    logic [111:0] q_before,q_after;
    logic [79:0] rx_before;
    logic signed [96:0] skew;
    logic error_seen = 0;
    always @(negedge tx_clk) if (!tx_rst && clock_cmd_error) error_seen = 1;
    initial begin
        #0.1 arst = 1;
        repeat(8) @(negedge tx_clk);
        arst = 0;
        wait(!tx_rst && tx_time_valid && rx_time_valid);
        wr(8'h00,1);
        ts(8'h20,48'd1700000000,0); ts(8'h30,0,1000);
        ts(8'h40,0,2000); ts(8'h50,48'd1700000000,3000);
        wr(8'h60,1);
        wait_epoch(1);
        if (ctl_tx_systemtimerin[79:32] != 48'd1700000000)
            $fatal(1,"initial epoch step was truncated");
        wr(8'h00,0);
        before_step = ns(ctl_tx_systemtimerin);
        wr(8'h84,32'h6afd0700); // -2500000000 low word
        wr(8'h88,32'hffffffff);
        wait_epoch(2);
        after_step = ns(ctl_tx_systemtimerin);
        if (after_step+96'd2500000000 < before_step ||
            after_step+96'd2500000000-before_step > 96'd2000)
            $fatal(1,"negative step incorrect");
        wr(8'h80,32'd6553600);
        repeat(8) @(negedge tx_clk);
        if (dut.clock_unit.tx_rate != 32'sd1332741) $fatal(1,"positive rate conversion");
        q_before = dut.clock_unit.tx_q32;
        repeat(100) @(negedge tx_clk);
        q_after = dut.clock_unit.tx_q32;
        if (q_after-q_before != 112'd1332874641100) $fatal(1,"positive rate tick");
        wr(8'h80,-32'sd6553600);
        repeat(8) @(negedge tx_clk);
        if (dut.clock_unit.tx_rate != -32'sd1332741) $fatal(1,"negative rate conversion");
        q_before = dut.clock_unit.tx_q32;
        repeat(100) @(negedge tx_clk);
        q_after = dut.clock_unit.tx_q32;
        if (q_after-q_before != 112'd1332608092900) $fatal(1,"negative rate tick");
        skew = $signed({1'b0,ns(ctl_tx_systemtimerin)})-$signed({1'b0,ns(ctl_rx_systemtimerin)});
        if (skew > 97'sd100 || skew < -97'sd100) $fatal(1,"RX skew in ideal simulation");
        if (error_seen) $fatal(1,"unexpected clock error");

        // Clock status through AXI: generation, valid bits, no errors so far
        rd(8'h8C,rdat); if (rdat != 2 || rdat != tx_phase_epoch) $fatal(1,"CLK_EPOCH %0d != 2",rdat);
        rd(8'h90,rdat); if (rdat != 32'h3) $fatal(1,"CLK_STATUS 0x%0h != 0x3",rdat);
        rd(8'h94,rdat); if (rdat != 0) $fatal(1,"CLK_ERR_CNT %0d != 0",rdat);
        // A step the clock must reject (-9e9 s from ~1.7e9 s): error flagged, epoch unchanged
        wr(8'h84,32'h1d7c0000);
        wr(8'h88,32'h831993af);
        wait(!step_busy);
        repeat(4) @(negedge tx_clk);
        rd(8'h90,rdat); if (rdat != 32'h13) $fatal(1,"rejected step: CLK_STATUS 0x%0h != 0x13",rdat);
        rd(8'h94,rdat); if (rdat != 1) $fatal(1,"rejected step: CLK_ERR_CNT %0d != 1",rdat);
        rd(8'h8C,rdat); if (rdat != 2) $fatal(1,"rejected step changed CLK_EPOCH to %0d",rdat);
        wr(8'h90,32'h10);
        rd(8'h90,rdat); if (rdat != 32'h3) $fatal(1,"W1C: CLK_STATUS 0x%0h != 0x3",rdat);
        $display("ALL TESTS PASSED");
        $finish;
    end
    initial begin #100000; $fatal(1,"timeout"); end
endmodule
