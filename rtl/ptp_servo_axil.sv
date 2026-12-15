// =============================================================================
// ptp_servo_axil.sv
// IE 421 Group 22 - Hardware PTP
//
// AXI4-Lite register block around ptp_servo_core. Firmware writes the four
// timestamps of a PTP exchange, writes CMD, and the servo corrects the clock.
//
// Firmware can also drive the clock directly (SW_FREQ / SW_STEP) while the
// servo is disabled, so clock correction can be moved into software without
// changing the hardware interface to the adjustable clock.
//
// Register map (32-bit registers, byte addresses):
//   0x00 CTRL        RW  [0] servo_en (reset 0)  [1] servo_reset (write 1, self-clearing)
//   0x04 STATUS      R/W1C
//                        [0] busy        (RO) servo is processing a sample
//                        [1] locked      (RO)
//                        [2] last_step   (RO) last sample stepped the clock
//                        [3] neg_delay   (RO) last sample had negative path delay
//                        [4] done        (W1C) a sample finished since last clear
//                        [5] overrun     (W1C) CMD written while busy (sample dropped)
//   0x08 KP          RW  Q16.16 scaled_ppm per ns   (reset: linuxptp 0.7 ppb/ns)
//   0x0C KI          RW  Q16.16 scaled_ppm per ns   (reset: linuxptp 0.3 ppb/ns)
//   0x10 MAX_FREQ    RW  scaled_ppm                 (reset: 200 ppm)
//   0x14 FIRST_STEP  RW  ns, 0 = off                (reset: 20000)
//   0x18 STEP_THRESH RW  ns, 0 = off                (reset: 0)
//   0x1C VERSION     RO  0x5054_5331 ("PTS1")
//   0x20/24/28 T1    RW  ns[31:0] / sec[31:0] / sec[47:32]
//   0x30/34/38 T2    RW  same layout
//   0x40/44/48 T3    RW  same layout
//   0x50/54/58 T4    RW  same layout
//   0x60 CMD         WO  [0] start: process T1..T4
//   0x64 SAMPLE_CNT  RO  samples processed
//   0x68 FREQ_OUT    RO  frequency (scaled_ppm) last sent to the clock
//   0x70/74 OFFSET   RO  last offset ns, signed 64 (lo / hi)
//   0x78/7C DELAY    RO  last path delay ns, signed 64 (lo / hi)
//   0x80 SW_FREQ     WO  if servo_en=0: send this frequency (scaled_ppm) to the clock
//   0x84 SW_STEP_LO  RW  low word of a software step (ns)
//   0x88 SW_STEP_HI  WO  if servo_en=0: writing this word sends step {HI,LO} to the clock
//   0x8C CLK_EPOCH   RO  clock generation: increments on every clock step/set
//                        (tx_phase_epoch). Samples whose timestamps were taken in
//                        different generations must be discarded.
//   0x90 CLK_STATUS  R/W1C
//                        [0] tx_time_valid  (RO)
//                        [1] rx_time_valid  (RO, synchronized from the RX clock)
//                        [2] step_busy      (RO) a step is being applied (~70 cycles)
//                        [3] step_overrun   (RO) a step was dropped (sticky in the clock)
//                        [4] cmd_error      (W1C) the clock rejected a step or rate
//   0x94 CLK_ERR_CNT RO  number of rejected clock commands (saturates)
// =============================================================================
`timescale 1ns/1ps

module ptp_servo_axil (
    input  logic               clk,
    input  logic               rst_n,

    // AXI4-Lite slave
    input  logic [7:0]         s_axil_awaddr,
    input  logic               s_axil_awvalid,
    output logic               s_axil_awready,
    input  logic [31:0]        s_axil_wdata,
    input  logic [3:0]         s_axil_wstrb,
    input  logic               s_axil_wvalid,
    output logic               s_axil_wready,
    output logic [1:0]         s_axil_bresp,
    output logic               s_axil_bvalid,
    input  logic               s_axil_bready,
    input  logic [7:0]         s_axil_araddr,
    input  logic               s_axil_arvalid,
    output logic               s_axil_arready,
    output logic [31:0]        s_axil_rdata,
    output logic [1:0]         s_axil_rresp,
    output logic               s_axil_rvalid,
    input  logic               s_axil_rready,

    // To the adjustable clock
    output logic               freq_valid,
    output logic signed [31:0] freq_scaled_ppm,
    output logic               step_valid,
    output logic signed [63:0] step_ns,

    // Interrupt-style pulse when a sample finishes
    output logic               sample_done,

    // Status from the adjustable clock (tie to 0 if there is no clock)
    input  logic [31:0]        clk_epoch,          // clk domain
    input  logic               clk_tx_time_valid,  // clk domain
    input  logic               clk_rx_time_valid,  // RX clock domain: synchronized here
    input  logic               clk_step_busy,      // clk domain
    input  logic               clk_step_overrun,   // clk domain
    input  logic               clk_cmd_error       // clk domain, 1-cycle pulse
);

    localparam logic [31:0] VERSION         = 32'h5054_5332;   // "PTS2": adds CLK_* registers
    localparam logic [31:0] KP_RESET        = 32'd3006493;   // ~0.7 ppb/ns (exact would be 3006477; 6 ppm off)
    localparam logic [31:0] KI_RESET        = 32'd1288497;   // ~0.3 ppb/ns (exact would be 1288490; 5 ppm off)
    localparam logic [31:0] MAX_FREQ_RESET  = 32'd13107200;  // 200 ppm
    localparam logic [31:0] FIRST_STEP_RST  = 32'd20000;     // 20 us

    // ------------------------------------------------------------------
    // Registers
    // ------------------------------------------------------------------
    logic        servo_en, servo_reset;
    logic [31:0] kp, ki, max_freq, first_step, step_thresh;
    logic [31:0] t_ns  [4];
    logic [31:0] t_slo [4];
    logic [15:0] t_shi [4];
    logic [31:0] sw_step_lo;
    logic        done_sticky, overrun_sticky;
    logic        start;

    // Clock status
    (* ASYNC_REG = "TRUE" *) logic [1:0] rx_valid_sync;
    logic        clk_err_sticky;
    logic [31:0] clk_err_cnt;

    always_ff @(posedge clk) begin
        if (!rst_n) rx_valid_sync <= '0;
        else        rx_valid_sync <= {rx_valid_sync[0], clk_rx_time_valid};
    end

    // ------------------------------------------------------------------
    // Core
    // ------------------------------------------------------------------
    logic               core_ready;
    logic               core_freq_valid, core_step_valid, core_result_valid;
    logic signed [31:0] core_freq;
    logic signed [63:0] core_step;
    logic signed [63:0] core_offset, core_delay;
    logic               core_locked, core_neg_delay, core_last_step;
    logic [31:0]        core_count;

    ptp_servo_core u_core (
        .clk               (clk),
        .rst_n             (rst_n),
        .servo_en          (servo_en),
        .servo_reset       (servo_reset),
        .kp                (kp),
        .ki                (ki),
        .max_freq          (max_freq),
        .first_step_thresh (first_step),
        .step_thresh       (step_thresh),
        .sample_valid      (start),
        .sample_ready      (core_ready),
        .t1                ({t_shi[0], t_slo[0], t_ns[0]}),
        .t2                ({t_shi[1], t_slo[1], t_ns[1]}),
        .t3                ({t_shi[2], t_slo[2], t_ns[2]}),
        .t4                ({t_shi[3], t_slo[3], t_ns[3]}),
        .freq_valid        (core_freq_valid),
        .freq_scaled_ppm   (core_freq),
        .step_valid        (core_step_valid),
        .step_ns           (core_step),
        .result_valid      (core_result_valid),
        .offset_ns         (core_offset),
        .delay_ns          (core_delay),
        .locked            (core_locked),
        .neg_delay         (core_neg_delay),
        .last_was_step     (core_last_step),
        .sample_count      (core_count)
    );

    // ------------------------------------------------------------------
    // AXI write channel: accept address+data together, one at a time
    // ------------------------------------------------------------------
    wire wr_en = s_axil_awvalid && s_axil_wvalid && !s_axil_bvalid;
    assign s_axil_awready = wr_en;
    assign s_axil_wready  = wr_en;
    assign s_axil_bresp   = 2'b00;

    wire [5:0] wr_idx = s_axil_awaddr[7:2];
    wire [1:0] ts_k   = {~wr_idx[3], wr_idx[2]};   // timestamp number for idx 0x08..0x17

    function automatic logic [31:0] strb(input logic [31:0] old_v,
                                         input logic [31:0] new_v,
                                         input logic [3:0]  be);
        for (int b = 0; b < 4; b++)
            strb[b*8 +: 8] = be[b] ? new_v[b*8 +: 8] : old_v[b*8 +: 8];
    endfunction

    wire [31:0] wd = s_axil_wdata;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            servo_en        <= 1'b0;
            servo_reset     <= 1'b0;
            kp              <= KP_RESET;
            ki              <= KI_RESET;
            max_freq        <= MAX_FREQ_RESET;
            first_step      <= FIRST_STEP_RST;
            step_thresh     <= '0;
            for (int i = 0; i < 4; i++) begin
                t_ns[i]  <= '0;
                t_slo[i] <= '0;
                t_shi[i] <= '0;
            end
            sw_step_lo      <= '0;
            done_sticky     <= 1'b0;
            overrun_sticky  <= 1'b0;
            clk_err_sticky  <= 1'b0;
            clk_err_cnt     <= '0;
            start           <= 1'b0;
            s_axil_bvalid   <= 1'b0;
            freq_valid      <= 1'b0;
            freq_scaled_ppm <= '0;
            step_valid      <= 1'b0;
            step_ns         <= '0;
            sample_done     <= 1'b0;
        end else begin
            servo_reset <= 1'b0;
            start       <= 1'b0;
            freq_valid  <= 1'b0;
            step_valid  <= 1'b0;
            sample_done <= core_result_valid;

            if (core_result_valid) done_sticky <= 1'b1;

            // A W1C write in the same cycle as a new error loses to the error (below).
            if (clk_cmd_error && clk_err_cnt != '1) clk_err_cnt <= clk_err_cnt + 1;

            // core -> clock
            if (core_freq_valid) begin
                freq_valid      <= 1'b1;
                freq_scaled_ppm <= core_freq;
            end
            if (core_step_valid) begin
                step_valid <= 1'b1;
                step_ns    <= core_step;
            end

            // B channel
            if (wr_en)
                s_axil_bvalid <= 1'b1;
            else if (s_axil_bready)
                s_axil_bvalid <= 1'b0;

            if (wr_en) begin
                case (wr_idx)
                    6'h00: begin // CTRL
                        if (s_axil_wstrb[0]) begin
                            servo_en    <= wd[0];
                            servo_reset <= wd[1];
                        end
                    end
                    6'h01: begin // STATUS (W1C)
                        if (s_axil_wstrb[0]) begin
                            if (wd[4]) done_sticky    <= 1'b0;
                            if (wd[5]) overrun_sticky <= 1'b0;
                        end
                    end
                    6'h02: kp          <= strb(kp,          wd, s_axil_wstrb);
                    6'h03: ki          <= strb(ki,          wd, s_axil_wstrb);
                    6'h04: max_freq    <= strb(max_freq,    wd, s_axil_wstrb);
                    6'h05: first_step  <= strb(first_step,  wd, s_axil_wstrb);
                    6'h06: step_thresh <= strb(step_thresh, wd, s_axil_wstrb);
                    default: ;
                endcase

                // Timestamp registers: Tk at 0x20 + 0x10*k, words {ns, sec_lo, sec_hi}
                // word index 0x08..0x17 -> k = idx[3:2] - 2, field = idx[1:0]
                if (wr_idx >= 6'h08 && wr_idx <= 6'h17) begin
                    case (wr_idx[1:0])
                        2'd0: t_ns [ts_k] <= strb(t_ns[ts_k],  wd, s_axil_wstrb);
                        2'd1: t_slo[ts_k] <= strb(t_slo[ts_k], wd, s_axil_wstrb);
                        2'd2: begin
                            if (s_axil_wstrb[0]) t_shi[ts_k][7:0]  <= wd[7:0];
                            if (s_axil_wstrb[1]) t_shi[ts_k][15:8] <= wd[15:8];
                        end
                        default: ;
                    endcase
                end

                case (wr_idx)
                    6'h18: begin // CMD
                        if (s_axil_wstrb[0] && wd[0]) begin
                            if (core_ready) start <= 1'b1;
                            else            overrun_sticky <= 1'b1;
                        end
                    end
                    6'h20: begin // SW_FREQ
                        if (!servo_en) begin
                            freq_valid      <= 1'b1;
                            freq_scaled_ppm <= wd;
                        end
                    end
                    6'h21: sw_step_lo <= strb(sw_step_lo, wd, s_axil_wstrb);
                    6'h22: begin // SW_STEP_HI
                        if (!servo_en) begin
                            step_valid <= 1'b1;
                            step_ns    <= {wd, sw_step_lo};
                        end
                    end
                    6'h24: begin // CLK_STATUS (W1C)
                        if (s_axil_wstrb[0] && wd[4]) clk_err_sticky <= 1'b0;
                    end
                    default: ;
                endcase
            end

            if (clk_cmd_error) clk_err_sticky <= 1'b1;
        end
    end

    // ------------------------------------------------------------------
    // AXI read channel
    // ------------------------------------------------------------------
    assign s_axil_arready = !s_axil_rvalid;
    assign s_axil_rresp   = 2'b00;

    logic [31:0] rd_mux;
    always_comb begin
        rd_mux = '0;
        case (s_axil_araddr[7:2])
            6'h00: rd_mux = {31'd0, servo_en};
            6'h01: rd_mux = {26'd0, overrun_sticky, done_sticky, core_neg_delay,
                             core_last_step, core_locked, !core_ready};
            6'h02: rd_mux = kp;
            6'h03: rd_mux = ki;
            6'h04: rd_mux = max_freq;
            6'h05: rd_mux = first_step;
            6'h06: rd_mux = step_thresh;
            6'h07: rd_mux = VERSION;
            6'h08: rd_mux = t_ns[0];
            6'h09: rd_mux = t_slo[0];
            6'h0A: rd_mux = {16'd0, t_shi[0]};
            6'h0C: rd_mux = t_ns[1];
            6'h0D: rd_mux = t_slo[1];
            6'h0E: rd_mux = {16'd0, t_shi[1]};
            6'h10: rd_mux = t_ns[2];
            6'h11: rd_mux = t_slo[2];
            6'h12: rd_mux = {16'd0, t_shi[2]};
            6'h14: rd_mux = t_ns[3];
            6'h15: rd_mux = t_slo[3];
            6'h16: rd_mux = {16'd0, t_shi[3]};
            6'h19: rd_mux = core_count;
            6'h1A: rd_mux = freq_scaled_ppm;
            6'h1C: rd_mux = core_offset[31:0];
            6'h1D: rd_mux = core_offset[63:32];
            6'h1E: rd_mux = core_delay[31:0];
            6'h1F: rd_mux = core_delay[63:32];
            6'h21: rd_mux = sw_step_lo;
            6'h23: rd_mux = clk_epoch;
            6'h24: rd_mux = {27'd0, clk_err_sticky, clk_step_overrun, clk_step_busy,
                             rx_valid_sync[1], clk_tx_time_valid};
            6'h25: rd_mux = clk_err_cnt;
            default: rd_mux = '0;
        endcase
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            s_axil_rvalid <= 1'b0;
            s_axil_rdata  <= '0;
        end else if (s_axil_arvalid && s_axil_arready) begin
            s_axil_rvalid <= 1'b1;
            s_axil_rdata  <= rd_mux;
        end else if (s_axil_rready) begin
            s_axil_rvalid <= 1'b0;
        end
    end

endmodule
