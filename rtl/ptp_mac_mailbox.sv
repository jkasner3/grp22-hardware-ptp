// =============================================================================
// ptp_mac_mailbox.sv
// IE 421 Group 22 - Hardware PTP
//
// Frame mailbox between the 100G CMAC (AXI4-Stream user interface, 1588 two-step
// time stamping) and the PTP firmware. PTP traffic is a few frames per second, so
// the firmware moves frames and timestamps through AXI4-Lite registers: no DMA.
//
//   RX: frames whose EtherType passes FILTER are stored (first 128 bytes) in a
//       RX_DEPTH-frame FIFO together with the CMAC RX timestamp and the clock
//       generation. Other frames, and frames with a bad FCS (tuser), are dropped.
//   TX: firmware writes a frame (<= 128 bytes) into the TX buffer and writes
//       TX_CTRL. Short frames are zero-padded to 60 bytes (the CMAC adds the FCS).
//       With TX_CTRL[16] the CMAC returns a two-step TX timestamp tagged with
//       TX_TAG, which lands in a TXTS_DEPTH-entry FIFO.
//
// Clocking: everything runs on the CMAC TX user clock. The CMAC's rx_clk must be
// driven by the same clock (gt_txusrclk2), as in AMD's example design, so the RX
// stream and rx_ptp_tstamp_out are already in this domain.
//
// Generations: a timestamp is only usable with the clock generation it was taken
// in (docs/servo.md). The RX timestamp is taken on the RX time-of-day copy, which
// follows a step a few cycles late; a timestamp taken within RX_GUARD cycles of a
// generation change is reported with generation 0xFFFF_FFFF, which never matches,
// so the firmware drops the sample instead of mixing two generations.
//
// RX timestamps are the CMAC's raw rx_ptp_tstamp_out (taken at SOP, presented on
// the frame's last beat). PG203's per-PCS-lane alignment correction (a few ns) is
// not applied yet.
//
// Register map (byte addresses within the core; 0x000-0x0FF is the servo):
//   0x100 MB_ID        RO  0x504D_4231 ("PMB1")
//   0x104 MB_STATUS    RO  [0] rx_avail [1] tx_busy [2] txts_avail [3] link_up
//                          [11:8] RX frames queued [19:16] TX timestamps queued
//   0x108 MB_FILTER    RW  accept EtherType: [0] 0x88F7 PTP  [1] 0x88B5 probes
//                          [2] 0x0800 IPv4  [3] 0x86DD IPv6  [4] everything
//                          (one 802.1Q tag is skipped).  Reset 0x3.
//   0x10C MB_FLAGS     W1C [0] rx_drop: matching frame dropped, FIFO full
//                          [1] tx_reject: TX_CTRL/TX buffer written while busy, or bad length
//                          [2] txts_drop: TX timestamp dropped, FIFO full
//                          [3] rx_fcs: matching frame dropped for a bad FCS
//   0x110 MB_RX_DROPS  RO  frames dropped (FIFO full)
//   0x114 MB_RX_COUNT  RO  frames accepted
//   0x118 MB_TX_COUNT  RO  frames sent
//   0x120 RX_LEN       RO  head frame: [13:0] length in bytes (FCS stripped), [16] truncated
//   0x124 RX_TS_NS     RO  head frame RX timestamp: ns
//   0x128 RX_TS_SEC_LO RO                           seconds[31:0]
//   0x12C RX_TS_SEC_HI RO                           seconds[47:32]
//   0x130 RX_GEN       RO  clock generation of the timestamp (0xFFFF_FFFF: unusable)
//   0x134 RX_POP       WO  any write: drop the head frame
//   0x140 TX_CTRL      WO  [7:0] length 1..128 bytes, [16] two-step timestamp; starts the send
//   0x144 TX_TAG       RW  [15:0] tag for the next timestamped send
//   0x150 TXTS_TAG     RO  head TX timestamp: [15:0] tag
//   0x154 TXTS_NS      RO  ns
//   0x158 TXTS_SEC_LO  RO  seconds[31:0]
//   0x15C TXTS_SEC_HI  RO  seconds[47:32]
//   0x160 TXTS_GEN     RO  clock generation (0xFFFF_FFFF: unusable)
//   0x164 TXTS_POP     WO  any write: drop the head TX timestamp
//   0x200-0x27F RX_DATA RO head frame bytes; word i holds bytes 4i..4i+3, byte 4i in [7:0]
//   0x300-0x37F TX_DATA RW TX buffer, same layout; byte strobes honored
// Reads of unmapped addresses return 0. Control registers ignore WSTRB.
// Reads take two cycles; writes one.
// =============================================================================
`timescale 1ns/1ps

module ptp_mac_mailbox #(
    parameter integer RX_DEPTH   = 4,     // frames, power of two
    parameter integer TXTS_DEPTH = 4,     // TX timestamps, power of two
    parameter integer RX_GUARD   = 512,   // cycles after a generation change
    parameter integer TX_GUARD   = 64
)(
    input  logic         clk,
    input  logic         rst,            // synchronous, active high

    // AXI4-Lite slave (core byte address)
    input  logic [9:0]   s_axil_awaddr,
    input  logic         s_axil_awvalid,
    output logic         s_axil_awready,
    input  logic [31:0]  s_axil_wdata,
    input  logic [3:0]   s_axil_wstrb,
    input  logic         s_axil_wvalid,
    output logic         s_axil_wready,
    output logic [1:0]   s_axil_bresp,
    output logic         s_axil_bvalid,
    input  logic         s_axil_bready,
    input  logic [9:0]   s_axil_araddr,
    input  logic         s_axil_arvalid,
    output logic         s_axil_arready,
    output logic [31:0]  s_axil_rdata,
    output logic [1:0]   s_axil_rresp,
    output logic         s_axil_rvalid,
    input  logic         s_axil_rready,

    // CMAC RX (AXI4-Stream, no back-pressure)
    input  logic         rx_axis_tvalid,
    input  logic [511:0] rx_axis_tdata,
    input  logic [63:0]  rx_axis_tkeep,
    input  logic         rx_axis_tlast,
    input  logic         rx_axis_tuser,
    input  logic [79:0]  rx_ptp_tstamp_out,
    input  logic         stat_rx_aligned,

    // CMAC TX
    output logic         tx_axis_tvalid,
    input  logic         tx_axis_tready,
    output logic [511:0] tx_axis_tdata,
    output logic [63:0]  tx_axis_tkeep,
    output logic         tx_axis_tlast,
    output logic         tx_axis_tuser,
    output logic [1:0]   tx_ptp_1588op_in,
    output logic [15:0]  tx_ptp_tag_field_in,
    input  logic         tx_ptp_tstamp_valid_out,
    input  logic [15:0]  tx_ptp_tstamp_tag_out,
    input  logic [79:0]  tx_ptp_tstamp_out,

    // Clock generation (tx_phase_epoch of the adjustable clock)
    input  logic [31:0]  clk_epoch
);
    localparam integer RXA = $clog2(RX_DEPTH);
    localparam integer TSA = $clog2(TXTS_DEPTH);
    localparam logic [31:0] ID = 32'h504D_4231;
    localparam logic [31:0] BAD_GEN = 32'hFFFF_FFFF;

    // ------------------------------------------------------------------ helpers
    function automatic logic [6:0] keep_count(input logic [63:0] k);
        keep_count = 7'd0;
        for (int i = 0; i < 64; i++) if (k[i]) keep_count = 7'(i + 1);
    endfunction
    function automatic logic [63:0] keep_mask(input logic [6:0] n);   // n in 1..64
        for (int i = 0; i < 64; i++) keep_mask[i] = (i < n);
    endfunction

    // ------------------------------------------------------- generation guard
    logic [31:0] epoch_q;
    logic [15:0] epoch_age;      // cycles since the last generation change (saturating)
    always_ff @(posedge clk) begin
        if (rst) begin
            epoch_q <= clk_epoch;
            epoch_age <= 16'hFFFF;       // no generation change seen yet
        end else begin
            epoch_q <= clk_epoch;
            if (clk_epoch != epoch_q) epoch_age <= '0;
            else if (epoch_age != 16'hFFFF) epoch_age <= epoch_age + 1'b1;
        end
    end
    wire [31:0] rx_gen_now = (epoch_age >= 16'(RX_GUARD)) ? epoch_q : BAD_GEN;
    wire [31:0] tx_gen_now = (epoch_age >= 16'(TX_GUARD)) ? epoch_q : BAD_GEN;

    (* ASYNC_REG = "TRUE" *) logic [1:0] aligned_sync;
    always_ff @(posedge clk) aligned_sync <= {aligned_sync[0], stat_rx_aligned};
    wire link_up = aligned_sync[1];

    // -------------------------------------------------------------- registers
    logic [4:0]  filter;
    logic [3:0]  flags;
    logic [31:0] rx_drops, rx_count, tx_count;
    logic [15:0] tx_tag_reg;

    // ------------------------------------------------------------- RX FIFO
    logic [511:0] rxmem [2*RX_DEPTH];
    logic [13:0]  rx_len_m   [RX_DEPTH];
    logic         rx_trunc_m [RX_DEPTH];
    logic [79:0]  rx_ts_m    [RX_DEPTH];
    logic [31:0]  rx_gen_m   [RX_DEPTH];
    logic [RXA:0] rx_wp, rx_rp;
    wire  [RXA:0] rx_used = rx_wp - rx_rp;
    wire          rx_full = (rx_used == (RXA+1)'(RX_DEPTH));
    wire          rx_avail = (rx_used != '0);
    wire  [RXA-1:0] rx_wslot = rx_wp[RXA-1:0];
    wire  [RXA-1:0] rx_rslot = rx_rp[RXA-1:0];

    // EtherType of the first beat, skipping one 802.1Q tag. Byte n is tdata[8n +: 8].
    wire [15:0] et0 = {rx_axis_tdata[12*8 +: 8], rx_axis_tdata[13*8 +: 8]};
    wire [15:0] et1 = {rx_axis_tdata[16*8 +: 8], rx_axis_tdata[17*8 +: 8]};
    wire [15:0] ethertype = (et0 == 16'h8100) ? et1 : et0;
    wire match = filter[4] ||
                 (filter[0] && ethertype == 16'h88F7) || (filter[1] && ethertype == 16'h88B5) ||
                 (filter[2] && ethertype == 16'h0800) || (filter[3] && ethertype == 16'h86DD);

    logic        rx_in_frame, rx_accept;
    logic [1:0]  rx_beat;        // saturates at 2: only beats 0 and 1 are stored
    logic [13:0] rx_bytes;
    wire         rx_first = rx_axis_tvalid && !rx_in_frame;
    wire         rx_acc_now = rx_first ? (match && !rx_full) : rx_accept;
    wire [14:0]  rx_bytes_now = {1'b0, rx_bytes} +
                                (rx_axis_tlast ? 15'(keep_count(rx_axis_tkeep)) : 15'd64);
    wire [13:0]  rx_bytes_sat = rx_bytes_now[14] ? 14'h3FFF : rx_bytes_now[13:0];
    logic        rx_pop, txts_pop;   // from the register write decode

    always_ff @(posedge clk) begin
        if (rx_axis_tvalid && rx_acc_now && !rx_beat[1])
            rxmem[{rx_wslot, rx_beat[0]}] <= rx_axis_tdata;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            rx_in_frame <= 1'b0;
            rx_accept   <= 1'b0;
            rx_beat     <= '0;
            rx_bytes    <= '0;
            rx_wp       <= '0;
            rx_rp       <= '0;
            rx_drops    <= '0;
            rx_count    <= '0;
        end else begin
            if (rx_axis_tvalid) begin
                if (rx_first && match && rx_full) rx_drops <= rx_drops + 1'b1;
                if (rx_axis_tlast) begin
                    rx_in_frame <= 1'b0;
                    rx_beat     <= '0;
                    rx_bytes    <= '0;
                    if (rx_acc_now && !rx_axis_tuser) begin
                        rx_len_m[rx_wslot]   <= rx_bytes_sat;
                        rx_trunc_m[rx_wslot] <= (rx_bytes_sat > 14'd128);
                        rx_ts_m[rx_wslot]    <= rx_ptp_tstamp_out;
                        rx_gen_m[rx_wslot]   <= rx_gen_now;
                        rx_wp    <= rx_wp + 1'b1;
                        rx_count <= rx_count + 1'b1;
                    end
                end else begin
                    rx_in_frame <= 1'b1;
                    rx_accept   <= rx_acc_now;
                    rx_bytes    <= rx_bytes_sat;
                    if (!rx_beat[1]) rx_beat <= rx_beat + 1'b1;
                end
            end
            if (rx_pop && rx_avail) rx_rp <= rx_rp + 1'b1;
        end
    end
    wire rx_drop_ev = rx_axis_tvalid && rx_first && match && rx_full;
    wire rx_fcs_ev  = rx_axis_tvalid && rx_axis_tlast && rx_acc_now && rx_axis_tuser;

    // ------------------------------------------------------------------ TX
    logic [31:0] txbuf [32];
    logic        tx_busy, tx_beat, tx_want_ts;
    logic [7:0]  tx_len, tx_len_p;
    logic [15:0] tx_tag_q;
    wire         tx_two = (tx_len_p > 8'd64);
    assign tx_axis_tvalid = tx_busy;
    assign tx_axis_tlast  = tx_beat || !tx_two;
    assign tx_axis_tuser  = 1'b0;
    assign tx_ptp_1588op_in    = (tx_busy && tx_want_ts) ? 2'd2 : 2'd0;   // 2 = two-step
    assign tx_ptp_tag_field_in = tx_tag_q;
    always_comb begin
        for (int i = 0; i < 64; i++) begin
            automatic int b = (tx_beat ? 64 : 0) + i;
            tx_axis_tdata[8*i +: 8] = (b < tx_len) ? txbuf[b/4][8*(b%4) +: 8] : 8'h00;
        end
        tx_axis_tkeep = tx_axis_tlast ? keep_mask(7'(tx_len_p - (tx_beat ? 8'd64 : 8'd0)))
                                      : {64{1'b1}};
    end

    // -------------------------------------------------- TX timestamp FIFO
    logic [15:0]  ts_tag_m [TXTS_DEPTH];
    logic [79:0]  ts_ts_m  [TXTS_DEPTH];
    logic [31:0]  ts_gen_m [TXTS_DEPTH];
    logic [TSA:0] ts_wp, ts_rp;
    wire  [TSA:0] ts_used = ts_wp - ts_rp;
    wire          ts_full = (ts_used == (TSA+1)'(TXTS_DEPTH));
    wire          ts_avail = (ts_used != '0);
    wire          ts_drop_ev = tx_ptp_tstamp_valid_out && ts_full;
    always_ff @(posedge clk) begin
        if (rst) begin
            ts_wp <= '0;
            ts_rp <= '0;
        end else begin
            if (tx_ptp_tstamp_valid_out && !ts_full) begin
                ts_tag_m[ts_wp[TSA-1:0]] <= tx_ptp_tstamp_tag_out;
                ts_ts_m[ts_wp[TSA-1:0]]  <= tx_ptp_tstamp_out;
                ts_gen_m[ts_wp[TSA-1:0]] <= tx_gen_now;
                ts_wp <= ts_wp + 1'b1;
            end
            if (txts_pop && ts_avail) ts_rp <= ts_rp + 1'b1;
        end
    end

    // ------------------------------------------------------- AXI-Lite write
    wire wr_en = s_axil_awvalid && s_axil_wvalid && !s_axil_bvalid;
    assign s_axil_awready = wr_en;
    assign s_axil_wready  = wr_en;
    assign s_axil_bresp   = 2'b00;
    wire [9:0] wa = {s_axil_awaddr[9:2], 2'b00};
    wire tx_ctrl_wr = wr_en && wa == 10'h140;
    wire [7:0] tx_req_len = s_axil_wdata[7:0];
    wire tx_len_bad = (s_axil_wdata[13:0] == 14'd0) || (s_axil_wdata[13:0] > 14'd128);
    wire txbuf_wr = wr_en && wa[9:7] == 3'b110;              // 0x300-0x37F
    wire tx_reject_ev = (tx_ctrl_wr && (tx_busy || tx_len_bad)) || (txbuf_wr && tx_busy);
    assign rx_pop   = wr_en && wa == 10'h134;
    assign txts_pop = wr_en && wa == 10'h164;

    always_ff @(posedge clk) begin
        if (rst) begin
            s_axil_bvalid <= 1'b0;
            filter     <= 5'h03;
            flags      <= '0;
            tx_tag_reg <= '0;
            tx_busy    <= 1'b0;
            tx_beat    <= 1'b0;
            tx_want_ts <= 1'b0;
            tx_len     <= '0;
            tx_len_p   <= '0;
            tx_tag_q   <= '0;
            tx_count   <= '0;
        end else begin
            if (wr_en) s_axil_bvalid <= 1'b1;
            else if (s_axil_bready) s_axil_bvalid <= 1'b0;

            if (wr_en && wa == 10'h108) filter <= s_axil_wdata[4:0];
            if (wr_en && wa == 10'h144) tx_tag_reg <= s_axil_wdata[15:0];
            if (txbuf_wr && !tx_busy)
                for (int j = 0; j < 4; j++)
                    if (s_axil_wstrb[j]) txbuf[wa[6:2]][8*j +: 8] <= s_axil_wdata[8*j +: 8];

            // Sticky flags: events set, W1C clears (an event in the same cycle wins).
            flags <= (flags & ~((wr_en && wa == 10'h10C) ? s_axil_wdata[3:0] : 4'h0))
                     | {rx_fcs_ev, ts_drop_ev, tx_reject_ev, rx_drop_ev};

            if (tx_busy) begin
                if (tx_axis_tready) begin
                    if (tx_axis_tlast) begin
                        tx_busy  <= 1'b0;
                        tx_beat  <= 1'b0;
                        tx_count <= tx_count + 1'b1;
                    end else begin
                        tx_beat <= 1'b1;
                    end
                end
            end else if (tx_ctrl_wr && !tx_len_bad) begin
                tx_busy    <= 1'b1;
                tx_beat    <= 1'b0;
                tx_len     <= tx_req_len;
                tx_len_p   <= (tx_req_len < 8'd60) ? 8'd60 : tx_req_len;
                tx_want_ts <= s_axil_wdata[16];
                tx_tag_q   <= tx_tag_reg;
            end
        end
    end

    // -------------------------------------------------------- AXI-Lite read
    // Two-cycle read: stage 1 latches the address, stage 2 the data.
    logic       rd_pend;
    logic [9:0] ra;
    assign s_axil_arready = !rd_pend && !s_axil_rvalid;
    assign s_axil_rresp   = 2'b00;
    logic [31:0] rd_word;
    always_comb begin
        rd_word = 32'h0;
        case (ra[9:8])
            2'b01: case ({ra[7:2], 2'b00})
                8'h00: rd_word = ID;
                8'h04: rd_word = {12'h0, 4'(ts_used), 4'h0, 4'(rx_used), 4'h0,
                                  link_up, ts_avail, tx_busy, rx_avail};
                8'h08: rd_word = {27'h0, filter};
                8'h0C: rd_word = {28'h0, flags};
                8'h10: rd_word = rx_drops;
                8'h14: rd_word = rx_count;
                8'h18: rd_word = tx_count;
                8'h20: rd_word = rx_avail ? {15'h0, rx_trunc_m[rx_rslot], 2'b00, rx_len_m[rx_rslot]} : 32'h0;
                8'h24: rd_word = rx_avail ? rx_ts_m[rx_rslot][31:0]  : 32'h0;
                8'h28: rd_word = rx_avail ? rx_ts_m[rx_rslot][63:32] : 32'h0;
                8'h2C: rd_word = rx_avail ? {16'h0, rx_ts_m[rx_rslot][79:64]} : 32'h0;
                8'h30: rd_word = rx_avail ? rx_gen_m[rx_rslot] : BAD_GEN;
                8'h44: rd_word = {16'h0, tx_tag_reg};
                8'h50: rd_word = ts_avail ? {16'h0, ts_tag_m[ts_rp[TSA-1:0]]} : 32'h0;
                8'h54: rd_word = ts_avail ? ts_ts_m[ts_rp[TSA-1:0]][31:0]  : 32'h0;
                8'h58: rd_word = ts_avail ? ts_ts_m[ts_rp[TSA-1:0]][63:32] : 32'h0;
                8'h5C: rd_word = ts_avail ? {16'h0, ts_ts_m[ts_rp[TSA-1:0]][79:64]} : 32'h0;
                8'h60: rd_word = ts_avail ? ts_gen_m[ts_rp[TSA-1:0]] : BAD_GEN;
                default: rd_word = 32'h0;
            endcase
            2'b10: if (!ra[7]) rd_word = rxmem[{rx_rslot, ra[6]}][32*ra[5:2] +: 32];
            2'b11: if (!ra[7]) rd_word = txbuf[ra[6:2]];
            default: rd_word = 32'h0;
        endcase
    end
    always_ff @(posedge clk) begin
        if (rst) begin
            rd_pend <= 1'b0;
            s_axil_rvalid <= 1'b0;
            ra <= '0;
            s_axil_rdata <= '0;
        end else begin
            if (s_axil_arvalid && s_axil_arready) begin
                rd_pend <= 1'b1;
                ra <= s_axil_araddr;
            end else if (rd_pend) begin
                rd_pend <= 1'b0;
                s_axil_rvalid <= 1'b1;
                s_axil_rdata <= rd_word;
            end else if (s_axil_rvalid && s_axil_rready) begin
                s_axil_rvalid <= 1'b0;
            end
        end
    end
endmodule
