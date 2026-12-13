// SPDX-License-Identifier: Apache-2.0
// WireForge — Unified Dual-Core Programmable Protocol Emulator ASIC
// Target: Tiny Tapeout IHP 130nm SG13CMOS5L (8x4 tiles)
// Author: Joshua Okolo
//
// Architecture Highlights:
//   1. Zero hardcoded protocol FSMs — every protocol (UART, SPI 0-3 controller/target,
//      Quad-SPI, I2C + stretching, USB LS/FS NRZI+CRC, 10BASE-T Manchester+CRC, CAN,
//      1-Wire, PS/2, I2S, WS2812B, Joybus, SWD, and post-freeze protocols) runs as
//      loaded firmware on two symmetric Protocol Execution Cores (PEC0, PEC1).
//   2. Unified 128-Byte 4-Bank FWFT Zero-Copy Ownership-Transfer Ring Fabric serving BOTH
//      programmable cores: unified 128B mode, split 64B+64B concurrent mode, or
//      zero-copy hardware protocol bridge (PEC0 <-> PEC1 with zero host CPU!).
//   3. Zero-latency instruction prefetch + Single-cycle Direct Reflex Table + generic
//      32-bit CRC/LFSR + bit-stuffer/unstuffer + edge-realigned digital CDR +
//      pipelined DUPLEX MISO capture with hazard interlock + sticky hardware telemetry.
//   4. 4-bit nibble command port (9 clocks/cmd fast sync OR unified 2-FF phase-aligned
//      slow-host RP2350 mode) + independent multi-mode hardware trigger reflex.
module tt_um_joshua_wireforge (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    wire disabled = !rst_n || !ena;

    // -------------------------------------------------------------------------
    // Async-Assert, Sync-Deassert Core Reset Synchronizer + Async Hard-Stop
    // Decouples internal core reset from external rst_n input delay (3.32 ns)!
    // -------------------------------------------------------------------------
    (* async_reg = "true" *) reg rst_core;
    always @(posedge clk or posedge disabled) begin
        if (disabled) rst_core <= 1'b1;
        else          rst_core <= 1'b0;
    end

    wire inhibit = disabled || ui_in[7];
    (* async_reg = "true" *) reg [1:0] stop_sync;
    always @(posedge clk or posedge inhibit) begin
        if (inhibit) stop_sync <= 2'b11;
        else         stop_sync <= {stop_sync[0], 1'b0};
    end

    // Dedicated low-fanout output safety gate (0-cycle async kill-switch on 24 pins)
    wire safe     = rst_n && ena && !ui_in[7] && !stop_sync[1];
    wire run_safe = !rst_core && !stop_sync[1];

    // -------------------------------------------------------------------------
    // Unified Phase-Aligned 2-FF Host Input Bank for slow_host_mode (ui_in[6:0])
    // Eliminates ALL bit-skew between cfg_mode (ui[6]), strobes (ui[5:4]), and
    // nibbles (ui[3:0]) when driven asynchronously by an RP2350 demo board!
    // -------------------------------------------------------------------------
    reg slow_host_mode;
    (* async_reg = "true" *) reg [6:0] ui_meta;
    reg [6:0] ui_sync;
    reg [2:0] ui_prev; // tracks previous ui_sync[6:4] for edge & cfg-exit qualification

    always @(posedge clk) begin
        if (rst_core) begin
            ui_meta <= 7'd0;
            ui_sync <= 7'd0;
            ui_prev <= 3'd0;
        end else begin
            ui_meta <= ui_in[6:0];
            ui_sync <= ui_meta;
            ui_prev <= ui_sync[6:4];
        end
    end

    // Aligned effective config & host streaming control signals
    wire       cfg_mode_eff   = slow_host_mode ? ui_sync[6] : ui_in[6];
    wire [3:0] nibble_eff     = slow_host_mode ? ui_sync[3:0] : ui_in[3:0];
    wire       cfg_strobe_eff = slow_host_mode ? (ui_sync[6] && ui_prev[2] && ui_sync[4] && !ui_prev[0]) : ui_in[4];
    wire       cfg_commit_eff = slow_host_mode ? (ui_sync[6] && ui_prev[2] && ui_sync[5] && !ui_prev[1]) : ui_in[5];

    wire       stream_active_fast = run_safe && !ui_in[6];
    wire       stream_active_slow = run_safe && !ui_sync[6] && !ui_prev[2];
    wire       host_tx_valid_eff  = slow_host_mode ? (stream_active_slow && ui_sync[4] && !ui_prev[0])
                                                   : (stream_active_fast && ui_in[4]);
    wire       host_rx_ready_eff  = slow_host_mode ? (stream_active_slow && ui_sync[5] && !ui_prev[1])
                                                   : (stream_active_fast && ui_in[5]);

    // -------------------------------------------------------------------------
    // 4-bit High-Speed Nibble Command Loader
    // -------------------------------------------------------------------------
    wire        cmd_valid;
    wire [2:0]  cmd_op;
    wire [6:0]  cmd_addr;
    wire [21:0] cmd_data;

    wf_cfg_port u_cfg (
        .clk       (clk),
        .rst       (rst_core),
        .cfg_mode  (cfg_mode_eff),
        .nibble_in (nibble_eff),
        .strobe    (cfg_strobe_eff),
        .commit    (cfg_commit_eff),
        .cmd_valid (cmd_valid),
        .cmd_op    (cmd_op),
        .cmd_addr  (cmd_addr),
        .cmd_data  (cmd_data)
    );

    // -------------------------------------------------------------------------
    // Global Control Registers
    // -------------------------------------------------------------------------
    reg        pec0_run_reg;
    reg        pec1_run_reg;
    reg [1:0]  ring_mode;       // 00=128B PEC0, 01=64+64 split, 10=0->1 bridge, 11=bidir bridge
    reg        host_lane_sel;
    reg        wide_pin_en;     // 1 = PEC0 owns uio[7:0] (QSPI / 8-pin protocols)
    reg [1:0]  trig_mode;       // 00=off, 01=2FF async, 10=dual-edge, 11=1-cyc sync
    reg        ring_flush;
    reg [2:0]  status_sel;      // selects uo_out[7:6] telemetry meaning
    reg        hitless_arm;
    reg [1:0]  hitless_target;

    // Atomic error clear directly from registered cmd_valid_q/cmd_word_q (same edge as status_sel!)
    wire err_clear_cmd = !stop_sync[1] && cmd_valid && (cmd_op == 3'd7) && cmd_data[4];

    wire       cfg_push_en   = cmd_valid && (cmd_op == 3'd5);
    wire       cfg_push_lane = cmd_addr[0];
    wire [7:0] cfg_push_byte = cmd_data[7:0];

    wire [3:0] pec0_evt_out, pec1_evt_out;
    wire       pec0_done, pec1_done;
    wire       pec0_crc_ok, pec1_crc_ok;
    wire       pec0_stuff_err, pec1_stuff_err;
    wire       pec0_reflex_err, pec1_reflex_err;
    wire       pec0_rx_overrun, pec1_rx_overrun;
    wire       pec0_tx_underrun, pec1_tx_underrun;

    wire pec0_run = run_safe && pec0_run_reg;
    wire pec1_run = run_safe && pec1_run_reg;

    always @(posedge clk) begin
        if (rst_core) begin
            pec0_run_reg    <= 1'b0;
            pec1_run_reg    <= 1'b0;
            ring_mode       <= 2'b00;
            host_lane_sel   <= 1'b0;
            wide_pin_en     <= 1'b0;
            trig_mode       <= 2'b00;
            ring_flush      <= 1'b0;
            status_sel      <= 3'b000;
            slow_host_mode  <= 1'b0;
            hitless_arm     <= 1'b0;
            hitless_target  <= 2'b00;
        end else begin
            ring_flush      <= 1'b0;

            if (stop_sync[1]) begin
                pec0_run_reg <= 1'b0;
                pec1_run_reg <= 1'b0;
                hitless_arm  <= 1'b0;
            end else begin
                // Atomic hitless role swap on ACTIVE core's EVENT[3] or DONE boundary
                if (hitless_arm && ((pec0_run && (pec0_evt_out[3] || pec0_done)) ||
                                    (pec1_run && (pec1_evt_out[3] || pec1_done)))) begin
                    pec0_run_reg <= hitless_target[0];
                    pec1_run_reg <= hitless_target[1];
                    hitless_arm  <= 1'b0;
                end

                if (cmd_valid && cmd_op == 3'd4) begin
                    if (cmd_data[9]) begin
                        hitless_arm    <= 1'b1;
                        hitless_target <= cmd_data[1:0];
                    end else begin
                        pec0_run_reg <= cmd_data[0];
                        pec1_run_reg <= cmd_data[1];
                    end
                    ring_mode     <= cmd_data[3:2];
                    host_lane_sel <= cmd_data[4];
                    wide_pin_en   <= cmd_data[5];
                    trig_mode     <= cmd_data[7:6];
                    ring_flush    <= cmd_data[8];
                end

                if (cmd_valid && cmd_op == 3'd7) begin
                    status_sel      <= cmd_data[2:0];
                    // Explicit write-enable bit [5] prevents accidental slow_host_mode clobber!
                    if (cmd_data[5])
                        slow_host_mode <= cmd_data[3];
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Unified 128-Byte 4-Bank FWFT Zero-Copy Ownership-Transfer Ring Fabric
    // -------------------------------------------------------------------------
    wire [7:0] pec0_tx_data, pec1_tx_data;
    wire       pec0_tx_valid, pec1_tx_valid;
    wire       pec0_tx_pop, pec1_tx_pop;
    wire [7:0] pec0_rx_data, pec1_rx_data;
    wire       pec0_rx_push, pec1_rx_push;
    wire       pec0_rx_ready, pec1_rx_ready;
    wire       pec0_rx_almost_full, pec1_rx_almost_full;
    wire [1:0] pec0_slot_mode, pec1_slot_mode;

    wire [3:0] host_rx_nibble;
    wire       host_tx_ready;
    wire       host_rx_valid;
    wire [7:0] ring_a_occ;
    wire [6:0] ring_b_occ;

    wf_ring_fabric u_ring (
        .clk             (clk),
        .rst             (rst_core || ring_flush),
        .ring_mode       (ring_mode),
        .host_lane_sel   (host_lane_sel),
        .lane0_slot_mode (pec0_slot_mode),
        .lane1_slot_mode (pec1_slot_mode),
        .host_tx_nibble  (nibble_eff),
        .host_tx_valid   (host_tx_valid_eff),
        .host_tx_ready   (host_tx_ready),
        .host_rx_nibble  (host_rx_nibble),
        .host_rx_valid   (host_rx_valid),
        .host_rx_ready   (host_rx_ready_eff),
        .cfg_push_en     (cfg_push_en),
        .cfg_push_lane   (cfg_push_lane),
        .cfg_push_byte   (cfg_push_byte),
        .pec0_tx_data    (pec0_tx_data),
        .pec0_tx_valid   (pec0_tx_valid),
        .pec0_tx_pop     (pec0_tx_pop),
        .pec0_rx_data        (pec0_rx_data),
        .pec0_rx_push        (pec0_rx_push),
        .pec0_rx_ready       (pec0_rx_ready),
        .pec0_rx_almost_full (pec0_rx_almost_full),
        .pec1_tx_data        (pec1_tx_data),
        .pec1_tx_valid       (pec1_tx_valid),
        .pec1_tx_pop         (pec1_tx_pop),
        .pec1_rx_data        (pec1_rx_data),
        .pec1_rx_push        (pec1_rx_push),
        .pec1_rx_ready       (pec1_rx_ready),
        .pec1_rx_almost_full (pec1_rx_almost_full),
        .ring_a_occ      (ring_a_occ),
        .ring_b_occ      (ring_b_occ)
    );

    // -------------------------------------------------------------------------
    // Dual Symmetric Protocol Execution Cores (PEC0 & PEC1)
    // -------------------------------------------------------------------------
    wire [7:0] pec0_val, pec0_oe;
    wire [7:0] pec1_val, pec1_oe;

    wf_pec #(.WIDE_PINS(1)) u_pec0 (
        .clk             (clk),
        .rst             (rst_core),
        .run             (pec0_run),
        .err_clear       (err_clear_cmd),
        .we_imem         (cmd_valid && (cmd_op == 3'd0)),
        .w_imem_addr     (cmd_addr[5:0]),
        .w_imem_data     (cmd_data[19:0]),
        .we_reflex       (cmd_valid && (cmd_op == 3'd2) && !cmd_addr[4]),
        .w_reflex_addr   (cmd_addr[3:0]),
        .w_reflex_data   (cmd_data[11:0]),
        .we_cfg          (cmd_valid && (cmd_op == 3'd3) && !cmd_addr[4]),
        .w_cfg_addr      (cmd_addr[3:0]),
        .w_cfg_data      (cmd_data[15:0]),
        .ring_tx_data    (pec0_tx_data),
        .ring_tx_valid   (pec0_tx_valid),
        .ring_tx_pop     (pec0_tx_pop),
        .ring_rx_data        (pec0_rx_data),
        .ring_rx_push        (pec0_rx_push),
        .ring_rx_ready       (pec0_rx_ready),
        .ring_rx_almost_full (pec0_rx_almost_full),
        .pin_raw_in      (uio_in),
        .pin_val         (pec0_val),
        .pin_oe          (pec0_oe),
        .peer_evt_in     (pec1_evt_out),
        .peer_evt_out    (pec0_evt_out),
        .done            (pec0_done),
        .crc_ok_out      (pec0_crc_ok),
        .slot_mode_out   (pec0_slot_mode),
        .stuff_err_out   (pec0_stuff_err),
        .reflex_err_out  (pec0_reflex_err),
        .rx_overrun_out  (pec0_rx_overrun),
        .tx_underrun_out (pec0_tx_underrun)
    );

    wf_pec #(.WIDE_PINS(0)) u_pec1 (
        .clk             (clk),
        .rst             (rst_core),
        .run             (pec1_run),
        .err_clear       (err_clear_cmd),
        .we_imem         (cmd_valid && (cmd_op == 3'd1)),
        .w_imem_addr     (cmd_addr[5:0]),
        .w_imem_data     (cmd_data[19:0]),
        .we_reflex       (cmd_valid && (cmd_op == 3'd2) && cmd_addr[4]),
        .w_reflex_addr   (cmd_addr[3:0]),
        .w_reflex_data   (cmd_data[11:0]),
        .we_cfg          (cmd_valid && (cmd_op == 3'd3) && cmd_addr[4]),
        .w_cfg_addr      (cmd_addr[3:0]),
        .w_cfg_data      (cmd_data[15:0]),
        .ring_tx_data    (pec1_tx_data),
        .ring_tx_valid   (pec1_tx_valid),
        .ring_tx_pop     (pec1_tx_pop),
        .ring_rx_data        (pec1_rx_data),
        .ring_rx_push        (pec1_rx_push),
        .ring_rx_ready       (pec1_rx_ready),
        .ring_rx_almost_full (pec1_rx_almost_full),
        .pin_raw_in      ({4'd0, uio_in[7:4]}),
        .pin_val         (pec1_val),
        .pin_oe          (pec1_oe),
        .peer_evt_in     (pec0_evt_out),
        .peer_evt_out    (pec1_evt_out),
        .done            (pec1_done),
        .crc_ok_out      (pec1_crc_ok),
        .slot_mode_out   (pec1_slot_mode),
        .stuff_err_out   (pec1_stuff_err),
        .reflex_err_out  (pec1_reflex_err),
        .rx_overrun_out  (pec1_rx_overrun),
        .tx_underrun_out (pec1_tx_underrun)
    );

    // -------------------------------------------------------------------------
    // Independent Fast-Reflex Hardware Trigger (uio[3] -> uio[4] & uo[7])
    // -------------------------------------------------------------------------
    wire trig_ack;
    wf_trigger u_trig (
        .clk     (clk),
        .rst     (!run_safe || (trig_mode == 2'b00)),
        .mode    (trig_mode),
        .trig_in (uio_in[3]),
        .ack_out (trig_ack)
    );

    // -------------------------------------------------------------------------
    // Safe Pin Ownership Crossbar
    // -------------------------------------------------------------------------
    wire [3:0] raw_out_hi = wide_pin_en ? pec0_val[7:4] : pec1_val[3:0];
    wire [3:0] raw_oe_hi  = wide_pin_en ? (pec0_run ? pec0_oe[7:4] : 4'd0)
                                        : (pec1_run ? pec1_oe[3:0] : 4'd0);

    wire [7:0] mux_uio_out = {
        raw_out_hi[3:1],
        (trig_mode != 2'b00) ? trig_ack : raw_out_hi[0],
        pec0_val[3:0]
    };

    wire [7:0] mux_uio_oe = {
        raw_oe_hi[3:1],
        (trig_mode != 2'b00) ? 1'b1 : raw_oe_hi[0],
        pec0_run ? { (trig_mode != 2'b00) ? 1'b0 : pec0_oe[3], pec0_oe[2:0] } : 4'd0
    };

    assign uio_out = safe ? mux_uio_out : 8'd0;
    assign uio_oe  = safe ? mux_uio_oe  : 8'd0;

    // -------------------------------------------------------------------------
    // Host Output Bus (uo_out) + Sticky Telemetry Mux
    // -------------------------------------------------------------------------
    wire pec0_err_any = pec0_stuff_err | pec0_reflex_err | pec0_rx_overrun | pec0_tx_underrun;
    wire pec1_err_any = pec1_stuff_err | pec1_reflex_err | pec1_rx_overrun | pec1_tx_underrun;

    wire [1:0] status_bits =
        (status_sel == 3'b000) ? {pec1_done, pec0_done} :
        (status_sel == 3'b001) ? {pec1_crc_ok, pec0_crc_ok} :
        (status_sel == 3'b010) ? {trig_ack, (ring_a_occ != 8'd0) || (ring_b_occ != 7'd0)} :
        (status_sel == 3'b011) ? {pec1_evt_out[0], pec0_evt_out[0]} :
        (status_sel == 3'b100) ? {pec1_err_any, pec0_err_any} :
        (status_sel == 3'b101) ? {pec0_rx_overrun, pec0_tx_underrun} :
        (status_sel == 3'b110) ? {pec0_stuff_err, pec0_reflex_err} :
                                 {pec1_stuff_err | pec1_reflex_err, pec1_rx_overrun | pec1_tx_underrun};

    assign uo_out = safe ? {status_bits, host_rx_valid, host_tx_ready, host_rx_nibble} : 8'd0;

    wire _unused_ok = &{1'b0, cmd_addr[6], cmd_data[21:20], pec1_val[7:4], pec1_oe[7:4]};

`ifdef FORMAL
    always @(*) begin
        if (!safe) begin
            assert(uio_oe == 8'd0);
            assert(uio_out == 8'd0);
            assert(uo_out == 8'd0);
        end
        if (trig_mode != 2'b00 && safe) begin
            assert(uio_oe[3] == 1'b0);
            assert(uio_oe[4] == 1'b1);
        end
    end
`endif
endmodule
