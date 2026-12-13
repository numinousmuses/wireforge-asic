// SPDX-License-Identifier: Apache-2.0
// WireForge Protocol Execution Core (PEC)
//
// A unified, deterministic 1-cycle-per-instruction programmable I/O engine with:
//   - 48 x 20-bit instruction RAM with zero-latency instruction prefetch (ir <= imem[next_pc])
//   - 16 x 12-bit Direct Reflex Table (1-cycle stateful wire reaction at full f_clk)
//   - OSR/ISR auto-shift connected directly to the 4-bank Ownership-Transfer Ring
//   - Zero-bubble DUPLEX opcode (1/2/4-bit simultaneous TX+RX at f_clk/2) + optional
//     1-cycle pipelined MISO capture (cfg_dup_delay) for >25 ns real-board round-trip budget
//   - Programmable 32-bit CRC/LFSR engine (CRC-5/8/15/16/32, LSB or MSB first)
//   - Programmable bit-stuffer / unstuffer (USB K=6, CAN K=5, custom K=1..7)
//   - Edge-realigned Digital Clock & Data Recovery (CDR) phase accumulator
//   - Sticky hardware error telemetry (stuff_err, reflex_err, rx_overrun, tx_underrun)
//   - Zero hardcoded protocol state machines.
module wf_pec #(
    parameter WIDE_PINS = 1  // 1 for 8-pin capable (PEC0), 0 for 4-pin (PEC1)
) (
    input  wire        clk,
    input  wire        rst,          // global hard reset
    input  wire        run,          // 1 = executing, 0 = stopped (retains config!)
    input  wire        err_clear,    // 1-cycle pulse to clear sticky error flags

    // Configuration writes (accepted only when !run)
    input  wire        we_imem,
    input  wire [5:0]  w_imem_addr,
    input  wire [19:0] w_imem_data,
    input  wire        we_reflex,
    input  wire [3:0]  w_reflex_addr,
    input  wire [11:0] w_reflex_data,
    input  wire        we_cfg,
    input  wire [3:0]  w_cfg_addr,
    input  wire [15:0] w_cfg_data,

    // Ownership-Transfer Ring interface
    input  wire [7:0]  ring_tx_data,
    input  wire        ring_tx_valid,
    output reg         ring_tx_pop,
    output reg  [7:0]  ring_rx_data,
    output reg         ring_rx_push,
    input  wire        ring_rx_ready,
    input  wire        ring_rx_almost_full,

    // Pin interface (8 bits for PEC0, lower 4 bits used by PEC1)
    input  wire [7:0]  pin_raw_in,
    output reg  [7:0]  pin_val,
    output reg  [7:0]  pin_oe,

    // Inter-PEC hardware event bus
    input  wire [3:0]  peer_evt_in,
    output reg  [3:0]  peer_evt_out,

    // Status & sticky telemetry outputs
    output reg         done,
    output wire        crc_ok_out,
    output wire [1:0]  slot_mode_out,
    output wire        stuff_err_out,
    output wire        reflex_err_out,
    output wire        rx_overrun_out,
    output wire        tx_underrun_out
);
    // -------------------------------------------------------------------------
    // Config Storage (retained across run=0 stops; isolated from rst fanout!)
    // -------------------------------------------------------------------------
    reg [19:0] imem   [0:47];
    reg [11:0] reflex [0:15];

    wire imem_we_eff   = !rst && !run && we_imem && (w_imem_addr < 6'd48);
    wire reflex_we_eff = !rst && !run && we_reflex;

    always @(posedge clk) begin
        if (imem_we_eff)
            imem[w_imem_addr] <= w_imem_data;
        if (reflex_we_eff)
            reflex[w_reflex_addr] <= w_reflex_data;
    end

    // Config registers
    reg [11:0] cfg_cdr_period;   // reg 0 [11:0]
    reg [2:0]  cfg_cdr_pin;      // reg 0 [14:12]
    reg        cfg_cdr_edge_en;  // reg 0 [15]
    reg [31:0] cfg_crc_poly;     // reg 1 (lo), reg 2 (hi)
    reg [31:0] cfg_crc_seed;     // reg 3 (lo), reg 4 (hi)
    reg [2:0]  cfg_crc_width;    // reg 5 [2:0]: 0=5b, 1=8b, 2=15b, 3=16b, 4=32b
    reg        cfg_crc_lsb;      // reg 5 [3]: 1=LSB-first right-shift, 0=MSB-first left-shift
    reg [2:0]  cfg_stuff_k;      // reg 5 [6:4]: 0=off, 5=CAN, 6=USB
    reg        cfg_shift_lsb;    // reg 5 [7]: 1=LSB-first OSR/ISR, 0=MSB-first
    reg [1:0]  cfg_slot_mode;    // reg 5 [9:8]: 0=DUPLEX, 1=TX_ONLY, 2=RX_ONLY
    reg        cfg_sync_bypass;  // reg 5 [10]: 1=bypass 2-FF pin input sync (synchronous peers)
    reg        cfg_stuff_pol;    // reg 5 [11]: 1=count consecutive 1s (USB), 0=count same-bit runs (CAN)
    reg        cfg_dup_delay;    // reg 5 [12]: 1=delay DUPLEX SAMPLE capture by +1 clk for pad/PCB RT
    reg [2:0]  cfg_side_pin;     // reg 6 [2:0]: pin index driven by inline side-set
    reg [2:0]  cfg_tx_pin;       // reg 6 [5:3]: default 1-bit DUPLEX TX pin (e.g. 1=MOSI)
    reg [2:0]  cfg_rx_pin;       // reg 6 [8:6]: default 1-bit DUPLEX RX pin (e.g. 2=MISO)
    reg [5:0]  cfg_init_pc;      // reg 7 [5:0]
    reg [3:0]  cfg_init_val;     // reg 7 [9:6]
    reg [3:0]  cfg_init_oe;      // reg 7 [13:10]
    reg [7:0]  cfg_match_val;    // reg 8 [7:0]
    reg [7:0]  cfg_match_mask;   // reg 8 [15:8]
    reg [31:0] cfg_crc_magic;    // reg 9 (lo), reg 10 (hi)

    assign slot_mode_out = cfg_slot_mode;

    // -------------------------------------------------------------------------
    // Input Synchronizers + Edge Detectors
    // -------------------------------------------------------------------------
    (* async_reg = "true" *) reg [7:0] pin_meta;
    reg [7:0] pin_sync;
    reg [7:0] pin_prev;

    wire [7:0] pins     = cfg_sync_bypass ? pin_raw_in : pin_sync;
    wire [7:0] pin_rise =  pins & ~pin_prev;
    wire [7:0] pin_fall = ~pins &  pin_prev;
    wire [7:0] pin_chg  =  pins ^  pin_prev;

    // -------------------------------------------------------------------------
    // Execution State + Zero-Latency Instruction Prefetch Register (ir)
    // -------------------------------------------------------------------------
    reg [5:0]  pc;
    reg [19:0] ir;          // pre-fetched imem[pc] (cuts 48x20 mux off decode/ALU/CRC path!)
    reg [10:0] delay_cnt;
    reg [7:0]  osr;
    reg [3:0]  osr_cnt;     // remaining bits in OSR (0..8)
    reg [7:0]  isr;
    reg [3:0]  isr_cnt;     // accumulated bits in ISR (0..8)
    reg [7:0]  x_reg;
    reg [7:0]  y_reg;
    reg [1:0]  rstate;
    reg [2:0]  ones_cnt;
    reg        prev_tx_bit;
    reg        prev_rx_bit;
    reg [31:0] crc_reg;
    reg        crc_ok;
    reg        reflex_err;
    reg        stuff_err;
    reg        rx_overrun;
    reg        tx_underrun;
    reg        match_flag;
    reg [11:0] cdr_cnt;
    reg        nrzi_level;

    // Pipelined DUPLEX +1-cycle MISO sample state (used when cfg_dup_delay=1)
    reg        dup_pend_valid;
    reg [1:0]  dup_pend_width;
    reg        dup_pend_crc;
    reg        was_running;     // prevents unprogrammed GL-sim cores from loading X from imem[0]

    assign crc_ok_out      = crc_ok;
    assign stuff_err_out   = stuff_err;
    assign reflex_err_out  = reflex_err;
    assign rx_overrun_out  = rx_overrun;
    assign tx_underrun_out = tx_underrun;

    // -------------------------------------------------------------------------
    // Digital CDR Phase Accumulator (Edge-Realigned Bit Timer)
    // -------------------------------------------------------------------------
    wire cdr_edge     = cfg_cdr_edge_en && pin_chg[cfg_cdr_pin];
    wire cdr_wrap     = (cfg_cdr_period != 12'd0) && (cdr_cnt >= (cfg_cdr_period - 12'd1));
    wire cdr_mid_tick = (cdr_cnt == {1'b0, cfg_cdr_period[11:1]});
    wire cdr_end_tick = cdr_wrap;

    // -------------------------------------------------------------------------
    // Instruction Decode (from registered ir!) + Parallel Direct Reflex Lookup
    // -------------------------------------------------------------------------
    wire [3:0]  op       = ir[19:16];
    wire        side_en  = ir[15];
    wire        side_val = ir[14];
    wire [2:0]  idelay   = ir[13:11];
    wire [10:0] imm      = ir[10:0];

    wire [2:0]  rfx_base   = imm[2:0];
    wire [2:0]  rfx_basep1 = rfx_base + 3'd1;
    wire [1:0]  rfx_sym    = {pins[rfx_basep1], pins[rfx_base]};
    wire [11:0] rfx_word   = reflex[{rstate, rfx_sym}];
    wire [1:0]  rfx_nstate = rfx_word[1:0];
    wire        rfx_emit   = rfx_word[2];
    wire        rfx_bit    = rfx_word[3];
    wire        rfx_err    = rfx_word[4];
    wire        rfx_drv    = rfx_word[5];
    wire [1:0]  rfx_out    = rfx_word[7:6];
    wire        rfx_oe     = rfx_word[8];
    wire        rfx_exit   = rfx_word[9];
    wire        rfx_rst1   = rfx_word[10];

    wire _unused_ok = &{1'b0, rfx_word[11]};

    // -------------------------------------------------------------------------
    // Programmable 1-Bit CRC/LFSR Step Function (CRC-5/8/15/16/32, LSB or MSB)
    // -------------------------------------------------------------------------
    function [31:0] crc_step;
        input [31:0] cur;
        input        b;
        input [31:0] poly;
        input [2:0]  w;
        input        lsb_first;
        reg          fb;
        reg [31:0]   mask;
        begin
            case (w)
                3'd0: mask = 32'h0000_001F;
                3'd1: mask = 32'h0000_00FF;
                3'd2: mask = 32'h0000_7FFF;
                3'd3: mask = 32'h0000_FFFF;
                default: mask = 32'hFFFF_FFFF;
            endcase
            if (lsb_first) begin
                fb = cur[0] ^ b;
                crc_step = ((cur >> 1) ^ (fb ? poly : 32'd0)) & mask;
            end else begin
                case (w)
                    3'd0: fb = cur[4]  ^ b;
                    3'd1: fb = cur[7]  ^ b;
                    3'd2: fb = cur[14] ^ b;
                    3'd3: fb = cur[15] ^ b;
                    default: fb = cur[31] ^ b;
                endcase
                crc_step = (((cur << 1) ^ (fb ? poly : 32'd0)) & mask);
            end
        end
    endfunction

    // Bit-reverse helper for MOV
    function [7:0] bitrev8;
        input [7:0] v;
        begin
            bitrev8 = {v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]};
        end
    endfunction

    // Condition evaluation for JMP
    wire stuff_hit = (cfg_stuff_k != 3'd0) && (ones_cnt >= cfg_stuff_k);
    reg  jmp_taken;
    always @(*) begin
        case (imm[10:6])
            5'd0:  jmp_taken = 1'b1;
            5'd1:  jmp_taken = (x_reg == 8'd0);
            5'd2:  jmp_taken = (x_reg != 8'd0);
            5'd3:  jmp_taken = (y_reg == 8'd0);
            5'd4:  jmp_taken = (y_reg != 8'd0);
            5'd5:  jmp_taken =  pins[0];
            5'd6:  jmp_taken = !pins[0];
            5'd7:  jmp_taken =  pins[1];
            5'd8:  jmp_taken = !pins[1];
            5'd9:  jmp_taken =  pins[2];
            5'd10: jmp_taken = !pins[2];
            5'd11: jmp_taken =  pins[3];
            5'd12: jmp_taken = !pins[3];
            5'd13: jmp_taken = (osr_cnt == 4'd0);
            5'd14: jmp_taken = (isr_cnt >= 4'd8);
            5'd15: jmp_taken = ring_tx_valid;
            5'd16: jmp_taken = crc_ok;
            5'd17: jmp_taken = stuff_hit;
            5'd18: jmp_taken = match_flag;
            5'd19: jmp_taken = reflex_err;
            5'd20: jmp_taken = peer_evt_in[0];
            5'd21: jmp_taken = !ring_tx_valid;
            5'd22: jmp_taken = (isr_cnt < 4'd8);
            5'd23: jmp_taken = (osr_cnt != 4'd0);
            default: jmp_taken = 1'b0;
        endcase
    end

    // WAIT ready evaluation (ring_rx_push is registered; allow 1 byte/clk back-to-back
    // streaming whenever >=2 slots exist, guarding only the exact final slot!)
    wire rx_ready_eff = ring_rx_ready && !(ring_rx_push && ring_rx_almost_full);
    reg wait_met;
    always @(*) begin
        case (imm[10:8])
            3'd0: wait_met = (pins[imm[6:4]] == imm[7]);
            3'd1: wait_met = imm[7] ? pin_rise[imm[6:4]] : pin_fall[imm[6:4]];
            3'd2: wait_met = cdr_mid_tick;
            3'd3: wait_met = cdr_end_tick;
            3'd4: wait_met = ring_tx_valid;
            3'd5: wait_met = rx_ready_eff;
            3'd6: wait_met = (peer_evt_in[imm[5:4]] == imm[7]);
            3'd7: wait_met = ((pins[3:0] & imm[3:0]) == imm[7:4]);
            default: wait_met = 1'b1;
        endcase
    end

    // Wait / ring stall checks (ring_rx_push is registered, so guard back-to-back blocking push)
    wire dup_need_pull = (op == 4'd4) && !imm[10] && (osr_cnt == 4'd0);
    wire dup_ext_wait  = (op == 4'd4) && imm[5] && !(imm[4] ? pin_rise[cfg_side_pin] : pin_fall[cfg_side_pin]);
    wire dup_stalled   = dup_ext_wait || (dup_need_pull && !ring_tx_valid);

    wire out_need_pull = (op == 4'd2) && imm[2] && (osr_cnt == 4'd0) && !(imm[0] && stuff_hit);
    wire out_stalled   = out_need_pull && !ring_tx_valid;
    wire ring_stalled  = (op == 4'd5) && (((imm[2:0] == 3'd0) && !ring_tx_valid) ||
                                          ((imm[2:0] == 3'd2) && !rx_ready_eff));
    wire wait_stalled  = (op == 4'd1) && !wait_met;
    wire rfx_wait_cdr  = (op == 4'd8) && imm[10] && !cdr_mid_tick;

    // Interlock when +1-clk pipelined DUPLEX sample (dup_pend_valid) is committing
    // isr/isr_cnt/crc_reg on this cycle and the next instruction accesses those regs.
    // Standard DUPLEX LAUNCH(crc=0) streaming has ZERO conflict and ZERO bubbles!
    wire dup_pend_writes_crc = dup_pend_crc && (dup_pend_width == 2'd0);
    wire next_uses_crc = (op == 4'd11) ||
                         (op == 4'd2 && imm[1]) ||
                         (op == 4'd3 && imm[1]) ||
                         (op == 4'd4 && !imm[10] && imm[6]) ||
                         (op == 4'd8 && imm[8]) ||
                         (op == 4'd0 && imm[10:6] == 5'd16) ||
                         (op == 4'd7 && (imm[7:5] == 3'd5 || imm[7:5] == 3'd6));
    wire next_uses_isr = (op == 4'd3) ||
                         (op == 4'd8) ||
                         (op == 4'd13) ||
                         (op == 4'd5 && (imm[2:0] == 3'd2 || imm[2:0] == 3'd3 || imm[2:0] == 3'd5)) ||
                         (op == 4'd7 && (imm[10:8] == 3'd1 || imm[7:5] == 3'd1)) ||
                         (op == 4'd0 && (imm[10:6] == 5'd14 || imm[10:6] == 5'd18 || imm[10:6] == 5'd22));
    wire dup_pend_conflict = dup_pend_valid && (next_uses_isr || (dup_pend_writes_crc && next_uses_crc));

    wire stalled  = wait_stalled || dup_stalled || out_stalled || ring_stalled || dup_pend_conflict;
    wire can_exec = run && !done && (delay_cnt == 11'd0) && !stalled;

    // -------------------------------------------------------------------------
    // Combinational Datapath Helpers (clean wires — 0 BLKSEQ warnings, fast sim!)
    // -------------------------------------------------------------------------
    wire       out_auto_load   = imm[2] && (osr_cnt == 4'd0);
    wire [7:0] out_cur_osr     = out_auto_load ? ring_tx_data : osr;
    wire [3:0] out_cur_osr_cnt = out_auto_load ? 4'd8         : osr_cnt;
    wire       out_tx_bit      = (imm[0] && stuff_hit)
                                 ? (cfg_stuff_pol ? 1'b0 : ~prev_tx_bit)
                                 : (cfg_shift_lsb ? out_cur_osr[0] : out_cur_osr[7]);
    wire [3:0] out_tx_nib      = cfg_shift_lsb ? out_cur_osr[3:0] : out_cur_osr[7:4];

    wire [7:0] dup_cur_osr     = (osr_cnt == 4'd0) ? ring_tx_data : osr;
    wire [3:0] dup_cur_osr_cnt = (osr_cnt == 4'd0) ? 4'd8         : osr_cnt;
    wire       dup_tx_bit      = cfg_shift_lsb ? dup_cur_osr[0]   : dup_cur_osr[7];
    wire [3:0] dup_tx_nib      = cfg_shift_lsb ? dup_cur_osr[3:0] : dup_cur_osr[7:4];

    wire in_rx_bit =
        (imm[10:8] == 3'd0) ? pins[imm[5:3]] :
        (imm[10:8] == 3'd1) ? x_reg[0] :
        (imm[10:8] == 3'd2) ? y_reg[0] :
        (imm[10:8] == 3'd3) ? 1'b0 :
        (imm[10:8] == 3'd4) ? 1'b1 : pins[0];
    wire in_do_skip = imm[0] && stuff_hit;

    wire [7:0] in_wide_val =
        (imm[10:8] == 3'd1) ? x_reg :
        (imm[10:8] == 3'd2) ? y_reg :
        (imm[10:8] == 3'd6) ? crc_reg[7:0] :
        (imm[10:8] == 3'd7) ? {crc_ok, reflex_err, stuff_err, match_flag, rstate, rx_overrun, tx_underrun} :
                              pins;
    wire [7:0] in_next_isr =
        (imm[7:6] == 2'd0) ? (cfg_shift_lsb ? {in_rx_bit, isr[7:1]}  : {isr[6:0], in_rx_bit}) :
        (imm[7:6] == 2'd1) ? (cfg_shift_lsb ? {pins[2:1], isr[7:2]}  : {isr[5:0], pins[2:1]}) :
        (imm[7:6] == 2'd2) ? (cfg_shift_lsb ? {pins[3:0], isr[7:4]}  : {isr[3:0], pins[3:0]}) :
                             in_wide_val;
    wire [3:0] in_next_isr_cnt =
        (imm[7:6] == 2'd0) ? (isr_cnt + 4'd1) :
        (imm[7:6] == 2'd1) ? (isr_cnt + 4'd2) :
        (imm[7:6] == 2'd2) ? (isr_cnt + 4'd4) : 4'd8;

    // Shared DUPLEX sample datapath (used by immediate SAMPLE or pipelined dup_pend_valid)
    wire       dup_samp_en    = (run && dup_pend_valid) || (can_exec && (op == 4'd4) && imm[10] && !cfg_dup_delay);
    wire [1:0] dup_samp_width = dup_pend_valid ? dup_pend_width : imm[9:8];
    wire       dup_samp_rxbit = pins[cfg_rx_pin];
    wire [3:0] dup_samp_rxnib = {pins[6], pins[5], pins[2], pins[1]};
    wire [7:0] dup_samp_next_isr =
        (dup_samp_width == 2'd0) ? (cfg_shift_lsb ? {dup_samp_rxbit, isr[7:1]} : {isr[6:0], dup_samp_rxbit}) :
        (dup_samp_width == 2'd1) ? (cfg_shift_lsb ? {pins[2:1],      isr[7:2]} : {isr[5:0], pins[2:1]}) :
                                   (cfg_shift_lsb ? {dup_samp_rxnib, isr[7:4]} : {isr[3:0], dup_samp_rxnib});
    wire [3:0] dup_samp_next_cnt =
        (dup_samp_width == 2'd0) ? (isr_cnt + 4'd1) :
        (dup_samp_width == 2'd1) ? (isr_cnt + 4'd2) : (isr_cnt + 4'd4);

    // REFLEX next_isr & exit evaluation
    wire       rfx_do_skip      = imm[7] && stuff_hit;
    wire       rfx_emit_eff     = rfx_emit && !rfx_do_skip;
    wire [7:0] rfx_next_isr     = rfx_emit_eff
                                  ? (cfg_shift_lsb ? {rfx_bit, isr[7:1]} : {isr[6:0], rfx_bit})
                                  : isr;
    wire [3:0] rfx_next_isr_cnt = rfx_emit_eff ? (isr_cnt + 4'd1) : isr_cnt;
    wire       rfx_is_match     = rfx_emit_eff && ((rfx_next_isr & cfg_match_mask) == (cfg_match_val & cfg_match_mask));
    wire       rfx_should_exit  = rfx_exit || rfx_err ||
                                  (imm[5] && rfx_emit_eff && (rfx_next_isr_cnt >= 4'd8)) ||
                                  (imm[4] && rfx_is_match);

    // MOV source & modifier
    wire [7:0] mov_src_byte =
        (imm[7:5] == 3'd0) ? osr :
        (imm[7:5] == 3'd1) ? isr :
        (imm[7:5] == 3'd2) ? x_reg :
        (imm[7:5] == 3'd3) ? y_reg :
        (imm[7:5] == 3'd4) ? pins :
        (imm[7:5] == 3'd5) ? crc_reg[7:0] :
        (imm[7:5] == 3'd6) ? crc_reg[15:8] : 8'd0;
    wire [7:0] mov_val =
        (imm[4:3] == 2'd1) ? ~mov_src_byte :
        (imm[4:3] == 2'd2) ? bitrev8(mov_src_byte) : mov_src_byte;

    // CRC POP_OSR byte selection
    wire [7:0] crc_msb_raw =
        (cfg_crc_width == 3'd0) ? {crc_reg[4:0], 3'd0} :
        (cfg_crc_width == 3'd1) ? crc_reg[7:0] :
        (cfg_crc_width == 3'd2) ? crc_reg[14:7] :
        (cfg_crc_width == 3'd3) ? crc_reg[15:8] : crc_reg[31:24];
    wire [7:0] crc_raw_byte = cfg_crc_lsb ? crc_reg[7:0] : crc_msb_raw;
    wire [7:0] crc_byte_out = imm[3] ? ~crc_raw_byte : crc_raw_byte;

    // Next PC & parallel IMEM prefetch: pre-read sequential vs jump targets from pure FFs
    // so pins/uio_in/jmp_taken/stalls NEVER traverse the 48x20 imem mux!
    wire [5:0]  pc_plus1     = pc + 6'd1;
    wire [5:0]  pc_minus1    = pc - 6'd1;
    wire        rfx_stay     = (op == 4'd8) && (rfx_wait_cdr || (imm[6] && !rfx_should_exit));
    wire        pc_advance   = can_exec && !rfx_stay && (op != 4'd15);
    wire [5:0]  seq_next_pc  = (op == 4'd4 && imm[7]) ? pc_minus1 : pc_plus1;
    wire [19:0] imem_seq     = (seq_next_pc < 6'd48) ? imem[seq_next_pc] : 20'hF0000;
    wire [19:0] imem_jmp     = (imm[5:0]    < 6'd48) ? imem[imm[5:0]]    : 20'hF0000;
    wire        take_jmp     = (op == 4'd0) && jmp_taken;
    wire [5:0]  exec_next_pc = take_jmp ? imm[5:0] : seq_next_pc;
    wire [19:0] exec_next_ir = take_jmp ? imem_jmp : imem_seq;

    // Fast dedicated ring_tx_pop (bypasses wait_met/rfx/isr/rx_ready for low cross-chip delay!)
    wire exec_base      = run && !done && (delay_cnt == 11'd0);
    wire out_crc_stall  = dup_pend_valid && dup_pend_writes_crc && imm[1];
    wire dup_crc_stall  = dup_pend_valid && dup_pend_writes_crc && imm[6];
    wire fast_tx_pop    = exec_base && ring_tx_valid && (
        (op == 4'd2 && imm[2] && (osr_cnt == 4'd0) && !(imm[0] && stuff_hit) && !out_crc_stall) ||
        (op == 4'd4 && !imm[10] && (osr_cnt == 4'd0) && !dup_ext_wait && !dup_crc_stall) ||
        (op == 4'd5 && (imm[2:0] == 3'd0 || imm[2:0] == 3'd1))
    );

    // Ring RX push request (registered at PEC output to sever u_pec -> u_ring.bank* critical path!)
    wire in_want_push  = can_exec && (op == 4'd3) && imm[2] && !in_do_skip && (in_next_isr_cnt >= 4'd8);
    wire rng_want_push = can_exec && (op == 4'd5) && (imm[2:0] == 3'd2 || imm[2:0] == 3'd3);
    wire rfx_want_push = can_exec && (op == 4'd8) && !rfx_wait_cdr && imm[9] && rfx_emit_eff && (rfx_next_isr_cnt >= 4'd8);
    wire dup_want_push = dup_samp_en && (dup_samp_next_cnt >= 4'd8);

    wire       rx_want_push = dup_want_push || in_want_push || rng_want_push || rfx_want_push;
    wire [7:0] rx_want_data = dup_want_push ? dup_samp_next_isr :
                              in_want_push  ? in_next_isr :
                              rfx_want_push ? rfx_next_isr : isr;

    always @(*) begin
        ring_tx_pop = fast_tx_pop;
    end

    wire [5:0] init_pc_next = (we_cfg && (w_cfg_addr == 4'd7)) ? w_cfg_data[5:0] : cfg_init_pc;

    // -------------------------------------------------------------------------
    // Main Sequential Engine
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            cfg_cdr_period  <= 12'd10;
            cfg_cdr_pin     <= 3'd0;
            cfg_cdr_edge_en <= 1'b0;
            cfg_crc_poly    <= 32'hEDB8_8320;
            cfg_crc_seed    <= 32'hFFFF_FFFF;
            cfg_crc_magic   <= 32'hDEBB_20E3;
            cfg_crc_width   <= 3'd4;
            cfg_crc_lsb     <= 1'b1;
            cfg_stuff_k     <= 3'd0;
            cfg_shift_lsb   <= 1'b0;
            cfg_slot_mode   <= 2'd0;
            cfg_sync_bypass <= 1'b0;
            cfg_stuff_pol   <= 1'b1;
            cfg_dup_delay   <= 1'b0;
            cfg_side_pin    <= 3'd0;
            cfg_tx_pin      <= 3'd1;
            cfg_rx_pin      <= 3'd2;
            cfg_init_pc     <= 6'd0;
            cfg_init_val    <= 4'd0;
            cfg_init_oe     <= 4'd0;
            cfg_match_val   <= 8'd0;
            cfg_match_mask  <= 8'hFF;

            pin_meta        <= 8'd0;
            pin_sync        <= 8'd0;
            pin_prev        <= 8'd0;
            pin_val         <= 8'd0;
            pin_oe          <= 8'd0;
            peer_evt_out    <= 4'd0;
            pc              <= 6'd0;
            ir              <= 20'hF0000;
            delay_cnt       <= 11'd0;
            osr             <= 8'd0;
            osr_cnt         <= 4'd0;
            isr             <= 8'd0;
            isr_cnt         <= 4'd0;
            x_reg           <= 8'd0;
            y_reg           <= 8'd0;
            rstate          <= 2'd0;
            ones_cnt        <= 3'd0;
            prev_tx_bit     <= 1'b0;
            prev_rx_bit     <= 1'b0;
            crc_reg         <= 32'd0;
            crc_ok          <= 1'b0;
            reflex_err      <= 1'b0;
            stuff_err       <= 1'b0;
            rx_overrun      <= 1'b0;
            tx_underrun     <= 1'b0;
            match_flag      <= 1'b0;
            cdr_cnt         <= 12'd0;
            nrzi_level      <= 1'b1;
            done            <= 1'b0;
            dup_pend_valid  <= 1'b0;
            dup_pend_width  <= 2'd0;
            dup_pend_crc    <= 1'b0;
            was_running     <= 1'b0;
            ring_rx_push    <= 1'b0;
            ring_rx_data    <= 8'd0;
        end else begin
            // Always update synchronizers
            pin_meta <= pin_raw_in;
            pin_sync <= pin_meta;
            pin_prev <= pins;

            if (!run) begin
                if (we_cfg) begin
                    case (w_cfg_addr)
                        4'd0: begin
                            cfg_cdr_period  <= w_cfg_data[11:0];
                            cfg_cdr_pin     <= w_cfg_data[14:12];
                            cfg_cdr_edge_en <= w_cfg_data[15];
                        end
                        4'd1: cfg_crc_poly[15:0]  <= w_cfg_data;
                        4'd2: cfg_crc_poly[31:16] <= w_cfg_data;
                        4'd3: cfg_crc_seed[15:0]  <= w_cfg_data;
                        4'd4: cfg_crc_seed[31:16] <= w_cfg_data;
                        4'd5: begin
                            cfg_crc_width   <= w_cfg_data[2:0];
                            cfg_crc_lsb     <= w_cfg_data[3];
                            cfg_stuff_k     <= w_cfg_data[6:4];
                            cfg_shift_lsb   <= w_cfg_data[7];
                            cfg_slot_mode   <= w_cfg_data[9:8];
                            cfg_sync_bypass <= w_cfg_data[10];
                            cfg_stuff_pol   <= w_cfg_data[11];
                            cfg_dup_delay   <= w_cfg_data[12];
                        end
                        4'd6: begin
                            cfg_side_pin <= w_cfg_data[2:0];
                            cfg_tx_pin   <= w_cfg_data[5:3];
                            cfg_rx_pin   <= w_cfg_data[8:6];
                        end
                        4'd7: begin
                            cfg_init_pc  <= w_cfg_data[5:0];
                            cfg_init_val <= w_cfg_data[9:6];
                            cfg_init_oe  <= w_cfg_data[13:10];
                        end
                        4'd8: begin
                            cfg_match_val  <= w_cfg_data[7:0];
                            cfg_match_mask <= w_cfg_data[15:8];
                        end
                        4'd9:  cfg_crc_magic[15:0]  <= w_cfg_data;
                        4'd10: cfg_crc_magic[31:16] <= w_cfg_data;
                        default: ;
                    endcase
                end

                // Reset execution state while preserving config arrays & pre-loading ir!
                // Gate imem read on programming or stop-after-run so unprogrammed cores
                // keep ir=HALT (zero X-leakage in post-PnR gate-level simulation).
                pc <= init_pc_next;
                if (imem_we_eff && (w_imem_addr == init_pc_next))
                    ir <= w_imem_data;
                else if (was_running || (we_cfg && (w_cfg_addr == 4'd7)))
                    ir <= (init_pc_next < 6'd48) ? imem[init_pc_next] : 20'hF0000;
                was_running <= 1'b0;

                // Clear sticky telemetry flags if requested by host (works while stopped too!)
                if (err_clear) begin
                    stuff_err   <= 1'b0;
                    reflex_err  <= 1'b0;
                    rx_overrun  <= 1'b0;
                    tx_underrun <= 1'b0;
                end

                delay_cnt      <= 11'd0;
                osr            <= 8'd0;
                osr_cnt        <= 4'd0;
                isr            <= 8'd0;
                isr_cnt        <= 4'd0;
                x_reg          <= 8'd0;
                y_reg          <= 8'd0;
                rstate         <= 2'd0;
                ones_cnt       <= 3'd0;
                prev_tx_bit    <= 1'b0;
                prev_rx_bit    <= 1'b0;
                crc_reg        <= cfg_crc_seed;
                crc_ok         <= 1'b0;
                match_flag     <= 1'b0;
                cdr_cnt        <= 12'd0;
                nrzi_level     <= 1'b1;
                done           <= 1'b0;
                pin_val        <= {4'd0, cfg_init_val};
                pin_oe         <= {4'd0, cfg_init_oe};
                peer_evt_out   <= 4'd0;
                dup_pend_valid <= 1'b0;
                dup_pend_width <= 2'd0;
                dup_pend_crc   <= 1'b0;
                ring_rx_push   <= 1'b0;
            end else begin
                was_running <= 1'b1;
                // Active execution: advance CDR timer every clock
                if (cdr_edge || cdr_wrap)
                    cdr_cnt <= 12'd0;
                else
                    cdr_cnt <= cdr_cnt + 12'd1;

                // Clear sticky telemetry flags if requested by host
                if (err_clear) begin
                    stuff_err   <= 1'b0;
                    reflex_err  <= 1'b0;
                    rx_overrun  <= 1'b0;
                    tx_underrun <= 1'b0;
                end

                // Registered ring RX push output (severs u_pec -> u_ring.bank* critical path!)
                ring_rx_push <= rx_want_push && rx_ready_eff;
                if (rx_want_push && rx_ready_eff)
                    ring_rx_data <= rx_want_data;

                // Sticky RX overrun flag if any auto-push drops a byte into a full ring
                if (rx_want_push && !rx_ready_eff)
                    rx_overrun <= 1'b1;

                // Drain pipelined +1-cycle DUPLEX SAMPLE capture (runs independently of LAUNCH!)
                if (dup_pend_valid) begin
                    dup_pend_valid <= 1'b0;
                    isr            <= dup_samp_next_isr;
                    isr_cnt        <= (dup_samp_next_cnt >= 4'd8) ? 4'd0 : dup_samp_next_cnt;
                    if (dup_pend_crc && (dup_pend_width == 2'd0))
                        crc_reg <= crc_step(crc_reg, dup_samp_rxbit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);
                end

                if (delay_cnt != 11'd0) begin
                    delay_cnt <= delay_cnt - 11'd1;
                end else if (can_exec) begin
                    // Advance PC & zero-latency pre-fetch next instruction ONLY when PC changes
                    // (uses parallel imem_seq/imem_jmp so uio_in/jmp_taken only hit 1 2:1 mux!)
                    if (pc_advance) begin
                        pc <= exec_next_pc;
                        ir <= exec_next_ir;
                    end

                    if (side_en)
                        pin_val[cfg_side_pin] <= side_val;

                    if (op != 4'd9 && op != 4'd8)
                        delay_cnt <= {8'd0, idelay};

                    case (op)
                        // 0: JMP cond, target_pc
                        4'd0: begin
                            if (imm[10:6] == 5'd2 && x_reg != 8'd0)
                                x_reg <= x_reg - 8'd1;
                            if (imm[10:6] == 5'd4 && y_reg != 8'd0)
                                y_reg <= y_reg - 8'd1;
                        end

                        // 1: WAIT (already met if can_exec)
                        4'd1: ;

                        // 2: OUT dst, width, pin_off, auto_pull, crc, stuff
                        4'd2: begin
                            if (imm[0] && stuff_hit) begin
                                ones_cnt    <= cfg_stuff_pol ? 3'd0 : 3'd1;
                                prev_tx_bit <= out_tx_bit;
                                case (imm[10:8])
                                    3'd0: pin_val[imm[5:3]] <= out_tx_bit;
                                    3'd1: begin
                                        pin_val[imm[5:3]] <= 1'b0;
                                        pin_oe[imm[5:3]]  <= !out_tx_bit;
                                    end
                                    3'd5: begin
                                        if (!out_tx_bit) begin
                                            nrzi_level   <= !nrzi_level;
                                            pin_val[1:0] <= {!nrzi_level, nrzi_level};
                                        end else begin
                                            pin_val[1:0] <= {nrzi_level, !nrzi_level};
                                        end
                                    end
                                    default: ;
                                endcase
                                osr     <= out_cur_osr;
                                osr_cnt <= out_cur_osr_cnt;
                            end else begin
                                if (!imm[2] && (osr_cnt == 4'd0))
                                    tx_underrun <= 1'b1;

                                if (imm[0]) begin
                                    if (cfg_stuff_pol)
                                        ones_cnt <= out_tx_bit ? (ones_cnt + 3'd1) : 3'd0;
                                    else
                                        ones_cnt <= (out_tx_bit == prev_tx_bit) ? (ones_cnt + 3'd1) : 3'd1;
                                    prev_tx_bit <= out_tx_bit;
                                end

                                if (imm[1])
                                    crc_reg <= crc_step(crc_reg, out_tx_bit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);

                                case (imm[10:8])
                                    3'd0: begin
                                        if (imm[7:6] == 2'd0)
                                            pin_val[imm[5:3]] <= out_tx_bit;
                                        else if (imm[7:6] == 2'd1)
                                            pin_val[1:0] <= cfg_shift_lsb ? out_cur_osr[1:0] : out_cur_osr[7:6];
                                        else if (imm[7:6] == 2'd2)
                                            {pin_val[6], pin_val[5], pin_val[2], pin_val[1]} <= out_tx_nib;
                                        else
                                            pin_val <= out_cur_osr;
                                    end
                                    3'd1: begin
                                        pin_val[imm[5:3]] <= 1'b0;
                                        pin_oe[imm[5:3]]  <= !out_tx_bit;
                                    end
                                    3'd2: begin
                                        if (imm[7:6] == 2'd0)
                                            pin_oe[imm[5:3]] <= out_tx_bit;
                                        else
                                            pin_oe[3:0] <= out_tx_nib;
                                    end
                                    3'd3: x_reg <= out_cur_osr;
                                    3'd4: y_reg <= out_cur_osr;
                                    3'd5: begin
                                        if (!out_tx_bit) begin
                                            nrzi_level   <= !nrzi_level;
                                            pin_val[1:0] <= {!nrzi_level, nrzi_level};
                                        end else begin
                                            pin_val[1:0] <= {nrzi_level, !nrzi_level};
                                        end
                                    end
                                    3'd6: begin
                                        pin_val[{1'b0, imm[4:3]}] <= imm[5] ? out_tx_bit : !out_tx_bit;
                                    end
                                    default: ;
                                endcase

                                if (!(imm[10:8] == 3'd6 && !imm[5])) begin
                                    case (imm[7:6])
                                        2'd0: begin
                                            osr     <= cfg_shift_lsb ? {1'b0, out_cur_osr[7:1]} : {out_cur_osr[6:0], 1'b0};
                                            osr_cnt <= (out_cur_osr_cnt > 4'd0) ? (out_cur_osr_cnt - 4'd1) : 4'd0;
                                        end
                                        2'd1: begin
                                            osr     <= cfg_shift_lsb ? {2'b0, out_cur_osr[7:2]} : {out_cur_osr[5:0], 2'b0};
                                            osr_cnt <= (out_cur_osr_cnt >= 4'd2) ? (out_cur_osr_cnt - 4'd2) : 4'd0;
                                        end
                                        2'd2: begin
                                            osr     <= cfg_shift_lsb ? {4'b0, out_cur_osr[7:4]} : {out_cur_osr[3:0], 4'b0};
                                            osr_cnt <= (out_cur_osr_cnt >= 4'd4) ? (out_cur_osr_cnt - 4'd4) : 4'd0;
                                        end
                                        default: begin
                                            osr     <= 8'd0;
                                            osr_cnt <= 4'd0;
                                        end
                                    endcase
                                end
                            end
                        end

                        // 3: IN src, width, pin_off, auto_push, crc, stuff
                        4'd3: begin
                            if (imm[0]) begin
                                if (in_do_skip) begin
                                    if (cfg_stuff_pol && in_rx_bit)
                                        stuff_err <= 1'b1;
                                    ones_cnt <= cfg_stuff_pol ? 3'd0 : 3'd1;
                                end else if (cfg_stuff_pol) begin
                                    ones_cnt <= in_rx_bit ? (ones_cnt + 3'd1) : 3'd0;
                                end else begin
                                    ones_cnt <= (in_rx_bit == prev_rx_bit) ? (ones_cnt + 3'd1) : 3'd1;
                                end
                                prev_rx_bit <= in_rx_bit;
                            end

                            if (!in_do_skip) begin
                                if (imm[1])
                                    crc_reg <= crc_step(crc_reg, in_rx_bit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);

                                if (imm[2] && (in_next_isr_cnt >= 4'd8)) begin
                                    isr     <= in_next_isr;
                                    isr_cnt <= 4'd0;
                                end else begin
                                    isr     <= in_next_isr;
                                    isr_cnt <= in_next_isr_cnt;
                                end
                            end
                        end

                        // 4: DUPLEX (Zero-Bubble Full-Duplex 1/2/4-bit @ f_clk/2!)
                        4'd4: begin
                            if (!imm[10]) begin
                                // LAUNCH phase
                                if (imm[9:8] == 2'd0) begin
                                    pin_val[cfg_tx_pin] <= dup_tx_bit;
                                    osr     <= cfg_shift_lsb ? {1'b0, dup_cur_osr[7:1]} : {dup_cur_osr[6:0], 1'b0};
                                    osr_cnt <= dup_cur_osr_cnt - 4'd1;
                                    if (imm[6])
                                        crc_reg <= crc_step(crc_reg, dup_tx_bit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);
                                end else if (imm[9:8] == 2'd1) begin
                                    pin_val[2:1] <= cfg_shift_lsb ? dup_cur_osr[1:0] : dup_cur_osr[7:6];
                                    osr          <= cfg_shift_lsb ? {2'b0, dup_cur_osr[7:2]} : {dup_cur_osr[5:0], 2'b0};
                                    osr_cnt      <= dup_cur_osr_cnt - 4'd2;
                                end else begin
                                    {pin_val[6], pin_val[5], pin_val[2], pin_val[1]} <= dup_tx_nib;
                                    osr     <= cfg_shift_lsb ? {4'b0, dup_cur_osr[7:4]} : {dup_cur_osr[3:0], 4'b0};
                                    osr_cnt <= dup_cur_osr_cnt - 4'd4;
                                end
                            end else begin
                                // SAMPLE phase: immediate or +1-cycle pipelined for high-latency PCB/pads
                                if (cfg_dup_delay) begin
                                    dup_pend_valid <= 1'b1;
                                    dup_pend_width <= imm[9:8];
                                    dup_pend_crc   <= imm[6];
                                end else begin
                                    isr     <= dup_samp_next_isr;
                                    isr_cnt <= (dup_samp_next_cnt >= 4'd8) ? 4'd0 : dup_samp_next_cnt;
                                    if (imm[6] && (imm[9:8] == 2'd0))
                                        crc_reg <= crc_step(crc_reg, dup_samp_rxbit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);
                                end
                            end
                        end

                        // 5: RING (explicit PULL/PUSH/LOAD_IMM)
                        4'd5: begin
                            case (imm[2:0])
                                3'd0, 3'd1: begin
                                    if (ring_tx_valid) begin
                                        osr     <= ring_tx_data;
                                        osr_cnt <= 4'd8;
                                    end else if (imm[2:0] == 3'd1) begin
                                        tx_underrun <= 1'b1;
                                    end
                                end
                                3'd2, 3'd3: begin
                                    isr_cnt <= 4'd0;
                                end
                                3'd4: begin osr <= 8'd0; osr_cnt <= 4'd0; end
                                3'd5: begin isr <= 8'd0; isr_cnt <= 4'd0; end
                                3'd6: begin osr <= imm[10:3]; osr_cnt <= 4'd8; end
                                default: ;
                            endcase
                        end

                        // 6: SET
                        4'd6: begin
                            case (imm[10:8])
                                3'd0: pin_val[3:0] <= (pin_val[3:0] & ~imm[7:4]) | (imm[3:0] & imm[7:4]);
                                3'd1: pin_oe[3:0]  <= (pin_oe[3:0]  & ~imm[7:4]) | (imm[3:0] & imm[7:4]);
                                3'd2: x_reg        <= imm[7:0];
                                3'd3: y_reg        <= imm[7:0];
                                3'd4: begin
                                    rstate     <= imm[1:0];
                                    reflex_err <= 1'b0;
                                    stuff_err  <= 1'b0;
                                    ones_cnt   <= 3'd0;
                                end
                                3'd5: cdr_cnt      <= {4'd0, imm[7:0]};
                                3'd6: if (WIDE_PINS) pin_val[7:4] <= (pin_val[7:4] & ~imm[7:4]) | (imm[3:0] & imm[7:4]);
                                3'd7: if (WIDE_PINS) pin_oe[7:4]  <= (pin_oe[7:4]  & ~imm[7:4]) | (imm[3:0] & imm[7:4]);
                                default: ;
                            endcase
                        end

                        // 7: MOV
                        4'd7: begin
                            case (imm[10:8])
                                3'd0: begin osr <= mov_val; osr_cnt <= 4'd8; end
                                3'd1: begin isr <= mov_val; isr_cnt <= 4'd8; end
                                3'd2: x_reg   <= mov_val;
                                3'd3: y_reg   <= mov_val;
                                3'd4: pin_val <= mov_val;
                                3'd5: pin_oe  <= mov_val;
                                default: ;
                            endcase
                        end

                        // 8: REFLEX
                        4'd8: begin
                            if (!rfx_wait_cdr) begin
                                rstate <= rfx_nstate;
                                if (rfx_err)
                                    reflex_err <= 1'b1;
                                if (rfx_drv) begin
                                    pin_val[rfx_base]   <= rfx_out[0];
                                    pin_val[rfx_basep1] <= rfx_out[1];
                                    pin_oe[rfx_base]    <= rfx_oe;
                                    pin_oe[rfx_basep1]  <= rfx_oe;
                                end
                                if (rfx_rst1)
                                    ones_cnt <= 3'd0;

                                if (rfx_emit) begin
                                    if (imm[7]) begin
                                        if (rfx_do_skip) begin
                                            if (cfg_stuff_pol && rfx_bit)
                                                stuff_err <= 1'b1;
                                            ones_cnt <= cfg_stuff_pol ? 3'd0 : 3'd1;
                                        end else if (cfg_stuff_pol) begin
                                            ones_cnt <= rfx_bit ? (ones_cnt + 3'd1) : 3'd0;
                                        end else begin
                                            ones_cnt <= (rfx_bit == prev_rx_bit) ? (ones_cnt + 3'd1) : 3'd1;
                                        end
                                        prev_rx_bit <= rfx_bit;
                                    end

                                    if (!rfx_do_skip) begin
                                        if (imm[8])
                                            crc_reg <= crc_step(crc_reg, rfx_bit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);
                                        if (rfx_is_match)
                                            match_flag <= 1'b1;

                                        if (imm[4] && rfx_is_match && imm[3]) begin
                                            isr     <= rfx_next_isr;
                                            isr_cnt <= 4'd0;
                                        end else if (imm[9] && (rfx_next_isr_cnt >= 4'd8)) begin
                                            isr     <= rfx_next_isr;
                                            isr_cnt <= 4'd0;
                                        end else begin
                                            isr     <= rfx_next_isr;
                                            isr_cnt <= rfx_next_isr_cnt;
                                        end
                                    end
                                end
                            end
                        end

                        // 9: SLEEP imm11
                        4'd9: begin
                            delay_cnt <= imm;
                        end

                        // 10: EVENT
                        4'd10: begin
                            if (!imm[10])
                                peer_evt_out <= imm[3:0];
                            else
                                peer_evt_out <= (peer_evt_out & ~imm[7:4]) | (imm[3:0] & imm[7:4]);
                        end

                        // 11: CRC_OP
                        4'd11: begin
                            case (imm[2:0])
                                3'd0: begin
                                    crc_reg <= cfg_crc_seed;
                                    crc_ok  <= 1'b0;
                                end
                                3'd1: begin
                                    if (cfg_crc_lsb)
                                        crc_reg <= {8'd0, crc_reg[31:8]};
                                    else
                                        crc_reg <= {crc_reg[23:0], 8'd0};
                                    osr     <= crc_byte_out;
                                    osr_cnt <= imm[4] ? 4'd7 : 4'd8;
                                end
                                3'd2: begin
                                    crc_ok <= (crc_reg == cfg_crc_magic);
                                end
                                3'd3: crc_reg <= crc_step(crc_reg, osr[0], cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);
                                3'd4: crc_reg <= crc_step(crc_reg, isr[7], cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);
                                default: ;
                            endcase
                        end

                        // 12: CFG_DYN
                        4'd12: begin
                            case (imm[10:8])
                                3'd0: cfg_shift_lsb   <= imm[0];
                                3'd1: cfg_cdr_period  <= {4'd0, imm[7:0]};
                                3'd2: cfg_cdr_edge_en <= imm[0];
                                3'd3: cfg_stuff_k     <= imm[2:0];
                                3'd4: cfg_side_pin    <= imm[2:0];
                                3'd5: if (imm[1:0] != 2'b11) cfg_slot_mode <= imm[1:0];
                                3'd6: cfg_dup_delay   <= imm[0];
                                default: ;
                            endcase
                        end

                        // 13: MATCH
                        4'd13: begin
                            if (imm[8])
                                match_flag <= ((isr & cfg_match_mask) == (imm[7:0] & cfg_match_mask));
                            else
                                match_flag <= (isr == imm[7:0]);
                        end

                        // 14: NOP
                        4'd14: ;

                        // 15: HALT
                        4'd15: begin
                            done <= 1'b1;
                            if (imm[0])
                                pin_oe <= 8'd0;
                        end
                    endcase
                end
            end
        end
    end
endmodule
