// SPDX-License-Identifier: Apache-2.0
// WireForge Protocol Execution Core (PEC)
//
// A unified, deterministic 1-cycle-per-instruction programmable I/O engine with:
//   - 48 x 20-bit instruction RAM (with inline 2-bit side-set & 3-bit delay)
//   - 16 x 12-bit Direct Reflex Table (1-cycle stateful wire reaction at full f_clk)
//   - OSR/ISR auto-shift connected directly to the 4-bank Ownership-Transfer Ring
//   - Zero-bubble DUPLEX opcode (1/2/4-bit simultaneous TX+RX at f_clk/2)
//   - Programmable 32-bit CRC/LFSR engine (CRC-5/8/15/16/32, LSB or MSB first)
//   - Programmable bit-stuffer / unstuffer (USB K=6, CAN K=5, custom K=1..7)
//   - Edge-realigned Digital Clock & Data Recovery (CDR) phase accumulator
//   - Zero hardcoded protocol state machines.
module wf_pec #(
    parameter WIDE_PINS = 1  // 1 for 8-pin capable (PEC0), 0 for 4-pin (PEC1)
) (
    input  wire        clk,
    input  wire        rst,          // global hard reset
    input  wire        run,          // 1 = executing, 0 = stopped (retains config!)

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

    // Pin interface (8 bits for PEC0, lower 4 bits used by PEC1)
    input  wire [7:0]  pin_raw_in,
    output reg  [7:0]  pin_val,
    output reg  [7:0]  pin_oe,

    // Inter-PEC hardware event bus
    input  wire [3:0]  peer_evt_in,
    output reg  [3:0]  peer_evt_out,

    // Status outputs
    output reg         done,
    output wire        crc_ok_out,
    output wire [1:0]  slot_mode_out
);
    // -------------------------------------------------------------------------
    // Config Storage (retained across run=0 stops!)
    // -------------------------------------------------------------------------
    reg [19:0] imem   [0:47];
    reg [11:0] reflex [0:15];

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

    wire [7:0] pins = cfg_sync_bypass ? pin_raw_in : pin_sync;
    wire [7:0] pin_rise =  pins & ~pin_prev;
    wire [7:0] pin_fall = ~pins &  pin_prev;
    wire [7:0] pin_chg  =  pins ^  pin_prev;

    // -------------------------------------------------------------------------
    // Execution State
    // -------------------------------------------------------------------------
    reg [5:0]  pc;
    reg [10:0] delay_cnt;
    reg [7:0]  osr;
    reg [3:0]  osr_cnt;    // remaining bits in OSR (0..8)
    reg [7:0]  isr;
    reg [3:0]  isr_cnt;    // accumulated bits in ISR (0..8)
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
    reg        match_flag;
    reg [11:0] cdr_cnt;
    reg        nrzi_level;

    assign crc_ok_out = crc_ok;

    // -------------------------------------------------------------------------
    // Digital CDR Phase Accumulator (Edge-Realigned Bit Timer)
    // -------------------------------------------------------------------------
    wire cdr_edge = cfg_cdr_edge_en && pin_chg[cfg_cdr_pin];
    wire cdr_wrap = (cfg_cdr_period != 12'd0) && (cdr_cnt >= (cfg_cdr_period - 12'd1));
    wire cdr_mid_tick = (cdr_cnt == {1'b0, cfg_cdr_period[11:1]});
    wire cdr_end_tick = cdr_wrap;

    // -------------------------------------------------------------------------
    // Instruction Decode + Parallel Direct Reflex Lookup
    // -------------------------------------------------------------------------
    wire [19:0] instr    = (pc < 6'd48) ? imem[pc] : 20'hF0000;
    wire [3:0]  op       = instr[19:16];
    wire        side_en  = instr[15];
    wire        side_val = instr[14];
    wire [2:0]  idelay   = instr[13:11];
    wire [10:0] imm      = instr[10:0];

    // Reflex lookup runs in parallel with instruction decode (0 extra delay!)
    wire [2:0]  rfx_base = imm[2:0];
    wire [1:0]  rfx_sym  = {pins[(rfx_base + 3'd1) & 3'd7], pins[rfx_base]};
    wire [11:0] rfx_word = reflex[{rstate, rfx_sym}];
    wire [1:0]  rfx_nstate = rfx_word[1:0];
    wire        rfx_emit   = rfx_word[2];
    wire        rfx_bit    = rfx_word[3];
    wire        rfx_err    = rfx_word[4];
    wire        rfx_drv    = rfx_word[5];
    wire [1:0]  rfx_out    = rfx_word[7:6];
    wire        rfx_oe     = rfx_word[8];
    wire        rfx_exit   = rfx_word[9];
    wire        rfx_rst1   = rfx_word[10];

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
                3'd0: mask = 32'h0000_001F; // CRC-5 (USB token)
                3'd1: mask = 32'h0000_00FF; // CRC-8 (SMBus/1-Wire)
                3'd2: mask = 32'h0000_7FFF; // CRC-15 (CAN)
                3'd3: mask = 32'h0000_FFFF; // CRC-16 (USB data / CCITT)
                default: mask = 32'hFFFF_FFFF; // CRC-32 (Ethernet)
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

    // WAIT ready evaluation
    reg wait_met;
    always @(*) begin
        case (imm[10:8])
            3'd0: wait_met = (pins[imm[6:4]] == imm[7]);
            3'd1: wait_met = imm[7] ? pin_rise[imm[6:4]] : pin_fall[imm[6:4]];
            3'd2: wait_met = cdr_mid_tick;
            3'd3: wait_met = cdr_end_tick;
            3'd4: wait_met = ring_tx_valid;
            3'd5: wait_met = ring_rx_ready;
            3'd6: wait_met = (peer_evt_in[imm[5:4]] == imm[7]);
            3'd7: wait_met = ((pins[3:0] & imm[3:0]) == imm[7:4]);
            default: wait_met = 1'b1;
        endcase
    end

    // DUPLEX stall check
    wire dup_need_pull   = (op == 4'd4) && !imm[10] && (osr_cnt == 4'd0);
    wire dup_ext_wait    = (op == 4'd4) && imm[5] && !(imm[4] ? pin_rise[cfg_side_pin] : pin_fall[cfg_side_pin]);
    wire dup_stalled     = dup_ext_wait || (dup_need_pull && !ring_tx_valid);

    // OUT / RING stall checks (do NOT pull a new byte when emitting a bit-stuffed override!)
    wire out_need_pull   = (op == 4'd2) && imm[2] && (osr_cnt == 4'd0) && !(imm[0] && stuff_hit);
    wire out_stalled     = out_need_pull && !ring_tx_valid;
    wire ring_stalled    = (op == 4'd5) && (((imm[2:0] == 3'd0) && !ring_tx_valid) ||
                                            ((imm[2:0] == 3'd2) && !ring_rx_ready));
    wire wait_stalled    = (op == 4'd1) && !wait_met;
    wire rfx_wait_cdr    = (op == 4'd8) && imm[10] && !cdr_mid_tick;

    wire stalled = wait_stalled || dup_stalled || out_stalled || ring_stalled;
    wire can_exec = run && !done && (delay_cnt == 11'd0) && !stalled;

    // Combinational ring handshake outputs (registered timing-clean triggers)
    always @(*) begin
        ring_tx_pop  = 1'b0;
        ring_rx_push = 1'b0;
        ring_rx_data = isr;
        if (can_exec) begin
            // Auto-pull on OUT or DUPLEX LAUNCH
            if ((op == 4'd2 && imm[2] && osr_cnt == 4'd0 && !(imm[0] && stuff_hit) && ring_tx_valid) ||
                (op == 4'd4 && !imm[10] && osr_cnt == 4'd0 && ring_tx_valid) ||
                (op == 4'd5 && (imm[2:0] == 3'd0 || imm[2:0] == 3'd1) && ring_tx_valid))
                ring_tx_pop = 1'b1;

            // Auto-push on IN (when reaching 8 bits)
            if (op == 4'd3 && imm[2]) begin
                if ((imm[7:6] == 2'd3) ||
                    (imm[7:6] == 2'd2 && isr_cnt >= 4'd4) ||
                    (imm[7:6] == 2'd1 && isr_cnt >= 4'd6) ||
                    (imm[7:6] == 2'd0 && isr_cnt >= 4'd7 && !(imm[0] && stuff_hit))) begin
                    ring_rx_push = ring_rx_ready;
                    if (imm[7:6] == 2'd0)
                        ring_rx_data = cfg_shift_lsb ? {pins[imm[5:3]], isr[7:1]} : {isr[6:0], pins[imm[5:3]]};
                    else if (imm[7:6] == 2'd2)
                        ring_rx_data = cfg_shift_lsb ? {pins[3:0], isr[7:4]} : {isr[3:0], pins[3:0]};
                    else if (imm[7:6] == 2'd3)
                        ring_rx_data = pins;
                end
            end

            // Auto-push on DUPLEX SAMPLE when final bit/nibble completes the byte
            if (op == 4'd4 && imm[10]) begin
                if ((imm[9:8] == 2'd0 && isr_cnt == 4'd7) ||
                    (imm[9:8] == 2'd1 && isr_cnt == 4'd6) ||
                    (imm[9:8] == 2'd2 && isr_cnt == 4'd4)) begin
                    ring_rx_push = ring_rx_ready;
                    if (imm[9:8] == 2'd0)
                        ring_rx_data = cfg_shift_lsb ? {pins[cfg_rx_pin], isr[7:1]} : {isr[6:0], pins[cfg_rx_pin]};
                    else if (imm[9:8] == 2'd1)
                        ring_rx_data = cfg_shift_lsb ? {pins[2:1], isr[7:2]} : {isr[5:0], pins[2:1]};
                    else
                        ring_rx_data = cfg_shift_lsb
                            ? {{pins[6], pins[5], pins[2], pins[1]}, isr[7:4]}
                            : {isr[3:0], {pins[6], pins[5], pins[2], pins[1]}};
                end
            end

            // Explicit RING PUSH
            if (op == 4'd5 && (imm[2:0] == 3'd2 || imm[2:0] == 3'd3) && ring_rx_ready) begin
                ring_rx_push = 1'b1;
                ring_rx_data = isr;
            end

            // Auto-push on REFLEX emit when reaching 8th bit
            if (op == 4'd8 && !rfx_wait_cdr && imm[9] && rfx_emit && !(imm[7] && stuff_hit) && isr_cnt == 4'd7) begin
                ring_rx_push = ring_rx_ready;
                ring_rx_data = cfg_shift_lsb ? {rfx_bit, isr[7:1]} : {isr[6:0], rfx_bit};
            end
        end
    end

    // Temporaries used inside sequential block
    reg [7:0]  src_byte;
    reg [7:0]  cur_osr;
    reg [3:0]  cur_osr_cnt;
    reg        tx_bit;
    reg [3:0]  tx_nib;
    reg [3:0]  rx_nib;
    reg [7:0]  next_isr;
    reg [3:0]  next_isr_cnt;
    reg        rx_bit;
    reg        do_skip;
    reg [7:0]  mov_val;
    reg [7:0]  crc_byte_out;
    reg        rfx_should_exit;
    reg        is_match;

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
            match_flag      <= 1'b0;
            cdr_cnt         <= 12'd0;
            nrzi_level      <= 1'b1;
            done            <= 1'b0;
        end else begin
            // Always update synchronizers
            pin_meta <= pin_raw_in;
            pin_sync <= pin_meta;
            pin_prev <= pins;

            // Configuration writes (only while stopped!)
            if (!run) begin
                if (we_imem && (w_imem_addr < 6'd48))
                    imem[w_imem_addr] <= w_imem_data;
                if (we_reflex)
                    reflex[w_reflex_addr] <= w_reflex_data;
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

                // Reset execution state while preserving config arrays
                pc           <= cfg_init_pc;
                delay_cnt    <= 11'd0;
                osr          <= 8'd0;
                osr_cnt      <= 4'd0;
                isr          <= 8'd0;
                isr_cnt      <= 4'd0;
                x_reg        <= 8'd0;
                y_reg        <= 8'd0;
                rstate       <= 2'd0;
                ones_cnt     <= 3'd0;
                prev_tx_bit  <= 1'b0;
                prev_rx_bit  <= 1'b0;
                crc_reg      <= cfg_crc_seed;
                crc_ok       <= 1'b0;
                reflex_err   <= 1'b0;
                stuff_err    <= 1'b0;
                match_flag   <= 1'b0;
                cdr_cnt      <= 12'd0;
                nrzi_level   <= 1'b1;
                done         <= 1'b0;
                pin_val      <= {4'd0, cfg_init_val};
                pin_oe       <= {4'd0, cfg_init_oe};
                peer_evt_out <= 4'd0;
            end else begin
                // Active execution: advance CDR timer every clock
                if (cdr_edge || cdr_wrap)
                    cdr_cnt <= 12'd0;
                else
                    cdr_cnt <= cdr_cnt + 12'd1;

                if (delay_cnt != 11'd0) begin
                    delay_cnt <= delay_cnt - 11'd1;
                end else if (can_exec) begin
                    // Apply inline side-set on ANY non-stalled instruction!
                    if (side_en)
                        pin_val[cfg_side_pin] <= side_val;

                    // Default inline delay (SLEEP overrides)
                    if (op != 4'd9 && op != 4'd8)
                        delay_cnt <= {8'd0, idelay};

                    // Default PC advance (JMP / DUPLEX wrap / REFLEX loop / HALT override)
                    pc <= pc + 6'd1;

                    case (op)
                        // -----------------------------------------------------
                        // 0: JMP cond, target_pc
                        // -----------------------------------------------------
                        4'd0: begin
                            if (imm[10:6] == 5'd2 && x_reg != 8'd0)
                                x_reg <= x_reg - 8'd1;
                            if (imm[10:6] == 5'd4 && y_reg != 8'd0)
                                y_reg <= y_reg - 8'd1;
                            if (jmp_taken)
                                pc <= imm[5:0];
                        end

                        // -----------------------------------------------------
                        // 1: WAIT (already met if can_exec)
                        // -----------------------------------------------------
                        4'd1: ;

                        // -----------------------------------------------------
                        // 2: OUT dst, width, pin_off, auto_pull, crc, stuff
                        // -----------------------------------------------------
                        4'd2: begin
                            if (imm[2] && osr_cnt == 4'd0) begin
                                cur_osr     = ring_tx_data;
                                cur_osr_cnt = 4'd8;
                            end else begin
                                cur_osr     = osr;
                                cur_osr_cnt = osr_cnt;
                            end

                            // Bit-stuffing override on TX (1-bit mode)
                            if (imm[0] && stuff_hit) begin
                                tx_bit      = cfg_stuff_pol ? 1'b0 : ~prev_tx_bit;
                                // ISO 11898 CAN (!cfg_stuff_pol) counts the stuffed bit as bit 1 of the next run!
                                ones_cnt    <= cfg_stuff_pol ? 3'd0 : 3'd1;
                                prev_tx_bit <= tx_bit;
                                // Drive stuffed bit without consuming OSR!
                                case (imm[10:8])
                                    3'd0: pin_val[imm[5:3]] <= tx_bit;
                                    3'd1: begin
                                        pin_val[imm[5:3]] <= 1'b0;
                                        pin_oe[imm[5:3]]  <= !tx_bit;
                                    end
                                    3'd5: begin // NRZI differential (0 toggles, 1 holds)
                                        if (!tx_bit) begin
                                            nrzi_level   <= !nrzi_level;
                                            pin_val[1:0] <= {!nrzi_level, nrzi_level};
                                        end else begin
                                            pin_val[1:0] <= {nrzi_level, !nrzi_level};
                                        end
                                    end
                                    default: ;
                                endcase
                                osr     <= cur_osr;
                                osr_cnt <= cur_osr_cnt;
                            end else begin
                                tx_bit = cfg_shift_lsb ? cur_osr[0] : cur_osr[7];
                                tx_nib = cfg_shift_lsb ? cur_osr[3:0] : cur_osr[7:4];

                                // Update TX bit-stuff counter if enabled
                                if (imm[0]) begin
                                    if (cfg_stuff_pol)
                                        ones_cnt <= tx_bit ? (ones_cnt + 3'd1) : 3'd0;
                                    else
                                        ones_cnt <= (tx_bit == prev_tx_bit) ? (ones_cnt + 3'd1) : 3'd1;
                                    prev_tx_bit <= tx_bit;
                                end

                                // Feed CRC if enabled
                                if (imm[1])
                                    crc_reg <= crc_step(crc_reg, tx_bit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);

                                // Drive destination
                                case (imm[10:8])
                                    3'd0: begin // PINS_VAL push-pull
                                        if (imm[7:6] == 2'd0)
                                            pin_val[imm[5:3]] <= tx_bit;
                                        else if (imm[7:6] == 2'd1)
                                            pin_val[1:0] <= cfg_shift_lsb ? cur_osr[1:0] : cur_osr[7:6];
                                        else if (imm[7:6] == 2'd2)
                                            {pin_val[6], pin_val[5], pin_val[2], pin_val[1]} <= tx_nib;
                                        else
                                            pin_val <= cur_osr;
                                    end
                                    3'd1: begin // PINS_OD open-drain (0=drive low, 1=release)
                                        pin_val[imm[5:3]] <= 1'b0;
                                        pin_oe[imm[5:3]]  <= !tx_bit;
                                    end
                                    3'd2: begin // PINDIRS
                                        if (imm[7:6] == 2'd0)
                                            pin_oe[imm[5:3]] <= tx_bit;
                                        else
                                            pin_oe[3:0] <= tx_nib;
                                    end
                                    3'd3: x_reg <= cur_osr;
                                    3'd4: y_reg <= cur_osr;
                                    3'd5: begin // NRZI differential D+/D- on pins[1:0]
                                        if (!tx_bit) begin
                                            nrzi_level   <= !nrzi_level;
                                            pin_val[1:0] <= {!nrzi_level, nrzi_level};
                                        end else begin
                                            pin_val[1:0] <= {nrzi_level, !nrzi_level};
                                        end
                                    end
                                    3'd6: begin // Manchester: imm[5] selects 1st half (0) vs 2nd half (1)
                                        pin_val[{1'b0, imm[4:3]}] <= imm[5] ? tx_bit : !tx_bit;
                                    end
                                    default: ;
                                endcase

                                // Advance OSR (for Manchester 1st half imm[10:8]==6 && !imm[5], hold OSR!)
                                if (!(imm[10:8] == 3'd6 && !imm[5])) begin
                                    case (imm[7:6])
                                        2'd0: begin
                                            osr     <= cfg_shift_lsb ? {1'b0, cur_osr[7:1]} : {cur_osr[6:0], 1'b0};
                                            osr_cnt <= (cur_osr_cnt > 4'd0) ? (cur_osr_cnt - 4'd1) : 4'd0;
                                        end
                                        2'd1: begin
                                            osr     <= cfg_shift_lsb ? {2'b0, cur_osr[7:2]} : {cur_osr[5:0], 2'b0};
                                            osr_cnt <= (cur_osr_cnt >= 4'd2) ? (cur_osr_cnt - 4'd2) : 4'd0;
                                        end
                                        2'd2: begin
                                            osr     <= cfg_shift_lsb ? {4'b0, cur_osr[7:4]} : {cur_osr[3:0], 4'b0};
                                            osr_cnt <= (cur_osr_cnt >= 4'd4) ? (cur_osr_cnt - 4'd4) : 4'd0;
                                        end
                                        default: begin
                                            osr     <= 8'd0;
                                            osr_cnt <= 4'd0;
                                        end
                                    endcase
                                end
                            end
                        end

                        // -----------------------------------------------------
                        // 3: IN src, width, pin_off, auto_push, crc, stuff
                        // -----------------------------------------------------
                        4'd3: begin
                            case (imm[10:8])
                                3'd0: rx_bit = pins[imm[5:3]];
                                3'd1: rx_bit = x_reg[0];
                                3'd2: rx_bit = y_reg[0];
                                3'd3: rx_bit = 1'b0;
                                3'd4: rx_bit = 1'b1;
                                default: rx_bit = pins[0];
                            endcase

                            do_skip = imm[0] && stuff_hit;
                            if (imm[0]) begin
                                if (do_skip) begin
                                    if (cfg_stuff_pol && rx_bit)
                                        stuff_err <= 1'b1;
                                    ones_cnt <= cfg_stuff_pol ? 3'd0 : 3'd1;
                                end else if (cfg_stuff_pol) begin
                                    ones_cnt <= rx_bit ? (ones_cnt + 3'd1) : 3'd0;
                                end else begin
                                    ones_cnt <= (rx_bit == prev_rx_bit) ? (ones_cnt + 3'd1) : 3'd1;
                                end
                                prev_rx_bit <= rx_bit;
                            end

                            if (!do_skip) begin
                                if (imm[1])
                                    crc_reg <= crc_step(crc_reg, rx_bit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);

                                case (imm[7:6])
                                    2'd0: begin
                                        next_isr     = cfg_shift_lsb ? {rx_bit, isr[7:1]} : {isr[6:0], rx_bit};
                                        next_isr_cnt = isr_cnt + 4'd1;
                                    end
                                    2'd1: begin
                                        next_isr     = cfg_shift_lsb ? {pins[2:1], isr[7:2]} : {isr[5:0], pins[2:1]};
                                        next_isr_cnt = isr_cnt + 4'd2;
                                    end
                                    2'd2: begin
                                        next_isr     = cfg_shift_lsb ? {pins[3:0], isr[7:4]} : {isr[3:0], pins[3:0]};
                                        next_isr_cnt = isr_cnt + 4'd4;
                                    end
                                    default: begin
                                        case (imm[10:8])
                                            3'd1: next_isr = x_reg;
                                            3'd2: next_isr = y_reg;
                                            3'd6: next_isr = crc_reg[7:0];
                                            3'd7: next_isr = {crc_ok, reflex_err, stuff_err, match_flag, rstate, 2'b00};
                                            default: next_isr = pins;
                                        endcase
                                        next_isr_cnt = 4'd8;
                                    end
                                endcase

                                if (imm[2] && next_isr_cnt >= 4'd8) begin
                                    isr     <= next_isr;
                                    isr_cnt <= 4'd0;
                                end else begin
                                    isr     <= next_isr;
                                    isr_cnt <= next_isr_cnt;
                                end
                            end
                        end

                        // -----------------------------------------------------
                        // 4: DUPLEX (Zero-Bubble Full-Duplex 1/2/4-bit @ f_clk/2!)
                        // -----------------------------------------------------
                        4'd4: begin
                            if (!imm[10]) begin
                                // LAUNCH phase: auto-pop if OSR empty, drive TX pin(s)
                                if (osr_cnt == 4'd0) begin
                                    cur_osr     = ring_tx_data;
                                    cur_osr_cnt = 4'd8;
                                end else begin
                                    cur_osr     = osr;
                                    cur_osr_cnt = osr_cnt;
                                end

                                if (imm[9:8] == 2'd0) begin
                                    // 1-bit SPI
                                    tx_bit = cfg_shift_lsb ? cur_osr[0] : cur_osr[7];
                                    pin_val[cfg_tx_pin] <= tx_bit;
                                    osr     <= cfg_shift_lsb ? {1'b0, cur_osr[7:1]} : {cur_osr[6:0], 1'b0};
                                    osr_cnt <= cur_osr_cnt - 4'd1;
                                    if (imm[6])
                                        crc_reg <= crc_step(crc_reg, tx_bit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);
                                end else if (imm[9:8] == 2'd1) begin
                                    // 2-bit Dual-SPI on pins[2:1]
                                    pin_val[2:1] <= cfg_shift_lsb ? cur_osr[1:0] : cur_osr[7:6];
                                    osr          <= cfg_shift_lsb ? {2'b0, cur_osr[7:2]} : {cur_osr[5:0], 2'b0};
                                    osr_cnt      <= cur_osr_cnt - 4'd2;
                                end else begin
                                    // 4-bit Quad-SPI on {pin6, pin5, pin2, pin1}
                                    tx_nib = cfg_shift_lsb ? cur_osr[3:0] : cur_osr[7:4];
                                    {pin_val[6], pin_val[5], pin_val[2], pin_val[1]} <= tx_nib;
                                    osr     <= cfg_shift_lsb ? {4'b0, cur_osr[7:4]} : {cur_osr[3:0], 4'b0};
                                    osr_cnt <= cur_osr_cnt - 4'd4;
                                end
                            end else begin
                                // SAMPLE phase: capture RX pin(s), auto-commit on byte boundary
                                if (imm[9:8] == 2'd0) begin
                                    rx_bit       = pins[cfg_rx_pin];
                                    next_isr     = cfg_shift_lsb ? {rx_bit, isr[7:1]} : {isr[6:0], rx_bit};
                                    next_isr_cnt = isr_cnt + 4'd1;
                                    if (imm[6])
                                        crc_reg <= crc_step(crc_reg, rx_bit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);
                                end else if (imm[9:8] == 2'd1) begin
                                    next_isr     = cfg_shift_lsb ? {pins[2:1], isr[7:2]} : {isr[5:0], pins[2:1]};
                                    next_isr_cnt = isr_cnt + 4'd2;
                                end else begin
                                    rx_nib       = {pins[6], pins[5], pins[2], pins[1]};
                                    next_isr     = cfg_shift_lsb ? {rx_nib, isr[7:4]} : {isr[3:0], rx_nib};
                                    next_isr_cnt = isr_cnt + 4'd4;
                                end

                                isr     <= next_isr;
                                isr_cnt <= (next_isr_cnt >= 4'd8) ? 4'd0 : next_isr_cnt;
                            end

                            // Auto-wrap back 1 instruction for 2-cycle f_clk/2 streaming!
                            if (imm[7])
                                pc <= pc - 6'd1;
                        end

                        // -----------------------------------------------------
                        // 5: RING (explicit PULL/PUSH/LOAD_IMM)
                        // -----------------------------------------------------
                        4'd5: begin
                            case (imm[2:0])
                                3'd0, 3'd1: begin
                                    if (ring_tx_valid) begin
                                        osr     <= ring_tx_data;
                                        osr_cnt <= 4'd8;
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

                        // -----------------------------------------------------
                        // 6: SET (masked pins/oe, X, Y, rstate, CDR)
                        // -----------------------------------------------------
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

                        // -----------------------------------------------------
                        // 7: MOV dst, src, mod (none/invert/bitrev)
                        // -----------------------------------------------------
                        4'd7: begin
                            case (imm[7:5])
                                3'd0: src_byte = osr;
                                3'd1: src_byte = isr;
                                3'd2: src_byte = x_reg;
                                3'd3: src_byte = y_reg;
                                3'd4: src_byte = pins;
                                3'd5: src_byte = crc_reg[7:0];
                                3'd6: src_byte = crc_reg[15:8];
                                default: src_byte = 8'd0;
                            endcase
                            case (imm[4:3])
                                2'd1: mov_val = ~src_byte;
                                2'd2: mov_val = bitrev8(src_byte);
                                default: mov_val = src_byte;
                            endcase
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

                        // -----------------------------------------------------
                        // 8: REFLEX (Single-Cycle Direct Event-Table Execution!)
                        // -----------------------------------------------------
                        4'd8: begin
                            if (rfx_wait_cdr) begin
                                // Stay at PC waiting for next CDR mid-bit tick
                                pc <= pc;
                            end else begin
                                rstate <= rfx_nstate;
                                if (rfx_err)
                                    reflex_err <= 1'b1;
                                if (rfx_drv) begin
                                    pin_val[rfx_base]               <= rfx_out[0];
                                    pin_val[(rfx_base + 3'd1)&3'd7] <= rfx_out[1];
                                    pin_oe[rfx_base]                <= rfx_oe;
                                    pin_oe[(rfx_base + 3'd1)&3'd7]  <= rfx_oe;
                                end
                                if (rfx_rst1)
                                    ones_cnt <= 3'd0;

                                next_isr     = isr;
                                next_isr_cnt = isr_cnt;
                                is_match     = 1'b0;

                                if (rfx_emit) begin
                                    do_skip = imm[7] && stuff_hit;
                                    if (imm[7]) begin
                                        if (do_skip) begin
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

                                    if (!do_skip) begin
                                        next_isr     = cfg_shift_lsb ? {rfx_bit, isr[7:1]} : {isr[6:0], rfx_bit};
                                        next_isr_cnt = isr_cnt + 4'd1;
                                        if (imm[8])
                                            crc_reg <= crc_step(crc_reg, rfx_bit, cfg_crc_poly, cfg_crc_width, cfg_crc_lsb);
                                        is_match = ((next_isr & cfg_match_mask) == (cfg_match_val & cfg_match_mask));
                                        if (is_match)
                                            match_flag <= 1'b1;

                                        if (imm[4] && is_match && imm[3]) begin
                                            isr     <= next_isr;
                                            isr_cnt <= 4'd0;
                                        end else if (imm[9] && next_isr_cnt >= 4'd8) begin
                                            isr     <= next_isr;
                                            isr_cnt <= 4'd0;
                                        end else begin
                                            isr     <= next_isr;
                                            isr_cnt <= next_isr_cnt;
                                        end
                                    end
                                end

                                rfx_should_exit = rfx_exit || rfx_err ||
                                                  (imm[5] && rfx_emit && !(imm[7] && stuff_hit) && (next_isr_cnt >= 4'd8)) ||
                                                  (imm[4] && is_match);
                                if (imm[6] && !rfx_should_exit)
                                    pc <= pc;
                                else
                                    pc <= pc + 6'd1;
                            end
                        end

                        // -----------------------------------------------------
                        // 9: SLEEP imm11
                        // -----------------------------------------------------
                        4'd9: begin
                            delay_cnt <= imm;
                        end

                        // -----------------------------------------------------
                        // 10: EVENT (Inter-PEC Hardware Signal)
                        // -----------------------------------------------------
                        4'd10: begin
                            if (!imm[10])
                                peer_evt_out <= imm[3:0];
                            else
                                peer_evt_out <= (peer_evt_out & ~imm[7:4]) | (imm[3:0] & imm[7:4]);
                        end

                        // -----------------------------------------------------
                        // 11: CRC_OP
                        // -----------------------------------------------------
                        4'd11: begin
                            case (imm[2:0])
                                3'd0: begin
                                    crc_reg <= cfg_crc_seed;
                                    crc_ok  <= 1'b0;
                                end
                                3'd1: begin // POP_OSR: load next CRC byte (LSB or MSB-first; imm[3]=invert, imm[4]=7-bit tail for CRC-15!)
                                    if (cfg_crc_lsb) begin
                                        crc_byte_out = imm[3] ? ~crc_reg[7:0] : crc_reg[7:0];
                                        crc_reg      <= {8'd0, crc_reg[31:8]};
                                    end else begin
                                        case (cfg_crc_width)
                                            3'd0: crc_byte_out = {crc_reg[4:0], 3'd0};
                                            3'd1: crc_byte_out = crc_reg[7:0];
                                            3'd2: crc_byte_out = crc_reg[14:7];
                                            3'd3: crc_byte_out = crc_reg[15:8];
                                            default: crc_byte_out = crc_reg[31:24];
                                        endcase
                                        if (imm[3]) crc_byte_out = ~crc_byte_out;
                                        crc_reg <= {crc_reg[23:0], 8'd0};
                                    end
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

                        // -----------------------------------------------------
                        // 12: CFG_DYN (Runtime Firmware Config Tweak)
                        // -----------------------------------------------------
                        4'd12: begin
                            case (imm[10:8])
                                3'd0: cfg_shift_lsb   <= imm[0];
                                3'd1: cfg_cdr_period  <= {4'd0, imm[7:0]};
                                3'd2: cfg_cdr_edge_en <= imm[0];
                                3'd3: cfg_stuff_k     <= imm[2:0];
                                3'd4: cfg_side_pin    <= imm[2:0];
                                3'd5: cfg_slot_mode   <= imm[1:0];
                                default: ;
                            endcase
                        end

                        // -----------------------------------------------------
                        // 13: MATCH (Pattern match against ISR)
                        // -----------------------------------------------------
                        4'd13: begin
                            if (imm[8])
                                match_flag <= ((isr & cfg_match_mask) == (imm[7:0] & cfg_match_mask));
                            else
                                match_flag <= (isr == imm[7:0]);
                        end

                        // -----------------------------------------------------
                        // 14: NOP
                        // -----------------------------------------------------
                        4'd14: ;

                        // -----------------------------------------------------
                        // 15: HALT
                        // -----------------------------------------------------
                        4'd15: begin
                            done <= 1'b1;
                            pc   <= pc;
                            if (imm[0])
                                pin_oe <= 8'd0;
                        end
                    endcase
                end
            end
        end
    end
endmodule
