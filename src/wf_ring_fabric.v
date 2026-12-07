// SPDX-License-Identifier: Apache-2.0
// WireForge 128-Byte 4-Bank Zero-Copy Ownership-Transfer Ring Fabric
//
// Physically partitioned into 4 banks of 32 bytes (bank = slot[1:0], row = slot[6:2])
// to halve read mux depth (32:1 vs 128:1) for >=100 MHz slow-corner closure AND
// eliminate host-TX vs wire-RX write-port stalls via a 1-byte conflict skid buffer.
//
// Operating Modes (ring_mode):
//   2'b00: Unified 128-slot ring owned by PEC0 (supports DUPLEX ownership-transfer,
//          TX_ONLY, or RX_ONLY depending on lane_slot_mode0).
//   2'b01: Split dual 64-slot independent rings:
//            Ring A (slots 0..63)  -> PEC0
//            Ring B (slots 64..127)-> PEC1
//          Host nibble port services Ring A when host_lane_sel=0, Ring B when 1.
//   2'b10: Zero-Copy Hardware Bridge PEC0 -> PEC1 (128 slots):
//            PEC0 writes RX bytes directly into alloc slots; PEC1 pops the exact
//            same slots as TX bytes with ZERO host CPU intervention or byte copy.
//   2'b11: Bidirectional Zero-Copy Bridge:
//            Ring A (0..63):   PEC0 RX -> PEC1 TX
//            Ring B (64..127): PEC1 RX -> PEC0 TX
//
// Per-lane slot_mode (used in modes 00 and 01):
//   2'b00: DUPLEX   (host alloc -> PEC issue -> PEC complete in same slot -> host reclaim)
//   2'b01: TX_ONLY  (host alloc -> PEC issue immediately reclaims slot)
//   2'b10: RX_ONLY  (PEC complete allocates & writes slot -> host reclaim)
module wf_ring_fabric (
    input  wire       clk,
    input  wire       rst,
    input  wire [1:0] ring_mode,
    input  wire       host_lane_sel,
    input  wire [1:0] lane0_slot_mode,
    input  wire [1:0] lane1_slot_mode,

    // Synchronous 4-bit ready/valid host port (high nibble first)
    input  wire [3:0] host_tx_nibble,
    input  wire       host_tx_valid,
    output wire       host_tx_ready,
    output wire [3:0] host_rx_nibble,
    output wire       host_rx_valid,
    input  wire       host_rx_ready,

    // Direct 1-byte command-port push (for config-mode setup / tiny tests)
    input  wire       cfg_push_en,
    input  wire       cfg_push_lane,
    input  wire [7:0] cfg_push_byte,

    // PEC0 ring interface (zero-wait registered TX prefetch + 1-cycle RX commit)
    output wire [7:0] pec0_tx_data,
    output wire       pec0_tx_valid,
    input  wire       pec0_tx_pop,
    input  wire [7:0] pec0_rx_data,
    input  wire       pec0_rx_push,
    output wire       pec0_rx_ready,

    // PEC1 ring interface
    output wire [7:0] pec1_tx_data,
    output wire       pec1_tx_valid,
    input  wire       pec1_tx_pop,
    input  wire [7:0] pec1_rx_data,
    input  wire       pec1_rx_push,
    output wire       pec1_rx_ready,

    // Status counters for verification / host monitoring
    output wire [7:0] ring_a_occ,
    output wire [6:0] ring_b_occ
);
    // 4 physical banks x 32 bytes = 128 bytes total
    reg [7:0] bank0 [0:31];
    reg [7:0] bank1 [0:31];
    reg [7:0] bank2 [0:31];
    reg [7:0] bank3 [0:31];

    // Ring A pointers (8-bit: MSB = wrap phase; lower 7 bits = 0..127 in unified/bridge10,
    // or lower 6 bits = 0..63 in split/bidir-bridge modes)
    reg [7:0] a_alloc, a_issue, a_complete, a_reclaim;
    // Ring B pointers (7-bit: MSB = wrap phase; lower 6 bits = 0..63 -> physical slots 64..127)
    reg [6:0] b_alloc, b_issue, b_complete, b_reclaim;

    wire unified_128 = (ring_mode == 2'b00) || (ring_mode == 2'b10);
    wire bridge_0to1 = (ring_mode == 2'b10);
    wire bridge_bi   = (ring_mode == 2'b11);
    wire split_mode  = (ring_mode == 2'b01);

    // Helper: advance Ring A pointer (mod 128 when unified_128, else mod 64)
    function [7:0] adv_a;
        input [7:0] ptr;
        input       is_128;
        begin
            if (is_128)
                adv_a = ptr + 8'd1; // natural 8-bit wrap: [6:0] wraps at 128, [7] toggles
            else
                adv_a = {ptr[7], ptr[6] ^ (ptr[5:0] == 6'd63), (ptr[5:0] == 6'd63) ? 6'd0 : (ptr[5:0] + 6'd1)};
        end
    endfunction

    // Helper: advance Ring B pointer (always mod 64; bit 6 is phase)
    function [6:0] adv_b;
        input [6:0] ptr;
        begin
            adv_b = ptr + 7'd1;
        end
    endfunction

    // Full / empty comparisons
    wire a_full = unified_128
        ? ((a_alloc[7] != a_reclaim[7]) && (a_alloc[6:0] == a_reclaim[6:0]))
        : ((a_alloc[6] != a_reclaim[6]) && (a_alloc[5:0] == a_reclaim[5:0]));

    wire b_full = (b_alloc[6] != b_reclaim[6]) && (b_alloc[5:0] == b_reclaim[5:0]);

    wire a_tx_avail = unified_128 ? (a_issue != a_alloc)    : (a_issue[6:0] != a_alloc[6:0]);
    wire a_rx_avail = unified_128 ? (a_complete != a_reclaim): (a_complete[6:0] != a_reclaim[6:0]);
    wire b_tx_avail = (b_issue != b_alloc);
    wire b_rx_avail = (b_complete != b_reclaim);

    assign ring_a_occ = unified_128 ? (a_alloc - a_reclaim) : {1'b0, (a_alloc[6:0] - a_reclaim[6:0])};
    assign ring_b_occ = b_alloc - b_reclaim;

    // -------------------------------------------------------------------------
    // Host 4-bit Nibble Packing / Unpacking + 1-byte Write-Conflict Skid Buffer
    // -------------------------------------------------------------------------
    reg       host_tx_half;
    reg [3:0] host_tx_upper;
    reg       host_rx_half;

    // 1-byte skid absorbs any rare same-bank collision between host TX push and wire RX push
    reg       skid_valid;
    reg [6:0] skid_addr;
    reg [7:0] skid_data;

    wire host_on_b = split_mode && host_lane_sel;
    wire host_enabled = (ring_mode == 2'b00) || (ring_mode == 2'b01);

    wire a_non_bridge = (ring_mode == 2'b00) || split_mode;
    wire a_tx_only    = a_non_bridge && (lane0_slot_mode == 2'b01);
    wire a_rx_only    = a_non_bridge && (lane0_slot_mode == 2'b10);
    wire b_tx_only    = split_mode   && (lane1_slot_mode == 2'b01);
    wire b_rx_only    = split_mode   && (lane1_slot_mode == 2'b10);

    wire host_target_rxonly = host_on_b ? b_rx_only : a_rx_only;
    wire cfg_on_b           = split_mode && cfg_push_lane;
    wire cfg_target_rxonly  = cfg_on_b ? b_rx_only : a_rx_only;

    wire target_full = host_on_b ? b_full : a_full;
    // Host can always accept a nibble unless target ring is full, RX-only, OR skid buffer is already occupied
    // on the second nibble (guarantees zero bubbles for consecutive bytes).
    assign host_tx_ready = host_enabled && !host_target_rxonly && !target_full && !(host_tx_half && skid_valid);

    wire host_tx_fire   = host_tx_valid && host_tx_ready;
    wire host_tx_commit = host_tx_fire && host_tx_half;
    wire [7:0] host_tx_byte = {host_tx_upper, host_tx_nibble};

    wire host_rx_avail_sel = host_enabled && (host_on_b ? b_rx_avail : a_rx_avail);
    assign host_rx_valid = host_rx_avail_sel;
    wire host_rx_fire   = host_rx_valid && host_rx_ready;
    wire host_rx_pop    = host_rx_fire && host_rx_half;

    // -------------------------------------------------------------------------
    // Physical addresses for each active consumer/producer
    // Physical mapping: bank = {saddr[6], saddr[0]}, row = saddr[5:1]
    //   - Ring A (slots 0..63)  ONLY touches banks 0 & 1
    //   - Ring B (slots 64..127) ONLY touches banks 2 & 3
    //   -> PEC0 and PEC1 writes NEVER collide in split/bridge modes!
    //   -> Consecutive slots alternate even/odd banks in ALL modes!
    // -------------------------------------------------------------------------
    wire [6:0] a_alloc_phys    = unified_128 ? a_alloc[6:0]    : {1'b0, a_alloc[5:0]};
    wire [6:0] a_issue_phys    = unified_128 ? a_issue[6:0]    : {1'b0, a_issue[5:0]};
    wire [6:0] a_complete_phys = unified_128 ? a_complete[6:0] : {1'b0, a_complete[5:0]};
    wire [6:0] a_reclaim_phys  = unified_128 ? a_reclaim[6:0]  : {1'b0, a_reclaim[5:0]};

    wire [6:0] b_alloc_phys    = {1'b1, b_alloc[5:0]};
    wire [6:0] b_issue_phys    = {1'b1, b_issue[5:0]};
    wire [6:0] b_complete_phys = {1'b1, b_complete[5:0]};
    wire [6:0] b_reclaim_phys  = {1'b1, b_reclaim[5:0]};

    // Direct mux bank reads (explicit array indexing avoids Verilog-2005 function sensitivity bug!)
    wire [6:0] host_rx_addr = host_on_b ? b_reclaim_phys : a_reclaim_phys;
    wire [7:0] host_rx_raw  = ({host_rx_addr[6], host_rx_addr[0]} == 2'd0) ? bank0[host_rx_addr[5:1]] :
                              ({host_rx_addr[6], host_rx_addr[0]} == 2'd1) ? bank1[host_rx_addr[5:1]] :
                              ({host_rx_addr[6], host_rx_addr[0]} == 2'd2) ? bank2[host_rx_addr[5:1]] :
                                                                             bank3[host_rx_addr[5:1]];
    wire [7:0] host_rx_word = (skid_valid && (skid_addr == host_rx_addr)) ? skid_data : host_rx_raw;
    // Gate output nibble by host_rx_valid so uninitialized RAM slots never leak X onto uo_out[3:0] (GL-sim safe!)
    assign host_rx_nibble = host_rx_valid ? (host_rx_half ? host_rx_word[3:0] : host_rx_word[7:4]) : 4'd0;

    // -------------------------------------------------------------------------
    // PEC0 & PEC1 TX/RX Routing Across All 4 Ring Modes
    // -------------------------------------------------------------------------
    wire [6:0] pec0_tx_addr = bridge_bi ? b_issue_phys : a_issue_phys;
    wire [6:0] pec1_tx_addr = (bridge_0to1 || bridge_bi) ? a_issue_phys : b_issue_phys;

    wire [7:0] pec0_tx_raw  = ({pec0_tx_addr[6], pec0_tx_addr[0]} == 2'd0) ? bank0[pec0_tx_addr[5:1]] :
                              ({pec0_tx_addr[6], pec0_tx_addr[0]} == 2'd1) ? bank1[pec0_tx_addr[5:1]] :
                              ({pec0_tx_addr[6], pec0_tx_addr[0]} == 2'd2) ? bank2[pec0_tx_addr[5:1]] :
                                                                             bank3[pec0_tx_addr[5:1]];
    wire [7:0] pec1_tx_raw  = ({pec1_tx_addr[6], pec1_tx_addr[0]} == 2'd0) ? bank0[pec1_tx_addr[5:1]] :
                              ({pec1_tx_addr[6], pec1_tx_addr[0]} == 2'd1) ? bank1[pec1_tx_addr[5:1]] :
                              ({pec1_tx_addr[6], pec1_tx_addr[0]} == 2'd2) ? bank2[pec1_tx_addr[5:1]] :
                                                                             bank3[pec1_tx_addr[5:1]];

    assign pec0_tx_valid = bridge_0to1 ? 1'b0 : (bridge_bi ? b_tx_avail : a_tx_avail);
    assign pec1_tx_valid = (ring_mode == 2'b00) ? 1'b0 :
                           ((bridge_0to1 || bridge_bi) ? a_tx_avail : b_tx_avail);

    assign pec0_tx_data  = (skid_valid && (skid_addr == pec0_tx_addr)) ? skid_data : pec0_tx_raw;
    assign pec1_tx_data  = (skid_valid && (skid_addr == pec1_tx_addr)) ? skid_data : pec1_tx_raw;

    // RX ready signals for PEC0 and PEC1
    // In DUPLEX mode, PEC writes into `complete` ONLY when at least one issued slot is in-flight
    // (a_complete != a_issue), mathematically preventing complete from ever overtaking issue!
    // In RX_ONLY or Bridge mode, PEC allocates directly into `alloc` when !full.
    wire pec0_is_rxonly = (lane0_slot_mode == 2'b10) || bridge_0to1 || bridge_bi;
    wire pec1_is_rxonly = (lane1_slot_mode == 2'b10) || bridge_bi;

    wire a_inflight = unified_128 ? (a_issue != a_complete) : (a_issue[6:0] != a_complete[6:0]);
    wire b_inflight = (b_issue != b_complete);

    assign pec0_rx_ready = pec0_is_rxonly ? !a_full : a_inflight;
    assign pec1_rx_ready = (ring_mode == 2'b00 || bridge_0to1) ? 1'b0 :
                           (pec1_is_rxonly ? !b_full : b_inflight);

    // -------------------------------------------------------------------------
    // Multi-Bank Write Arbitration (4 Independent Banks!)
    // Priority per bank:
    //   1. PEC0 RX write
    //   2. PEC1 RX write
    //   3. Host / Config TX write (goes to skid buffer if its target bank is busy!)
    //   4. Skid drain (drains whenever its bank is free!)
    // -------------------------------------------------------------------------
    wire       w_pec0_en   = pec0_rx_push && pec0_rx_ready;
    wire [6:0] w_pec0_addr = pec0_is_rxonly ? a_alloc_phys : a_complete_phys;
    wire [7:0] w_pec0_data = pec0_rx_data;

    wire       w_pec1_en   = pec1_rx_push && pec1_rx_ready;
    wire [6:0] w_pec1_addr = pec1_is_rxonly ? b_alloc_phys : b_complete_phys;
    wire [7:0] w_pec1_data = pec1_rx_data;

    wire       w_host_en   = (host_tx_commit) || (cfg_push_en && host_enabled && !cfg_target_rxonly && !skid_valid && (cfg_on_b ? !b_full : !a_full));
    wire       w_host_on_b = cfg_push_en ? cfg_on_b : host_on_b;
    wire [6:0] w_host_addr = w_host_on_b ? b_alloc_phys : a_alloc_phys;
    wire [7:0] w_host_data = cfg_push_en ? cfg_push_byte : host_tx_byte;

    // Bank busy flags from PEC0/PEC1 writes (using bank = {addr[6], addr[0]})
    wire [1:0] pec0_bank = {w_pec0_addr[6], w_pec0_addr[0]};
    wire [1:0] pec1_bank = {w_pec1_addr[6], w_pec1_addr[0]};
    wire [1:0] host_bank = {w_host_addr[6], w_host_addr[0]};
    wire [1:0] skid_bank = {skid_addr[6],   skid_addr[0]};

    wire [3:0] bank_pec0_hit = w_pec0_en ? (4'b0001 << pec0_bank) : 4'b0000;
    wire [3:0] bank_pec1_hit = w_pec1_en ? (4'b0001 << pec1_bank) : 4'b0000;
    wire [3:0] bank_pec_busy = bank_pec0_hit | bank_pec1_hit;

    wire host_bank_busy = bank_pec_busy[host_bank];
    wire skid_bank_busy = bank_pec_busy[skid_bank] || (w_host_en && !host_bank_busy && (host_bank == skid_bank));

    wire host_direct_write = w_host_en && !host_bank_busy;
    wire host_to_skid      = w_host_en &&  host_bank_busy;
    wire skid_drain        = skid_valid && !skid_bank_busy;

    // Per-bank write mux (clean 4 independent 32x8 register arrays)
    always @(posedge clk) begin
        if (rst) begin
            a_alloc       <= 8'd0;
            a_issue       <= 8'd0;
            a_complete    <= 8'd0;
            a_reclaim     <= 8'd0;
            b_alloc       <= 7'd0;
            b_issue       <= 7'd0;
            b_complete    <= 7'd0;
            b_reclaim     <= 7'd0;
            host_tx_half  <= 1'b0;
            host_tx_upper <= 4'd0;
            host_rx_half  <= 1'b0;
            skid_valid    <= 1'b0;
            skid_addr     <= 7'd0;
            skid_data     <= 8'd0;
        end else begin
            // Host nibble state
            if (host_tx_fire) begin
                host_tx_half  <= !host_tx_half;
                if (!host_tx_half)
                    host_tx_upper <= host_tx_nibble;
            end
            if (host_rx_fire) begin
                host_rx_half <= !host_rx_half;
            end

            // Skid buffer lifecycle
            if (host_to_skid) begin
                skid_valid <= 1'b1;
                skid_addr  <= w_host_addr;
                skid_data  <= w_host_data;
            end else if (skid_drain) begin
                skid_valid <= 1'b0;
            end

            // Execute writes into the 4 banks (non-overlapping by construction!)
            if (skid_drain) begin
                case (skid_bank)
                    2'd0: bank0[skid_addr[5:1]] <= skid_data;
                    2'd1: bank1[skid_addr[5:1]] <= skid_data;
                    2'd2: bank2[skid_addr[5:1]] <= skid_data;
                    default: bank3[skid_addr[5:1]] <= skid_data;
                endcase
            end
            if (host_direct_write) begin
                case (host_bank)
                    2'd0: bank0[w_host_addr[5:1]] <= w_host_data;
                    2'd1: bank1[w_host_addr[5:1]] <= w_host_data;
                    2'd2: bank2[w_host_addr[5:1]] <= w_host_data;
                    default: bank3[w_host_addr[5:1]] <= w_host_data;
                endcase
            end
            if (w_pec1_en) begin
                case (pec1_bank)
                    2'd0: bank0[w_pec1_addr[5:1]] <= w_pec1_data;
                    2'd1: bank1[w_pec1_addr[5:1]] <= w_pec1_data;
                    2'd2: bank2[w_pec1_addr[5:1]] <= w_pec1_data;
                    default: bank3[w_pec1_addr[5:1]] <= w_pec1_data;
                endcase
            end
            if (w_pec0_en) begin
                case (pec0_bank)
                    2'd0: bank0[w_pec0_addr[5:1]] <= w_pec0_data;
                    2'd1: bank1[w_pec0_addr[5:1]] <= w_pec0_data;
                    2'd2: bank2[w_pec0_addr[5:1]] <= w_pec0_data;
                    default: bank3[w_pec0_addr[5:1]] <= w_pec0_data;
                endcase
            end

            // -----------------------------------------------------------------
            // Pointer Updates (Ring A) — keep all 4 pointers consistent in EVERY mode!
            // -----------------------------------------------------------------
            // a_alloc: host TX push (modes 00/01 on A) OR PEC0 RX push (RX_ONLY / Bridge)
            if ((w_host_en && !w_host_on_b) || (w_pec0_en && pec0_is_rxonly))
                a_alloc <= adv_a(a_alloc, unified_128);

            // a_issue: PEC0 TX pop (modes 00/01), PEC1 TX pop (bridge), OR lockstep in RX_ONLY
            if ((a_non_bridge && pec0_tx_pop && a_tx_avail) ||
                ((bridge_0to1 || bridge_bi) && pec1_tx_pop && a_tx_avail) ||
                (a_rx_only && w_pec0_en))
                a_issue <= adv_a(a_issue, unified_128);

            // a_complete: PEC0 RX push (non-bridge), TX_ONLY lockstep, or Bridge lockstep with PEC1 pop
            if ((a_non_bridge && w_pec0_en) ||
                (a_tx_only && pec0_tx_pop && a_tx_avail) ||
                ((bridge_0to1 || bridge_bi) && pec1_tx_pop && a_tx_avail))
                a_complete <= adv_a(a_complete, unified_128);

            // a_reclaim: Host RX pop, TX_ONLY lockstep on PEC0 pop, or Bridge reclaim on PEC1 pop
            if ((host_rx_pop && !host_on_b) ||
                (a_tx_only && pec0_tx_pop && a_tx_avail) ||
                ((bridge_0to1 || bridge_bi) && pec1_tx_pop && a_tx_avail))
                a_reclaim <= adv_a(a_reclaim, unified_128);

            // -----------------------------------------------------------------
            // Pointer Updates (Ring B: slots 64..127)
            // -----------------------------------------------------------------
            if ((w_host_en && w_host_on_b) || (w_pec1_en && pec1_is_rxonly))
                b_alloc <= adv_b(b_alloc);

            if ((split_mode && pec1_tx_pop && b_tx_avail) ||
                (bridge_bi && pec0_tx_pop && b_tx_avail) ||
                (b_rx_only && w_pec1_en))
                b_issue <= adv_b(b_issue);

            if ((split_mode && w_pec1_en) ||
                (b_tx_only && pec1_tx_pop && b_tx_avail) ||
                (bridge_bi && pec0_tx_pop && b_tx_avail))
                b_complete <= adv_b(b_complete);

            if ((host_rx_pop && host_on_b) ||
                (b_tx_only && pec1_tx_pop && b_tx_avail) ||
                (bridge_bi && pec0_tx_pop && b_tx_avail))
                b_reclaim <= adv_b(b_reclaim);
        end
    end

`ifdef FORMAL
    // Formal unbounded k-induction across ALL 12 legal (ring_mode, slot_mode) configurations
    // for BOTH Ring A (128B or 64B) and Ring B (64B), plus skid overwrite protection!
    reg f_past_valid;
    initial f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    // Static configuration contract: ring_mode and slot modes are legal (0..2) and stable between flushes
    always @(*) begin
        if (!f_past_valid)
            assume(rst);
        assume(lane0_slot_mode != 2'b11);
        assume(lane1_slot_mode != 2'b11);
        assume(!(cfg_push_en && host_tx_valid));
        // In non-host modes (bridges), host port is gated off
        if (!host_enabled) assume(!cfg_push_en);
    end

    always @(posedge clk) begin
        if (f_past_valid) begin
            assume($stable(ring_mode));
            assume($stable(lane0_slot_mode));
            assume($stable(lane1_slot_mode));
        end
    end

    // Ring A pointer distances (zero-extended 10-bit to prevent modular wrap aliasing in k-induction)
    wire [9:0] a_cap      = unified_128 ? 10'd128 : 10'd64;
    wire [9:0] d_tx_wait  = unified_128 ? {2'b00, (a_alloc    - a_issue)}    : {3'b000, (a_alloc[6:0]    - a_issue[6:0])};
    wire [9:0] d_inflight = unified_128 ? {2'b00, (a_issue    - a_complete)} : {3'b000, (a_issue[6:0]    - a_complete[6:0])};
    wire [9:0] d_rx_wait  = unified_128 ? {2'b00, (a_complete - a_reclaim)}  : {3'b000, (a_complete[6:0] - a_reclaim[6:0])};
    wire [9:0] d_total    = unified_128 ? {2'b00, (a_alloc    - a_reclaim)}  : {3'b000, (a_alloc[6:0]    - a_reclaim[6:0])};

    // Ring B pointer distances (always 64B)
    wire [8:0] fb_tx_wait  = {2'b00, (b_alloc    - b_issue)};
    wire [8:0] fb_inflight = {2'b00, (b_issue    - b_complete)};
    wire [8:0] fb_rx_wait  = {2'b00, (b_complete - b_reclaim)};
    wire [8:0] fb_total    = {2'b00, (b_alloc    - b_reclaim)};

    always @(*) begin
        if (f_past_valid || !rst) begin
            // Ring A invariants across ALL 12 mode combinations!
            assert(d_total <= a_cap);
            assert((d_tx_wait + d_inflight + d_rx_wait) == d_total);
            assert(a_full == (d_total == a_cap));
            if (a_tx_only) begin
                assert(d_inflight == 10'd0);
                assert(d_rx_wait  == 10'd0);
            end
            if (a_rx_only) begin
                assert(d_tx_wait  == 10'd0);
                assert(d_inflight == 10'd0);
            end

            // Ring B invariants across ALL 12 mode combinations!
            assert(fb_total <= 9'd64);
            assert((fb_tx_wait + fb_inflight + fb_rx_wait) == fb_total);
            assert(b_full == (fb_total == 9'd64));
            if (b_tx_only) begin
                assert(fb_inflight == 9'd0);
                assert(fb_rx_wait  == 9'd0);
            end
            if (b_rx_only) begin
                assert(fb_tx_wait  == 9'd0);
                assert(fb_inflight == 9'd0);
            end

            // Never push to full ring or overwrite an occupied skid slot!
            assert(!(host_tx_commit && target_full));
            assert(!(host_to_skid && skid_valid));
        end
    end
`endif
endmodule
