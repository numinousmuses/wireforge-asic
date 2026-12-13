// SPDX-License-Identifier: Apache-2.0
// WireForge 128-Byte 4-Bank Zero-Copy Ownership-Transfer Ring Fabric
//
// Physically partitioned into 4 banks of 32 bytes (bank = {slot[6], slot[0]}, row = slot[5:1])
// with First-Word Fall-Through (FWFT) registered head prefetches (a_issue_q, b_issue_q,
// a_reclaim_q, b_reclaim_q) to completely decouple the 128-byte storage arrays from BOTH
// the PEC execution critical paths and the chip output pins (uo_out[3:0]), while preserving
// zero-wait 1-cycle ownership transfer and a 1-byte write-conflict skid buffer.
//
// Operating Modes (ring_mode):
//   2'b00: Unified 128-slot ring owned by PEC0 (DUPLEX, TX_ONLY, or RX_ONLY)
//   2'b01: Split dual 64-slot independent rings:
//            Ring A (slots 0..63)   -> PEC0 (banks 0 & 1)
//            Ring B (slots 64..127) -> PEC1 (banks 2 & 3)
//          Host nibble port services Ring A when host_lane_sel=0, Ring B when 1.
//   2'b10: Zero-Copy Hardware Bridge PEC0 -> PEC1 (128 slots)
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
    output wire       pec0_rx_almost_full,

    // PEC1 ring interface
    output wire [7:0] pec1_tx_data,
    output wire       pec1_tx_valid,
    input  wire       pec1_tx_pop,
    input  wire [7:0] pec1_rx_data,
    input  wire       pec1_rx_push,
    output wire       pec1_rx_ready,
    output wire       pec1_rx_almost_full,

    // Status counters for verification / host monitoring
    output wire [7:0] ring_a_occ,
    output wire [6:0] ring_b_occ
);
    // 4 physical single-write-port banks x 32 bytes = 128 bytes total
    reg [7:0] bank0 [0:31];
    reg [7:0] bank1 [0:31];
    reg [7:0] bank2 [0:31];
    reg [7:0] bank3 [0:31];

    // Ring A pointers (8-bit: MSB = wrap phase; lower 7 bits = 0..127 in unified/bridge10,
    // or lower 6 bits = 0..63 in split/bidir-bridge modes)
    reg [7:0] a_alloc, a_issue, a_complete, a_reclaim;
    // Ring B pointers (7-bit: MSB = wrap phase; lower 6 bits = 0..63 -> physical slots 64..127)
    reg [6:0] b_alloc, b_issue, b_complete, b_reclaim;

    // FWFT registered head prefetches + registered TX-available flags
    // (cuts BOTH bank muxes AND pointer comparators off PEC & uo_out paths!)
    reg [7:0] a_issue_q;
    reg [7:0] b_issue_q;
    reg [7:0] a_reclaim_q;
    reg [7:0] b_reclaim_q;
    reg       a_tx_avail_q;
    reg       b_tx_avail_q;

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
                adv_a = ptr + 8'd1;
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

    wire a_tx_avail = unified_128 ? (a_issue != a_alloc)     : (a_issue[6:0] != a_alloc[6:0]);
    wire a_rx_avail = unified_128 ? (a_complete != a_reclaim) : (a_complete[6:0] != a_reclaim[6:0]);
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

    wire host_on_b    = split_mode && host_lane_sel;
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
    assign host_tx_ready = host_enabled && !host_target_rxonly && !target_full && !(host_tx_half && skid_valid);

    wire host_tx_fire   = host_tx_valid && host_tx_ready;
    wire host_tx_commit = host_tx_fire && host_tx_half;
    wire [7:0] host_tx_byte = {host_tx_upper, host_tx_nibble};

    wire host_rx_avail_sel = host_enabled && (host_on_b ? b_rx_avail : a_rx_avail);
    assign host_rx_valid = host_rx_avail_sel;
    wire host_rx_fire   = host_rx_valid && host_rx_ready;
    wire host_rx_pop    = host_rx_fire && host_rx_half;

    // -------------------------------------------------------------------------
    // Physical addresses (bank = {saddr[6], saddr[0]}, row = saddr[5:1])
    //   - Ring A (slots 0..63 in split/bidir, 0..127 in unified/bridge10)
    //   - Ring B (slots 64..127 -> ALWAYS banks 2 & 3 only!)
    // -------------------------------------------------------------------------
    wire [6:0] a_alloc_phys    = unified_128 ? a_alloc[6:0]    : {1'b0, a_alloc[5:0]};
    wire [6:0] a_issue_phys    = unified_128 ? a_issue[6:0]    : {1'b0, a_issue[5:0]};
    wire [6:0] a_complete_phys = unified_128 ? a_complete[6:0] : {1'b0, a_complete[5:0]};
    wire [6:0] a_reclaim_phys  = unified_128 ? a_reclaim[6:0]  : {1'b0, a_reclaim[5:0]};

    wire [6:0] b_alloc_phys    = {1'b1, b_alloc[5:0]};
    wire [6:0] b_issue_phys    = {1'b1, b_issue[5:0]};
    wire [6:0] b_complete_phys = {1'b1, b_complete[5:0]};
    wire [6:0] b_reclaim_phys  = {1'b1, b_reclaim[5:0]};

    // Pre-computed +1 physical addresses (zero dependency on pec*_tx_pop / host_rx_pop!)
    wire [7:0] a_issue_p1      = adv_a(a_issue, unified_128);
    wire [7:0] a_reclaim_p1    = adv_a(a_reclaim, unified_128);
    wire [6:0] a_issue_p1_phys   = unified_128 ? a_issue_p1[6:0]   : {1'b0, a_issue_p1[5:0]};
    wire [6:0] a_reclaim_p1_phys = unified_128 ? a_reclaim_p1[6:0] : {1'b0, a_reclaim_p1[5:0]};

    wire [6:0] b_issue_p1      = adv_b(b_issue);
    wire [6:0] b_reclaim_p1    = adv_b(b_reclaim);
    wire [6:0] b_issue_p1_phys   = {1'b1, b_issue_p1[5:0]};
    wire [6:0] b_reclaim_p1_phys = {1'b1, b_reclaim_p1[5:0]};

    // Registered FWFT outputs (0.5 ns to uo_out[3:0] and wf_pec OSR!)
    wire [7:0] host_rx_word = host_on_b ? b_reclaim_q : a_reclaim_q;
    assign host_rx_nibble = host_rx_valid ? (host_rx_half ? host_rx_word[3:0] : host_rx_word[7:4]) : 4'd0;

    assign pec0_tx_valid = bridge_0to1 ? 1'b0 : (bridge_bi ? b_tx_avail_q : a_tx_avail_q);
    assign pec1_tx_valid = (ring_mode == 2'b00) ? 1'b0 :
                           ((bridge_0to1 || bridge_bi) ? a_tx_avail_q : b_tx_avail_q);

    assign pec0_tx_data  = bridge_bi ? b_issue_q : a_issue_q;
    assign pec1_tx_data  = (bridge_0to1 || bridge_bi) ? a_issue_q : b_issue_q;

    // Local bank reads for +1 prefetch refill ONLY
    wire [7:0] a_issue_p1_bank =
        ({a_issue_p1_phys[6], a_issue_p1_phys[0]} == 2'd0) ? bank0[a_issue_p1_phys[5:1]] :
        ({a_issue_p1_phys[6], a_issue_p1_phys[0]} == 2'd1) ? bank1[a_issue_p1_phys[5:1]] :
        ({a_issue_p1_phys[6], a_issue_p1_phys[0]} == 2'd2) ? bank2[a_issue_p1_phys[5:1]] :
                                                             bank3[a_issue_p1_phys[5:1]];

    wire [7:0] a_reclaim_p1_bank =
        ({a_reclaim_p1_phys[6], a_reclaim_p1_phys[0]} == 2'd0) ? bank0[a_reclaim_p1_phys[5:1]] :
        ({a_reclaim_p1_phys[6], a_reclaim_p1_phys[0]} == 2'd1) ? bank1[a_reclaim_p1_phys[5:1]] :
        ({a_reclaim_p1_phys[6], a_reclaim_p1_phys[0]} == 2'd2) ? bank2[a_reclaim_p1_phys[5:1]] :
                                                                 bank3[a_reclaim_p1_phys[5:1]];

    // Ring B only ever accesses banks 2 & 3 (halves Ring B read mux area & wire congestion!)
    wire [7:0] b_issue_p1_bank   = b_issue_p1_phys[0]   ? bank3[b_issue_p1_phys[5:1]]   : bank2[b_issue_p1_phys[5:1]];
    wire [7:0] b_reclaim_p1_bank = b_reclaim_p1_phys[0] ? bank3[b_reclaim_p1_phys[5:1]] : bank2[b_reclaim_p1_phys[5:1]];

    // RX ready signals for PEC0 and PEC1
    wire pec0_is_rxonly = (lane0_slot_mode == 2'b10) || bridge_0to1 || bridge_bi;
    wire pec1_is_rxonly = (lane1_slot_mode == 2'b10) || bridge_bi;

    wire a_inflight = unified_128 ? (a_issue != a_complete) : (a_issue[6:0] != a_complete[6:0]);
    wire b_inflight = (b_issue != b_complete);

    assign pec0_rx_ready = pec0_is_rxonly ? !a_full : a_inflight;
    assign pec1_rx_ready = (ring_mode == 2'b00 || bridge_0to1) ? 1'b0 :
                           (pec1_is_rxonly ? !b_full : b_inflight);

    // Almost-full lookahead (exactly 1 RX slot remaining) so PEC's registered
    // ring_rx_push streams at full 1 byte/clock back-to-back without false overruns!
    wire [7:0] a_alloc_p1    = adv_a(a_alloc, unified_128);
    wire [7:0] a_complete_p1 = adv_a(a_complete, unified_128);
    wire [6:0] b_alloc_p1    = adv_b(b_alloc);
    wire [6:0] b_complete_p1 = adv_b(b_complete);

    wire a_almost_full = unified_128
        ? ((a_alloc_p1[7] != a_reclaim[7]) && (a_alloc_p1[6:0] == a_reclaim[6:0]))
        : ((a_alloc_p1[6] != a_reclaim[6]) && (a_alloc_p1[5:0] == a_reclaim[5:0]));
    wire b_almost_full = (b_alloc_p1[6] != b_reclaim[6]) && (b_alloc_p1[5:0] == b_reclaim[5:0]);
    wire a_one_inflight = unified_128 ? (a_complete_p1 == a_issue) : (a_complete_p1[6:0] == a_issue[6:0]);
    wire b_one_inflight = (b_complete_p1 == b_issue);

    assign pec0_rx_almost_full = pec0_is_rxonly ? a_almost_full : a_one_inflight;
    assign pec1_rx_almost_full = (ring_mode == 2'b00 || bridge_0to1) ? 1'b1 :
                                 (pec1_is_rxonly ? b_almost_full : b_one_inflight);

    // -------------------------------------------------------------------------
    // Multi-Bank Write Arbitration (4 Independent Single-Write-Port Banks!)
    // Priority per bank:
    //   1. PEC0 RX write
    //   2. PEC1 RX write (banks 2 & 3 only)
    //   3. Host / Config TX write (goes to skid buffer if its target bank is busy)
    //   4. Skid drain (drains whenever its bank is free)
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

    wire [1:0] pec0_bank = {w_pec0_addr[6], w_pec0_addr[0]};
    wire [1:0] pec1_bank = {1'b1,           w_pec1_addr[0]}; // Ring B is always bank 2 or 3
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

    // Clean single-port per-bank write muxes (isolates rst fanout to 4 gates, NOT 1,024 bank FFs!)
    reg       b0_we, b1_we, b2_we, b3_we;
    reg [4:0] b0_row, b1_row, b2_row, b3_row;
    reg [7:0] b0_wdata, b1_wdata, b2_wdata, b3_wdata;

    always @(*) begin
        // Bank 0 (PEC0, host, skid)
        b0_we    = 1'b0;
        b0_row   = 5'd0;
        b0_wdata = 8'd0;
        if (!rst) begin
            if (w_pec0_en && (pec0_bank == 2'd0)) begin
                b0_we = 1'b1; b0_row = w_pec0_addr[5:1]; b0_wdata = w_pec0_data;
            end else if (host_direct_write && (host_bank == 2'd0)) begin
                b0_we = 1'b1; b0_row = w_host_addr[5:1]; b0_wdata = w_host_data;
            end else if (skid_drain && (skid_bank == 2'd0)) begin
                b0_we = 1'b1; b0_row = skid_addr[5:1];   b0_wdata = skid_data;
            end
        end

        // Bank 1 (PEC0, host, skid)
        b1_we    = 1'b0;
        b1_row   = 5'd0;
        b1_wdata = 8'd0;
        if (!rst) begin
            if (w_pec0_en && (pec0_bank == 2'd1)) begin
                b1_we = 1'b1; b1_row = w_pec0_addr[5:1]; b1_wdata = w_pec0_data;
            end else if (host_direct_write && (host_bank == 2'd1)) begin
                b1_we = 1'b1; b1_row = w_host_addr[5:1]; b1_wdata = w_host_data;
            end else if (skid_drain && (skid_bank == 2'd1)) begin
                b1_we = 1'b1; b1_row = skid_addr[5:1];   b1_wdata = skid_data;
            end
        end

        // Bank 2 (PEC0, PEC1, host, skid)
        b2_we    = 1'b0;
        b2_row   = 5'd0;
        b2_wdata = 8'd0;
        if (!rst) begin
            if (w_pec0_en && (pec0_bank == 2'd2)) begin
                b2_we = 1'b1; b2_row = w_pec0_addr[5:1]; b2_wdata = w_pec0_data;
            end else if (w_pec1_en && (pec1_bank == 2'd2)) begin
                b2_we = 1'b1; b2_row = w_pec1_addr[5:1]; b2_wdata = w_pec1_data;
            end else if (host_direct_write && (host_bank == 2'd2)) begin
                b2_we = 1'b1; b2_row = w_host_addr[5:1]; b2_wdata = w_host_data;
            end else if (skid_drain && (skid_bank == 2'd2)) begin
                b2_we = 1'b1; b2_row = skid_addr[5:1];   b2_wdata = skid_data;
            end
        end

        // Bank 3 (PEC0, PEC1, host, skid)
        b3_we    = 1'b0;
        b3_row   = 5'd0;
        b3_wdata = 8'd0;
        if (!rst) begin
            if (w_pec0_en && (pec0_bank == 2'd3)) begin
                b3_we = 1'b1; b3_row = w_pec0_addr[5:1]; b3_wdata = w_pec0_data;
            end else if (w_pec1_en && (pec1_bank == 2'd3)) begin
                b3_we = 1'b1; b3_row = w_pec1_addr[5:1]; b3_wdata = w_pec1_data;
            end else if (host_direct_write && (host_bank == 2'd3)) begin
                b3_we = 1'b1; b3_row = w_host_addr[5:1]; b3_wdata = w_host_data;
            end else if (skid_drain && (skid_bank == 2'd3)) begin
                b3_we = 1'b1; b3_row = skid_addr[5:1];   b3_wdata = skid_data;
            end
        end
    end

    // Pointer advance enables
    wire a_alloc_adv    = (w_host_en && !w_host_on_b) || (w_pec0_en && pec0_is_rxonly);
    wire a_issue_adv    = (a_non_bridge && pec0_tx_pop && a_tx_avail) ||
                          ((bridge_0to1 || bridge_bi) && pec1_tx_pop && a_tx_avail) ||
                          (a_rx_only && w_pec0_en);
    wire a_complete_adv = (a_non_bridge && w_pec0_en) ||
                          (a_tx_only && pec0_tx_pop && a_tx_avail) ||
                          ((bridge_0to1 || bridge_bi) && pec1_tx_pop && a_tx_avail);
    wire a_reclaim_adv  = (host_rx_pop && !host_on_b) ||
                          (a_tx_only && pec0_tx_pop && a_tx_avail) ||
                          ((bridge_0to1 || bridge_bi) && pec1_tx_pop && a_tx_avail);

    wire b_alloc_adv    = (w_host_en && w_host_on_b) || (w_pec1_en && pec1_is_rxonly);
    wire b_issue_adv    = (split_mode && pec1_tx_pop && b_tx_avail) ||
                          (bridge_bi && pec0_tx_pop && b_tx_avail) ||
                          (b_rx_only && w_pec1_en);
    wire b_complete_adv = (split_mode && w_pec1_en) ||
                          (b_tx_only && pec1_tx_pop && b_tx_avail) ||
                          (bridge_bi && pec0_tx_pop && b_tx_avail);
    wire b_reclaim_adv  = (host_rx_pop && host_on_b) ||
                          (b_tx_only && pec1_tx_pop && b_tx_avail) ||
                          (bridge_bi && pec0_tx_pop && b_tx_avail);

    // Pre-compute stay vs advance FWFT bypass candidates in parallel so pec*_tx_pop /
    // host_rx_pop only drive a single final 2:1 mux at the FF D pins!
    wire [7:0] a_issue_stay_val =
        (w_pec0_en && (w_pec0_addr == a_issue_phys)) ? w_pec0_data :
        (w_host_en && !w_host_on_b && (w_host_addr == a_issue_phys)) ? w_host_data :
        a_issue_q;
    wire [7:0] a_issue_adv_val =
        (w_pec0_en && (w_pec0_addr == a_issue_p1_phys)) ? w_pec0_data :
        (w_host_en && !w_host_on_b && (w_host_addr == a_issue_p1_phys)) ? w_host_data :
        (skid_valid && (skid_addr == a_issue_p1_phys)) ? skid_data :
        a_issue_p1_bank;

    wire [7:0] a_reclaim_stay_val =
        (w_pec0_en && (w_pec0_addr == a_reclaim_phys)) ? w_pec0_data :
        (w_host_en && !w_host_on_b && (w_host_addr == a_reclaim_phys)) ? w_host_data :
        a_reclaim_q;
    wire [7:0] a_reclaim_adv_val =
        (w_pec0_en && (w_pec0_addr == a_reclaim_p1_phys)) ? w_pec0_data :
        (w_host_en && !w_host_on_b && (w_host_addr == a_reclaim_p1_phys)) ? w_host_data :
        (skid_valid && (skid_addr == a_reclaim_p1_phys)) ? skid_data :
        a_reclaim_p1_bank;

    wire [7:0] b_issue_stay_val =
        (w_pec1_en && (w_pec1_addr == b_issue_phys)) ? w_pec1_data :
        (w_host_en && w_host_on_b && (w_host_addr == b_issue_phys)) ? w_host_data :
        b_issue_q;
    wire [7:0] b_issue_adv_val =
        (w_pec1_en && (w_pec1_addr == b_issue_p1_phys)) ? w_pec1_data :
        (w_host_en && w_host_on_b && (w_host_addr == b_issue_p1_phys)) ? w_host_data :
        (skid_valid && (skid_addr == b_issue_p1_phys)) ? skid_data :
        b_issue_p1_bank;

    wire [7:0] b_reclaim_stay_val =
        (w_pec1_en && (w_pec1_addr == b_reclaim_phys)) ? w_pec1_data :
        (w_host_en && w_host_on_b && (w_host_addr == b_reclaim_phys)) ? w_host_data :
        b_reclaim_q;
    wire [7:0] b_reclaim_adv_val =
        (w_pec1_en && (w_pec1_addr == b_reclaim_p1_phys)) ? w_pec1_data :
        (w_host_en && w_host_on_b && (w_host_addr == b_reclaim_p1_phys)) ? w_host_data :
        (skid_valid && (skid_addr == b_reclaim_p1_phys)) ? skid_data :
        b_reclaim_p1_bank;

    // Pre-computed next-cycle TX-available flags (a_issue_adv/b_issue_adv drive only 1 final 2:1 mux!)
    wire [7:0] a_alloc_next = a_alloc_adv ? a_alloc_p1 : a_alloc;
    wire [6:0] b_alloc_next = b_alloc_adv ? b_alloc_p1 : b_alloc;
    wire a_tx_avail_stay = unified_128 ? (a_issue    != a_alloc_next) : (a_issue[6:0]    != a_alloc_next[6:0]);
    wire a_tx_avail_adv  = unified_128 ? (a_issue_p1 != a_alloc_next) : (a_issue_p1[6:0] != a_alloc_next[6:0]);
    wire b_tx_avail_stay = (b_issue    != b_alloc_next);
    wire b_tx_avail_adv  = (b_issue_p1 != b_alloc_next);

    // Dedicated bank storage block (no rst fanout into 1,024 bank FFs!)
    always @(posedge clk) begin
        if (b0_we) bank0[b0_row] <= b0_wdata;
        if (b1_we) bank1[b1_row] <= b1_wdata;
        if (b2_we) bank2[b2_row] <= b2_wdata;
        if (b3_we) bank3[b3_row] <= b3_wdata;
    end

    // Control pointers, skid buffer, and FWFT head prefetch registers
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
            a_issue_q     <= 8'd0;
            b_issue_q     <= 8'd0;
            a_reclaim_q   <= 8'd0;
            b_reclaim_q   <= 8'd0;
            a_tx_avail_q  <= 1'b0;
            b_tx_avail_q  <= 1'b0;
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

            // Skid buffer lifecycle (newer PEC RX write to same slot supersedes stale skid entry)
            if (host_to_skid) begin
                skid_valid <= 1'b1;
                skid_addr  <= w_host_addr;
                skid_data  <= w_host_data;
            end else if (skid_drain ||
                         (skid_valid && w_pec0_en && (w_pec0_addr == skid_addr)) ||
                         (skid_valid && w_pec1_en && (w_pec1_addr == skid_addr))) begin
                skid_valid <= 1'b0;
            end

            // FWFT head prefetch & TX-available flag updates (1-level 2:1 select from stay/adv!)
            a_issue_q    <= a_issue_adv   ? a_issue_adv_val   : a_issue_stay_val;
            a_reclaim_q  <= a_reclaim_adv ? a_reclaim_adv_val : a_reclaim_stay_val;
            b_issue_q    <= b_issue_adv   ? b_issue_adv_val   : b_issue_stay_val;
            b_reclaim_q  <= b_reclaim_adv ? b_reclaim_adv_val : b_reclaim_stay_val;
            a_tx_avail_q <= a_issue_adv   ? a_tx_avail_adv    : a_tx_avail_stay;
            b_tx_avail_q <= b_issue_adv   ? b_tx_avail_adv    : b_tx_avail_stay;

            // Pointer updates (Ring A & Ring B)
            if (a_alloc_adv)    a_alloc    <= adv_a(a_alloc, unified_128);
            if (a_issue_adv)    a_issue    <= a_issue_p1;
            if (a_complete_adv) a_complete <= adv_a(a_complete, unified_128);
            if (a_reclaim_adv)  a_reclaim  <= a_reclaim_p1;

            if (b_alloc_adv)    b_alloc    <= adv_b(b_alloc);
            if (b_issue_adv)    b_issue    <= b_issue_p1;
            if (b_complete_adv) b_complete <= adv_b(b_complete);
            if (b_reclaim_adv)  b_reclaim  <= b_reclaim_p1;
        end
    end

`ifdef FORMAL
    // Formal unbounded k-induction across ALL 12 legal (ring_mode, slot_mode) configurations
    // for BOTH Ring A (128B or 64B) and Ring B (64B), plus skid overwrite protection AND
    // full byte-level FWFT data-integrity proof via an arbitrary tracked slot (anyconst)!
    reg f_past_valid;
    initial f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    always @(*) begin
        if (!f_past_valid)
            assume(rst);
        assume(lane0_slot_mode != 2'b11);
        assume(lane1_slot_mode != 2'b11);
        assume(!(cfg_push_en && host_tx_valid));
        if (!host_enabled) assume(!cfg_push_en);
    end

    always @(posedge clk) begin
        if (f_past_valid) begin
            assume($stable(ring_mode));
            assume($stable(lane0_slot_mode));
            assume($stable(lane1_slot_mode));
        end
    end

    wire [9:0] a_cap      = unified_128 ? 10'd128 : 10'd64;
    wire [9:0] d_tx_wait  = unified_128 ? {2'b00, (a_alloc    - a_issue)}    : {3'b000, (a_alloc[6:0]    - a_issue[6:0])};
    wire [9:0] d_inflight = unified_128 ? {2'b00, (a_issue    - a_complete)} : {3'b000, (a_issue[6:0]    - a_complete[6:0])};
    wire [9:0] d_rx_wait  = unified_128 ? {2'b00, (a_complete - a_reclaim)}  : {3'b000, (a_complete[6:0] - a_reclaim[6:0])};
    wire [9:0] d_total    = unified_128 ? {2'b00, (a_alloc    - a_reclaim)}  : {3'b000, (a_alloc[6:0]    - a_reclaim[6:0])};

    wire [8:0] fb_tx_wait  = {2'b00, (b_alloc    - b_issue)};
    wire [8:0] fb_inflight = {2'b00, (b_issue    - b_complete)};
    wire [8:0] fb_rx_wait  = {2'b00, (b_complete - b_reclaim)};
    wire [8:0] fb_total    = {2'b00, (b_alloc    - b_reclaim)};

    // Single-slot anyconst byte-integrity & FWFT equivalence proof!
    // Because f_track_addr is universally quantified (anyconst over 0..127),
    // proving byte preservation + FWFT head equality at f_track_addr proves it
    // for ALL 128 physical slots without bit-blasting 5x1024-bit muxes in SMT!
    (* anyconst *) wire [6:0] f_track_addr;
    wire [7:0] f_track_bank_val =
        ({f_track_addr[6], f_track_addr[0]} == 2'd0) ? bank0[f_track_addr[5:1]] :
        ({f_track_addr[6], f_track_addr[0]} == 2'd1) ? bank1[f_track_addr[5:1]] :
        ({f_track_addr[6], f_track_addr[0]} == 2'd2) ? bank2[f_track_addr[5:1]] :
                                                       bank3[f_track_addr[5:1]];
    wire [7:0] f_track_mem = (skid_valid && (skid_addr == f_track_addr)) ? skid_data : f_track_bank_val;

    reg        f_track_valid;
    reg [7:0]  f_track_data;
    always @(posedge clk) begin
        if (rst) begin
            f_track_valid <= 1'b0;
            f_track_data  <= 8'd0;
        end else begin
            if (w_pec0_en && (w_pec0_addr == f_track_addr)) begin
                f_track_valid <= 1'b1;
                f_track_data  <= w_pec0_data;
            end else if (w_pec1_en && (w_pec1_addr == f_track_addr)) begin
                f_track_valid <= 1'b1;
                f_track_data  <= w_pec1_data;
            end else if (w_host_en && (w_host_addr == f_track_addr)) begin
                f_track_valid <= 1'b1;
                f_track_data  <= w_host_data;
            end
        end
    end

    always @(*) begin
        if (!rst) begin
            // Ring A pointer invariants across ALL 12 mode combinations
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

            // Ring B pointer invariants across ALL 12 mode combinations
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

            // Never push to full ring or overwrite an occupied skid slot
            assert(!(host_tx_commit && target_full));
            assert(!(host_to_skid && skid_valid));

            // Prove registered TX-available flags are 100% cycle-exact with pointer inequality
            assert(a_tx_avail_q == a_tx_avail);
            assert(b_tx_avail_q == b_tx_avail);

            // Prove almost_full guarantees >=2 free/inflight RX slots whenever ready && !almost_full
            if (pec0_rx_ready && !pec0_rx_almost_full) begin
                if (pec0_is_rxonly)
                    assert((d_total + 10'd2) <= a_cap);
                else
                    assert(d_inflight >= 10'd2);
            end
            if (pec1_rx_ready && !pec1_rx_almost_full) begin
                if (pec1_is_rxonly)
                    assert((fb_total + 9'd2) <= 9'd64);
                else
                    assert(fb_inflight >= 9'd2);
            end

            // In unified 128B modes (00 and 10), Ring B is inactive and remains quiescent at 0
            if (unified_128) begin
                assert(b_alloc == 7'd0 && b_issue == 7'd0 && b_complete == 7'd0 && b_reclaim == 7'd0);
            end

            // Prove arbitrary byte written into f_track_addr is preserved bit-for-bit across
            // bank arbitration, skid buffering, AND all 4 FWFT head prefetch registers!
            if (f_track_valid) begin
                assert(f_track_mem == f_track_data);
                if (a_tx_avail && (a_issue_phys   == f_track_addr)) assert(a_issue_q   == f_track_data);
                if (a_rx_avail && (a_reclaim_phys == f_track_addr)) assert(a_reclaim_q == f_track_data);
                if (!unified_128 && b_tx_avail && (b_issue_phys   == f_track_addr)) assert(b_issue_q   == f_track_data);
                if (!unified_128 && b_rx_avail && (b_reclaim_phys == f_track_addr)) assert(b_reclaim_q == f_track_data);
            end
        end
    end
`endif
endmodule
