// SPDX-License-Identifier: Apache-2.0
// WireForge 4-bit Nibble Command Loader
// Loads a 32-bit command in 9 clock cycles (8 nibbles MSB-first + 1 commit),
// 11.4x faster than a 1-bit serial command port.
//
// Supports two host timing modes:
//   slow_host_mode = 0 (default): 1-cycle-per-nibble synchronous fast host (9 clocks/cmd)
//   slow_host_mode = 1:           2-FF synchronized rising-edge strobe & commit for slow/async
//                                 hosts (e.g. RP2350 demo board while WireForge runs at 60+ MHz).
module wf_cfg_port (
    input  wire        clk,
    input  wire        rst,
    input  wire        cfg_mode,
    input  wire        slow_host_mode,
    input  wire [3:0]  nibble_in,
    input  wire        strobe,
    input  wire        commit,
    output wire        cmd_valid,
    output wire [2:0]  cmd_op,
    output wire [6:0]  cmd_addr,
    output wire [21:0] cmd_data
);
    reg [31:0] shift_reg;
    reg [3:0]  nib_cnt;
    reg        commit_q;

    // 2-FF synchronizers + edge detectors for slow/async host mode
    (* async_reg = "true" *) reg strobe_meta;
    reg strobe_sync;
    reg strobe_prev;
    (* async_reg = "true" *) reg commit_meta;
    reg commit_sync;
    reg commit_prev;

    wire strobe_rise_slow = strobe_sync && !strobe_prev;
    wire commit_rise_slow = commit_sync && !commit_prev;
    wire commit_rise_fast = commit && !commit_q;

    wire strobe_eff = slow_host_mode ? strobe_rise_slow : strobe;
    wire commit_eff = slow_host_mode ? commit_rise_slow : commit_rise_fast;

    assign cmd_valid = !rst && cfg_mode && commit_eff && !strobe_eff && (nib_cnt == 4'd8);
    assign cmd_op    = shift_reg[31:29];
    assign cmd_addr  = shift_reg[28:22];
    assign cmd_data  = shift_reg[21:0];

    always @(posedge clk) begin
        if (rst) begin
            shift_reg   <= 32'd0;
            nib_cnt     <= 4'd0;
            commit_q    <= 1'b0;
            strobe_meta <= 1'b0;
            strobe_sync <= 1'b0;
            strobe_prev <= 1'b0;
            commit_meta <= 1'b0;
            commit_sync <= 1'b0;
            commit_prev <= 1'b0;
        end else begin
            strobe_meta <= cfg_mode && strobe;
            strobe_sync <= strobe_meta;
            strobe_prev <= strobe_sync;

            commit_meta <= cfg_mode && commit;
            commit_sync <= commit_meta;
            commit_prev <= commit_sync;

            commit_q <= cfg_mode && commit;

            if (!cfg_mode) begin
                nib_cnt  <= 4'd0;
                commit_q <= 1'b0;
            end else if (commit_eff) begin
                nib_cnt <= 4'd0;
            end else if (strobe_eff) begin
                shift_reg <= {shift_reg[27:0], nibble_in};
                if (nib_cnt < 4'd9)
                    nib_cnt <= nib_cnt + 4'd1;
            end
        end
    end
endmodule
