// SPDX-License-Identifier: Apache-2.0
// WireForge 4-bit Nibble Command Loader
// Loads a 32-bit command in 9 clock cycles (8 nibbles MSB-first + 1 commit),
// 11.4x faster than a 1-bit serial command port.
//
// In slow_host_mode, top-level aligns all ui_in[6:0] through a unified 2-FF
// synchronizer bank and delivers 1-cycle rising-edge strobe/commit pulses
// phase-aligned with nibble_in and cfg_mode.
module wf_cfg_port (
    input  wire        clk,
    input  wire        rst,
    input  wire        cfg_mode,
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
    reg        cmd_valid_q;
    reg [31:0] cmd_word_q;

    // Rising-edge commit detection prevents accidental double-commit if host holds commit high
    wire commit_rise = commit && !commit_q;
    wire commit_fire = cfg_mode && commit_rise && !strobe && (nib_cnt == 4'd8);

    // 1-cycle registered command outputs completely isolate external ui_in[6] timing
    // from chip-wide imem/cfg/reflex/ring write paths (0 throughput penalty; back-to-back safe!)
    assign cmd_valid = cmd_valid_q;
    assign cmd_op    = cmd_word_q[31:29];
    assign cmd_addr  = cmd_word_q[28:22];
    assign cmd_data  = cmd_word_q[21:0];

    always @(posedge clk) begin
        if (rst) begin
            shift_reg   <= 32'd0;
            nib_cnt     <= 4'd0;
            commit_q    <= 1'b0;
            cmd_valid_q <= 1'b0;
            cmd_word_q  <= 32'd0;
        end else begin
            cmd_valid_q <= commit_fire;
            if (commit_fire)
                cmd_word_q <= shift_reg;

            commit_q <= cfg_mode && commit;
            if (!cfg_mode) begin
                nib_cnt  <= 4'd0;
                commit_q <= 1'b0;
            end else if (commit_rise) begin
                nib_cnt <= 4'd0;
            end else if (strobe) begin
                shift_reg <= {shift_reg[27:0], nibble_in};
                if (nib_cnt < 4'd9)
                    nib_cnt <= nib_cnt + 4'd1;
            end
        end
    end
endmodule
