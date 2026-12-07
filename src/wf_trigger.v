// SPDX-License-Identifier: Apache-2.0
// WireForge Dual-Mode Independent Hardware Trigger Reflex Unit
// Modes:
//   2'b00: Disabled (ack = 0)
//   2'b01: Standard 2-FF posedge async synchronizer (metastability-safe)
//   2'b10: Dual-edge (posedge + negedge) async fast capture (cuts arrival quantization 2x)
//   2'b11: 1-cycle synchronous bypass (10 ns at 100 MHz for synchronous peers)
module wf_trigger (
    input  wire       clk,
    input  wire       rst,
    input  wire [1:0] mode,
    input  wire       trig_in,
    output wire       ack_out
);
    (* async_reg = "true" *) reg [1:0] sync_pos;
    (* async_reg = "true" *) reg       sync_neg_meta;
    (* async_reg = "true" *) reg       sync_neg_clean;
    reg                                sync_fast;

    always @(posedge clk) begin
        if (rst) begin
            sync_pos       <= 2'b00;
            sync_neg_clean <= 1'b0;
            sync_fast      <= 1'b0;
        end else begin
            sync_pos       <= {sync_pos[0], trig_in};
            sync_neg_clean <= sync_neg_meta;
            sync_fast      <= trig_in;
        end
    end

    always @(negedge clk) begin
        if (rst) begin
            sync_neg_meta <= 1'b0;
        end else begin
            sync_neg_meta <= trig_in;
        end
    end

    // Dual-edge mode merges posedge-sampled and negedge-sampled paths cleanly
    // on posedge-aligned registers to preserve synchronous downstream timing.
    wire dual_edge_ack = sync_pos[1] | sync_neg_clean;

    assign ack_out = (mode == 2'b01) ? sync_pos[1] :
                     (mode == 2'b10) ? dual_edge_ack :
                     (mode == 2'b11) ? sync_fast :
                     1'b0;
endmodule
