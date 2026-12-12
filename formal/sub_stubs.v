// Unconstrained symbolic stubs for wf_pec and wf_ring_fabric.
// Proving top-level safety against unconstrained anyseq submodules is strictly
// STRONGER than proving against concrete internals: safety holds for ALL possible
// internal states and outputs of both PECs and the ring fabric!
module wf_pec #(parameter WIDE_PINS = 1) (
    input wire clk, rst, run, err_clear, we_imem,
    input wire [5:0] w_imem_addr, input wire [19:0] w_imem_data,
    input wire we_reflex, input wire [3:0] w_reflex_addr, input wire [11:0] w_reflex_data,
    input wire we_cfg, input wire [3:0] w_cfg_addr, input wire [15:0] w_cfg_data,
    input wire [7:0] ring_tx_data, input wire ring_tx_valid, output wire ring_tx_pop,
    output wire [7:0] ring_rx_data, output wire ring_rx_push, input wire ring_rx_ready, input wire ring_rx_almost_full,
    input wire [7:0] pin_raw_in, output wire [7:0] pin_val, output wire [7:0] pin_oe,
    input wire [3:0] peer_evt_in, output wire [3:0] peer_evt_out,
    output wire done, output wire crc_ok_out, output wire [1:0] slot_mode_out,
    output wire stuff_err_out, output wire reflex_err_out,
    output wire rx_overrun_out, output wire tx_underrun_out
);
    (* anyseq *) reg r_tx_pop, r_rx_push, r_done, r_crc, r_se, r_re, r_ro, r_tu;
    (* anyseq *) reg [7:0] r_rx_data, r_val, r_oe;
    (* anyseq *) reg [3:0] r_evt;
    (* anyseq *) reg [1:0] r_sm;
    assign ring_tx_pop = r_tx_pop; assign ring_rx_data = r_rx_data; assign ring_rx_push = r_rx_push;
    assign pin_val = r_val; assign pin_oe = r_oe; assign peer_evt_out = r_evt;
    assign done = r_done; assign crc_ok_out = r_crc; assign slot_mode_out = r_sm;
    assign stuff_err_out = r_se; assign reflex_err_out = r_re;
    assign rx_overrun_out = r_ro; assign tx_underrun_out = r_tu;
endmodule

module wf_ring_fabric (
    input wire clk, rst, input wire [1:0] ring_mode, input wire host_lane_sel,
    input wire [1:0] lane0_slot_mode, lane1_slot_mode,
    input wire [3:0] host_tx_nibble, input wire host_tx_valid, output wire host_tx_ready,
    output wire [3:0] host_rx_nibble, output wire host_rx_valid, input wire host_rx_ready,
    input wire cfg_push_en, cfg_push_lane, input wire [7:0] cfg_push_byte,
    output wire [7:0] pec0_tx_data, output wire pec0_tx_valid, input wire pec0_tx_pop,
    input wire [7:0] pec0_rx_data, input wire pec0_rx_push, output wire pec0_rx_ready, output wire pec0_rx_almost_full,
    output wire [7:0] pec1_tx_data, output wire pec1_tx_valid, input wire pec1_tx_pop,
    input wire [7:0] pec1_rx_data, input wire pec1_rx_push, output wire pec1_rx_ready, output wire pec1_rx_almost_full,
    output wire [7:0] ring_a_occ, output wire [6:0] ring_b_occ
);
    (* anyseq *) reg r_txr, r_rxv, r_p0tv, r_p0rr, r_p0af, r_p1tv, r_p1rr, r_p1af;
    (* anyseq *) reg [3:0] r_rxn;
    (* anyseq *) reg [7:0] r_p0d, r_p1d, r_ao;
    (* anyseq *) reg [6:0] r_bo;
    assign host_tx_ready = r_txr; assign host_rx_nibble = r_rxn; assign host_rx_valid = r_rxv;
    assign pec0_tx_data = r_p0d; assign pec0_tx_valid = r_p0tv; assign pec0_rx_ready = r_p0rr; assign pec0_rx_almost_full = r_p0af;
    assign pec1_tx_data = r_p1d; assign pec1_tx_valid = r_p1tv; assign pec1_rx_ready = r_p1rr; assign pec1_rx_almost_full = r_p1af;
    assign ring_a_occ = r_ao; assign ring_b_occ = r_bo;
endmodule
