// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich
//
// Vector-Matrix Engine execution unit integration.

module vme
  import vme_pkg::*;
#(
  parameter int unsigned ComputeEdge       = VME_COMPUTE_EDGE,
  parameter int unsigned TileEdge          = VME_TILE_EDGE,
  parameter int unsigned AccWordWidth      = VME_ACC_WORD_WIDTH,
  parameter int unsigned MaxVregGroupWords = VME_MAX_VREG_GROUP_WORDS,
  parameter bit          EnableFMA16       = VME_ENABLE_FMA16,
  parameter bit          EnableFMA32       = VME_ENABLE_FMA32,
  parameter int unsigned NrMemPorts        = VME_NR_MEM_PORTS,
  parameter int unsigned NumPipeRegs       = VME_NUM_PIPE_REGS,
  parameter bit          FullWordMacOnly   = 1'b0
) (
  input  logic                           clk_i,
  input  logic                           rst_ni,

  // Interface with the controller.
  input  request_t                       req_i,
  input  logic                           req_valid_i,
  output logic                           req_ready_o,
  input  logic [VME_NR_INFLIGHT-1:0]     matrix_enable_i,

  output logic                           rsp_valid_o,
  input  logic                           rsp_ready_i,
  output response_t                      rsp_o,

  // Interface with the VRF.
  output vrf_addr_t                      vrf_waddr_o,
  output vrf_data_t                      vrf_wdata_o,
  output logic                           vrf_we_o,
  output vrf_be_t                        vrf_wbe_o,
  input  logic                           vrf_wvalid_i,

  output vrf_addr_t       [2:0]          vrf_raddr_o,
  output logic            [2:0]          vrf_re_o,
  input  logic            [2:0]          vrf_rgnt_i,
  input  vrf_data_t       [2:0]          vrf_rdata_i,
  input  logic            [2:0]          vrf_rvalid_i,
  output instruction_id_t [3:0]          vrf_id_o,

  // Tile memory ports.
  output tile_mem_req_t [NrMemPorts-1:0] tile_mem_req_o,
  output logic          [NrMemPorts-1:0] tile_mem_req_valid_o,
  input  logic          [NrMemPorts-1:0] tile_mem_req_ready_i,
  input  tile_mem_rsp_t [NrMemPorts-1:0] tile_mem_rsp_i,
  input  logic          [NrMemPorts-1:0] tile_mem_rsp_valid_i,
  output logic                           tile_mem_finished_o,
  output logic                           tile_mem_store_finished_o
);

  // Geometry determines issue beats. Pipeline latency includes operand capture.
  localparam int unsigned BeatsPerEdge  = TileEdge / ComputeEdge;
  localparam int unsigned BeatsPerTile  = BeatsPerEdge * BeatsPerEdge;
  localparam int unsigned TileBeatWidth = BeatsPerTile > 1 ? $clog2(BeatsPerTile) : 1;
  localparam int unsigned AccWordBytes = AccWordWidth >> 3;

  mac_req_t compute_req;
  move_req_t move_req, t2v_req_q, v2t_req_q;
  lsu_req_t tile_req;
  logic mac_req_valid, mac_req_ready, mac_queue_valid;
  logic t2v_accept, v2t_accept;
  tile_mask_t clear_tiles;

  // MAC scheduler interface.
  logic [TileBeatWidth-1:0] mac_beat;
  logic mac_vrf_re;
  logic [ComputeEdge-1:0] mac_row_active, mac_col_active;
  logic mac_fire, mac_last_beat, mac_empty_complete;
  logic mac_scheduler_busy;
  tile_mask_t mac_pending_tiles;
  instruction_id_t mac_id, mac_vrf_id;
  mt_t mac_tile;
  vew_e mac_sew, mac_tew;
  logic mac_commit_valid, mac_commit_ready;

  // FPU pipeline and MAC completion.
  logic fpu_pipe_result_fire;
  logic fpu_result_completion;
  instruction_id_t fpu_result_id;
  mt_t fpu_result_tile;
  logic [TileBeatWidth-1:0] fpu_result_beat;
  logic [VME_NR_LOGICAL_TILES-1:0][BeatsPerTile-1:0] fpu_pipe_tile_busy;
  logic fpu_pipe_busy;

  // Tile -> VRF move.
  logic t2v_busy_q;
  logic t2v_commit_valid, t2v_commit_ready;
  logic [$clog2(MaxVregGroupWords)-1:0] t2v_word_idx_q;

  // VRF -> tile move.
  logic v2t_busy_q;
  logic v2t_commit_valid, v2t_commit_ready;
  logic [$clog2(MaxVregGroupWords)-1:0] v2t_word_idx_q;
  vrf_data_t v2t_vrf_data;
  logic v2t_vrf_avail;
  logic v2t_acc_wen;
  logic v2t_rd_en;
  logic [$clog2(MaxVregGroupWords):0] v2t_rd_idx;

  tile_mask_t pipe_tiles;
  logic mac_use_sdotp;
  logic tile_write_blocked, tile_read_blocked;

  logic tile_cmd_valid, tile_cmd_ready;
  response_t tile_cmd_rsp;
  logic tile_cmd_rsp_valid, tile_cmd_rsp_ready;
  logic tile_wvalid, tile_wready;
  tile_write_req_t tile_w_req;
  logic tile_rvalid, tile_rready;
  tile_read_req_t tile_r_req;
  tile_word_t tile_rdata;

  logic [ComputeEdge-1:0][AccWordWidth-1:0] fpu_x_operand, fpu_w_operand;

  ///////////////////////////////
  //  Dispatch and retirement  //
  ///////////////////////////////

  vme_controller #(
    .TileEdge (TileEdge)
  ) i_controller (
    .clk_i,
    .rst_ni,
    .req_i,
    .req_valid_i,
    .req_ready_o,
    .matrix_enable_i,
    .rsp_o,
    .rsp_valid_o,
    .rsp_ready_i,
    .mac_req_o            (compute_req),
    .mac_valid_o          (mac_req_valid),
    .mac_ready_i          (mac_req_ready),
    .mac_queued_o         (mac_queue_valid),
    .mac_id_i             (mac_id),
    .mac_consumed_i       (mac_commit_valid),
    .mac_commit_ready_o   (mac_commit_ready),
    .mac_empty_i          (mac_empty_complete),
    .mac_writeback_i      (fpu_pipe_result_fire && fpu_result_completion),
    .mac_result_id_i      (fpu_result_id),
    .move_req_o           (move_req),
    .t2v_accept_o         (t2v_accept),
    .v2t_accept_o         (v2t_accept),
    .t2v_slice_i          (t2v_req_q.slice),
    .v2t_slice_i          (v2t_req_q.slice),
    .v2t_data_pending_i   (v2t_vrf_avail),
    .t2v_busy_i           (t2v_busy_q),
    .v2t_busy_i           (v2t_busy_q),
    .t2v_id_i             (t2v_req_q.id),
    .v2t_id_i             (v2t_req_q.id),
    .t2v_commit_valid_i   (t2v_commit_valid),
    .v2t_commit_valid_i   (v2t_commit_valid),
    .t2v_commit_ready_o   (t2v_commit_ready),
    .v2t_commit_ready_o   (v2t_commit_ready),
    .lsu_req_o            (tile_req),
    .lsu_valid_o          (tile_cmd_valid),
    .lsu_ready_i          (tile_cmd_ready),
    .lsu_rsp_i            (tile_cmd_rsp),
    .lsu_rsp_valid_i      (tile_cmd_rsp_valid),
    .lsu_rsp_ready_o      (tile_cmd_rsp_ready),
    .clear_tiles_o        (clear_tiles),
    .mac_busy_i           (mac_scheduler_busy),
    .pipe_busy_i          (fpu_pipe_busy),
    .mac_pending_i        (mac_pending_tiles),
    .pipe_tiles_i         (pipe_tiles),
    .tile_rvalid_i        (tile_rvalid),
    .tile_wvalid_i        (tile_wvalid),
    .read_tile_i          (tile_r_req.idx),
    .write_tile_i         (tile_w_req.idx),
    .read_tew_i           (tile_r_req.tew),
    .write_tew_i          (tile_w_req.tew),
    .tile_read_blocked_o  (tile_read_blocked),
    .tile_write_blocked_o (tile_write_blocked)
  );

  /////////////////////
  //  MAC scheduler  //
  /////////////////////

  mac_scheduler #(
    .ComputeEdge  (ComputeEdge),
    .TileEdge     (TileEdge),
    .BeatsPerEdge (BeatsPerEdge),
    .BeatsPerTile (BeatsPerTile),
    .AccWordWidth (AccWordWidth)
  ) i_mac_scheduler (
    .clk_i,
    .rst_ni,
    .req_i               (compute_req),
    .req_valid_i         (mac_req_valid),
    .req_ready_o         (mac_req_ready),
    .vrf_pair_valid_i    (&vrf_rvalid_i[1:0]),
    .vrf_re_o            (mac_vrf_re),
    .vrf_raddr_o         (vrf_raddr_o[1:0]),
    .vrf_id_o            (mac_vrf_id),
    .commit_ready_i      (mac_commit_ready),
    .commit_valid_o      (mac_commit_valid),
    .vrf_rdata_i         (vrf_rdata_i[1:0]),
    .x_operand_o         (fpu_x_operand),
    .w_operand_o         (fpu_w_operand),
    .tile_read_valid_i   (tile_rvalid),
    .tile_read_idx_i     (tile_r_req.idx),
    .pipe_tile_busy_i    (fpu_pipe_tile_busy),
    .pipe_result_valid_i (fpu_pipe_result_fire),
    .pipe_result_tile_i  (fpu_result_tile),
    .pipe_result_beat_i  (fpu_result_beat),
    .fire_o              (mac_fire),
    .last_beat_o         (mac_last_beat),
    .empty_complete_o    (mac_empty_complete),
    .busy_o              (mac_scheduler_busy),
    .pending_tiles_o     (mac_pending_tiles),
    .id_o                (mac_id),
    .tile_o              (mac_tile),
    .sew_o               (mac_sew),
    .tew_o               (mac_tew),
    .beat_o              (mac_beat),
    .row_active_o        (mac_row_active),
    .col_active_o        (mac_col_active),
    .use_sdotp_o         (mac_use_sdotp)
  );

  //////////////////
  //  Tile moves  //
  //////////////////

  mover #(
    .MaxVregGroupWords (MaxVregGroupWords)
  ) i_mover (
    .clk_i,
    .rst_ni,
    .req_i              (move_req),
    .t2v_accept_i       (t2v_accept),
    .t2v_commit_ready_i (t2v_commit_ready),
    .t2v_req_o          (t2v_req_q),
    .t2v_busy_o         (t2v_busy_q),
    .t2v_commit_valid_o (t2v_commit_valid),
    .t2v_word_idx_o     (t2v_word_idx_q),
    .v2t_accept_i       (v2t_accept),
    .v2t_commit_ready_i (v2t_commit_ready),
    .v2t_req_o          (v2t_req_q),
    .v2t_busy_o         (v2t_busy_q),
    .v2t_commit_valid_o (v2t_commit_valid),
    .v2t_word_idx_o     (v2t_word_idx_q),
    .vrf_wvalid_i,
    .v2t_vrf_rgnt_i     (vrf_rgnt_i[2]),
    .v2t_vrf_rvalid_i   (vrf_rvalid_i[2]),
    .v2t_vrf_rdata_i    (vrf_rdata_i[2]),
    .v2t_vrf_re_o       (v2t_rd_en),
    .v2t_vrf_word_idx_o (v2t_rd_idx),
    .v2t_acc_wen_o      (v2t_acc_wen),
    .v2t_data_pending_o (v2t_vrf_avail),
    .v2t_acc_wdata_o    (v2t_vrf_data)
  );

  for (genvar tile = 0; tile < VME_NR_LOGICAL_TILES; tile++) begin : gen_pipe_tiles
    assign pipe_tiles[tile] = |fpu_pipe_tile_busy[tile];
  end

  // MAC reads use ports 0/1. Mover reads on port 2 and writes on port 3.
  assign vrf_id_o = {t2v_req_q.id, v2t_req_q.id, mac_vrf_id, mac_vrf_id};
  assign vrf_re_o = {v2t_rd_en, {2{mac_vrf_re}}};
  assign vrf_raddr_o[2] = (vrf_addr_t'(v2t_req_q.vreg) << $clog2(VME_WORDS_PER_VREG)) +
                          vrf_addr_t'(v2t_rd_idx);
  assign vrf_waddr_o = (vrf_addr_t'(t2v_req_q.vreg) << $clog2(VME_WORDS_PER_VREG)) +
                       vrf_addr_t'(t2v_word_idx_q);
  assign vrf_we_o = t2v_busy_q && t2v_req_q.to_vrf;

  ///////////////////
  //  Tile memory  //
  ///////////////////

  tile_lsu #(
    .NrMemPorts   (NrMemPorts),
    .TileEdge     (TileEdge),
    .AccWordBytes (AccWordBytes)
  ) i_tile_lsu (
    .clk_i,
    .rst_ni,
    .req_i                (tile_req),
    .req_valid_i          (tile_cmd_valid),
    .req_ready_o          (tile_cmd_ready),
    .rsp_o                (tile_cmd_rsp),
    .rsp_valid_o          (tile_cmd_rsp_valid),
    .rsp_ready_i          (tile_cmd_rsp_ready),
    .mem_finished_o       (tile_mem_finished_o),
    .mem_store_finished_o (tile_mem_store_finished_o),
    .mem_req_o            (tile_mem_req_o),
    .mem_req_valid_o      (tile_mem_req_valid_o),
    .mem_req_ready_i      (tile_mem_req_ready_i),
    .mem_rsp_i            (tile_mem_rsp_i),
    .mem_rsp_valid_i      (tile_mem_rsp_valid_i),
    .tile_wvalid_o        (tile_wvalid),
    .tile_w_req_o         (tile_w_req),
    .tile_wready_i        (tile_wready),
    .tile_rvalid_o        (tile_rvalid),
    .tile_r_req_o         (tile_r_req),
    .tile_rdata_i         (tile_rdata),
    .tile_rready_i        (tile_rready)
  );

  /////////////////////
  //  Compute array  //
  /////////////////////

  compute_array #(
    .ComputeEdge       (ComputeEdge),
    .TileEdge          (TileEdge),
    .AccWordWidth      (AccWordWidth),
    .AccWordBytes      (AccWordBytes),
    .BeatsPerTile      (BeatsPerTile),
    .MaxVregGroupWords (MaxVregGroupWords),
    .NumPipeRegs       (NumPipeRegs),
    .EnableFMA16       (EnableFMA16),
    .EnableFMA32       (EnableFMA32),
    .FullWordMacOnly   (FullWordMacOnly)
  ) i_compute_array (
    .clk_i,
    .rst_ni,
    .compute_valid_i      (mac_fire),
    .compute_id_i         (mac_id),
    .compute_tile_i       (mac_tile),
    .compute_beat_i       (mac_beat),
    .compute_completion_i (mac_last_beat),
    .compute_sdotp_i      (mac_use_sdotp),
    .compute_sew_i        (mac_sew),
    .compute_tew_i        (mac_tew),
    .x_operand_i          (fpu_x_operand),
    .w_operand_i          (fpu_w_operand),
    .row_active_i         (mac_row_active),
    .col_active_i         (mac_col_active),
    .t2v_req_i            (t2v_req_q),
    .t2v_busy_i           (t2v_busy_q),
    .t2v_word_idx_i       (t2v_word_idx_q),
    .t2v_data_o           (vrf_wdata_o),
    .t2v_be_o             (vrf_wbe_o),
    .v2t_req_i            (v2t_req_q),
    .v2t_write_i          (v2t_acc_wen),
    .v2t_word_idx_i       (v2t_word_idx_q),
    .v2t_data_i           (v2t_vrf_data),
    .clear_tiles_i        (clear_tiles),
    .tile_wvalid_i        (tile_wvalid),
    .tile_w_req_i         (tile_w_req),
    .tile_w_blocked_i     (tile_write_blocked),
    .tile_wready_o        (tile_wready),
    .tile_rvalid_i        (tile_rvalid),
    .tile_r_req_i         (tile_r_req),
    .tile_r_blocked_i     (tile_read_blocked),
    .tile_rready_o        (tile_rready),
    .tile_rdata_o         (tile_rdata),
    .pipe_tile_busy_o     (fpu_pipe_tile_busy),
    .pipe_busy_o          (fpu_pipe_busy),
    .result_valid_o       (fpu_pipe_result_fire),
    .result_completion_o  (fpu_result_completion),
    .result_id_o          (fpu_result_id),
    .result_tile_o        (fpu_result_tile),
    .result_beat_o        (fpu_result_beat)
  );
`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin : check_tile_rw_exclusive
    if (rst_ni) assert (!(tile_rvalid && tile_wvalid))
      else $error("Tile read and write requested in the same cycle");
  end
`endif
  /*------------------------------------------------------------*/
  /*                      Parameter Checks                      */
  /*------------------------------------------------------------*/

  if ((TileEdge == 0) || ((TileEdge & (TileEdge-1)) != 0))
    $error("[VME] TileEdge must be a power of two.");
  if ((ComputeEdge == 0) || ((ComputeEdge & (ComputeEdge-1)) != 0))
    $error("[VME] ComputeEdge must be a power of two.");
  if (TileEdge < ComputeEdge)
    $error("[VME] TileEdge must be greater than or equal to ComputeEdge.");
  if ((ComputeEdge != 0) && ((TileEdge % ComputeEdge) != 0))
    $error("[VME] TileEdge must be an integer multiple of ComputeEdge.");
  if (MaxVregGroupWords > VME_MAX_VREG_GROUP_WORDS)
    $error("[VME] MaxVregGroupWords exceeds the architectural interface width.");
  if (NumPipeRegs < 2)
    $error("[VME] NumPipeRegs must be at least two.");
endmodule : vme
