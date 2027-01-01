// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

// VTFMM instruction buffering, spatial/reduction beat sequencing, and VRF
// operand lookahead.  FPU latency, accumulator forwarding, and result
// write-back belong to the compute array.
module mac_scheduler
  import vme_pkg::*;
#(
  parameter int unsigned ComputeEdge  = VME_COMPUTE_EDGE,
  parameter int unsigned TileEdge     = VME_TILE_EDGE,
  parameter int unsigned BeatsPerEdge = TileEdge / ComputeEdge,
  parameter int unsigned BeatsPerTile = BeatsPerEdge * BeatsPerEdge,
  parameter int unsigned AccWordWidth = VME_ACC_WORD_WIDTH
) (
  input  logic                                              clk_i,
  input  logic                                              rst_ni,

  input  mac_req_t                                          req_i,
  input  logic                                              req_valid_i,
  output logic                                              req_ready_o,

  // Both operands share a request. Consume only a complete response pair.
  input  logic                                              vrf_pair_valid_i,
  output logic                                              vrf_re_o,
  output vrf_addr_t [1:0]                                   vrf_raddr_o,
  output instruction_id_t                                   vrf_id_o,

  input  logic                                              commit_ready_i,
  output logic                                              commit_valid_o,

  input  logic                                              tile_read_valid_i,
  input  mt_t                                               tile_read_idx_i,
  input  logic [VME_NR_LOGICAL_TILES-1:0][BeatsPerTile-1:0] pipe_tile_busy_i,
  input  logic                                              pipe_result_valid_i,
  input  mt_t                                               pipe_result_tile_i,
  input  logic [((BeatsPerTile > 1) ? $clog2(BeatsPerTile) : 1)-1:0]
         pipe_result_beat_i,

  output logic                                              fire_o,
  input  vrf_data_t [1:0]                                   vrf_rdata_i,
  output logic [ComputeEdge-1:0][AccWordWidth-1:0]          x_operand_o,
  output logic [ComputeEdge-1:0][AccWordWidth-1:0]          w_operand_o,
  output logic                                              last_beat_o,
  output logic                                              empty_complete_o,
  output logic                                              busy_o,
  output tile_mask_t                                        pending_tiles_o,

  output instruction_id_t                                   id_o,
  output mt_t                                               tile_o,
  output vew_e                                              sew_o,
  output vew_e                                              tew_o,
  output logic [((BeatsPerTile > 1) ? $clog2(BeatsPerTile) : 1)-1:0]
               beat_o,
  output logic [ComputeEdge-1:0]                            row_active_o,
  output logic [ComputeEdge-1:0]                            col_active_o,
  output logic                                              use_sdotp_o
);

  `include "common_cells/registers.svh"

  localparam int unsigned EdgeBeatWidth = BeatsPerEdge > 1 ? $clog2(BeatsPerEdge) : 1;
  localparam int unsigned TileBeatWidth = BeatsPerTile > 1 ? $clog2(BeatsPerTile) : 1;
  localparam int unsigned KStepWidth    = VME_K_MAX > 1 ? $clog2(VME_K_MAX) : 1;

  typedef logic [$clog2(BeatsPerEdge + 1)-1:0] edge_beat_count_t;
  typedef logic [5:0] operand_width_t;

  typedef struct packed {
    instruction_id_t id;
    vrf_addr_t       vs1_base;
    vrf_addr_t       vs2_base;
    vew_e            sew;
    vew_e            tew;
    mt_t             tile;
    tile_count_t     tm;
    tile_count_t     tn;
    k_count_t        tk;
  } mac_op_t;

  typedef struct packed {
    mac_op_t op;
    logic    valid;
  } mac_op_slot_t;

  mac_op_slot_t current_d, current_q;
  mac_op_slot_t next_d, next_q;
  logic [TileBeatWidth-1:0] tile_beat_d, tile_beat_q;
  logic [KStepWidth-1:0] k_step_d, k_step_q;

  mac_op_t new_op;
  logic current_empty, exec_valid;
  logic has_more_spatial, has_more_reductions, has_more_beats;
  logic operand_fire, operands_valid;
  logic result_match, tile_hazard, implicit_sdotp;
  logic reuse_k_rows, replay, prefetch, take_k0;

  logic [EdgeBeatWidth-1:0] row_beat, col_beat;
  edge_beat_count_t row_beat_next, col_beat_next;
  logic [TileBeatWidth-1:0] next_tile_beat;

  logic rd_valid_d, rd_valid_q;
  vrf_addr_t [1:0] rd_addr_d, rd_addr_q;
  logic more_cols, advance_op, req_blocked;
  operand_width_t operand_bits;

  assign new_op = '{
    id      : req_i.id,
    vs1_base: vrf_addr_t'(req_i.vs1) * VME_WORDS_PER_VREG,
    vs2_base: vrf_addr_t'(req_i.vs2) * VME_WORDS_PER_VREG,
    sew     : req_i.sew,
    tew     : req_i.tew,
    tile    : req_i.tile,
    tm      : req_i.tm > TileEdge ? tile_count_t'(TileEdge) : req_i.tm,
    tn      : req_i.tn > TileEdge ? tile_count_t'(TileEdge) : req_i.tn,
    tk      : req_i.tk
  };

  assign row_beat = EdgeBeatWidth'(tile_beat_q / BeatsPerEdge);
  assign col_beat = EdgeBeatWidth'(tile_beat_q % BeatsPerEdge);
  assign row_beat_next = {1'b0, row_beat} + 1'b1;
  assign col_beat_next = {1'b0, col_beat} + 1'b1;

  always_comb begin : active_shape
    if (more_cols)
      next_tile_beat = tile_beat_q + 1'b1;
    else
      next_tile_beat = TileBeatWidth'(row_beat_next * BeatsPerEdge);

    for (int unsigned lane = 0; lane < ComputeEdge; lane++) begin
      row_active_o[lane] = (row_beat * ComputeEdge + lane) < current_q.op.tm;
      col_active_o[lane] = (col_beat * ComputeEdge + lane) < current_q.op.tn;
    end
  end

  assign result_match = pipe_result_valid_i &&
                        (pipe_result_tile_i == current_q.op.tile) &&
                        (pipe_result_beat_i == tile_beat_q);
  assign tile_hazard = pipe_tile_busy_i[current_q.op.tile][tile_beat_q] && !result_match;
  assign current_empty = (current_q.op.tm == tile_count_t'(0)) ||
                         (current_q.op.tn == tile_count_t'(0)) ||
                         (current_q.op.tk == 3'd0);
  assign exec_valid = current_q.valid && !current_empty && !tile_hazard &&
                      !(tile_read_valid_i && tile_read_idx_i == current_q.op.tile);

  assign use_sdotp_o = current_q.op.sew != current_q.op.tew;
`ifdef VME_IMPLICIT_K_ROWS
  assign implicit_sdotp = use_sdotp_o;
`else
  assign implicit_sdotp = 1'b0;
`endif
  // One VRF word holds a complete FP16 edge. Keep the last K step
  // selected while the remaining spatial beats consume the same words.
  assign reuse_k_rows = implicit_sdotp && (TileEdge * 16 <= VME_VRF_WORD_WIDTH) &&
                        (sew_o == EW_16) && (tew_o == EW_32) && (current_q.op.tk <= 2);
  assign replay = reuse_k_rows && (tile_beat_q != 0);

  // The last buffered beat reads K0 locally. Its closing edge can replace
  // K0 with the next admitted command's pair. Never wait for a VRF grant.
  assign prefetch = replay && !has_more_spatial && next_q.valid &&
                    (next_q.op.sew == EW_16) && (next_q.op.tew == EW_32) &&
                    (next_q.op.tk == 2) && (next_q.op.tm != 0) && (next_q.op.tn != 0);
  assign take_k0 = prefetch && vrf_pair_valid_i;

  // A further beat is needed only if its first lane lies inside the tile.
  assign more_cols = (col_beat_next * ComputeEdge) < current_q.op.tn;
  assign has_more_spatial = more_cols || ((row_beat_next * ComputeEdge) < current_q.op.tm);
  assign has_more_reductions = (!use_sdotp_o || implicit_sdotp) &&
      (({1'b0, k_step_q} + 1'b1) < current_q.op.tk);
  assign has_more_beats = has_more_spatial || has_more_reductions;

  assign operands_valid = exec_valid && (replay || vrf_pair_valid_i);
  assign operand_fire = operands_valid && (has_more_beats || commit_ready_i);
  assign fire_o = operand_fire && (!implicit_sdotp || !has_more_reductions);
  assign last_beat_o = !has_more_beats;
  assign empty_complete_o = current_q.valid && current_empty && commit_ready_i;
  assign commit_valid_o = (current_q.valid && current_empty) || (operands_valid && !has_more_beats);
  assign advance_op = commit_valid_o && commit_ready_i;
  assign req_blocked = tile_read_valid_i && (tile_read_idx_i == req_i.tile);
  assign req_ready_o = !req_blocked && (!next_q.valid || advance_op);

  always_comb begin : operation_update
    current_d = current_q;
    next_d = next_q;
    tile_beat_d = tile_beat_q;
    k_step_d = k_step_q;

    if (advance_op) begin
      current_d = next_q;
      next_d = '0;
      tile_beat_d = '0;
      k_step_d = KStepWidth'(take_k0);
    end else if (operand_fire) begin
      if (implicit_sdotp && has_more_reductions) begin
        k_step_d = k_step_q + 1'b1;
      end else if (has_more_spatial) begin
        tile_beat_d = next_tile_beat;
        if (implicit_sdotp && !reuse_k_rows)
          k_step_d = '0;
      end else begin
        tile_beat_d = '0;
        k_step_d = k_step_q + 1'b1;
      end
    end

    if (req_valid_i && req_ready_o) begin
      if (!current_q.valid || (advance_op && !next_q.valid))
        current_d = '{op: new_op, valid: 1'b1};
      else
        next_d = '{op: new_op, valid: 1'b1};
    end
  end

  `FF(current_q, current_d, mac_op_slot_t'(0))
  `FF(next_q, next_d, mac_op_slot_t'(0))
  `FF(tile_beat_q, tile_beat_d, '0)
  `FF(k_step_q, k_step_d, '0)

  // The current operation already holds clamped dimensions. On a stall
  // keep the registered addresses. A successful K0 prefetch starts the
  // replacement at K1. Otherwise use its unmodified base addresses.
  always_comb begin : read_lookahead
    logic replacement_valid;
    mac_op_t replacement;
    logic [TileBeatWidth-1:0] beat;
    logic [KStepWidth-1:0] reduction;
    vrf_addr_t k_offset, row_offset, col_offset;

    beat = next_tile_beat;
    reduction = implicit_sdotp ? '0 : k_step_q;
    if ((implicit_sdotp && has_more_reductions) || !has_more_spatial) begin
      beat = implicit_sdotp ? tile_beat_q : '0;
      reduction = k_step_q + 1'b1;
    end

    unique case (current_q.op.sew)
      EW_8:    k_offset = vrf_addr_t'(reduction * 2 * VME_WORDS_PER_VREG);
      EW_16:   k_offset = vrf_addr_t'(reduction * 4 * VME_WORDS_PER_VREG);
      default: k_offset = vrf_addr_t'(reduction * 8 * VME_WORDS_PER_VREG);
    endcase
    row_offset = vrf_addr_t'(((beat / BeatsPerEdge) * ComputeEdge * operand_bits) /
                             VME_VRF_WORD_WIDTH);
    col_offset = vrf_addr_t'(((beat % BeatsPerEdge) * ComputeEdge * operand_bits) /
                             VME_VRF_WORD_WIDTH);

    // Decode the replacement in parallel with the current hazard check.
    replacement = next_q.valid ? next_q.op : new_op;
    replacement_valid = (next_q.valid || (req_valid_i && !req_blocked)) &&
                        (replacement.tm != 0) && (replacement.tn != 0) &&
                        (replacement.tk != 0);
    if (take_k0) begin
      replacement.vs2_base = next_q.op.vs2_base + vrf_addr_t'(4 * VME_WORDS_PER_VREG);
      replacement.vs1_base = next_q.op.vs1_base + vrf_addr_t'(4 * VME_WORDS_PER_VREG);
    end
    rd_valid_d = rd_valid_q;
    rd_addr_d = rd_addr_q;
    if (!current_q.valid || advance_op) begin
      rd_valid_d = replacement_valid;
      rd_addr_d[0] = replacement.vs2_base;
      rd_addr_d[1] = replacement.vs1_base;
    end else if (operand_fire && reuse_k_rows && !has_more_reductions) begin
      rd_valid_d = 1'b0;
    end else if (operand_fire) begin
      rd_addr_d[0] = current_q.op.vs2_base + k_offset + row_offset;
      rd_addr_d[1] = current_q.op.vs1_base + k_offset + col_offset;
    end
  end

  `FF(rd_valid_q, rd_valid_d, 1'b0)
  `FF(rd_addr_q, rd_addr_d, '0)

  always_comb begin : pending_tiles
    pending_tiles_o = '0;
    if (current_q.valid)
      pending_tiles_o[current_q.op.tile] = 1'b1;
    if (next_q.valid)
      pending_tiles_o[next_q.op.tile] = 1'b1;
  end


  always_comb begin : operand_width
    unique case (sew_o)
      EW_8:    operand_bits = 6'd8;
      EW_16:   operand_bits = 6'd16;
      default: operand_bits = 6'd32;
    endcase
`ifndef VME_IMPLICIT_K_ROWS
    if (use_sdotp_o)
      operand_bits = 6'(1 << (3 + int'(tew_o)));
`endif
  end

  // Select one aligned group per port. The lane offsets within that
  // group are constant, so no per-lane variable bit selects are needed.
  for (genvar port = 0; port < 2; port++) begin : gen_operand
    logic [EdgeBeatWidth-1:0] edge_idx;
    logic [ComputeEdge-1:0][AccWordWidth-1:0] operand;
    logic [ComputeEdge-1:0][7:0] bytes;
    logic [ComputeEdge-1:0][15:0] halves;
    logic [ComputeEdge-1:0][31:0] words;

    assign edge_idx = port == 0 ? row_beat : col_beat;
    assign bytes = vrf_rdata_i[port]
        [((edge_idx * ComputeEdge) << 3) % VME_VRF_WORD_WIDTH +: ComputeEdge << 3];
    assign halves = vrf_rdata_i[port]
        [(edge_idx * ComputeEdge * 16) % VME_VRF_WORD_WIDTH +: ComputeEdge * 16];
    assign words = vrf_rdata_i[port]
        [(edge_idx * ComputeEdge * 32) % VME_VRF_WORD_WIDTH +: ComputeEdge * 32];

`ifdef VME_IMPLICIT_K_ROWS
    // K0 feeds the low half of each SDOTP lane. Bypass the final VRF
    // response into beat zero and save it only when another beat follows.
    vrf_data_t k0_q, last_k_q;
    logic [ComputeEdge-1:0][15:0] first_half, last_half;
    logic capture_k0, capture_last;
    assign capture_k0 = operand_fire &&
                        (take_k0 || (implicit_sdotp && k_step_q == 0 && has_more_reductions));
    assign capture_last = fire_o && reuse_k_rows && !replay && has_more_spatial;
    `FFLNR(k0_q, vrf_rdata_i[port], capture_k0, clk_i)
    `FFLNR(last_k_q, vrf_rdata_i[port], capture_last, clk_i)
    assign first_half = k0_q
        [(edge_idx * ComputeEdge * 16) % VME_VRF_WORD_WIDTH +: ComputeEdge * 16];
    assign last_half = last_k_q
        [(edge_idx * ComputeEdge * 16) % VME_VRF_WORD_WIDTH +: ComputeEdge * 16];
`endif
    for (genvar lane = 0; lane < ComputeEdge; lane++) begin : gen_lane
      always_comb begin
        operand[lane] = '0;
        if (use_sdotp_o) begin
`ifdef VME_IMPLICIT_K_ROWS
          if (k_step_q == 0)
            operand[lane][15:0] = replay ? last_half[lane] : halves[lane];
          else
            operand[lane] = {replay ? last_half[lane] : halves[lane], first_half[lane]};
`else
          operand[lane][15:0] = words[lane][15:0];
          if (current_q.op.tk >= 2)
            operand[lane][31:16] = words[lane][31:16];
`endif
        end else begin
          unique case (sew_o)
            EW_8:    operand[lane][7:0] = bytes[lane];
            EW_16:   operand[lane][15:0] = halves[lane];
            default: operand[lane] = words[lane];
          endcase
        end
      end
    end
    if (port == 0) assign x_operand_o = operand;
    else assign w_operand_o = operand;
  end

  assign vrf_re_o = rd_valid_q || prefetch;
  assign vrf_raddr_o = prefetch ? {next_q.op.vs1_base, next_q.op.vs2_base} : rd_addr_q;
  assign vrf_id_o = prefetch ? next_q.op.id : current_q.op.id;
  assign busy_o = current_q.valid || next_q.valid;
  assign id_o = current_q.op.id;
  assign tile_o = current_q.op.tile;
  assign sew_o = current_q.op.sew;
  assign tew_o = current_q.op.tew;
  assign beat_o = tile_beat_q;

  if ((ComputeEdge == 0) || ((ComputeEdge & (ComputeEdge-1)) != 0))
    $error("[mac_scheduler] ComputeEdge must be a power of two.");
  if ((ComputeEdge > TileEdge) || ((TileEdge % ComputeEdge) != 0))
    $error("[mac_scheduler] ComputeEdge must divide TileEdge.");

endmodule : mac_scheduler
