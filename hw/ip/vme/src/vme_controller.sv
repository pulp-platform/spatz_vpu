// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich
//

// Owns dispatch, tile dependencies and host responses. The host still owns
// instruction decode and vector-register dependencies.
module vme_controller
  import vme_pkg::*;
#(
  parameter int unsigned TileEdge = VME_TILE_EDGE
) (
  input  logic             clk_i,
  input  logic             rst_ni,
  input  request_t         req_i,
  input  logic             req_valid_i,
  output logic             req_ready_o,
  input  deps_t            matrix_enable_i,
  output response_t        rsp_o,
  output logic             rsp_valid_o,
  input  logic             rsp_ready_i,

  output mac_req_t         mac_req_o,
  output logic             mac_valid_o,
  input  logic             mac_ready_i,
  output logic             mac_queued_o,
  input  instruction_id_t  mac_id_i,
  input  logic             mac_consumed_i,
  output logic             mac_commit_ready_o,
  input  logic             mac_empty_i,
  input  logic             mac_writeback_i,
  input  instruction_id_t  mac_result_id_i,

  output move_req_t        move_req_o,
  output logic             t2v_accept_o,
  output logic             v2t_accept_o,
  input  slice_t           t2v_slice_i,
  input  slice_t           v2t_slice_i,
  input  logic             v2t_data_pending_i,
  input  logic             t2v_busy_i,
  input  logic             v2t_busy_i,
  input  instruction_id_t  t2v_id_i,
  input  instruction_id_t  v2t_id_i,
  input  logic             t2v_commit_valid_i,
  input  logic             v2t_commit_valid_i,
  output logic             t2v_commit_ready_o,
  output logic             v2t_commit_ready_o,

  output lsu_req_t         lsu_req_o,
  output logic             lsu_valid_o,
  input  logic             lsu_ready_i,
  input  response_t        lsu_rsp_i,
  input  logic             lsu_rsp_valid_i,
  output logic             lsu_rsp_ready_o,

  output tile_mask_t       clear_tiles_o,
  input  logic             mac_busy_i,
  input  logic             pipe_busy_i,
  input  tile_mask_t       mac_pending_i,
  input  tile_mask_t       pipe_tiles_i,
  input  logic             tile_rvalid_i,
  input  logic             tile_wvalid_i,
  input  mt_t read_tile_i, write_tile_i,
  input  vew_e read_tew_i, write_tew_i,
  output logic             tile_read_blocked_o,
  output logic             tile_write_blocked_o
);
  typedef struct packed {
    instruction_id_t id;
    mt_t tile;
    vew_e tew;
    logic discard;
  } clean_req_t;

  request_t ingress_req;
  logic ingress_valid, ingress_ready;
  slice_t slice;
  deps_t issue_ready, enabled;
  logic [VME_NR_COMPLETIONS-1:0] complete_valid;
  instruction_id_t [VME_NR_COMPLETIONS-1:0] complete_id;
  logic clean_valid, clean_ready, clean_commit_ready;
  logic move_valid, move_blocked;
  logic zero_ready, discard_ready, zero_pending;
  tile_mask_t clean_tiles;
  logic [VME_NR_LOGICAL_TILES/4-1:0] mac_busy, pipe_busy;
  mt_t clean_mask, t2v_mask, v2t_mask, read_mask, write_mask;
  logic clean_read_hit, clean_write_hit, t2v_write_hit, v2t_write_hit, v2t_read_hit;
  logic [3:0] commit_valid, commit_ready;
  response_t [3:0] commit_rsp;
  response_t [4:0] arb_data;
  logic [4:0] arb_valid, arb_ready;

  mac_req_t mac_in, mac_head;
  logic mac_select, mac_in_ready, mac_queued, mac_fire;

  move_req_t move_in, move_head;
  logic move_select, move_in_ready, move_queued, move_fire;

  clean_req_t clean_in, clean_head;
  logic clean_select, clean_in_ready, clean_queued, clean_fire;

  lsu_req_t lsu_in, lsu_head;
  tile_count_t slice_elems;
  logic lsu_select, lsu_in_ready, lsu_queued, lsu_fire;

  spill_register #(.T(request_t)) i_op_ingress_queue (
    .clk_i,
    .rst_ni,
    .data_i  (req_i),
    .valid_i (req_valid_i),
    .ready_o (req_ready_o),
    .data_o  (ingress_req),
    .valid_o (ingress_valid),
    .ready_i (ingress_ready)
  );

  assign mac_select = ingress_req.op_vme.is_mac;
  assign move_select = !ingress_req.is_tile_mem && ingress_req.op_vme.tss.tile_valid &&
                       (ingress_req.use_vd || ingress_req.use_vs2);
  assign clean_select = ingress_req.op_vme.is_zero_tile || ingress_req.op_vme.is_discard;
  assign lsu_select = ingress_req.is_tile_mem;
  assign ingress_ready = (mac_select && mac_in_ready) || (move_select && move_in_ready) ||
                         (clean_select && clean_in_ready) || (lsu_select && lsu_in_ready);

  assign slice = '{
    tile_id: ingress_req.op_vme.tss.tile_id, is_row: ingress_req.op_vme.tss.is_row,
    index: ingress_req.op_vme.tss.index, tew: ingress_req.op_vme.tew
  };
  assign mac_in = '{
    id: ingress_req.id, vs1: ingress_req.vs1, vs2: ingress_req.vs2,
    sew: ingress_req.vtype.vsew, tew: ingress_req.op_vme.tew, tile: ingress_req.mtd,
    tm: ingress_req.op_vme.tm, tn: ingress_req.op_vme.tn, tk: ingress_req.op_vme.tk
  };
  // Both paths use the clipped tile dimension. Only moves also apply VL.
  always_comb begin : slice_length
    slice_elems = slice.is_row ? ingress_req.op_vme.tn : ingress_req.op_vme.tm;
    if (slice_elems > TileEdge)
      slice_elems = tile_count_t'(TileEdge);
  end

  always_comb begin : decode_move
    tile_count_t length, slice_count;
    length = slice_elems;
    slice_count = slice.is_row ? ingress_req.op_vme.tm : ingress_req.op_vme.tn;
    if (ingress_req.vl < length)
      length = tile_count_t'(ingress_req.vl);

    move_in.id = ingress_req.id;
    move_in.slice = slice;
    move_in.elems = slice_count > slice.index ? length : '0;
    move_in.vstart = ingress_req.vstart < TileEdge ?
                         tile_count_t'(ingress_req.vstart) : tile_count_t'(TileEdge);
    move_in.to_vrf = ingress_req.use_vd;
    move_in.vreg = ingress_req.use_vd ? ingress_req.vd : ingress_req.vs2;
  end

  assign clean_in = '{
    id: ingress_req.id, tile: ingress_req.mtd, tew: ingress_req.op_vme.tew,
    discard: ingress_req.op_vme.is_discard
  };
  assign lsu_in = '{
    id: ingress_req.id, slice: slice, elems: slice_elems,
    load: ingress_req.tile_mem_load, addr: ingress_req.scalar_addr
  };

  // A zero-length MAC can retire on the same cycle as an older writeback.
  assign complete_valid = {lsu_rsp_valid_i && lsu_rsp_ready_o, clean_fire,
                           v2t_commit_valid_i && v2t_commit_ready_o,
                           t2v_commit_valid_i && t2v_commit_ready_o,
                           mac_empty_i, mac_writeback_i};
  assign complete_id = {lsu_rsp_i.id, clean_head.id, v2t_id_i, t2v_id_i,
                        mac_id_i, mac_result_id_i};

  tile_scoreboard i_scoreboard (
    .clk_i,
    .rst_ni,
    .dispatch_req_i   (ingress_req),
    .dispatch_valid_i (ingress_valid && ingress_ready),
    .complete_valid_i (complete_valid),
    .complete_id_i    (complete_id),
    .issue_ready_o    (issue_ready)
  );

  stream_fifo #(
    .FALL_THROUGH (1'b0),
    .DEPTH        (4),
    .T            (mac_req_t)
  ) i_mac_queue (
    .clk_i,
    .rst_ni,
    .flush_i    (1'b0),
    .testmode_i (1'b0),
    .usage_o    (),
    .data_i     (mac_in),
    .valid_i    (ingress_valid && mac_select),
    .ready_o    (mac_in_ready),
    .data_o     (mac_head),
    .valid_o    (mac_queued),
    .ready_i    (mac_fire)
  );

  stream_fifo #(
    .FALL_THROUGH (1'b0),
    .DEPTH        (4),
    .T            (move_req_t)
  ) i_move_queue (
    .clk_i,
    .rst_ni,
    .flush_i    (1'b0),
    .testmode_i (1'b0),
    .usage_o    (),
    .data_i     (move_in),
    .valid_i    (ingress_valid && move_select),
    .ready_o    (move_in_ready),
    .data_o     (move_head),
    .valid_o    (move_queued),
    .ready_i    (move_fire)
  );

  stream_fifo #(
    .FALL_THROUGH (1'b0),
    .DEPTH        (2),
    .T            (clean_req_t)
  ) i_clean_queue (
    .clk_i,
    .rst_ni,
    .flush_i    (1'b0),
    .testmode_i (1'b0),
    .usage_o    (),
    .data_i     (clean_in),
    .valid_i    (ingress_valid && clean_select),
    .ready_o    (clean_in_ready),
    .data_o     (clean_head),
    .valid_o    (clean_queued),
    .ready_i    (clean_fire)
  );

  stream_fifo #(
    .FALL_THROUGH (1'b0),
    .DEPTH        (2),
    .T            (lsu_req_t)
  ) i_lsu_queue (
    .clk_i,
    .rst_ni,
    .flush_i    (1'b0),
    .testmode_i (1'b0),
    .usage_o    (),
    .data_i     (lsu_in),
    .valid_i    (ingress_valid && lsu_select),
    .ready_o    (lsu_in_ready),
    .data_o     (lsu_head),
    .valid_o    (lsu_queued),
    .ready_i    (lsu_fire)
  );

  // A TEW32 MAC owns four adjacent byte slices. Keep protecting them
  // after host retirement until the last result leaves the pipeline.
  for (genvar group = 0; group < VME_NR_LOGICAL_TILES / 4; group++) begin : gen_ownership
    assign pipe_busy[group] = pipe_tiles_i[group*4];
    assign mac_busy[group] = pipe_busy[group] || mac_pending_i[group*4];
  end

  // Aligned slices overlap when the tile IDs match on the bits that
  // both views retain. Only the clear port needs a full slice mask.
  assign clean_mask = mt_t'('1) << clean_head.tew;
  assign t2v_mask = mt_t'('1) << t2v_slice_i.tew;
  assign v2t_mask = mt_t'('1) << v2t_slice_i.tew;
  assign read_mask = mt_t'('1) << read_tew_i;
  assign write_mask = mt_t'('1) << write_tew_i;
  for (genvar i = 0; i < VME_NR_LOGICAL_TILES; i++) begin : gen_clear
    assign clean_tiles[i] = ((mt_t'(i) ^ clean_head.tile) & clean_mask) == '0;
  end
  assign clean_read_hit = ((clean_head.tile ^ read_tile_i) & clean_mask & read_mask) == '0;
  assign clean_write_hit = ((clean_head.tile ^ write_tile_i) & clean_mask & write_mask) == '0;
  assign t2v_write_hit = ((t2v_slice_i.tile_id ^ write_tile_i) & t2v_mask & write_mask) == '0;
  assign v2t_write_hit = ((v2t_slice_i.tile_id ^ write_tile_i) & v2t_mask & write_mask) == '0;
  assign v2t_read_hit = ((v2t_slice_i.tile_id ^ read_tile_i) & v2t_mask & read_mask) == '0;

  assign move_blocked = mac_busy[move_head.slice.tile_id >> 2];
  assign discard_ready = !mac_busy_i && !pipe_busy_i && !t2v_busy_i && !v2t_busy_i &&
                         !tile_rvalid_i && !tile_wvalid_i;
  assign zero_ready = !mac_busy[clean_head.tile >> 2] && !(tile_rvalid_i && clean_read_hit);

  // Reserve zero before arbitration to avoid feeding ready back into valid.
  assign tile_write_blocked_o = mac_busy[write_tile_i >> 2] ||
      (zero_pending && clean_write_hit) || (t2v_busy_i && t2v_write_hit) ||
      (v2t_busy_i && v2t_data_pending_i && v2t_write_hit);
  assign tile_read_blocked_o = pipe_busy[read_tile_i >> 2] ||
      (v2t_busy_i && v2t_data_pending_i && v2t_read_hit);

  assign enabled = issue_ready & matrix_enable_i;
  assign mac_req_o = mac_head;
  assign mac_queued_o = mac_queued;
  assign mac_valid_o = mac_queued && enabled[mac_head.id];
  assign mac_fire = mac_valid_o && mac_ready_i;

  assign move_req_o = move_head;
  assign move_valid = move_queued && enabled[move_head.id];
  assign t2v_accept_o = move_valid && move_req_o.to_vrf && !move_blocked &&
                       (!t2v_busy_i || (t2v_commit_valid_i && t2v_commit_ready_o));
  assign v2t_accept_o = move_valid && !move_req_o.to_vrf && !move_blocked &&
                       (!v2t_busy_i || (v2t_commit_valid_i && v2t_commit_ready_o));
  assign move_fire = t2v_accept_o || v2t_accept_o;

  assign clean_valid = clean_queued && enabled[clean_head.id];
  assign clean_ready = clean_head.discard ? discard_ready : zero_ready;
  assign clean_fire = clean_valid && clean_ready && clean_commit_ready;
  assign zero_pending = clean_valid && !clean_head.discard && clean_commit_ready;
  assign clear_tiles_o = clean_fire ? (clean_head.discard ? '1 : clean_tiles) : '0;

  assign lsu_req_o = lsu_head;
  assign lsu_valid_o = lsu_queued && enabled[lsu_head.id];
  assign lsu_fire = lsu_valid_o && lsu_ready_i;

  // Host completion releases VRF operands. Tile ownership lasts to writeback.
  assign commit_rsp[0].id = mac_id_i;
  assign commit_rsp[1].id = t2v_id_i;
  assign commit_rsp[2].id = v2t_id_i;
  assign commit_rsp[3].id = clean_head.id;
  assign commit_valid = {clean_valid && clean_ready, v2t_commit_valid_i,
                         t2v_commit_valid_i, mac_consumed_i};
  assign {clean_commit_ready, v2t_commit_ready_o, t2v_commit_ready_o,
          mac_commit_ready_o} = commit_ready;

  for (genvar port = 0; port < 4; port++) begin : gen_response
    spill_register #(.T(response_t)) i_commit (
      .clk_i,
      .rst_ni,
      .data_i  (commit_rsp[port]),
      .valid_i (commit_valid[port]),
      .ready_o (commit_ready[port]),
      .data_o  (arb_data[port]),
      .valid_o (arb_valid[port]),
      .ready_i (arb_ready[port])
    );
  end
  assign arb_data[4] = lsu_rsp_i;
  assign arb_valid[4] = lsu_rsp_valid_i;
  assign lsu_rsp_ready_o = arb_ready[4];

  stream_arbiter #(
    .DATA_T  (response_t),
    .N_INP   (5),
    .ARBITER ("rr")
  ) i_rsp_arb (
    .clk_i       (clk_i),
    .rst_ni      (rst_ni),
    .inp_data_i  (arb_data),
    .inp_valid_i (arb_valid),
    .inp_ready_o (arb_ready),
    .oup_data_o  (rsp_o),
    .oup_valid_o (rsp_valid_o),
    .oup_ready_i (rsp_ready_i)
  );

`ifndef SYNTHESIS
  // Each ID has one wait mask. The host can reuse it after the command
  // leaves its FIFO, including while its MAC result is still in flight.
  deps_t queued_ids_q;
  always_ff @(posedge clk_i or negedge rst_ni) begin : check_queued_ids
    if (!rst_ni) begin
      queued_ids_q <= '0;
    end else begin
      if (mac_fire)   queued_ids_q[mac_head.id] <= 1'b0;
      if (move_fire)  queued_ids_q[move_head.id] <= 1'b0;
      if (clean_fire) queued_ids_q[clean_head.id] <= 1'b0;
      if (lsu_fire)   queued_ids_q[lsu_head.id] <= 1'b0;
      if (ingress_valid && ingress_ready) begin
        assert (!queued_ids_q[ingress_req.id])
          else $error("VME host reused queued ID %0d", ingress_req.id);
        queued_ids_q[ingress_req.id] <= 1'b1;
      end
    end
  end

  // Keep the standalone VME boundary honest even when it is connected to a
  // host other than Spatz.  TSS aliases must arrive canonicalized, whereas a
  // full-tile destination must be naturally aligned to its active TEW view.
  always_ff @(posedge clk_i) begin : check_tile_specifiers
    if (rst_ni && ingress_valid) begin
      if (ingress_req.op_vme.tss.tile_valid) begin
        unique case (ingress_req.op_vme.tew)
          EW_16: assert (!ingress_req.op_vme.tss.tile_id[0])
            else $error("VME received a noncanonical TEW16 TSS");
          EW_32: assert (!(|ingress_req.op_vme.tss.tile_id[1:0]))
            else $error("VME received a noncanonical TEW32 TSS");
          default:;
        endcase
      end
      if (ingress_req.op_vme.is_mac || ingress_req.op_vme.is_zero_tile) begin
        unique case (ingress_req.op_vme.tew)
          EW_16: assert (!ingress_req.mtd[0])
            else $error("VME received an unaligned TEW16 tile destination");
          EW_32: assert (!(|ingress_req.mtd[1:0]))
            else $error("VME received an unaligned TEW32 tile destination");
          default:;
        endcase
      end
    end
  end
`endif
endmodule : vme_controller
