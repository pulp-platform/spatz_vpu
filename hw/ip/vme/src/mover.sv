// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

// Sequences tile-to-vector and vector-to-tile transfers. Tile geometry and
// accumulator steering remain outside this unit; this block owns request
// lifetime, VRF response buffering, word counting, and retirement.
module mover
  import vme_pkg::*;
(
  input  logic                                 clk_i,
  input  logic                                 rst_ni,

  input  move_req_t                            req_i,
  input  logic                                 t2v_accept_i,
  input  logic                                 t2v_commit_ready_i,
  output instruction_id_t                      t2v_id_o,
  output slice_t                               t2v_slice_o,
  output vrf_addr_t                            t2v_vrf_addr_o,
  output logic                                 t2v_busy_o,
  output logic                                 t2v_commit_valid_o,

  input  logic                                 v2t_accept_i,
  input  logic                                 v2t_commit_ready_i,
  output instruction_id_t                      v2t_id_o,
  output slice_t                               v2t_slice_o,
  output vrf_addr_t                            v2t_vrf_addr_o,

  output tile_count_t                          start_o,
  output tile_count_t                          elems_o,
  output logic                                 second_o,
  output logic                                 v2t_busy_o,
  output logic                                 v2t_commit_valid_o,

  input  logic                                 vrf_wvalid_i,
  input  logic                                 v2t_vrf_rgnt_i,
  input  logic                                 v2t_vrf_rvalid_i,
  input  vrf_data_t                            v2t_vrf_rdata_i,
  output logic                                 v2t_vrf_re_o,
  output logic                                 v2t_acc_wen_o,
  output logic                                 v2t_data_pending_o,
  output vrf_data_t                            v2t_acc_wdata_o
);

  `include "common_cells/registers.svh"

  // A move spans one clipped tile slice, even for an LMUL=8 register group.
  localparam int unsigned SliceWords = (VME_TILE_WORD_BYTES + VME_VRF_WORD_BYTES - 1) /
                                       VME_VRF_WORD_BYTES;
  localparam int unsigned WordIdxWidth = SliceWords > 1 ? $clog2(SliceWords) : 1;
  typedef logic [WordIdxWidth-1:0] word_idx_t;

  move_req_t t2v_req_q, v2t_req_q;
  word_idx_t last_word, t2v_last_q, v2t_last_q, t2v_word_q, v2t_word_q;
  logic t2v_busy_q, v2t_busy_q, t2v_last, v2t_last;
  logic t2v_retire, v2t_retire, t2v_advance, v2t_advance;
  logic v2t_capture, v2t_pending_q, v2t_outstanding_q;

  // The last element and its last byte are in the same VRF word.
  // Empty slices retire without a read. Their last index is unused.
  assign last_word = word_idx_t'(((int'(req_i.elems) - 1) << req_i.slice.tew) >>
                                $clog2(VME_VRF_WORD_BYTES));
  assign t2v_last = t2v_word_q == t2v_last_q;
  assign v2t_last = v2t_word_q == v2t_last_q;
  assign t2v_commit_valid_o = t2v_busy_q && (t2v_req_q.elems == 0 || (vrf_wvalid_i && t2v_last));
  assign v2t_commit_valid_o = v2t_busy_q && (v2t_req_q.elems == 0 || (v2t_acc_wen_o && v2t_last));
  assign t2v_retire = t2v_commit_valid_o && t2v_commit_ready_i;
  assign v2t_retire = v2t_commit_valid_o && v2t_commit_ready_i;
  assign t2v_advance = t2v_busy_q && vrf_wvalid_i && !t2v_last && t2v_req_q.elems != 0;
  assign v2t_advance = v2t_acc_wen_o && !v2t_last;

  // The controller can replace a retiring move in the same cycle.
  `FFL(t2v_req_q, req_i, t2v_accept_i, move_req_t'(0))
  `FFL(v2t_req_q, req_i, v2t_accept_i, move_req_t'(0))
  `FFL(t2v_last_q, last_word, t2v_accept_i, '0)
  `FFL(v2t_last_q, last_word, v2t_accept_i, '0)
  `FF(t2v_busy_q, t2v_accept_i || (t2v_busy_q && !t2v_retire), 1'b0)
  `FF(v2t_busy_q, v2t_accept_i || (v2t_busy_q && !v2t_retire), 1'b0)
  `FF(t2v_word_q, t2v_retire ? '0 : t2v_word_q + word_idx_t'(t2v_advance), '0)
  `FF(v2t_word_q, v2t_retire ? '0 : v2t_word_q + word_idx_t'(v2t_advance), '0)

  // A buffered word can be replaced on the cycle it reaches the accumulator.
  // A grant reserves the slot until the response arrives, possibly immediately.
  assign v2t_acc_wen_o = v2t_busy_q && v2t_pending_q && !t2v_busy_q;
  assign v2t_vrf_re_o = v2t_busy_q && v2t_req_q.elems != 0 && !v2t_outstanding_q &&
                       (!v2t_pending_q || (v2t_acc_wen_o && !v2t_last));
  assign v2t_capture = v2t_busy_q && v2t_vrf_rvalid_i && (!v2t_pending_q || v2t_acc_wen_o);
  `FF(v2t_outstanding_q, v2t_busy_q && !v2t_vrf_rvalid_i &&
                        (v2t_outstanding_q || v2t_vrf_rgnt_i), 1'b0)
  `FF(v2t_pending_q, v2t_capture || (v2t_busy_q && v2t_pending_q && t2v_busy_q), 1'b0)
  // Pending is reset, so the wide payload needs only a load enable.
  `FFLNR(v2t_acc_wdata_o, v2t_vrf_rdata_i, v2t_capture, clk_i)

  // The accumulator accepts one direction per cycle. Tile reads take priority.
  assign start_o  = t2v_busy_q ? t2v_req_q.vstart : v2t_req_q.vstart;
  assign elems_o  = t2v_busy_q ? t2v_req_q.elems  : v2t_req_q.elems;
  assign second_o = t2v_busy_q ? t2v_word_q[0]    : v2t_word_q[0];

  // A replacement read addresses the word after the buffered one.
  logic [WordIdxWidth:0] read_idx;
  assign read_idx = {1'b0, v2t_word_q} + v2t_pending_q;
  assign v2t_vrf_addr_o = (vrf_addr_t'(v2t_req_q.vreg) << $clog2(VME_WORDS_PER_VREG)) +
                          vrf_addr_t'(read_idx);
  assign t2v_vrf_addr_o = (vrf_addr_t'(t2v_req_q.vreg) << $clog2(VME_WORDS_PER_VREG)) +
                          vrf_addr_t'(t2v_word_q);

  assign t2v_id_o = t2v_req_q.id;
  assign t2v_slice_o = t2v_req_q.slice;
  assign t2v_busy_o = t2v_busy_q;
  assign v2t_id_o = v2t_req_q.id;
  assign v2t_slice_o = v2t_req_q.slice;
  assign v2t_busy_o = v2t_busy_q;
  assign v2t_data_pending_o = v2t_pending_q;

endmodule : mover
