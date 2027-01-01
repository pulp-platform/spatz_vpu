// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

// VME-local logical-tile dependency scoreboard. Architectural register
// dependencies remain the host controller's responsibility.
module tile_scoreboard
  import vme_pkg::*;
(
  input  logic                                     clk_i,
  input  logic                                     rst_ni,
  input  request_t                                 dispatch_req_i,
  input  logic                                     dispatch_valid_i,
  input  logic            [VME_NR_COMPLETIONS-1:0] complete_valid_i,
  input  instruction_id_t [VME_NR_COMPLETIONS-1:0] complete_id_i,
  output deps_t                                    issue_ready_o
);

  tile_mask_t access_tiles, read_tiles, write_tiles;
  mt_t access_tile;
  tile_mask_t writer_valid_d, writer_valid_q;
  tile_mask_t writer_is_mac_d, writer_is_mac_q;
  instruction_id_t [VME_NR_LOGICAL_TILES-1:0] writer_id_d, writer_id_q;
  // Each outstanding non-MAC reader owns one aligned tile range.
  // Store its base and mask once per ID instead of a bit per tile and ID.
  deps_t reader_valid_q;
  mt_t [VME_NR_INFLIGHT-1:0] reader_base_q, reader_mask_q;
  mt_t access_mask;
  logic reader_dispatch;
  deps_t dispatch_deps, completed;
  deps_t [VME_NR_INFLIGHT-1:0] waiting_q;

  // Compare the significant tile bits directly. Each wider view owns
  // an aligned group of TEW8 slices, including noncanonical TSS aliases.
  assign access_tile = dispatch_req_i.op_vme.tss.tile_valid ?
                       dispatch_req_i.op_vme.tss.tile_id : dispatch_req_i.mtd;
  always_comb begin
    unique case (dispatch_req_i.op_vme.tew)
      EW_8:    access_mask = '1;
      EW_16:   access_mask = mt_t'('1) << 1;
      EW_32:   access_mask = mt_t'('1) << 2;
      default: access_mask = '0;
    endcase
  end
  for (genvar tile = 0; tile < VME_NR_LOGICAL_TILES; tile++) begin : gen_access
    assign access_tiles[tile] = ((access_tile ^ mt_t'(tile)) & access_mask) == '0;
  end

  always_comb begin : access_decode
    read_tiles = '0;
    write_tiles = '0;
    if (dispatch_req_i.is_tile_mem) begin
      if (dispatch_req_i.tile_mem_load)
        write_tiles = access_tiles;
      else
        read_tiles = access_tiles;
    end else if (dispatch_req_i.op_vme.is_mac) begin
      read_tiles = access_tiles;
      write_tiles = access_tiles;
    end else if (dispatch_req_i.op_vme.tss.tile_valid && dispatch_req_i.use_vd) begin
      read_tiles = access_tiles;
    end else if (dispatch_req_i.op_vme.tss.tile_valid && dispatch_req_i.use_vs2) begin
      write_tiles = access_tiles;
    end else if (dispatch_req_i.op_vme.is_zero_tile) begin
      write_tiles = access_tiles;
    end else if (dispatch_req_i.op_vme.is_discard) begin
      write_tiles = '1;
    end
  end

  // MACs issue in queue order and use accumulator forwarding. Other
  // producers must complete before a dependent access to any alias.
  tile_mask_t wait_writer;
  for (genvar tile = 0; tile < VME_NR_LOGICAL_TILES; tile++) begin : gen_writer
    assign wait_writer[tile] = (read_tiles[tile] || write_tiles[tile]) &&
        writer_valid_q[tile] && !(dispatch_req_i.op_vme.is_mac && writer_is_mac_q[tile]);
  end

  assign reader_dispatch = dispatch_valid_i && (|read_tiles) && !dispatch_req_i.op_vme.is_mac;

  // A queued command owns its host ID until issue. Clear dependencies
  // in place so a recycled producer ID cannot re-block an older consumer.
  // Only registered state drives issue, including on same-cycle completion.
  for (genvar id = 0; id < VME_NR_INFLIGHT; id++) begin : gen_waiting
    logic [VME_NR_COMPLETIONS-1:0] hits;
    tile_mask_t hazards;
    logic selected, reader_hit;
    assign selected = dispatch_req_i.id == id;
    for (genvar tile = 0; tile < VME_NR_LOGICAL_TILES; tile++) begin : gen_hazard
      assign hazards[tile] = wait_writer[tile] && writer_id_q[tile] == id;
    end
    // Discard writes all tiles. Otherwise only compare bits that are
    // significant in both the incoming and outstanding TEW views.
    assign reader_hit = reader_valid_q[id] && (|write_tiles) &&
        ((&write_tiles) || (((access_tile ^ reader_base_q[id]) &
                              access_mask & reader_mask_q[id]) == '0));
    assign dispatch_deps[id] = !selected && (reader_hit || (|hazards));

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni)
        reader_valid_q[id] <= 1'b0;
      else if (reader_dispatch && selected)
        reader_valid_q[id] <= 1'b1;
      else if (completed[id])
        reader_valid_q[id] <= 1'b0;
    end
    always_ff @(posedge clk_i) begin
      if (reader_dispatch && selected) begin
        reader_base_q[id] <= access_tile;
        reader_mask_q[id] <= access_mask;
      end
    end

    for (genvar port = 0; port < VME_NR_COMPLETIONS; port++) begin : gen_hit
      assign hits[port] = complete_valid_i[port] && complete_id_i[port] == id;
    end
    assign completed[id] = |hits;
    assign issue_ready_o[id] = !(|waiting_q[id]);

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni)
        waiting_q[id] <= '0;
      else if (dispatch_valid_i && selected)
        waiting_q[id] <= dispatch_deps & ~completed;
      else
        waiting_q[id] <= waiting_q[id] & ~completed;
    end
  end

  always_comb begin : scoreboard_update
    writer_is_mac_d = writer_is_mac_q;
    writer_id_d = writer_id_q;
    for (int unsigned tile = 0; tile < VME_NR_LOGICAL_TILES; tile++) begin
      writer_valid_d[tile] = writer_valid_q[tile] && !completed[writer_id_q[tile]];
    end

    if (dispatch_valid_i) begin
      for (int unsigned tile = 0; tile < VME_NR_LOGICAL_TILES; tile++) begin
        if (write_tiles[tile]) begin
          writer_valid_d[tile] = 1'b1;
          writer_is_mac_d[tile] = dispatch_req_i.op_vme.is_mac;
          writer_id_d[tile] = dispatch_req_i.id;
        end
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      writer_valid_q <= '0;
      writer_is_mac_q <= '0;
      writer_id_q <= '0;
    end else begin
      writer_valid_q <= writer_valid_d;
      writer_is_mac_q <= writer_is_mac_d;
      writer_id_q <= writer_id_d;
    end
  end

endmodule : tile_scoreboard
