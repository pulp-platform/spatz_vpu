// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

// Tile-memory command engine. The Spatz integration supplies decoded VTLE/VTSE
// commands and arbitrates this generic memory client with its vector LSU.
// Memory protocol details remain outside VME; this block owns tile traversal,
// unaligned packing, response tracking, and architectural completion.
module tile_lsu
  import vme_pkg::*;
#(
  parameter int unsigned NrMemPorts   = VME_NR_MEM_PORTS,
  parameter int unsigned TileEdge     = VME_TILE_EDGE,
  parameter int unsigned AccWordBytes = VME_ACC_WORD_BYTES,
  parameter int unsigned MemDataWidth = VME_MEM_DATA_WIDTH,
  parameter int unsigned MemDataBytes = MemDataWidth >> 3
) (
  input  logic                           clk_i,
  input  logic                           rst_ni,
  input  lsu_req_t                       req_i,
  input  logic                           req_valid_i,
  output logic                           req_ready_o,
  output response_t                      rsp_o,
  output logic                           rsp_valid_o,
  input  logic                           rsp_ready_i,
  output logic                           mem_finished_o,
  output logic                           mem_store_finished_o,

  output tile_mem_req_t [NrMemPorts-1:0] mem_req_o,
  output logic          [NrMemPorts-1:0] mem_req_valid_o,
  input  logic          [NrMemPorts-1:0] mem_req_ready_i,
  input  tile_mem_rsp_t [NrMemPorts-1:0] mem_rsp_i,
  input  logic          [NrMemPorts-1:0] mem_rsp_valid_i,

  output logic                           tile_wvalid_o,
  output tile_write_req_t                tile_w_req_o,
  input  logic                           tile_wready_i,
  output logic                           tile_rvalid_o,
  output tile_read_req_t                 tile_r_req_o,
  input  tile_word_t                     tile_rdata_i,
  input  logic                           tile_rready_i
);

  localparam int unsigned TileBytes = TileEdge * AccWordBytes;
  localparam int unsigned MaxChunks = (TileBytes + (MemDataBytes << 1) - 2) /
                                      MemDataBytes;
  localparam int unsigned Groups      = (MaxChunks + NrMemPorts - 1) / NrMemPorts;
  localparam int unsigned GroupW      = Groups > 1 ? $clog2(Groups) : 1;
  localparam int unsigned ByteCountW  = $clog2(TileBytes + 1);
  localparam int unsigned MemByteOffW = $clog2(MemDataBytes);
  localparam int unsigned AlignedBytes = MaxChunks * MemDataBytes;

  typedef logic [ByteCountW-1:0] byte_count_t;
  typedef logic [GroupW-1:0] group_t;
  typedef logic [AlignedBytes-1:0] byte_mask_t;
  typedef logic [MaxChunks-1:0][MemDataWidth-1:0] aligned_data_t;
  typedef logic [MaxChunks-1:0][MemDataBytes-1:0] aligned_mask_t;
  typedef enum logic [2:0] {
    Idle,
    Gather,
    MemoryRequest,
    Commit,
    Complete
  } state_e;

  state_e state_d, state_q;
  lsu_req_t req_d, req_q;
  tile_word_t data_d, data_q;
  // A column slice visits one accumulator row at a time.
  tile_dim_t row_idx_d, row_idx_q;
  byte_count_t bytes;
  group_t group_d, group_q;
  logic [NrMemPorts-1:0] accepted_d, accepted_q, pending_d, pending_q;
  logic [NrMemPorts-1:0] active_ports;
  logic [MemByteOffW-1:0] head_offset;
  mem_addr_t base_aligned;
  aligned_data_t store_data, response_data;
  aligned_mask_t byte_enable, response_enable;
  tile_word_t load_data;
  logic [TileBytes-1:0] valid_bytes, load_enable;
  logic more_groups;

  assign bytes = byte_count_t'(req_q.elems) << req_q.slice.tew;
  assign head_offset = req_q.addr[MemByteOffW-1:0];
  assign base_aligned = (req_q.addr >> MemByteOffW) << MemByteOffW;

  // Align the whole slice once. An unaligned full row needs one extra
  // memory word, served by port zero of the next group on eight ports.
  for (genvar b = 0; b < TileBytes; b++) begin : gen_valid_bytes
    assign valid_bytes[b] = b < bytes;
  end
  assign byte_enable = byte_mask_t'(valid_bytes) << head_offset;
  assign store_data = aligned_data_t'(data_q) << (int'(head_offset) << 3);
  assign load_data = tile_word_t'(response_data >> (int'(head_offset) << 3));
  // Apply the length mask after realignment, in parallel with response selection.
  assign load_enable = TileBytes'(response_enable >> head_offset) & valid_bytes;

  always_comb begin : memory_requests
    mem_req_o = '0;
    mem_req_valid_o = '0;
    active_ports = '0;
    more_groups = 1'b0;
    for (int unsigned chunk = 0; chunk < MaxChunks; chunk++) begin
      int unsigned port;
      port = chunk % NrMemPorts;
      if (chunk / NrMemPorts > group_q && (|byte_enable[chunk]))
        more_groups = 1'b1;
      if (state_q == MemoryRequest && chunk / NrMemPorts == group_q &&
          (|byte_enable[chunk])) begin
        active_ports[port] = 1'b1;
        mem_req_valid_o[port] = !accepted_q[port];
        mem_req_o[port].addr = base_aligned + mem_addr_t'(chunk * MemDataBytes);
        mem_req_o[port].write = !req_q.load;
        if (!req_q.load) begin
          mem_req_o[port].strb = byte_enable[chunk];
          for (int unsigned b = 0; b < MemDataBytes; b++)
            if (byte_enable[chunk][b])
              mem_req_o[port].data[(b << 3) +: 8] = store_data[chunk][(b << 3) +: 8];
        end
      end
    end
  end

  // Only the bytes of returning ports update the row buffer.
  always_comb begin : gather_responses
    response_data = '0;
    response_enable = '0;
    for (int unsigned chunk = 0; chunk < MaxChunks; chunk++) begin
      int unsigned port;
      port = chunk % NrMemPorts;
      if (chunk / NrMemPorts == group_q && pending_q[port] && mem_rsp_valid_i[port]) begin
        response_data[chunk] = mem_rsp_i[port].data;
        response_enable[chunk] = '1;
      end
    end
  end

  always_comb begin : tile_requests
    tile_rvalid_o = 1'b0;
    tile_r_req_o = '0;
    tile_r_req_o.idx = req_q.slice.tile_id;
    tile_r_req_o.tew = req_q.slice.tew;
    tile_r_req_o.row = req_q.slice.is_row ?
                       req_q.slice.index : row_idx_q;
    tile_r_req_o.col = req_q.slice.is_row ?
                       tile_dim_t'(0) : req_q.slice.index;
    tile_r_req_o.elems = req_q.slice.is_row ? req_q.elems : tile_count_t'(1);

    tile_wvalid_o = 1'b0;
    tile_w_req_o = '0;
    tile_w_req_o.idx = tile_r_req_o.idx;
    tile_w_req_o.tew = tile_r_req_o.tew;
    tile_w_req_o.row = tile_r_req_o.row;
    tile_w_req_o.col = tile_r_req_o.col;
    tile_w_req_o.elems = tile_r_req_o.elems;
    if (req_q.slice.is_row) begin
      tile_w_req_o.data = data_q;
    end else begin
      unique case (req_q.slice.tew)
        EW_8:    tile_w_req_o.data[7:0] = data_q[row_idx_q*8 +: 8];
        EW_16:   tile_w_req_o.data[15:0] = data_q[row_idx_q*16 +: 16];
        default: tile_w_req_o.data[31:0] = data_q[row_idx_q*32 +: 32];
      endcase
    end

    if (req_valid_i && req_ready_o &&
        !req_i.load && req_i.elems != 0) begin
      tile_rvalid_o = 1'b1;
      tile_r_req_o.idx = req_i.slice.tile_id;
      tile_r_req_o.tew = req_i.slice.tew;
      tile_r_req_o.row = req_i.slice.is_row ?
                         req_i.slice.index : tile_dim_t'(0);
      tile_r_req_o.col = req_i.slice.is_row ?
                         tile_dim_t'(0) : req_i.slice.index;
      tile_r_req_o.elems = req_i.slice.is_row ? req_i.elems : tile_count_t'(1);
    end else if ((state_q == Gather) && !req_q.load) begin
      tile_rvalid_o = 1'b1;
    end
    if ((state_q == Commit) && req_q.load)
      tile_wvalid_o = 1'b1;
  end

  assign req_ready_o = state_q == Idle;

  always_comb begin : next_state
    state_d = state_q;
    req_d = req_q;
    data_d = data_q;
    row_idx_d = row_idx_q;
    group_d = group_q;
    accepted_d = accepted_q;
    pending_d = pending_q;

    rsp_o.id = req_q.id;
    rsp_valid_o = (state_q == Complete);
    mem_finished_o = rsp_valid_o && rsp_ready_i;
    mem_store_finished_o = mem_finished_o && !req_q.load;

    if (req_valid_i && req_ready_o) begin
      req_d = req_i;
      data_d = '0;
      row_idx_d = '0;
      group_d = '0;
      accepted_d = '0;
      pending_d = '0;
      if (req_i.elems == 0)
        state_d = Complete;
      else
        state_d = req_i.load ? MemoryRequest : Gather;
    end

    // A store can consume its first tile beat on the dispatch cycle.
    if (tile_rvalid_o && tile_rready_i) begin
      if (req_d.slice.is_row) begin
        data_d = tile_rdata_i;
        state_d = MemoryRequest;
      end else begin
        unique case (req_d.slice.tew)
          EW_8:    data_d[tile_r_req_o.row*8 +: 8] = tile_rdata_i[7:0];
          EW_16:   data_d[tile_r_req_o.row*16 +: 16] = tile_rdata_i[15:0];
          default: data_d[tile_r_req_o.row*32 +: 32] = tile_rdata_i[31:0];
        endcase
        if (tile_count_t'(tile_r_req_o.row) + 1'b1 >= req_d.elems) begin
          row_idx_d = '0;
          state_d = MemoryRequest;
        end else begin
          row_idx_d = tile_r_req_o.row + 1'b1;
        end
      end
    end

    unique case (state_q)
      Idle, Gather: ;

      MemoryRequest: begin
        accepted_d = accepted_q | (mem_req_valid_o & mem_req_ready_i);
        pending_d = (pending_q & ~mem_rsp_valid_i) | (mem_req_valid_o & mem_req_ready_i);
        if (req_q.load) begin
          for (int unsigned b = 0; b < TileBytes; b++)
            if (load_enable[b])
              data_d[(b << 3) +: 8] = load_data[(b << 3) +: 8];
        end
        if ((accepted_d == active_ports) && (pending_d == '0)) begin
          if (more_groups) begin
            group_d = group_q + 1'b1;
            accepted_d = '0;
          end else if (req_q.load) begin
            row_idx_d = '0;
            state_d = Commit;
          end else begin
            rsp_valid_o = 1'b1;
            mem_finished_o = rsp_ready_i;
            mem_store_finished_o = rsp_ready_i;
            state_d = rsp_ready_i ? Idle : Complete;
          end
        end
      end

      Commit: begin
        if (tile_wvalid_o && tile_wready_i) begin
          if (req_q.slice.is_row ||
              ((tile_count_t'(row_idx_q) + 1'b1) >= req_q.elems)) begin
            state_d = Complete;
          end else begin
            row_idx_d = row_idx_q + 1'b1;
          end
        end
      end

      Complete: begin
        if (rsp_valid_o && rsp_ready_i) state_d = Idle;
      end

      default: state_d = Idle;
    endcase
  end

  // Acceptance initializes the payload before any memory or tile write.
  always_ff @(posedge clk_i) begin
    data_q <= data_d;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q <= Idle;
      req_q <= '0;
      row_idx_q <= '0;
      group_q <= '0;
      accepted_q <= '0;
      pending_q <= '0;
    end else begin
      state_q <= state_d;
      req_q <= req_d;
      row_idx_q <= row_idx_d;
      group_q <= group_d;
      accepted_q <= accepted_d;
      pending_q <= pending_d;
    end
  end

endmodule : tile_lsu
