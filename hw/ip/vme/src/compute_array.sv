// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

// Distributed compute array. Every PE contains its arithmetic datapath and its
// local accumulator, so the MAC feedback path never leaves the PE hierarchy.
module compute_array
  import vme_pkg::*;
  import fpnew_pkg::*;
#(
  parameter int unsigned ComputeEdge       = VME_COMPUTE_EDGE,
  parameter int unsigned TileEdge          = VME_TILE_EDGE,
  parameter int unsigned AccWordWidth      = VME_ACC_WORD_WIDTH,
  parameter int unsigned AccWordBytes      = AccWordWidth >> 3,
  parameter int unsigned BeatsPerTile      = (TileEdge / ComputeEdge) ** 2,
  parameter int unsigned MaxVregGroupWords = VME_MAX_VREG_GROUP_WORDS,
  parameter int unsigned NumPipeRegs       = VME_NUM_PIPE_REGS,
  parameter bit          EnableFMA16       = VME_ENABLE_FMA16,
  parameter bit          EnableFMA32       = VME_ENABLE_FMA32,
  parameter bit          FullWordMacOnly   = 1'b0
) (
  input  logic                                                       clk_i,
  input  logic                                                       rst_ni,

  input  logic                                                       compute_valid_i,
  input  instruction_id_t                                            compute_id_i,
  input  mt_t                                                        compute_tile_i,
  input  logic [((BeatsPerTile > 1) ? $clog2(BeatsPerTile) : 1)-1:0] compute_beat_i,
  input  logic                                                       compute_completion_i,
  input  logic                                                       compute_sdotp_i,
  input  vew_e                                                       compute_sew_i,
  input  vew_e                                                       compute_tew_i,
  input  logic [ComputeEdge-1:0][AccWordWidth-1:0]                   x_operand_i,
  input  logic [ComputeEdge-1:0][AccWordWidth-1:0]                   w_operand_i,
  input  logic [ComputeEdge-1:0]                                     row_active_i,
  input  logic [ComputeEdge-1:0]                                     col_active_i,

  input  move_req_t                                                  t2v_req_i,
  input  logic                                                       t2v_busy_i,
  input  logic [$clog2(MaxVregGroupWords)-1:0]                       t2v_word_idx_i,
  output vrf_data_t                                                  t2v_data_o,
  output vrf_be_t                                                    t2v_be_o,

  input  move_req_t                                                  v2t_req_i,
  input  logic                                                       v2t_write_i,
  input  logic [$clog2(MaxVregGroupWords)-1:0]                       v2t_word_idx_i,
  input  vrf_data_t                                                  v2t_data_i,

  input  tile_mask_t                                                 clear_tiles_i,

  input  logic                                                       tile_wvalid_i,
  input  tile_write_req_t                                            tile_w_req_i,
  input  logic                                                       tile_w_blocked_i,
  output logic                                                       tile_wready_o,
  input  logic                                                       tile_rvalid_i,
  input  tile_read_req_t                                             tile_r_req_i,
  input  logic                                                       tile_r_blocked_i,
  output logic                                                       tile_rready_o,
  output tile_word_t                                                 tile_rdata_o,

  output logic [VME_NR_LOGICAL_TILES-1:0][BeatsPerTile-1:0]          pipe_tile_busy_o,
  output logic                                                       pipe_busy_o,
  output logic                                                       result_valid_o,
  output logic                                                       result_completion_o,
  output instruction_id_t                                            result_id_o,
  output mt_t                                                        result_tile_o,
  output logic [((BeatsPerTile > 1) ? $clog2(BeatsPerTile) : 1)-1:0] result_beat_o
);

  localparam int unsigned BeatsPerEdge     = TileEdge / ComputeEdge;
  localparam int unsigned AccMaskWidth     = AccWordBytes;
  localparam int unsigned TileBeatWidth    = BeatsPerTile > 1 ? $clog2(BeatsPerTile) : 1;
  localparam int unsigned NrAccBankedTiles = VME_NR_LOGICAL_TILES / AccWordBytes;
  localparam int unsigned AccDepth         = NrAccBankedTiles * BeatsPerTile;
  localparam int unsigned GroupAddrW       = AccDepth > BeatsPerEdge ?
                                             $clog2(AccDepth / BeatsPerEdge) : 1;
  localparam int unsigned AccAddrW         = AccDepth > 1 ? $clog2(AccDepth) : 1;
  localparam int unsigned AccTileIdxW      = NrAccBankedTiles > 1 ?
                                              $clog2(NrAccBankedTiles) : 1;
  localparam int unsigned AccByteIdxW = AccWordBytes > 1 ? $clog2(AccWordBytes) : 1;

  typedef struct packed {
    logic valid;
    logic completion;
    logic fma16, fma32;
    instruction_id_t id;
    mt_t tile;
    logic [TileBeatWidth-1:0] beat;
    logic [AccMaskWidth-1:0] mask;
    logic [ComputeEdge-1:0] row_active, col_active;
  } pipe_tag_t;

  logic operand_clk, fpu_clk, fma16_clk, fma32_clk, sdotp_clk;
  logic [ComputeEdge-1:0][AccWordWidth-1:0] x_operand_q, w_operand_q;
  logic [ComputeEdge-1:0][ComputeEdge-1:0][AccWordWidth-1:0] addend_q;
  pipe_tag_t [NumPipeRegs-1:0] pipe_tag_d, pipe_tag_q;
  pipe_tag_t pipe_tag_in;
  logic [AccTileIdxW-1:0] compute_acc_tile, result_acc_tile;
  logic [AccByteIdxW-1:0] compute_byte_offset, result_byte_offset;
  logic [AccMaskWidth-1:0] read_mask, result_mask;
  logic [AccAddrW-1:0] compute_acc_raddr, result_acc_waddr;
  logic result_forward;
  logic [ComputeEdge-1:0][ComputeEdge-1:0][BeatsPerEdge-1:0][AccWordWidth-1:0]
      mover_acc_rdata, mover_acc_wdata, tlsu_acc_rdata, tlsu_acc_wdata;
  logic [ComputeEdge-1:0][ComputeEdge-1:0][BeatsPerEdge-1:0][AccMaskWidth-1:0]
      mover_acc_wen, tlsu_acc_wen;
  logic [GroupAddrW-1:0] mover_acc_addr, tlsu_acc_addr;
  localparam int unsigned MoveLanes = TileEdge < VME_VRF_WORD_BYTES ?
                                     TileEdge : VME_VRF_WORD_BYTES;
  slice_t move_slice;
  tile_count_t move_elems, move_start;
  logic move_second;
  tile_dim_t move_base;
  logic [MoveLanes-1:0] move_enable;
  tile_dim_t move_row, move_col;
  logic [AccByteIdxW-1:0] move_byte;
  vrf_be_t move_mask;
  vrf_data_t move_read, move_write;

  mt_t tile_access_tile;
  tile_dim_t tile_access_row, tile_access_col;
  tile_count_t tile_access_elems;
  vew_e tile_access_tew;
  tile_dim_t tile_base_row, tile_base_col;
  logic tile_single;
  logic [TileEdge-1:0] tile_selected;
  tile_word_t tile_write_data, tile_read_data;
  logic [VME_TILE_WORD_BYTES-1:0] tile_write_mask, tile_byte_enable;

  localparam bit SharedProduct = EnableFMA32 && NumPipeRegs == 4;
  localparam int unsigned SelectStage = NumPipeRegs - (SharedProduct ? 2 : 1);

  // One local control branch per PE row. The root drives ComputeEdge branches
  // and each branch drives ComputeEdge PEs, keeping fanout below 32.
  (* keep = "true" *) logic [ComputeEdge-1:0] fma16_select_row, fma32_select_row;
  (* keep = "true" *) logic [ComputeEdge-1:0] forward_row, result_write_row;
  (* keep = "true" *) logic [ComputeEdge-1:0][AccAddrW-1:0] mac_acc_raddr_row;
  (* keep = "true" *) logic [ComputeEdge-1:0][AccAddrW-1:0] mac_acc_waddr_row;
  (* keep = "true" *) logic [ComputeEdge-1:0][GroupAddrW-1:0] mover_acc_addr_row;
  (* keep = "true" *) logic [ComputeEdge-1:0][GroupAddrW-1:0] tlsu_acc_addr_row;
  (* keep = "true" *) logic [ComputeEdge-1:0][AccByteIdxW-1:0]
      acc_read_byte_offset_row;
  (* keep = "true" *) logic [ComputeEdge-1:0][AccByteIdxW-1:0]
      acc_write_byte_offset_row;
  (* keep = "true" *) logic [ComputeEdge-1:0][AccMaskWidth-1:0] acc_read_mask_row;
  (* keep = "true" *) logic [ComputeEdge-1:0][AccMaskWidth-1:0] acc_write_mask_row;

  for (genvar branch = 0; branch < ComputeEdge; branch++) begin : gen_control_branch
    assign fma16_select_row[branch] = pipe_tag_q[NumPipeRegs-1].fma16;
    assign fma32_select_row[branch] = pipe_tag_q[SelectStage].fma32;
    assign forward_row[branch] = result_forward;
    assign result_write_row[branch] = result_valid_o;
    assign mac_acc_raddr_row[branch] = compute_acc_raddr;
    assign mac_acc_waddr_row[branch] = result_acc_waddr;
    assign mover_acc_addr_row[branch] = mover_acc_addr;
    assign tlsu_acc_addr_row[branch] = tlsu_acc_addr;
    assign acc_read_byte_offset_row[branch] = compute_byte_offset;
    assign acc_write_byte_offset_row[branch] = result_byte_offset;
    assign acc_read_mask_row[branch] = read_mask;
    assign acc_write_mask_row[branch] = result_mask;
  end

  assign compute_acc_tile = AccTileIdxW'(compute_tile_i / AccWordBytes);
  assign compute_byte_offset = FullWordMacOnly ? '0 : AccByteIdxW'(compute_tile_i % AccWordBytes);
  // Decode width in parallel with halfword selection. Byte b is present
  // when the element contains at least b+1 bytes.
  logic [AccMaskWidth-1:0] element_mask;
  for (genvar b = 0; b < AccMaskWidth; b++) begin : gen_element_mask
    assign element_mask[b] = int'(compute_tew_i) >= $clog2(b + 1);
  end
  assign read_mask = FullWordMacOnly ? '1 : element_mask << compute_byte_offset[0];
  assign compute_acc_raddr = AccAddrW'(compute_acc_tile * BeatsPerTile + compute_beat_i);

  assign result_acc_tile = AccTileIdxW'(result_tile_o / AccWordBytes);
  assign result_byte_offset = FullWordMacOnly ? '0 : AccByteIdxW'(result_tile_o % AccWordBytes);
  assign result_mask = FullWordMacOnly ? '1 : pipe_tag_q[NumPipeRegs-1].mask;
  assign result_acc_waddr = AccAddrW'(result_acc_tile * BeatsPerTile + result_beat_o);
  assign result_forward = result_valid_o && (result_tile_o == compute_tile_i) &&
                          (result_beat_o == compute_beat_i);

  // Writeback uses the original byte positions in the accumulator word.
  assign pipe_tag_in = '{
    valid      : compute_valid_i,
    completion : compute_valid_i && compute_completion_i,
    fma16      : EnableFMA16 && !compute_sdotp_i && compute_sew_i == EW_16 && compute_tew_i == EW_16,
    fma32      : EnableFMA32 && !compute_sdotp_i && compute_sew_i == EW_32 && compute_tew_i == EW_32,
    id         : compute_id_i,
    tile       : compute_tile_i,
    beat       : compute_beat_i,
    mask       : read_mask << ((compute_byte_offset >> 1) << 1),
    row_active : row_active_i,
    col_active : col_active_i
  };
  assign pipe_tag_d = {pipe_tag_q[NumPipeRegs-2:0], pipe_tag_in};

  always_comb begin : pipe_occupancy
    pipe_tile_busy_o = '0;
    pipe_busy_o = 1'b0;
    for (int unsigned stage = 0; stage < NumPipeRegs; stage++) begin
      if (pipe_tag_q[stage].valid) begin
        pipe_busy_o = 1'b1;
        pipe_tile_busy_o[pipe_tag_q[stage].tile][pipe_tag_q[stage].beat] = 1'b1;
      end
    end
  end

  assign result_valid_o = pipe_tag_q[NumPipeRegs-1].valid;
  assign result_completion_o = pipe_tag_q[NumPipeRegs-1].completion;
  assign result_id_o = pipe_tag_q[NumPipeRegs-1].id;
  assign result_tile_o = pipe_tag_q[NumPipeRegs-1].tile;
  assign result_beat_o = pipe_tag_q[NumPipeRegs-1].beat;


  // The mover blocks VRF-to-tile writes while a tile-to-VRF read is active.
  // Both directions therefore use the same coordinates and element mask.
  // Each word starts on a lane-group boundary. Only enabled lanes are valid.
  assign move_slice = t2v_busy_i ? t2v_req_i.slice : v2t_req_i.slice;
  assign move_start = t2v_busy_i ? t2v_req_i.vstart : v2t_req_i.vstart;
  assign move_elems = t2v_busy_i ? t2v_req_i.elems : v2t_req_i.elems;
  // Only TEW32 spans two VRF words in the 16-element configuration.
  assign move_second = t2v_busy_i ? t2v_word_idx_i[0] : v2t_word_idx_i[0];
  assign move_base = move_second && move_slice.tew == EW_32 ? tile_dim_t'(8) : '0;
  assign mover_acc_addr = GroupAddrW'((move_slice.tile_id / AccWordBytes) * BeatsPerEdge +
                                 move_row / ComputeEdge);

  // Decode the first lane. All remaining lanes follow fixed permutations
  // within the same accumulator group.
  tile_address_decoder #(
    .TileEdge     (TileEdge),
    .AccWordBytes (AccWordBytes),
    .AccTileIdxW  (AccTileIdxW),
    .AccByteIdxW  (AccByteIdxW)
  ) i_move_address (
    .tile_i              (move_slice.tile_id),
    .row_i               (move_slice.is_row ? move_slice.index : move_base),
    .col_i               (move_slice.is_row ? move_base : move_slice.index),
    .tew_i               (move_slice.tew),
    .acc_tile_o          (),
    .physical_row_o      (move_row),
    .physical_col_o      (move_col),
    .word_byte_o         (move_byte),
    .state_byte_offset_o ()
  );

  for (genvar lane = 0; lane < MoveLanes; lane++) begin : gen_move_enable
    tile_dim_t elem;
    assign elem = move_base + tile_dim_t'(lane);
    assign move_enable[lane] = elem >= move_start && elem < move_elems;
  end

  always_comb begin : mover_mask
    move_mask = '0;
    unique case (move_slice.tew)
      EW_8: move_mask[MoveLanes-1:0] = move_enable;
      EW_16: for (int lane = 0; lane < MoveLanes; lane++)
        move_mask[lane*2 +: 2] = {2{move_enable[lane]}};
      EW_32: for (int lane = 0; lane < VME_VRF_WORD_BYTES / 4; lane++)
        move_mask[lane*4 +: 4] = {4{move_enable[lane]}};
      default: ;
    endcase
  end

  assign t2v_be_o = t2v_busy_i ? move_mask : '0;
  for (genvar b = 0; b < VME_VRF_WORD_BYTES; b++) begin : gen_move_byte
    assign t2v_data_o[(b << 3) +: 8] = t2v_be_o[b] ? move_read[(b << 3) +: 8] : '0;
    assign move_write[(b << 3) +: 8] = v2t_write_i && move_mask[b] ?
                                        v2t_data_i[(b << 3) +: 8] : '0;
  end

  // Align each column lane once before distributing it to the PEs.
  logic [MoveLanes-1:0][31:0] column_data;
  logic [MoveLanes-1:0][3:0] column_mask;
  for (genvar lane = 0; lane < MoveLanes; lane++) begin : gen_column_lane
    logic [15:0] value;
    logic [3:0] mask;
    assign value = move_slice.tew == EW_8 ? {8'b0, move_write[(lane << 3) +: 8]} :
                                            move_write[lane*16 +: 16];
    assign mask = move_slice.tew == EW_8 ? 4'b0001 : 4'b0011;
    assign column_data[lane] = {16'b0, value} << (int'(move_byte) << 3);
    assign column_mask[lane] = move_enable[lane] ? mask << move_byte : '0;
  end

  // Physical rows come in pairs. For a row move, TEW16 uses both
  // words in a pair. For a column move, TEW16 selects one row from
  // each pair and four consecutive columns. All indices below the
  // selected group are static permutations of the PE coordinates.
  always_comb begin : mover_routes
    logic [TileEdge-1:0][1:0][31:0] row_pair;
    logic [TileEdge/4-1:0][1:0][31:0] narrow_pair;
    logic [TileEdge/4-1:0][7:0][3:0][31:0] col_groups;
    logic [7:0][3:0][31:0] col_group;

    logic [7:0][3:0][31:0] col_write;
    logic [7:0][3:0][3:0] col_mask;

    // Column moves repeat the same four source lanes across column groups.
    col_write = '0;
    col_mask = '0;
    for (int r = 0; r < 8; r++) begin
      for (int c = 0; c < 4; c++) begin
        int unsigned lane8, lane16;
        lane8 = r*2 + c % 2;
        lane16 = (r / 2)*4 + c;
        unique case (move_slice.tew)
          EW_8: if (c / 2 == move_col[1]) begin
            col_write[r][c] = column_data[lane8];
            col_mask[r][c] = column_mask[lane8];
          end
          EW_16: if (r % 2 == move_row[0]) begin
            col_write[r][c] = column_data[lane16];
            col_mask[r][c] = column_mask[lane16];
          end
          EW_32: if (c == move_col[1:0]) begin
            col_write[r][c] = move_write[r*32 +: 32];
            col_mask[r][c] = move_mask[r*4 +: 4];
          end
          default: ;
        endcase
      end
    end

    col_groups = '0;
    for (int col = 0; col < TileEdge; col++) begin
      logic [(ComputeEdge+1)/2-1:0][1:0][31:0] pairs;
      logic narrow_col, same_group;
      logic [1:0][31:0] row_write;
      logic [1:0][3:0] row_mask;
      pairs = '0;
      narrow_col = col % 4 == move_col[1:0];
      same_group = col / 4 == move_col / 4;

      // Only TEW16 needs a distinct source for each row in a pair.
      row_write = '0;
      row_mask = '0;
      unique case (move_slice.tew)
        EW_8: if (narrow_col) begin
          row_write = {2{move_write[(col / 4)*32 +: 32]}};
          row_mask = {2{move_mask[(col / 4)*4 +: 4]}};
        end
        EW_16: if (narrow_col) begin
          row_write = move_write[(col / 4)*64 +: 64];
          row_mask = move_mask[(col / 4)*8 +: 8];
        end
        EW_32: if (col / 8 == move_col[3]) begin
          row_write = {2{move_write[(col % 8)*32 +: 32]}};
          row_mask = {2{move_mask[(col % 8)*4 +: 4]}};
        end
        default: ;
      endcase

      for (int row = 0; row < ComputeEdge; row++) begin
        logic [3:0] mask;
        logic same_pair, same_half, row_sel, col_sel;
        same_pair = row / 2 == (move_row % ComputeEdge) / 2;
        same_half = row / 8 == (move_row % ComputeEdge) / 8;
        row_sel = move_slice.is_row && same_pair &&
                  (move_slice.tew == EW_16 || row % 2 == move_row[0]);
        col_sel = !move_slice.is_row && same_half && same_group;

        pairs[row / 2][row % 2] = mover_acc_rdata[row][col % ComputeEdge][col / ComputeEdge];
        col_groups[col / 4][row % 8][col % 4] |= {32{same_half}} & pairs[row / 2][row % 2];

        mover_acc_wdata[row][col % ComputeEdge][col / ComputeEdge] =
            ({32{row_sel}} & row_write[row % 2]) |
            ({32{col_sel}} & col_write[row % 8][col % 4]);
        mask = ({4{row_sel}} & row_mask[row % 2]) |
               ({4{col_sel}} & col_mask[row % 8][col % 4]);
        mover_acc_wen[row][col % ComputeEdge][col / ComputeEdge] = v2t_write_i ? mask : '0;
      end
      row_pair[col] = pairs[(move_row % ComputeEdge) / 2];
    end
    for (int g = 0; g < TileEdge / 4; g++)
      narrow_pair[g] = row_pair[g*4 + move_col[1:0]];

    col_group = col_groups[move_col / 4];
    move_read = '0;
    unique case (move_slice.tew)
      EW_8: begin
        if (move_slice.is_row) begin
          for (int g = 0; g < 4; g++)
            move_read[g*32 +: 32] = narrow_pair[g][move_row[0]];
        end else begin
          for (int lane = 0; lane < 16; lane++)
            move_read[(lane << 3) +: 8] =
                col_group[lane / 2][{move_col[1], lane[0]}][(int'(move_byte) << 3) +: 8];
        end
      end
      EW_16: begin
        if (move_slice.is_row)
          move_read = narrow_pair;
        else
          for (int lane = 0; lane < 16; lane++)
            move_read[lane*16 +: 16] =
                col_group[{lane[3:2], move_row[0]}][lane % 4][(int'(move_byte) << 3) +: 16];
      end
      EW_32: begin
        for (int lane = 0; lane < 8; lane++)
          move_read[lane*32 +: 32] = move_slice.is_row ?
              row_pair[{move_col[3], lane[2:0]}][move_row[0]] :
              col_group[lane][move_col[1:0]];
      end
      default: ;
    endcase
  end

  assign tile_access_tile = tile_wvalid_i ? tile_w_req_i.idx : tile_r_req_i.idx;
  assign tile_access_row = tile_wvalid_i ? tile_w_req_i.row : tile_r_req_i.row;
  assign tile_access_col = tile_wvalid_i ? tile_w_req_i.col : tile_r_req_i.col;
  assign tile_access_elems = tile_wvalid_i ? tile_w_req_i.elems : tile_r_req_i.elems;
  assign tile_access_tew = tile_wvalid_i ? tile_w_req_i.tew : tile_r_req_i.tew;

  // Decode column zero once. Each group of four logical columns has
  // the same low physical column bits and the same physical row pattern.
  tile_address_decoder #(
    .TileEdge     (TileEdge),
    .AccWordBytes (AccWordBytes),
    .AccTileIdxW  (AccTileIdxW),
    .AccByteIdxW  (AccByteIdxW)
  ) i_tile_address (
    .tile_i              (tile_access_tile),
    .row_i               (tile_access_row),
    .col_i               ('0),
    .tew_i               (tile_access_tew),
    .acc_tile_o          (),
    .physical_row_o      (tile_base_row),
    .physical_col_o      (tile_base_col),
    .word_byte_o         (),
    .state_byte_offset_o ()
  );

  assign tile_wready_o = !tile_w_blocked_i;
  assign tile_rready_o = !tile_r_blocked_i;
  assign tlsu_acc_addr = GroupAddrW'((tile_access_tile / AccWordBytes) * BeatsPerEdge +
                                 tile_base_row / ComputeEdge);
  assign tile_single = tile_access_col != '0;

  // Place a column transfer in its logical lane. Mask the other bytes
  // before routing so a first partial write after VTZERO is zero-filled.
  for (genvar elem = 0; elem < TileEdge; elem++) begin : gen_tile_select
    assign tile_selected[elem] = tile_single ? (tile_access_col == elem && tile_access_elems != 0) :
                                               (elem < tile_access_elems);
  end

  always_comb begin : tile_pack
    // A column repeats the same aligned word across all enabled lanes.
    logic [31:0] column_word;

    column_word = tile_w_req_i.data[31:0];
    tile_byte_enable = '0;
    unique case (tile_access_tew)
      EW_8: begin
        column_word = {4{tile_w_req_i.data[7:0]}};
        tile_byte_enable[TileEdge-1:0] = tile_selected;
      end
      EW_16: begin
        column_word = {2{tile_w_req_i.data[15:0]}};
        for (int elem = 0; elem < TileEdge; elem++)
          tile_byte_enable[elem*2 +: 2] = {2{tile_selected[elem]}};
      end
      EW_32: begin
        for (int elem = 0; elem < TileEdge; elem++)
          tile_byte_enable[elem*4 +: 4] = {4{tile_selected[elem]}};
      end
      default: ;
    endcase

    tile_write_mask = tile_wvalid_i && tile_wready_o ? tile_byte_enable : '0;
    for (int b = 0; b < VME_TILE_WORD_BYTES; b++) begin
      tile_write_data[(b << 3) +: 8] = tile_wvalid_i && tile_byte_enable[b] ?
          (tile_single ? column_word[((b % 4) << 3) +: 8] :
                         tile_w_req_i.data[(b << 3) +: 8]) : '0;
    end
  end

  always_comb begin : tile_unpack
    tile_word_t selected_data;
    logic [31:0] single_data;
    logic row_read;

    row_read = tile_rvalid_i && !tile_wvalid_i && !tile_single;

    for (int b = 0; b < VME_TILE_WORD_BYTES; b++) begin
      tile_rdata_o[(b << 3) +: 8] = row_read && tile_byte_enable[b] ?
          tile_read_data[(b << 3) +: 8] : '0;
      selected_data[(b << 3) +: 8] = tile_byte_enable[b] ? tile_read_data[(b << 3) +: 8] : '0;
    end

    // Only one lane is enabled for a column transfer.
    for (int bit_idx = 0; bit_idx < 32; bit_idx++) begin
      logic [TileEdge-1:0] column_bits;
      for (int word_idx = 0; word_idx < TileEdge; word_idx++)
        column_bits[word_idx] = selected_data[word_idx*32 + bit_idx];
      single_data[bit_idx] = |column_bits;
    end
    if (tile_rvalid_i && !tile_wvalid_i && tile_single) begin
      unique case (tile_access_tew)
        EW_8:  tile_rdata_o[7:0] = single_data[7:0] | single_data[15:8] |
                                   single_data[23:16] | single_data[31:24];
        EW_16: tile_rdata_o[15:0] = single_data[15:0] | single_data[31:16];
        default: tile_rdata_o[31:0] = single_data;
      endcase
    end
  end

  // A physical column needs only the selected row and its partner.
  // TEW16 uses both rows of the pair. TEW8 and TEW32 use one.
  always_comb begin : tile_word_routes
    logic [TileEdge-1:0][1:0][31:0] read_pair;
    logic [TileEdge/4-1:0][1:0][31:0] narrow_pair;
    tile_read_data = '0;
    for (int col = 0; col < TileEdge; col++) begin
      logic [(ComputeEdge+1)/2-1:0][1:0][31:0] pairs;
      logic narrow_col;
      logic [1:0][31:0] write_pair;
      logic [1:0][3:0] mask_pair;
      pairs = '0;
      narrow_col = col % 4 == tile_base_col[1:0];

      // Decode the source once per column. Only TEW16 writes both rows.
      write_pair = '0;
      mask_pair = '0;
      unique case (tile_access_tew)
        EW_8: if (narrow_col) begin
          write_pair = {2{tile_write_data[(col / 4)*32 +: 32]}};
          mask_pair = {2{tile_write_mask[(col / 4)*4 +: 4]}};
        end
        EW_16: if (narrow_col) begin
          write_pair = tile_write_data[(col / 4)*64 +: 64];
          mask_pair = tile_write_mask[(col / 4)*8 +: 8];
        end
        EW_32: begin
          write_pair = {2{tile_write_data[col*32 +: 32]}};
          mask_pair = {2{tile_write_mask[col*4 +: 4]}};
        end
        default: ;
      endcase

      for (int row = 0; row < ComputeEdge; row++) begin
        logic same_pair, write_row;
        same_pair = row / 2 == (tile_base_row % ComputeEdge) / 2;
        write_row = same_pair && (tile_access_tew == EW_16 || row % 2 == tile_base_row[0]);
        pairs[row / 2][row % 2] = tlsu_acc_rdata[row][col % ComputeEdge][col / ComputeEdge];
        tlsu_acc_wdata[row][col % ComputeEdge][col / ComputeEdge] =
            write_row ? write_pair[row % 2] : '0;
        tlsu_acc_wen[row][col % ComputeEdge][col / ComputeEdge] =
            write_row ? mask_pair[row % 2] : '0;
      end
      read_pair[col] = pairs[(tile_base_row % ComputeEdge) / 2];
    end
    for (int g = 0; g < TileEdge / 4; g++)
      narrow_pair[g] = read_pair[g*4 + tile_base_col[1:0]];

    unique case (tile_access_tew)
      EW_8: for (int g = 0; g < TileEdge / 4; g++)
        tile_read_data[g*32 +: 32] = narrow_pair[g][tile_base_row[0]];
      EW_16: for (int g = 0; g < TileEdge / 4; g++)
        tile_read_data[g*64 +: 64] = narrow_pair[g];
      EW_32: for (int col = 0; col < TileEdge; col++)
        tile_read_data[col*32 +: 32] = read_pair[col][tile_base_row[0]];
      default: ;
    endcase
  end

  // A nonzero column selects a single element in the LSU request.
  // synthesis translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && (tile_rvalid_i || tile_wvalid_i))
      assert (tile_access_col == '0 || tile_access_elems == 1)
        else $error("[compute_array] Invalid tile LSU slice");
  end
  // synthesis translate_on

  // Waiting for VRF operands does not advance an empty MAC pipeline.
  // Keep clocking through the last valid tag so writeback drains.
  tc_clk_gating i_fpu_clk_gate (
    .clk_i,
    .en_i      (compute_valid_i || pipe_busy_o),
    .test_en_i (1'b0),
    .clk_o     (fpu_clk)
  );

  // Drain tags without clocking the operand and addend registers on bubbles.
  tc_clk_gating i_operand_clk_gate (
    .clk_i, .en_i(compute_valid_i), .test_en_i(1'b0), .clk_o(operand_clk)
  );

  // The final tag selects the result. No arithmetic stage advances on
  // the writeback edge unless another operation is still in flight.
  if (EnableFMA16 || EnableFMA32) begin : gen_mac_clocks
    // Only the half-precision path retains a private output register.
    logic [NumPipeRegs-2:0] run_fma16;
    logic [SelectStage-1:0] run_fma32, run_sdotp;
    for (genvar i = 0; i < NumPipeRegs - 1; i++) begin : gen_stage
      assign run_fma16[i] = pipe_tag_q[i].valid && pipe_tag_q[i].fma16;
    end
    for (genvar i = 0; i < SelectStage; i++) begin : gen_word_stage
      assign run_fma32[i] = pipe_tag_q[i].valid && pipe_tag_q[i].fma32;
      assign run_sdotp[i] = pipe_tag_q[i].valid && !pipe_tag_q[i].fma16 && !pipe_tag_q[i].fma32;
    end
    if (EnableFMA16) begin : gen_half
      tc_clk_gating i_gate (
        .clk_i, .en_i(|run_fma16), .test_en_i(1'b0), .clk_o(fma16_clk)
      );
    end
    if (EnableFMA32) begin : gen_single
      tc_clk_gating i_gate (
        .clk_i, .en_i(|run_fma32), .test_en_i(1'b0), .clk_o(fma32_clk)
      );
    end
    tc_clk_gating i_sdotp_gate (
      .clk_i, .en_i(|run_sdotp), .test_en_i(1'b0), .clk_o(sdotp_clk)
    );
  end else begin : gen_sdotp_only
    assign sdotp_clk = fpu_clk;
  end

  // Distributed pipelines of two or more arithmetic stages start with
  // an input register. Share its multiplicands along each row and column.
  // Each format keeps its own clock and each PE keeps its local addend.
  localparam bit SharedInputStage = NumPipeRegs >= 3 && NumPipeRegs <= 6;
  typedef logic [ComputeEdge-1:0][AccWordWidth-1:0] operand_vec_t;
  operand_vec_t fma16_x, fma16_w, fma32_x, fma32_w, sdotp_x, sdotp_w;
  if (SharedInputStage) begin : gen_shared_inputs
    if (EnableFMA16) begin : gen_half
      always_ff @(posedge fma16_clk) begin
        fma16_x <= x_operand_q;
        fma16_w <= w_operand_q;
      end
    end
    if (EnableFMA32) begin : gen_single
      always_ff @(posedge fma32_clk) begin
        fma32_x <= x_operand_q;
        fma32_w <= w_operand_q;
      end
    end
    always_ff @(posedge sdotp_clk) begin
      sdotp_x <= x_operand_q;
      sdotp_w <= w_operand_q;
    end
  end else begin : gen_direct_inputs
    assign fma16_x = x_operand_q;
    assign fma16_w = w_operand_q;
    assign fma32_x = x_operand_q;
    assign fma32_w = w_operand_q;
    assign sdotp_x = x_operand_q;
    assign sdotp_w = w_operand_q;
  end

  // Distributed depth two keeps the input and middle registers. The
  // final register is shared because each beat has one result format.
  localparam int unsigned MacRegs = SharedProduct ? 2 : NumPipeRegs - 1;
  logic result_clk;
  if (SharedProduct) begin : gen_result_clock
    tc_clk_gating i_gate (
      .clk_i, .en_i(pipe_tag_q[SelectStage].valid && !pipe_tag_q[SelectStage].fma16),
      .test_en_i(1'b0), .clk_o(result_clk)
    );
  end

  // Decode implicit bits once per row and column.
  logic [ComputeEdge-1:0][23:0] x_sig, w_sig, x_fp32, w_fp32;
  // Replicate the product enable at the row boundary. It advances
  // alongside the stage-one tag, independently of the format clocks.
  (* keep = "true" *) logic [ComputeEdge-1:0] product_enable_q;
  if (SharedProduct) begin : gen_significands
    for (genvar i = 0; i < ComputeEdge; i++) begin : gen_operand
      logic [1:0][11:0] x_pair, w_pair;
      always_ff @(posedge fpu_clk or negedge rst_ni) begin
        if (!rst_ni)
          product_enable_q[i] <= 1'b0;
        else
          product_enable_q[i] <= pipe_tag_q[0].valid && pipe_tag_q[0].fma32 &&
                                 pipe_tag_q[0].row_active[i];
      end
      assign x_fp32[i] = {(|fma32_x[i][30:23]) && !(&fma32_x[i][30:23]), fma32_x[i][22:0]};
      assign w_fp32[i] = {(|fma32_w[i][30:23]) && !(&fma32_w[i][30:23]), fma32_w[i][22:0]};
      for (genvar h = 0; h < 2; h++) begin : gen_half
        logic [4:0] xe, we;
        assign xe = sdotp_x[i][16*h+10 +: 5];
        assign we = sdotp_w[i][16*h+10 +: 5];
        assign x_pair[h] = {1'b0, (|xe) && !(&xe), sdotp_x[i][16*h +: 10]};
        assign w_pair[h] = {1'b0, (|we) && !(&we), sdotp_w[i][16*h +: 10]};
      end
      assign x_sig[i] = pipe_tag_q[1].fma32 ? x_fp32[i] : x_pair;
      assign w_sig[i] = pipe_tag_q[1].fma32 ? w_fp32[i] : w_pair;
    end
  end

  for (genvar row = 0; row < ComputeEdge; row++) begin : gen_row
    for (genvar col = 0; col < ComputeEdge; col++) begin : gen_col
      logic [AccWordWidth-1:0] mac_acc_rdata, mac_acc_wdata;
      logic [AccMaskWidth-1:0] mac_acc_wen;
      logic [AccWordWidth-1:0] result;
      logic [AccWordWidth-1:0] addend;
      logic [15:0] fma16_result;
      logic [31:0] fma32_result, sdotp16_result;
      logic result_active;
      logic [AccDepth-1:0] clear_word;

      assign result_active = pipe_tag_q[NumPipeRegs-1].row_active[row] &&
                             pipe_tag_q[NumPipeRegs-1].col_active[col];

      // Inverse of tile_address_decoder. Each word belongs to exactly one
      // raw tile. All indices are constant after elaboration.
      for (genvar addr = 0; addr < AccDepth; addr++) begin : gen_clear
        localparam int unsigned Beat = addr % BeatsPerTile;
        localparam int unsigned PhysRow = (Beat / BeatsPerEdge) * ComputeEdge + row;
        localparam int unsigned PhysCol = (Beat % BeatsPerEdge) * ComputeEdge + col;
        localparam int unsigned RawTile = (addr / BeatsPerTile) * AccWordBytes +
                                          ((PhysRow >> 3) << 1) + ((PhysCol >> 1) & 1);
        assign clear_word[addr] = clear_tiles_i[RawTile];
      end

      logic [31:0] word_result;
      if (SharedProduct) begin : gen_result
        always_ff @(posedge result_clk) begin
          word_result <= fma32_select_row[row] ? fma32_result : sdotp16_result;
        end
      end else begin : gen_select
        assign word_result = fma32_select_row[row] ? fma32_result : sdotp16_result;
      end

      always_comb begin : local_feedback
        logic [AccWordWidth-1:0] aligned_read, masked_read, aligned_result;

        result = word_result;
        if (fma16_select_row[row])
          result = {{(AccWordWidth-16){1'b0}}, fma16_result};

        // Select the halfword first. Mask before the final byte shift
        // so the width decode runs in parallel with the first shift.
        aligned_read = mac_acc_rdata >> ((int'(acc_read_byte_offset_row[row]) >> 1) << 4);
        aligned_result = result << (int'(acc_write_byte_offset_row[row]) << 3);
        mac_acc_wen = result_write_row[row] && result_active ? acc_write_mask_row[row] : '0;
        for (int unsigned b = 0; b < AccMaskWidth; b++) begin
          masked_read[(b << 3) +: 8] = acc_read_mask_row[row][b] ?
              aligned_read[(b << 3) +: 8] : '0;
          mac_acc_wdata[(b << 3) +: 8] = mac_acc_wen[b] ?
              aligned_result[(b << 3) +: 8] : '0;
        end
        addend = forward_row[row] && result_active ? result :
            masked_read >> (int'(acc_read_byte_offset_row[row][0]) << 3);
      end

      local_accumulator #(
        .AccWordWidth  (AccWordWidth),
        .AccWordBytes  (AccWordBytes),
        .AccMaskWidth  (AccMaskWidth),
        .AccDepth      (AccDepth),
        .AccPorts      (BeatsPerEdge)
      ) i_accumulator (
        .clk_i,
        .rst_ni,
        .clear_i       (clear_word),
        .mac_wdata_i   (mac_acc_wdata),
        .mac_wen_i     (mac_acc_wen),
        .mac_waddr_i   (mac_acc_waddr_row[row]),
        .mac_raddr_i   (mac_acc_raddr_row[row]),
        .mac_rdata_o   (mac_acc_rdata),
        .mover_wdata_i (mover_acc_wdata[row][col]),
        .mover_wen_i   (mover_acc_wen[row][col]),
        .mover_addr_i  (mover_acc_addr_row[row]),
        .mover_rdata_o (mover_acc_rdata[row][col]),
        .tlsu_wdata_i  (tlsu_acc_wdata[row][col]),
        .tlsu_wen_i    (tlsu_acc_wen[row][col]),
        .tlsu_addr_i   (tlsu_acc_addr_row[row]),
        .tlsu_rdata_o  (tlsu_acc_rdata[row][col])
      );

      // The diagonal products serve both formats. Cross products use
      // the gated FP32 registers so FP16 streams do not toggle them.
      logic [47:0] fp32_product;
      logic [1:0][21:0] fp16_products;
      if (SharedProduct) begin : gen_shared_product
        logic [23:0] lo, hi;
        logic [24:0] cross_sum;
        assign lo = x_sig[row][11:0] * w_sig[col][11:0];
        assign hi = x_sig[row][23:12] * w_sig[col][23:12];
        assign cross_sum = x_fp32[row][23:12] * w_fp32[col][11:0] +
                           x_fp32[row][11:0] * w_fp32[col][23:12];
        // Hold the FP32 alignment adder steady during packed FP16 beats.
        logic [47:0] diagonal;
        assign diagonal = product_enable_q[row] ? {hi, lo} : '0;
        assign fp32_product = diagonal + {11'b0, cross_sum, 12'b0};
        assign fp16_products = {hi[21:0], lo[21:0]};
      end else begin : gen_local_product
        assign fp32_product = '0;
        assign fp16_products = '0;
      end

      if (EnableFMA16) begin : gen_fma16
        ope_fma #(
          .FpFormat(fpnew_pkg::FP16), .NumPipeRegs(NumPipeRegs - 1),
          .PipeConfig(fpnew_pkg::DISTRIBUTED), .SharedInputStage(SharedInputStage), .Stallable(1'b1)
        ) i_fma16 (
          .product_i('0),
          .clk_i(fma16_clk), .rst_ni,
          .operands_i ({fma16_w[col][15:0], fma16_x[row][15:0]}),
          .addend_i   (addend_q[row][col][15:0]),
          .valid_i(1'b1),
          .ready_o(), .reg_enable_i(1'b1), .result_valid_o(),
          .result_ready_i(1'b1), .result_o(fma16_result)
        );
      end else begin : gen_no_fma16
        assign fma16_result = '0;
      end

      if (EnableFMA32) begin : gen_fma32
        ope_fma #(
          .FpFormat(fpnew_pkg::FP32), .NumPipeRegs(MacRegs),
          .PipeConfig(fpnew_pkg::DISTRIBUTED), .SharedInputStage(SharedInputStage),
          .SharedProduct(SharedProduct), .GatedPipeline(SharedProduct), .Stallable(1'b1)
        ) i_fma32 (
          .product_i(fp32_product),
          .clk_i(fma32_clk), .rst_ni,
          .operands_i ({fma32_w[col], fma32_x[row]}),
          .addend_i   (addend_q[row][col]),
          .valid_i(1'b1),
          .ready_o(), .reg_enable_i(1'b1), .result_valid_o(),
          .result_ready_i(1'b1), .result_o(fma32_result)
        );
      end else begin : gen_no_fma32
        assign fma32_result = '0;
      end

      ope_sdotp #(
        .SrcDotpFpFmtConfig(fpnew_pkg::fmt_logic_t'(6'b001000)),
        .DstDotpFpFmtConfig(fpnew_pkg::fmt_logic_t'(6'b100000)),
        .NumPipeRegs(MacRegs), .PipeConfig(fpnew_pkg::DISTRIBUTED),
        .GatedPipeline(SharedProduct),
        .SharedProduct(SharedProduct), .SharedInputStage(SharedInputStage), .Stallable(1'b1)
      ) i_sdotp16 (
        .products_i(fp16_products),
        .clk_i(sdotp_clk), .rst_ni,
        .operand_a_i ({{16{1'b0}}, sdotp_x[row][15:0]}),
        .operand_b_i (sdotp_w[col][15:0]),
        .operand_c_i ({{16{1'b0}}, sdotp_x[row][31:16]}),
        .operand_d_i (sdotp_w[col][31:16]),
        .dst_operands_i(addend_q[row][col]), .reg_enable_i(1'b1),
        .result_o(sdotp16_result)
      );

      always_ff @(posedge operand_clk) begin
        addend_q[row][col] <= addend;
      end
    end
  end

  // The resettable stage-zero tag qualifies operands and mode on the same edge.
  always_ff @(posedge operand_clk) begin
    x_operand_q <= x_operand_i;
    w_operand_q <= w_operand_i;
  end

  always_ff @(posedge fpu_clk or negedge rst_ni) begin
    if (!rst_ni)
      pipe_tag_q <= '0;
    else
      pipe_tag_q <= pipe_tag_d;
  end

  `ifndef SYNTHESIS
  if (FullWordMacOnly) begin : gen_check_mac_width
    always_ff @(posedge clk_i) begin
      if (rst_ni && compute_valid_i)
        assert (compute_tew_i == EW_32 && compute_tile_i % AccWordBytes == 0)
          else $error("[compute_array] Expected an aligned TEW32 MAC");
    end
  end
  `endif

  if (NumPipeRegs < 2)
    $error("[compute_array] NumPipeRegs must be at least two.");
  if (BeatsPerTile != BeatsPerEdge * BeatsPerEdge)
    $error("[compute_array] BeatsPerTile must match TileEdge and ComputeEdge.");

endmodule : compute_array
