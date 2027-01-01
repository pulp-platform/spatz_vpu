// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

// Zvt v0.4 tile-punning address decoder.  The architectural byte offset is
// also decomposed into the distributed accumulator coordinates used by VME.
module tile_address_decoder #(
  parameter integer TileEdge          = 16,
  parameter integer NrLogicalTiles    = 16,
  parameter integer AccWordBytes      = 4,
  parameter integer TileIdxW          = $clog2(NrLogicalTiles),
  parameter integer TileDimW          = $clog2(TileEdge),
  parameter integer AccTileIdxW       =
      ((NrLogicalTiles / AccWordBytes) > 1) ?
      $clog2(NrLogicalTiles / AccWordBytes) : 1,
  parameter integer AccByteIdxW       =
      (AccWordBytes > 1) ? $clog2(AccWordBytes) : 1,
  parameter integer StateAddrW        =
      $clog2(NrLogicalTiles * TileEdge * TileEdge)
) (
  input  logic [TileIdxW-1:0]         tile_i,
  input  logic [TileDimW-1:0]         row_i,
  input  logic [TileDimW-1:0]         col_i,
  input  logic [2:0]                  tew_i,
  output logic [AccTileIdxW-1:0]      acc_tile_o,
  output logic [TileDimW-1:0]         physical_row_o,
  output logic [TileDimW-1:0]         physical_col_o,
  output logic [AccByteIdxW-1:0]      word_byte_o,
  output logic [StateAddrW-1:0]       state_byte_offset_o
);
  localparam [2:0] EW8  = 3'b000;
  localparam [2:0] EW16 = 3'b001;

  // Zvt v0.4, 16 x 16 tiles and 32-bit accumulator words. TEW only
  // permutes address bits. The upper tile and column bits are invariant.
  logic [3:0] raw_tile, major_offset, minor_offset;

  always_comb begin : decode
    raw_tile = tile_i;
    major_offset = {row_i[3:2], col_i[3:2]};
    unique case (tew_i)
      EW8: minor_offset = {row_i[1:0], col_i[1:0]};
      EW16: begin
        raw_tile[0] = row_i[1];
        minor_offset = {col_i[1], row_i[0], col_i[0], 1'b0};
      end
      default: begin
        raw_tile[1:0] = {row_i[3], col_i[1]};
        major_offset[3:2] = row_i[2:1];
        minor_offset = {row_i[0], col_i[0], 2'b00};
      end
    endcase
  end

  assign acc_tile_o = tile_i[3:2];
  assign physical_row_o = {raw_tile[1], major_offset[3:2], minor_offset[3]};
  assign physical_col_o = {col_i[3:2], raw_tile[0], minor_offset[2]};
  assign word_byte_o = minor_offset[1:0];
  assign state_byte_offset_o = {raw_tile, major_offset, minor_offset};

endmodule : tile_address_decoder
