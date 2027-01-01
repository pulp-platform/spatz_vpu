// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

module tile_address_decoder_formal;
  localparam integer TileEdge = 16;
  localparam integer NrLogicalTiles = 16;
  localparam integer StateAddrW =
      $clog2(NrLogicalTiles * TileEdge * TileEdge);

  (* anyconst *) logic [3:0] tile;
  (* anyconst *) logic [3:0] row, col;
  (* anyconst *) logic [1:0] tew_select;

  logic [2:0] tew;
  logic [1:0] acc_tile;
  logic [3:0] physical_row, physical_col;
  logic [1:0] word_byte;
  logic [StateAddrW-1:0] state_byte_offset;

  logic [4:0] expected_raw_tile;
  logic [3:0] expected_major, expected_minor;
  logic [1:0] expected_acc_tile, expected_word_byte;
  logic [3:0] expected_physical_row, expected_physical_col;
  logic [StateAddrW-1:0] expected_state_byte_offset;

  assign tew = {1'b0, tew_select};

  tile_address_decoder i_dut (
    .tile_i              (tile),
    .row_i               (row),
    .col_i               (col),
    .tew_i               (tew),
    .acc_tile_o          (acc_tile),
    .physical_row_o      (physical_row),
    .physical_col_o      (physical_col),
    .word_byte_o         (word_byte),
    .state_byte_offset_o (state_byte_offset)
  );

  always_comb begin : reference_mapping
    expected_raw_tile = {1'b0, tile};
    expected_major = '0;
    expected_minor = '0;

    unique case (tew_select)
      2'd0: begin
        expected_major = ((row >> 2) << 2) + (col >> 2);
        expected_minor = ((row & 3) << 2) + (col & 3);
      end
      2'd1: begin
        expected_raw_tile = (tile & 14) + ((row & 2) >> 1);
        expected_major = ((row >> 2) << 2) + (col >> 2);
        expected_minor = ((row & 1) << 2) + ((col & 1) << 1) +
                         (((col >> 1) & 1) << 3);
      end
      default: begin
        expected_raw_tile = (tile & 12) + ((row >> 3) << 1) +
                            ((col & 2) >> 1);
        expected_major = (((row >> 1) & 3) << 2) + (col >> 2);
        expected_minor = ((row & 1) << 3) + ((col & 1) << 2);
      end
    endcase

    expected_acc_tile = expected_raw_tile[3:2];
    expected_physical_row = {expected_raw_tile[1], expected_major[3:2],
                             expected_minor[3]};
    expected_physical_col = {expected_major[1:0], expected_raw_tile[0],
                             expected_minor[2]};
    expected_word_byte = expected_minor[1:0];
    expected_state_byte_offset = {expected_raw_tile[3:0], expected_major,
                                  expected_minor};

    assume (tew_select < 3);
    assert (acc_tile == expected_acc_tile);
    assert (physical_row == expected_physical_row);
    assert (physical_col == expected_physical_col);
    assert (word_byte == expected_word_byte);
    assert (state_byte_offset == expected_state_byte_offset);
  end

endmodule : tile_address_decoder_formal
