// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

module tb_tile_address_decoder;
  import vme_pkg::*;

  localparam int unsigned StateAddrW =
      $clog2(VME_NR_LOGICAL_TILES * VME_TILE_EDGE * VME_TILE_EDGE);

  mt_t tile;
  tile_dim_t row, col;
  vew_e tew;
  logic [1:0] acc_tile;
  tile_dim_t physical_row, physical_col;
  logic [1:0] word_byte;
  logic [StateAddrW-1:0] state_byte_offset;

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

  initial begin : exhaustive_check
    int unsigned expected_raw_tile;
    int unsigned expected_major, expected_minor, expected_offset;
    int unsigned reconstructed_raw_tile, reconstructed_major;
    int unsigned reconstructed_minor, reconstructed_offset;
    int unsigned errors;

    tile = '0;
    row = '0;
    col = '0;
    tew = EW_8;
    errors = 0;

    for (int unsigned tew_idx = 0; tew_idx < 3; tew_idx++) begin
      tew = vew_e'(tew_idx);
      for (int unsigned tile_idx = 0; tile_idx < VME_NR_LOGICAL_TILES;
           tile_idx++) begin
        tile = mt_t'(tile_idx);
        for (int unsigned row_idx = 0; row_idx < VME_TILE_EDGE; row_idx++) begin
          row = tile_dim_t'(row_idx);
          for (int unsigned col_idx = 0; col_idx < VME_TILE_EDGE; col_idx++) begin
            col = tile_dim_t'(col_idx);
            #1;

            expected_raw_tile = tile_idx;
            expected_major = 0;
            expected_minor = 0;
            unique case (tew)
              EW_8: begin
                expected_major = (row_idx / 4) * (VME_TILE_EDGE / 4) + col_idx / 4;
                expected_minor = (row_idx % 4) * 4 + col_idx % 4;
              end
              EW_16: begin
                expected_raw_tile = (tile_idx & 14) + ((row_idx & 2) >> 1);
                expected_major = (row_idx / 4) * (VME_TILE_EDGE / 4) + col_idx / 4;
                expected_minor = (row_idx % 2) * 4 + (col_idx % 2) * 2 +
                                 ((col_idx / 2) % 2) * 8;
              end
              default: begin
                expected_raw_tile = (tile_idx & 12) +
                                    2 * (row_idx / (VME_TILE_EDGE / 2)) +
                                    ((col_idx & 2) >> 1);
                expected_major = ((row_idx / 2) % (VME_TILE_EDGE / 4)) *
                                 (VME_TILE_EDGE / 4) + col_idx / 4;
                expected_minor = (row_idx % 2) * 8 + (col_idx % 2) * 4;
              end
            endcase
            expected_offset = expected_raw_tile * VME_TILE_EDGE * VME_TILE_EDGE +
                              expected_major * 16 + expected_minor;
            reconstructed_raw_tile =
                (unsigned'(acc_tile) << 2) |
                (((unsigned'(physical_row) >> 3) & 1) << 1) |
                ((unsigned'(physical_col) >> 1) & 1);
            reconstructed_major =
                (((unsigned'(physical_row) >> 1) & 3) << 2) |
                ((unsigned'(physical_col) >> 2) & 3);
            reconstructed_minor =
                ((unsigned'(physical_row) & 1) << 3) |
                ((unsigned'(physical_col) & 1) << 2) |
                unsigned'(word_byte);
            reconstructed_offset =
                reconstructed_raw_tile * VME_TILE_EDGE * VME_TILE_EDGE +
                reconstructed_major * 16 + reconstructed_minor;

            if ((unsigned'(state_byte_offset) != expected_offset) ||
                (reconstructed_offset != expected_offset)) begin
              if (errors == 0)
                $error("TEW%0d mt%0d[%0d][%0d]: got offset %0d/reconstructed %0d, expected %0d",
                       8 << tew_idx, tile_idx, row_idx, col_idx,
                       state_byte_offset, reconstructed_offset, expected_offset);
              errors++;
            end
          end
        end
      end
    end

    if (errors != 0)
      $fatal(1, "Tile-address decoder has %0d mismatches", errors);
    $display("[PASS] Exhaustive Zvt TEW8/16/32 tile-address decoder check");
    $finish;
  end

endmodule : tb_tile_address_decoder
