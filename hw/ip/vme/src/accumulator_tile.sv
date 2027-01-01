// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Pei-Yu Lin, ETH Zürich

module accumulator_tile #(
  parameter int unsigned AccWordWidth  = vme_pkg::VME_ACC_WORD_WIDTH,
  parameter int unsigned AccWordBytes  = AccWordWidth >> 3,
  parameter int unsigned AccMaskWidth  = AccWordBytes,
  parameter int unsigned AccDepth      = 4,
  parameter int unsigned AccAddrWidth  = $clog2(AccDepth),
  parameter int unsigned AccPorts      = 2,
  parameter int unsigned GroupAddrW    = AccDepth > AccPorts ? $clog2(AccDepth / AccPorts) : 1
) (
  input  logic                                    clk_i,
  input  logic                                    rst_ni,
  input  logic [AccDepth-1:0]                     clear_i,
  // Interface with the VME compute array.
  input  logic [AccWordWidth-1:0]                 fpu_wdata_i,
  input  logic [AccMaskWidth-1:0]                 fpu_wen_i,
  input  logic [AccAddrWidth-1:0]                 fpu_waddr_i,
  input  logic [AccAddrWidth-1:0]                 fpu_raddr_i,
  output logic [AccWordWidth-1:0]                 fpu_rdata_o,
  // Interface with the VRF mover.
  input  logic [AccPorts-1:0][AccWordWidth-1:0]   vrf_wdata_i,
  input  logic [AccPorts-1:0][AccMaskWidth-1:0]   vrf_wen_i,
  input  logic [GroupAddrW-1:0]                   vrf_addr_i,
  output logic [AccPorts-1:0][AccWordWidth-1:0]   vrf_rdata_o,
  // Interface with the Tile LSU.
  input  logic [AccPorts-1:0][AccWordWidth-1:0]   vlsu_wdata_i,
  input  logic [AccPorts-1:0][AccMaskWidth-1:0]   vlsu_wen_i,
  input  logic [GroupAddrW-1:0]                   vlsu_addr_i,
  output logic [AccPorts-1:0][AccWordWidth-1:0]   vlsu_rdata_o
);

  logic [AccDepth-1:0][AccWordWidth-1:0] acc_mem;
  logic [AccDepth-1:0] zero_q;

  // Each transfer accesses an aligned group. Port p only reaches words
  // p, p + AccPorts, ... . The FPU can access any individual word.
  // Decode each read address once per word. Fold the lazy-clear bit
  // into the select so cleared words never drive the read buses.
  always_comb begin : read_words
    fpu_rdata_o = '0;
    vrf_rdata_o = '0;
    vlsu_rdata_o = '0;
    for (int unsigned word = 0; word < AccDepth; word++) begin
      if (!zero_q[word] && fpu_raddr_i == word)
        fpu_rdata_o |= acc_mem[word];
      if (!zero_q[word] && vrf_addr_i == word / AccPorts)
        vrf_rdata_o[word % AccPorts] |= acc_mem[word];
      if (!zero_q[word] && vlsu_addr_i == word / AccPorts)
        vlsu_rdata_o[word % AccPorts] |= acc_mem[word];
    end
  end

  // A transfer addresses one group. Keep the byte clocks of every
  // other group idle unless the FPU writes one of its words.
  logic [AccDepth/AccPorts-1:0] group_clk;
  for (genvar g = 0; g < AccDepth/AccPorts; g++) begin : gen_write_gate
    logic fpu_hit, vrf_hit, lsu_hit;
    assign fpu_hit = (|fpu_wen_i) && fpu_waddr_i / AccPorts == g;
    assign vrf_hit = (|vrf_wen_i) && vrf_addr_i == g;
    assign lsu_hit = (|vlsu_wen_i) && vlsu_addr_i == g;
    tc_clk_gating i_group_gate (
      .clk_i,
      .en_i      (fpu_hit || vrf_hit || lsu_hit),
      .test_en_i (1'b0),
      .clk_o     (group_clk[g])
    );
  end

  for (genvar word = 0; word < AccDepth; word++) begin : gen_word
    localparam int unsigned Port  = word % AccPorts;
    localparam int unsigned Group = word / AccPorts;

    logic fpu_write, vrf_write, lsu_write;
    assign fpu_write = (fpu_waddr_i == word) && (|fpu_wen_i);
    assign vrf_write = (vrf_addr_i == Group) && (|vrf_wen_i[Port]);
    assign lsu_write = (vlsu_addr_i == Group) && (|vlsu_wen_i[Port]);

    // Clear only the metadata. All producers zero-fill disabled bytes,
    // so the first write can replace the whole word after VTZERO.
    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni)
        zero_q[word] <= 1'b1;
      else if (clear_i[word] || fpu_write || vrf_write || lsu_write)
        zero_q[word] <= clear_i[word];
    end

    for (genvar b = 0; b < AccMaskWidth; b++) begin : gen_byte
      // Decode the write priority once per byte for all eight data bits.
      logic from_lsu, from_vrf, from_fpu;
      logic [7:0] data;
      assign from_lsu = lsu_write && (zero_q[word] || vlsu_wen_i[Port][b]);
      assign from_vrf = !from_lsu && vrf_write && (zero_q[word] || vrf_wen_i[Port][b]);
      assign from_fpu = !from_lsu && !from_vrf && fpu_write && (zero_q[word] || fpu_wen_i[b]);
      assign data = ({8{from_lsu}} & vlsu_wdata_i[Port][(b << 3) +: 8]) |
                    ({8{from_vrf}} & vrf_wdata_i[Port][(b << 3) +: 8]) |
                    ({8{from_fpu}} & fpu_wdata_i[(b << 3) +: 8]);
      // Gate the eight state bits together. The gate holds the byte
      // through idle cycles without a feedback mux on each data bit.
      logic byte_clk;
      tc_clk_gating i_byte_gate (
        .clk_i     (group_clk[Group]),
        .en_i      (from_lsu || from_vrf || from_fpu),
        .test_en_i (1'b0),
        .clk_o     (byte_clk)
      );
      always_ff @(posedge byte_clk)
        acc_mem[word][(b << 3) +: 8] <= data;
    end
  end

  if ((AccDepth == 0) || ((AccDepth & (AccDepth-1)) != 0))
    $error("[accumulator_tile] AccDepth must be power of 2.");
  if ((AccPorts == 0) || ((AccPorts & (AccPorts-1)) != 0) || (AccPorts > AccDepth))
    $error("[accumulator_tile] AccPorts must be a power of two no greater than AccDepth.");
  if (AccWordBytes != (AccWordWidth >> 3))
    $error("[accumulator_tile] AccWordBytes must match AccWordWidth.");
  if (AccMaskWidth != AccWordBytes)
    $error("[accumulator_tile] AccMaskWidth must provide one enable per byte.");

endmodule : accumulator_tile
