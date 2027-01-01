// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

module tb_vme;
  timeunit 1ns;
  timeprecision 1ps;
  import vme_pkg::*;

  localparam time ClockPeriod = 10ns;
  localparam int unsigned TimeoutCycles = 100;

  logic clk;
  logic rst_n;

  request_t vme_req;
  logic vme_req_valid;
  logic vme_req_ready;
  logic [VME_NR_INFLIGHT-1:0] matrix_enable;

  logic vme_rsp_valid;
  logic vme_rsp_ready;
  response_t vme_rsp;

  vrf_addr_t vrf_waddr;
  vrf_data_t vrf_wdata;
  logic vrf_we;
  vrf_be_t vrf_wbe;
  logic vrf_wvalid;

  vrf_addr_t [2:0] vrf_raddr;
  logic [2:0] vrf_re;
  logic [2:0] vrf_rgnt;
  vrf_data_t [2:0] vrf_rdata;
  logic [2:0] vrf_rvalid;
  instruction_id_t [3:0] vrf_id;

  localparam int unsigned Ports = VME_TILE_WORD_BYTES / (VME_MEM_DATA_WIDTH >> 3);
  tile_mem_req_t [Ports-1:0] mem_req;
  tile_mem_rsp_t [Ports-1:0] mem_rsp;
  logic [Ports-1:0] mem_valid, rsp_valid;
  tile_word_t memory;
  mem_data_t tail_word;
  logic expect_no_access = 1'b0;

  // One-cycle memory with an extra word for unaligned transfers.
  always @(posedge clk) begin
    if (expect_no_access && |mem_valid)
      $fatal(1, "Empty transfer issued a memory request");
    rsp_valid <= mem_valid;
    for (int port = 0; port < Ports; port++) begin
      mem_rsp[port].data <= mem_req[port].addr == 64 ? tail_word : memory[port*64 +: 64];
      if (mem_valid[port]) begin
        assert (mem_req[port].addr == port*8 || (port == 0 && mem_req[port].addr == 64));
        if (mem_req[port].write)
          for (int b = 0; b < 8; b++)
            if (mem_req[port].strb[b]) begin
              if (mem_req[port].addr == 64)
                tail_word[b*8 +: 8] <= mem_req[port].data[b*8 +: 8];
              else
                memory[port*64 + b*8 +: 8] <= mem_req[port].data[b*8 +: 8];
            end
      end
    end
  end

  vme #(.EnableFMA16(1'b1), .EnableFMA32(1'b1)) i_dut (
    .clk_i            (clk),
    .rst_ni           (rst_n),
    .req_i        (vme_req),
    .req_valid_i  (vme_req_valid),
    .req_ready_o  (vme_req_ready),
    .matrix_enable_i  (matrix_enable),
    .rsp_valid_o  (vme_rsp_valid),
    .rsp_ready_i  (vme_rsp_ready),
    .rsp_o        (vme_rsp),
    .vrf_waddr_o      (vrf_waddr),
    .vrf_wdata_o      (vrf_wdata),
    .vrf_we_o         (vrf_we),
    .vrf_wbe_o        (vrf_wbe),
    .vrf_wvalid_i     (vrf_wvalid),
    .vrf_raddr_o      (vrf_raddr),
    .vrf_re_o         (vrf_re),
    .vrf_rgnt_i       (vrf_rgnt),
    .vrf_rdata_i      (vrf_rdata),
    .vrf_rvalid_i     (vrf_rvalid),
    .vrf_id_o         (vrf_id),
    .tile_mem_req_o         (mem_req),
    .tile_mem_req_valid_o   (mem_valid),
    .tile_mem_req_ready_i   ('1),
    .tile_mem_rsp_i         (mem_rsp),
    .tile_mem_rsp_valid_i   (rsp_valid),
    .tile_mem_finished_o    (),
    .tile_mem_store_finished_o ()
  );

  always #(ClockPeriod / 2) clk = ~clk;

  task automatic issue(input request_t cmd);
    int unsigned cycles;
    begin
      @(negedge clk);
      vme_req = cmd;
      vme_req_valid = 1'b1;

      cycles = 0;
      do begin
        @(posedge clk);
        cycles++;
        if (cycles == TimeoutCycles)
          $fatal(1, "Timed out waiting for command readiness");
      end while (!vme_req_ready);

      @(negedge clk);
      vme_req_valid = 1'b0;
      vme_req = '0;

      cycles = 0;
      do begin
        @(posedge clk);
        cycles++;
        if (cycles == TimeoutCycles)
          $fatal(1, "Timed out waiting for command completion");
      end while (!vme_rsp_valid);

      if (vme_rsp.id !== cmd.id)
        $fatal(1, "Completion ID mismatch: expected %0d, got %0d", cmd.id, vme_rsp.id);
    end
  endtask

  task automatic issue_zero(input instruction_id_t id, input mt_t tile, input vew_e tew);
    request_t cmd;
    cmd = '0;
    cmd.id = id;
    cmd.mtd = tile;
    cmd.op_vme.is_zero_tile = 1'b1;
    cmd.op_vme.tew = tew;
    issue(cmd);
  endtask

  task automatic transfer(input mt_t tile, input vew_e tew, input logic load,
                          input tile_count_t cols = VME_TILE_EDGE, input tile_dim_t index = 0,
                          input logic is_row = 1'b1, input mem_addr_t addr = '0);
    request_t cmd;
    cmd = '0;
    cmd.scalar_addr = addr;
    cmd.is_tile_mem = 1'b1;
    cmd.tile_mem_load = load;
    cmd.tile_mem_ew = tew;
    cmd.op_vme.tss.index = index;
    cmd.op_vme.tss.tile_valid = 1'b1;
    cmd.op_vme.tss.tile_id = tile;
    cmd.op_vme.tss.is_row = is_row;
    cmd.op_vme.tew = tew;
    cmd.op_vme.tm = VME_TILE_EDGE;
    cmd.op_vme.tn = cols;
    issue(cmd);
  endtask

  task automatic write_tile_row(input mt_t tile, input vew_e tew, input tile_word_t data,
                                input tile_dim_t row = 0);
    memory = data;
    transfer(tile, tew, 1'b1, VME_TILE_EDGE, row);
  endtask

  task automatic read_and_check_tile_row(input mt_t tile, input vew_e tew,
                                         input tile_word_t expected, input tile_dim_t row = 0);
    memory = '0;
    transfer(tile, tew, 1'b0, VME_TILE_EDGE, row);
    if (memory !== expected)
      $fatal(1, "Tile row mismatch: expected %h, got %h", expected, memory);
  endtask

  // End a row prefix at every byte, halfword or word boundary. A live
  // accumulator must retain its tail, and a short store must preserve memory.
  task automatic check_lsu_prefixes(input vew_e tew);
    tile_word_t pattern, expected;
    int unsigned bytes;
    bytes = 1 << tew;
    for (int b = 0; b < VME_TILE_WORD_BYTES; b++)
      pattern[b*8 +: 8] = 8'(b + 1);
    for (int n = 1; n <= VME_TILE_EDGE; n++) begin
      tile_dim_t row;
      row = tile_dim_t'(n - 1);
      write_tile_row(12, tew, '1, row);
      memory = pattern;
      transfer(12, tew, 1'b1, tile_count_t'(n), row);
      expected = '0;
      for (int b = 0; b < VME_TILE_EDGE * bytes; b++)
        expected[b*8 +: 8] = b < n * bytes ? pattern[b*8 +: 8] : 8'hff;
      read_and_check_tile_row(12, tew, expected, row);

      memory = '0;
      transfer(12, tew, 1'b0, tile_count_t'(n), row);
      for (int b = n * bytes; b < VME_TILE_WORD_BYTES; b++)
        expected[b*8 +: 8] = '0;
      if (memory !== expected)
        $fatal(1, "LSU prefix mismatch at TEW %0d, length %0d", 8 << tew, n);
    end
  endtask

  // A column transfer uses the low element of each LSU beat. Read each
  // row independently to catch misrouted writes and damaged neighbors.
  task automatic check_lsu_columns(input vew_e tew);
    tile_word_t pattern, expected;
    int unsigned bytes;
    bytes = 1 << tew;
    pattern = '0;
    expected = '0;
    for (int b = 0; b < VME_TILE_EDGE * bytes; b++)
      pattern[b*8 +: 8] = 8'(b + 1);
    for (int c = 0; c < VME_TILE_EDGE; c++) begin
      issue_zero(1, 12, tew);
      memory = pattern;
      transfer(12, tew, 1'b1, VME_TILE_EDGE, tile_dim_t'(c), 1'b0);
      for (int r = 0; r < VME_TILE_EDGE; r++) begin
        expected = '0;
        for (int b = 0; b < bytes; b++)
          expected[(c*bytes + b)*8 +: 8] = pattern[(r*bytes + b)*8 +: 8];
        read_and_check_tile_row(12, tew, expected, tile_dim_t'(r));
      end
      memory = '0;
      transfer(12, tew, 1'b0, VME_TILE_EDGE, tile_dim_t'(c), 1'b0);
      if (memory !== pattern)
        $fatal(1, "LSU column mismatch at TEW %0d, column %0d", 8 << tew, c);
    end
  endtask

  task automatic check_moves(input tile_word_t pattern);
    request_t cmd;
    cmd = '0;
    cmd.id = 2;
    cmd.op_vme.tss.tile_valid = 1'b1;
    cmd.op_vme.tss.is_row = 1'b1;
    cmd.op_vme.tss.tile_id = 2;
    cmd.op_vme.tew = EW_16;
    cmd.op_vme.tm = 16;
    cmd.op_vme.tn = 16;
    cmd.vl = 16;
    cmd.vs2 = 3;
    cmd.use_vs2 = 1'b1;
    vrf_rgnt[2] = 1'b0;
    vrf_rdata[2] = pattern[255:0];
    fork
      issue(cmd);
      begin
        wait (vrf_re[2]);
        // Keep the address stable until grant, then delay the response.
        repeat (3) begin
          @(negedge clk);
          assert (vrf_re[2] && vrf_raddr[2] == 6)
            else $fatal(1, "Mover dropped a stalled VRF request");
        end
        vrf_rgnt[2] = 1'b1;
        repeat (3) begin
          @(negedge clk);
          vrf_rgnt[2] = 1'b0;
          assert (!vrf_re[2]) else $fatal(1, "Mover reissued an outstanding read");
        end
        vrf_rvalid[2] = 1'b1;
        @(negedge clk);
        vrf_rvalid[2] = 1'b0;
        vrf_rgnt[2] = 1'b1;
      end
    join
    cmd.id = 3;
    cmd.use_vs2 = 1'b0;
    cmd.use_vd = 1'b1;
    cmd.vd = 5;
    fork
      issue(cmd);
      begin
        wait (vrf_we);
        @(negedge clk);
        assert (vrf_waddr == 10 && (&vrf_wbe) && vrf_wdata === pattern[255:0])
          else $fatal(1, "VRF round trip failed");
      end
    join

    // Neither vl nor vstart may wrap when narrowed to a tile count.
    cmd.vl = 64;
    cmd.vstart = 32;
    fork
      issue(cmd);
      begin
        wait (vrf_we);
        @(negedge clk);
        assert (vrf_wbe === '0)
          else $fatal(1, "Out-of-range vstart enabled a write");
      end
    join
    cmd.vstart = 0;
    fork
      issue(cmd);
      begin
        wait (vrf_we);
        @(negedge clk);
        assert ((&vrf_wbe) && vrf_wdata === pattern[255:0])
          else $fatal(1, "Large vl truncated the slice");
      end
    join
  endtask

  // Exercise both directions across VRF word boundaries, including an
  // unaligned start and a tail limited by the tile dimension or vl.
  task automatic check_move_slice(input vew_e tew, input logic is_row,
                                  input tile_word_t pattern, input tile_dim_t index = 3,
                                  input logic full_slice = 1'b0);
    request_t cmd;
    tile_word_t expected;
    logic [VME_TILE_WORD_BYTES-1:0] enables;
    int unsigned words, length;
    cmd = '0;
    cmd.id = 2;
    cmd.op_vme.tss.tile_valid = 1'b1;
    cmd.op_vme.tss.is_row = is_row;
    cmd.op_vme.tss.index = index;
    cmd.op_vme.tss.tile_id = 8;
    cmd.op_vme.tew = tew;
    cmd.op_vme.tm = full_slice ? VME_TILE_EDGE : 13;
    cmd.op_vme.tn = 16;
    cmd.vl = full_slice ? VME_TILE_EDGE : 15;
    cmd.vstart = full_slice ? 0 : 3;
    cmd.vs2 = 3;
    cmd.use_vs2 = 1'b1;
    length = full_slice ? VME_TILE_EDGE : (is_row ? 15 : 13);
    words = ((length << tew) + VME_VRF_WORD_BYTES - 1) / VME_VRF_WORD_BYTES;
    enables = '0;
    expected = '0;
    for (int b = 0; b < VME_TILE_WORD_BYTES; b++) begin
      if ((b >> tew) >= cmd.vstart && (b >> tew) < length) begin
        enables[b] = 1'b1;
        expected[b*8 +: 8] = pattern[b*8 +: 8];
      end
    end
    issue_zero(1, 8, tew);
    fork
      issue(cmd);
      begin
        for (int w = 0; w < words; w++) begin
          wait (vrf_re[2]);
          @(negedge clk);
          assert (vrf_raddr[2] == 6 + w);
          vrf_rdata[2] = pattern[w*VME_VRF_WORD_WIDTH +: VME_VRF_WORD_WIDTH];
          vrf_rvalid[2] = 1'b1;
          @(negedge clk);
          vrf_rvalid[2] = 1'b0;
        end
      end
    join
    // Read through the independent LSU path so a mirrored mover error
    // cannot hide a bad write address or a clobbered tail.
    if (is_row) begin
      read_and_check_tile_row(8, tew, expected, index);
    end else begin
      for (int r = 0; r < VME_TILE_EDGE; r++) begin
        tile_word_t row_data;
        row_data = '0;
        for (int b = 0; b < (1 << tew); b++)
          row_data[((int'(index) << tew) + b)*8 +: 8] = expected[((r << tew) + b)*8 +: 8];
        read_and_check_tile_row(8, tew, row_data, tile_dim_t'(r));
      end
    end
    cmd.id = 3;
    cmd.use_vs2 = 1'b0;
    cmd.use_vd = 1'b1;
    cmd.vd = 5;
    fork
      issue(cmd);
      begin
        wait (vrf_we);
        for (int w = 0; w < words; w++) begin
          @(negedge clk);
          assert (vrf_we && vrf_waddr == 10 + w &&
                  vrf_wbe === enables[w*VME_VRF_WORD_BYTES +: VME_VRF_WORD_BYTES] &&
                  vrf_wdata === expected[w*VME_VRF_WORD_WIDTH +: VME_VRF_WORD_WIDTH])
            else $fatal(1, "Slice mismatch at TEW %0d, is_row %b, word %0d", 8 << tew, is_row, w);
        end
      end
    join
  endtask

  task automatic check_mac_forwarding(input logic grant_prefetch);
    // Two dependent SDOTP instructions accumulate into mt4.
    request_t cmd;
    int unsigned responses;
    cmd = '0;
    cmd.op_vme.is_mac = 1'b1;
    cmd.op_vme.tew = EW_32;
    cmd.vtype.vsew = EW_16;
    cmd.op_vme.tm = 16;
    cmd.op_vme.tn = 16;
    cmd.op_vme.tk = 2;
    cmd.mtd = 4;
    cmd.vs1 = 16;
    cmd.vs2 = 0;
    vrf_rdata[1:0] = {32{16'h3c00}};
    vrf_rvalid[1:0] = '0;
    for (int id = 1; id <= 2; id++) begin
      @(negedge clk);
      cmd.id = instruction_id_t'(id);
`ifdef VME_IMPLICIT_K_ROWS
      if (id == 2) begin
        cmd.vs2 = 8;
        cmd.vs1 = 24;
      end
`endif
      vme_req = cmd;
      vme_req_valid = 1'b1;
      do @(posedge clk); while (!vme_req_ready);
    end
    @(negedge clk);
    vme_req_valid = 1'b0;
    // A single valid port must neither consume data nor advance the pair.
    while (vrf_re[1:0] !== 2'b11) @(negedge clk);
    for (int port = 0; port < 2; port++) begin
      vrf_rvalid[1:0] = 2'b01 << port;
      vrf_rdata[1:0] = '0;
      @(negedge clk);
      assert (vrf_re[1:0] == 2'b11 && vrf_raddr[0] == 0 &&
              vrf_raddr[1] == 16 * VME_WORDS_PER_VREG && !vme_rsp_valid)
        else $fatal(1, "MAC advanced without a complete VRF operand pair");
    end
    vrf_rdata[1:0] = {32{16'h3c00}};
    vrf_rvalid[1:0] = '1;
    // vtfmm.tvv mt4, v0, v16. The destination does not affect VRF reads.
    for (int beat = 0; beat < 4; beat++) begin
`ifdef VME_IMPLICIT_K_ROWS
      if (beat == 0) begin
        @(posedge clk);
        assert (vrf_re[1:0] == 2'b11 && vrf_raddr[0] == 0 &&
                vrf_raddr[1] == 32 && !i_dut.mac_fire)
          else $fatal(1, "Incorrect implicit K0 read");
        @(posedge clk);
        assert (vrf_re[1:0] == 2'b11 && vrf_raddr[0] == 8 && vrf_raddr[1] == 40)
          else $fatal(1, "Incorrect implicit K1 read");
      end else begin
        @(negedge clk);
        vrf_rvalid[1:0] = '0;
        vrf_rdata[1:0] = 'x;
        if (beat == 3) begin
          vrf_rvalid[1:0] = grant_prefetch ? 2'b11 : 2'b01;
          vrf_rdata[1:0] = grant_prefetch ? {32{16'h4000}} : 'x;
        end
        @(posedge clk);
        if (beat == 3) begin
          assert (vrf_re[1:0] == 2'b11 && vrf_raddr[0] == 16 && vrf_raddr[1] == 48 &&
                  vrf_id[0] == 2 && vrf_id[1] == 2 && i_dut.mac_id == 1)
            else $fatal(1, "Incorrect K0 prefetch address or instruction ID");
        end else begin
          assert (vrf_re[1:0] == 0)
            else $fatal(1, "Repeated implicit VRF read at beat %0d", beat);
        end
      end
      assert (i_dut.mac_fire && i_dut.mac_beat == beat)
        else $fatal(1, "Missing SDOTP beat %0d", beat);
`else
      @(posedge clk);
      assert (vrf_re[1:0] == 2'b11 && vrf_raddr[0] == beat / 2 &&
              vrf_raddr[1] == 32 + beat % 2)
        else $fatal(1, "Incorrect packed VRF addresses at beat %0d", beat);
`endif
    end
    responses = 0;
`ifdef VME_IMPLICIT_K_ROWS
    @(negedge clk);
    vrf_rvalid[1:0] = '1;
    if (!grant_prefetch) begin
      vrf_rdata[1:0] = {32{16'h4000}};
      assert (vrf_re[1:0] == 2'b11 && vrf_raddr[0] == 16 && vrf_raddr[1] == 48)
        else $fatal(1, "Missing K0 retry");
      // The previous instruction may retire during the retry.
      @(posedge clk);
      if (vme_rsp_valid) begin
        assert (vme_rsp.id == 1) else $fatal(1, "Unexpected MAC completion");
        responses++;
      end
      @(negedge clk);
    end
    vrf_rdata[1:0] = {32{16'h3c00}};
    #1ps;
    assert (vrf_re[1:0] == 2'b11 && vrf_raddr[0] == 24 && vrf_raddr[1] == 56 &&
            i_dut.mac_fire && i_dut.mac_beat == 0)
      else $fatal(1, "Missing K1 read or bubble before second MAC");
`endif
    while (responses < 2) begin
      @(posedge clk);
      if (vme_rsp_valid) begin
        responses++;
        assert (vme_rsp.id == responses);
      end
    end
    vrf_rvalid[1:0] <= '0;
`ifdef VME_IMPLICIT_K_ROWS
    // 1*1 + 1*1 + 2*2 + 1*1 = 7.
    read_and_check_tile_row(4, EW_32, {16{32'h40e0_0000}});
`else
    read_and_check_tile_row(4, EW_32, {16{32'h4080_0000}});
`endif
  endtask

  initial begin : watchdog
    repeat (10000 * VME_TILE_EDGE) @(posedge clk);
    $fatal(1, "VME test timed out");
  end

  initial begin : test_sequence
    tile_word_t pattern8, pattern16, pattern32;

    clk = 1'b0;
    rst_n = 1'b0;
    vme_req = '0;
    vme_req_valid = 1'b0;
    matrix_enable = '1;
    vme_rsp_ready = 1'b1;
    vrf_wvalid = 1'b1;
    vrf_rgnt = '1;
    vrf_rdata = '0;
    vrf_rvalid = '0;
    pattern8 = '0;
    pattern16 = '0;
    pattern32 = '0;

    for (int unsigned element = 0; element < VME_TILE_EDGE; element++) begin
      pattern8[element*8 +: 8] = 8'h20 + element;
      pattern16[element*16 +: 16] = 16'h3c00 + element;
      pattern32[element*32 +: 32] = 32'h3f80_0000 + element;
    end

    repeat (5) @(posedge clk);
    @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // The ninth word reuses port zero. Preserve guard bytes on both ends.
    for (int offset = 1; offset < 8; offset++) begin
      logic [575:0] expected;
      expected = '1;
      expected[offset*8 +: 512] = pattern32;
      {tail_word, memory} = expected;
      transfer(12, EW_32, 1'b1, 16, 0, 1'b1, offset);
      read_and_check_tile_row(12, EW_32, pattern32);
      {tail_word, memory} = '1;
      transfer(12, EW_32, 1'b0, 16, 0, 1'b1, offset);
      if ({tail_word, memory} !== expected)
        $fatal(1, "Unaligned store mismatch at offset %0d", offset);
    end

    memory = '0;
    expect_no_access = 1'b1;
    transfer(12, EW_32, 1'b0, 0);
    if (memory !== '0) $fatal(1, "Empty store modified memory");
    transfer(12, EW_32, 1'b1, 0);
    expect_no_access = 1'b0;
    read_and_check_tile_row(12, EW_32, pattern32);

    // Check every aligned VTZERO group through its raw TEW8 aliases.
    for (int unsigned ew = 0; ew <= 2; ew++) begin
      for (int unsigned base = 0; base < VME_NR_LOGICAL_TILES; base += 1 << ew) begin
        for (int unsigned raw = 0; raw < VME_NR_LOGICAL_TILES; raw++)
          for (int unsigned r = 0; r < VME_TILE_EDGE; r++)
            write_tile_row(mt_t'(raw), EW_8, pattern8, tile_dim_t'(r));
        issue_zero(3, mt_t'(base), vew_e'(ew));
        for (int unsigned raw = 0; raw < VME_NR_LOGICAL_TILES; raw++)
          for (int unsigned r = 0; r < VME_TILE_EDGE; r++)
            read_and_check_tile_row(mt_t'(raw), EW_8,
                                    (raw >> ew) == (base >> ew) ? '0 : pattern8, tile_dim_t'(r));
      end
    end

    // Discard invalidates all groups, including those outside the active view.
    begin
      request_t cmd;
      cmd = '0;
      cmd.op_vme.is_discard = 1'b1;
      issue(cmd);
      for (int unsigned raw = 0; raw < VME_NR_LOGICAL_TILES; raw++)
        read_and_check_tile_row(mt_t'(raw), EW_8, '0);
    end

    // A one-byte write after VTZERO must leave the other three bytes zero.
    // TEW32 row 0 alternates two words of raw tile 0 and two of raw tile 1.
    write_tile_row(0, EW_32, '1);
    issue_zero(3, 0, EW_8);
    memory = pattern8;
    transfer(0, EW_8, 1'b1, 1);
    read_and_check_tile_row(0, EW_32, {{3{64'hffff_ffff_ffff_ffff, 64'b0}},
                                       64'hffff_ffff_ffff_ffff, 64'h20});

    // A subsequent short write must preserve the other bytes of a live word.
    write_tile_row(0, EW_32, '1);
    memory = pattern16;
    transfer(0, EW_16, 1'b1, 1);
    read_and_check_tile_row(0, EW_32, {{15{32'hffff_ffff}}, 32'hffff_3c00});
    issue_zero(3, 0, EW_16);
    memory = pattern16;
    transfer(0, EW_16, 1'b1, 1);
    read_and_check_tile_row(0, EW_32, {480'b0, 32'h0000_3c00});

    write_tile_row(mt_t'(0), EW_8, pattern8);
    write_tile_row(mt_t'(2), EW_16, pattern16);
    write_tile_row(mt_t'(4), EW_32, pattern32);
    read_and_check_tile_row(mt_t'(0), EW_8, pattern8);
    read_and_check_tile_row(mt_t'(2), EW_16, pattern16);
    read_and_check_tile_row(mt_t'(4), EW_32, pattern32);

    issue_zero(instruction_id_t'(3), mt_t'(2), EW_16);
    read_and_check_tile_row(mt_t'(2), EW_16, '0);
    read_and_check_tile_row(mt_t'(0), EW_8, pattern8);

    issue_zero(instruction_id_t'(4), mt_t'(0), EW_8);
    read_and_check_tile_row(mt_t'(0), EW_8, '0);

    issue_zero(instruction_id_t'(5), mt_t'(4), EW_32);
    read_and_check_tile_row(mt_t'(4), EW_32, '0);

    check_moves(pattern16);
    for (int ew = 0; ew <= 2; ew++) begin
      check_lsu_prefixes(vew_e'(ew));
      check_lsu_columns(vew_e'(ew));
      check_move_slice(vew_e'(ew), 1'b0, {4{pattern8[127:0]}});
      check_move_slice(vew_e'(ew), 1'b1, {4{pattern8[127:0]}});
      // Distinct bytes expose lane swaps across PE groups and VRF words.
      for (int idx = 0; idx < VME_TILE_EDGE; idx++) begin
        tile_word_t pattern;
        for (int b = 0; b < VME_TILE_WORD_BYTES; b++)
          pattern[(b << 3) +: 8] = 8'(b + 1);
        check_move_slice(vew_e'(ew), 1'b0, pattern, tile_dim_t'(idx), 1'b1);
        check_move_slice(vew_e'(ew), 1'b1, pattern, tile_dim_t'(idx), 1'b1);
      end
    end
    check_mac_forwarding(1'b1);
`ifdef VME_IMPLICIT_K_ROWS
    issue_zero(3, 4, EW_32);
    check_mac_forwarding(1'b0);
`endif

    // Cross the eight-column PE boundary and leave the next row inactive.
    begin
      request_t cmd;
      issue_zero(3, 4, EW_32);
      cmd = '0;
      cmd.id = 1;
      cmd.op_vme.is_mac = 1'b1;
      cmd.op_vme.tew = EW_32;
      cmd.vtype.vsew = EW_16;
      cmd.op_vme.tm = 1;
      cmd.op_vme.tn = 9;
      cmd.op_vme.tk = 2;
      cmd.mtd = 4;
      cmd.vs1 = 8;
      cmd.vs2 = 16;
      vrf_rdata[1:0] = {32{16'h3c00}};
      vrf_rvalid[1:0] = '1;
      issue(cmd);
      vrf_rvalid[1:0] = '0;
      read_and_check_tile_row(4, EW_32, {224'b0, {9{32'h4000_0000}}});
      read_and_check_tile_row(4, EW_32, '0, 1);
`ifdef VME_IMPLICIT_K_ROWS
      // TK=1 must use the new K0 on both beats, even after a TK=2 command.
      issue_zero(3, 4, EW_32);
      cmd.op_vme.tk = 1;
      vrf_rdata[0] = {16{16'h4000}};
      vrf_rdata[1] = {{8{16'h4200}}, {8{16'h3c00}}};
      vrf_rvalid[1:0] = '1;
      issue(cmd);
      vrf_rvalid[1:0] = '0;
      read_and_check_tile_row(4, EW_32, {224'b0, 32'h40c0_0000, {8{32'h4000_0000}}});
`endif
    end
    // Wake each gated pipeline and check that the previous result cannot
    // override the next operation after an idle interval.
    begin
      request_t cmd;
      cmd = '0;
      cmd.id = 1;
      cmd.op_vme.is_mac = 1'b1;
      cmd.op_vme.tm = 1;
      cmd.op_vme.tn = 1;
      cmd.mtd = 4;
      cmd.vs1 = 8;
      cmd.vs2 = 16;
      for (int mode = 0; mode < 3; mode++) begin
        cmd.op_vme.tew = mode == 0 ? EW_16 : EW_32;
        cmd.vtype.vsew = mode == 1 ? EW_32 : EW_16;
        cmd.op_vme.tk = mode == 2 ? 2 : 1;
        issue_zero(3, 4, cmd.op_vme.tew);
        vrf_rdata[1:0] = mode == 1 ? {16{32'h4000_0000}} : {32{16'h3c00}};
        vrf_rvalid[1:0] = '1;
        issue(cmd);
        vrf_rvalid[1:0] = '0;
        case (mode)
          0: read_and_check_tile_row(4, EW_16, 512'h3c00);
          1: read_and_check_tile_row(4, EW_32, 512'h4080_0000);
          2: read_and_check_tile_row(4, EW_32, 512'h4000_0000);
        endcase
      end
    end
    // Queue FMA32 and SDOTP before granting either. The same VRF word
    // encodes two FP16 ones or a small FP32 value. Check distinct results.
    begin
      request_t cmd;
      issue_zero(3, 4, EW_32);
      issue_zero(3, 8, EW_32);
      cmd = '0;
      cmd.op_vme.is_mac = 1'b1;
      cmd.op_vme.tew = EW_32;
      cmd.op_vme.tm = 1;
      cmd.op_vme.tn = 1;
      cmd.vs1 = 8;
      cmd.vs2 = 16;
      for (int id = 1; id <= 2; id++) begin
        @(negedge clk);
        cmd.id = instruction_id_t'(id);
        cmd.mtd = mt_t'(4 * id);
        cmd.vtype.vsew = id == 1 ? EW_32 : EW_16;
        cmd.op_vme.tk = id;
        vme_req = cmd;
        vme_req_valid = 1'b1;
        do @(posedge clk); while (!vme_req_ready);
      end
      @(negedge clk);
      vme_req_valid = 1'b0;
      vrf_rdata[1:0] = {16{32'h3c00_3c00}};
      vrf_rvalid[1:0] = '1;
      for (int id = 1; id <= 2; id++) begin
        do @(posedge clk); while (!vme_rsp_valid);
        assert (vme_rsp.id == id) else $fatal(1, "Mixed MAC completion mismatch");
      end
      @(negedge clk);
      vrf_rvalid[1:0] = '0;
      read_and_check_tile_row(4, EW_32, 512'h3880_781c);
      read_and_check_tile_row(8, EW_32, 512'h4000_0000);
    end
    $display("[PASS] VME tile LSU, zero, VRF moves and dependent MACs");
    $finish;
  end

endmodule
