// Copyright 2026 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Pei-Yu Lin, ETH Zürich

module tb_vme_scoreboard;
  timeunit 1ns;
  timeprecision 1ps;

  import vme_pkg::*;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  request_t dispatch_req;
  logic dispatch_valid;
  deps_t issue_ready;
  logic [VME_NR_COMPLETIONS-1:0] complete_valid;
  instruction_id_t [VME_NR_COMPLETIONS-1:0] complete_id;

  always #5ns clk = ~clk;

  tile_scoreboard i_dut (
    .clk_i            (clk),
    .rst_ni           (rst_n),
    .dispatch_req_i   (dispatch_req),
    .dispatch_valid_i (dispatch_valid),
    .complete_valid_i (complete_valid),
    .complete_id_i    (complete_id),
    .issue_ready_o    (issue_ready)
  );

  task step(input request_t req, input logic valid = 1'b1);
    dispatch_req = req;
    dispatch_valid = valid;
    @(posedge clk);
    #1ps;
    dispatch_valid = 1'b0;
    complete_valid = '0;
  endtask

  initial begin
    request_t mac, reader, writer;
    dispatch_req = '0;
    dispatch_valid = 1'b0;
    complete_valid = '0;
    complete_id = '0;
    repeat (2) @(negedge clk);
    rst_n = 1'b1;

    mac = '0;
    mac.op_vme.is_mac = 1'b1;
    mac.op_vme.tew = EW_32;
    step(mac);
    assert (issue_ready[0]) else $fatal(1, "First MAC blocked");

    // A narrow alias reads the group owned by the wide MAC.
    reader = '0;
    reader.id = 1;
    reader.use_vd = 1'b1;
    reader.op_vme.tss.tile_valid = 1'b1;
    reader.op_vme.tss.tile_id = 3;
    step(reader);
    assert (!issue_ready[1]) else $fatal(1, "Missing RAW dependency");

    writer = reader;
    writer.id = 2;
    writer.use_vd = 1'b0;
    writer.use_vs2 = 1'b1;
    writer.op_vme.tew = EW_16;
    writer.op_vme.tss.tile_id = 2;
    step(writer);
    assert (!issue_ready[2]) else $fatal(1, "Missing WAW or WAR dependency");

    mac.id = 3;
    mac.mtd = 4;
    step(mac);
    assert (issue_ready[3]) else $fatal(1, "Independent MAC blocked");

    complete_id[0] = 0;
    complete_valid[0] = 1'b1;
    step('0, 1'b0);
    assert (issue_ready[1] && !issue_ready[2]) else $fatal(1, "Reader still owns tile");

    // Two completion ports release different producers on the same edge.
    complete_id[0] = 1;
    complete_id[1] = 3;
    complete_valid[1:0] = '1;
    step('0, 1'b0);
    assert (issue_ready[2]) else $fatal(1, "Concurrent completion lost");

    // Dispatch a consumer on the producer's completion edge.
    reader.id = 5;
    complete_id[0] = 2;
    complete_valid[0] = 1'b1;
    step(reader);
    assert (issue_ready[5]) else $fatal(1, "Missed completion at dispatch");

    // A stalled consumer must stay ready even after a producer ID wraps
    // through many reuses. The new owner must still block younger reads.
    writer.id = 4;
    writer.op_vme.tss.tile_id = 8;
    step(writer);
    reader.id = 6;
    reader.op_vme.tss.tile_id = 9;
    step(reader);
    assert (!issue_ready[6]) else $fatal(1, "Missing alias dependency");
    writer.op_vme.tss.tile_id = 10;
    repeat (20) begin
      complete_id[0] = 4;
      complete_valid[0] = 1'b1;
      step(writer);
      assert (issue_ready[6] && issue_ready[4]) else $fatal(1, "Recycled ID blocked issue");
    end
    reader.id = 7;
    reader.op_vme.tss.tile_id = 11;
    step(reader);
    assert (!issue_ready[7]) else $fatal(1, "New writer lost during ID reuse");
    complete_id[0] = 4;
    complete_id[1] = 4;
    complete_valid[1:0] = '1;
    step('0, 1'b0);
    assert (issue_ready[7]) else $fatal(1, "Duplicate completion lost");

    // MACs bypass earlier MAC writers, while a move must wait for the last one.
    mac.mtd = 12;
    mac.id = 0;
    step(mac);
    mac.id = 1;
    step(mac);
    assert (issue_ready[1]) else $fatal(1, "MAC forwarding blocked");
    reader.id = 2;
    reader.op_vme.tss.tile_id = 15;
    step(reader);
    complete_id[0] = 0;
    complete_valid[0] = 1'b1;
    step('0, 1'b0);
    assert (!issue_ready[2]) else $fatal(1, "Earlier MAC released younger writer");
    complete_id[0] = 1;
    complete_valid[0] = 1'b1;
    step('0, 1'b0);
    assert (issue_ready[2]) else $fatal(1, "Final MAC did not release reader");

    // A full discard waits for all outstanding readers. Concurrent
    // completions clear their own bits while the last reader stays active.
    writer = '0;
    writer.id = 3;
    writer.op_vme.is_discard = 1'b1;
    step(writer);
    assert (!issue_ready[3]) else $fatal(1, "Discard passed live readers");
    complete_valid[5:3] = '1;
    complete_id[3] = 5;
    complete_id[4] = 6;
    complete_id[5] = 7;
    step('0, 1'b0);
    assert (!issue_ready[3]) else $fatal(1, "Discard passed the final reader");
    complete_valid[2] = 1'b1;
    complete_id[2] = 2;
    step('0, 1'b0);
    assert (issue_ready[3]) else $fatal(1, "Discard did not wake up");

    // A pure WAW hazard must wait even without any intervening reader.
    writer = '0;
    writer.id = 4;
    writer.op_vme.is_zero_tile = 1'b1;
    step(writer);
    assert (!issue_ready[4]) else $fatal(1, "Missing WAW after discard");
    complete_valid[4] = 1'b1;
    complete_id[4] = 3;
    step('0, 1'b0);
    assert (issue_ready[4]) else $fatal(1, "WAW did not clear");

    $display("[PASS] VME scoreboard aliases, dependencies, forwarding and ID reuse");
    $finish;
  end

endmodule : tb_vme_scoreboard
