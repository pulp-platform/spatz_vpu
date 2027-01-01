// Copyright 2023 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Matheus Cavalcante, ETH Zurich
//
// This is the toplevel module of Spatz. It contains all other Spatz modules.
// This includes the Controller, which interfaces with the main core and handles
// instruction decoding, operation issuing to the other units, and result write
// back to the core. The Vector Functional Unit (VFU) is the high throughput
// unit that executes all arithmetic and logical operations. The Load/Store Unit
// (LSU) is used to load vectors from memory to the register file and store them
// back again. Finally, the Vector Register File (VRF) is the main register file
// that stores all of the currently used vectors close to the execution units.

module spatz import spatz_pkg::*; import rvv_pkg::*; import fpnew_pkg::*; #(
    parameter int                  unsigned NrMemPorts          = 1,
    parameter bit                           RegisterRsp         = 0,
    // Memory request (VLSU)
    parameter type                          spatz_mem_req_t     = logic,
    parameter type                          spatz_mem_rsp_t     = logic,
    // Memory request (FP Sequencer)
    parameter type                          dreq_t              = logic,
    parameter type                          drsp_t              = logic,
    // Snitch interface
    parameter type                          spatz_issue_req_t   = logic,
    parameter type                          spatz_issue_rsp_t   = logic,
    parameter type                          spatz_rsp_t         = logic,
    /// FPU configuration.
    parameter fpu_implementation_t          FPUImplementation   = fpu_implementation_t'(0),
    // Derived parameters. DO NOT CHANGE!
    parameter int                  unsigned NumOutstandingLoads = 8
  ) (
    input  logic                              clk_i,
    input  logic                              rst_ni,
    input  logic                              testmode_i,
    input  logic             [31:0]           hart_id_i,
    // Snitch Interface
    input  logic                              issue_valid_i,
    output logic                              issue_ready_o,
    input  spatz_issue_req_t                  issue_req_i,
    output spatz_issue_rsp_t                  issue_rsp_o,
    output logic                              rsp_valid_o,
    input  logic                              rsp_ready_i,
    output spatz_rsp_t                        rsp_o,
    // Memory Request
    output spatz_mem_req_t   [NrMemPorts-1:0] spatz_mem_req_o,
    output logic             [NrMemPorts-1:0] spatz_mem_req_valid_o,
    input  logic             [NrMemPorts-1:0] spatz_mem_req_ready_i,
    input  spatz_mem_rsp_t   [NrMemPorts-1:0] spatz_mem_rsp_i,
    input  logic             [NrMemPorts-1:0] spatz_mem_rsp_valid_i,
    // Memory Finished
    output logic             [1:0]            spatz_mem_finished_o,
    output logic             [1:0]            spatz_mem_str_finished_o,
    // FPU memory interface interface
`ifdef MEMPOOL_SPATZ
    output logic                              fp_lsu_mem_req_valid_o,
    input  logic                              fp_lsu_mem_req_ready_i,
    input  logic                              fp_lsu_mem_rsp_valid_i,
    output logic                              fp_lsu_mem_rsp_ready_o,
`endif
    output dreq_t                             fp_lsu_mem_req_o,
    input  drsp_t                             fp_lsu_mem_rsp_i,
    // FPU side channel
    input  roundmode_e                        fpu_rnd_mode_i,
    input  fmt_mode_t                         fpu_fmt_mode_i,
    output status_t                           fpu_status_o
  );

`ifdef VME
  // Include FF
  `include "common_cells/registers.svh"

`endif
  ////////////////
  // Parameters //
  ////////////////

  // Number of ports of the vector register file
  localparam int unsigned NrWritePorts = 2 + NumVLSUInterfaces; // 1 for VFU and SLDU each and 1 for each VLSU interface
  localparam int unsigned NrReadPorts  = 4 + 2*NumVLSUInterfaces; // 3 for VFU/VME, 1 for SLDU and 2 for each VLSU interface

  // FPU buffer size (need atleast depth of 2 to hide conflicts)
  localparam int unsigned FpuBufDepth = 4;
  localparam int unsigned VlsuBufDepth = 2;

  /////////////
  // Signals //
  /////////////

  // Spatz request
  spatz_req_t spatz_req;
  logic       spatz_req_valid;

  logic     vfu_req_ready;
  logic     vfu_rsp_ready;
  logic     vfu_rsp_valid, vfu_rsp_buf_valid;
  vfu_rsp_t vfu_rsp, vfu_rsp_buf;
  logic     vfu_vxsat;

`ifdef VME
  logic     vme_req_ready;
  logic     vme_rsp_valid;
  logic     vme_rsp_ready;
  vme_rsp_t vme_rsp;
  logic [NrParallelInstructions-1:0] matrix_enable;

  spatz_mem_req_t [NrMemPorts-1:0] vlsu_mem_req, tile_mem_req;
  logic [NrMemPorts-1:0] vlsu_mem_req_valid, vlsu_mem_req_ready;
  logic [NrMemPorts-1:0] tile_mem_req_valid, tile_mem_req_ready;
  spatz_mem_rsp_t [NrMemPorts-1:0] vlsu_mem_rsp, tile_mem_rsp;
  logic [NrMemPorts-1:0] vlsu_mem_rsp_valid, tile_mem_rsp_valid;

  logic      vlsu_req_ready;
  logic      vlsu_rsp_valid, vlsu_rsp_buf_valid;
  vlsu_rsp_t vlsu_rsp, vlsu_rsp_buf;

  // Register VLSU completion before the controller scoreboard.
  always_ff @(posedge clk_i or negedge rst_ni) begin : vlsu_rsp_register
    if (!rst_ni) begin
      vlsu_rsp_buf       <= '0;
      vlsu_rsp_buf_valid <= 1'b0;
    end else begin
      vlsu_rsp_buf       <= vlsu_rsp;
      vlsu_rsp_buf_valid <= vlsu_rsp_valid;
    end
  end
`else
  logic      vlsu_req_ready;
  logic      vlsu_rsp_valid, vlsu_rsp_buf_valid;
  vlsu_rsp_t vlsu_rsp, vlsu_rsp_buf;
`endif

  logic       vsldu_req_ready;
  logic       vsldu_rsp_valid;
  vsldu_rsp_t vsldu_rsp;

`ifdef VENTAGLIO
  // VTL gets its own control-path handshakes to the controller. Sharing
  // the physical VRF port with VSLDU does not extend to admit/retire —
  // the controller has to know which unit took an op and which unit is
  // retiring it.
  logic       vtl_req_ready;
  logic       vtl_rsp_valid;
  vsldu_rsp_t vtl_rsp;
`endif

  // Buffer structure to track data information for writes from FPU and VLSU to VRF
  // When the responses from EX units are not committed to the VRF,
  // buffers store the metadata to commit to the VRF in later cycles

  logic [$clog2(FpuBufDepth)-1:0] vfu_buf_usage;
  logic [$clog2(VlsuBufDepth)-1:0] vlsu_buf_usage;

  typedef struct packed {
    vrf_data_t wdata;
    vrf_addr_t waddr;
    vrf_be_t   wbe;
    spatz_id_t wid;
    vfu_rsp_t rsp;
    logic rsp_valid;
  } vfu_buf_t;

  vfu_buf_t vfu_buf_data;

  typedef struct packed {
    vrf_data_t wdata;
    vrf_addr_t waddr;
    vrf_be_t   wbe;
    spatz_id_t wid;
    vlsu_rsp_t rsp;
    logic rsp_valid;
  } vlsu_buf_t;

  vlsu_buf_t vlsu_buf_data;

  /////////////////////
  //  FPU sequencer  //
  /////////////////////

  // X Interface
  spatz_issue_req_t issue_req;
  logic             issue_valid;
  logic             issue_ready;
  spatz_issue_rsp_t issue_rsp;
  spatz_rsp_t       resp;
  logic             resp_valid;
  logic             resp_ready;

  // Did we finish a memory request?
  logic fp_lsu_mem_finished;
  logic fp_lsu_mem_str_finished;
  logic spatz_mem_finished;
  logic spatz_mem_str_finished;
`ifdef VME
  logic vlsu_mem_finished, vlsu_mem_str_finished;
  logic tile_mem_finished, tile_mem_store_finished;
  logic [3:0] mem_load_completions_q, mem_load_completions_d;
  logic [3:0] mem_store_completions_q, mem_store_completions_d;
  logic [1:0] incoming_load_completions, incoming_store_completions;

  // The RVV VLSU and Tile LSU can complete in the same cycle, while Snitch
  // consumes at most one vector-memory completion per cycle.  Preserve both
  // events and serialize them instead of collapsing them with a logical OR.
  assign incoming_load_completions =
      (vlsu_mem_finished && !vlsu_mem_str_finished) +
      (tile_mem_finished && !tile_mem_store_finished);
  assign incoming_store_completions =
      vlsu_mem_str_finished + tile_mem_store_finished;

  always_comb begin : serialize_vme_memory_completions
    mem_load_completions_d = mem_load_completions_q;
    mem_store_completions_d = mem_store_completions_q;
    spatz_mem_finished = 1'b0;
    spatz_mem_str_finished = 1'b0;

    if (mem_store_completions_q != 0) begin
      spatz_mem_finished = 1'b1;
      spatz_mem_str_finished = 1'b1;
      mem_store_completions_d = mem_store_completions_q - 1'b1;
      mem_load_completions_d = mem_load_completions_q + incoming_load_completions;
      mem_store_completions_d = mem_store_completions_d + incoming_store_completions;
    end else if (mem_load_completions_q != 0) begin
      spatz_mem_finished = 1'b1;
      mem_load_completions_d = mem_load_completions_q - 1'b1 +
                               incoming_load_completions;
      mem_store_completions_d = incoming_store_completions;
    end else if (incoming_store_completions != 0) begin
      spatz_mem_finished = 1'b1;
      spatz_mem_str_finished = 1'b1;
      mem_store_completions_d = incoming_store_completions - 1'b1;
      mem_load_completions_d = incoming_load_completions;
    end else if (incoming_load_completions != 0) begin
      spatz_mem_finished = 1'b1;
      mem_load_completions_d = incoming_load_completions - 1'b1;
      mem_store_completions_d = '0;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mem_load_completions_q <= '0;
      mem_store_completions_q <= '0;
    end else begin
      mem_load_completions_q <= mem_load_completions_d;
      mem_store_completions_q <= mem_store_completions_d;
    end
  end

`endif
  assign spatz_mem_finished_o     = {spatz_mem_finished, fp_lsu_mem_finished};
  assign spatz_mem_str_finished_o = {spatz_mem_str_finished, fp_lsu_mem_str_finished};

  if (!FPU) begin: gen_no_fpu_sequencer
    // Spatz configured without an FPU. Just forward the requests to Spatz.
    assign issue_req     = issue_req_i;
    assign issue_valid   = issue_valid_i;
    assign issue_ready_o = issue_ready;
    assign issue_rsp_o   = issue_rsp;

    assign rsp_o       = resp;
    assign rsp_valid_o = resp_valid;
    assign resp_ready  = rsp_ready_i;

    // Tie the memory interface to zero
    assign fp_lsu_mem_req_o        = '0;
`ifdef MEMPOOL_SPATZ
    assign fp_lsu_mem_req_valid_o  = 1'b0;
    assign fp_lsu_mem_rsp_ready_o  = 1'b0;
`endif
    assign fp_lsu_mem_finished     = 1'b0;
    assign fp_lsu_mem_str_finished = 1'b0;
  end: gen_no_fpu_sequencer else begin: gen_fpu_sequencer
    spatz_fpu_sequencer #(
      .dreq_t             (dreq_t              ),
      .drsp_t             (drsp_t              ),
      .spatz_issue_req_t  (spatz_issue_req_t   ),
      .spatz_issue_rsp_t  (spatz_issue_rsp_t   ),
      .spatz_rsp_t        (spatz_rsp_t         ),
      .NumOutstandingLoads(NumOutstandingLoads )
    ) i_fpu_sequencer (
      .clk_i                    ( clk_i                  ),
      .rst_ni                   ( rst_ni                 ),
      // Snitch interface
      .issue_req_i              ( issue_req_i            ),
      .issue_valid_i            ( issue_valid_i          ),
      .issue_ready_o            ( issue_ready_o          ),
      .issue_rsp_o              ( issue_rsp_o            ),
      .resp_o                   ( rsp_o                  ),
      .resp_valid_o             ( rsp_valid_o            ),
      .resp_ready_i             ( rsp_ready_i            ),
      // Spatz interface
      .issue_req_o              ( issue_req              ),
      .issue_valid_o            ( issue_valid            ),
      .issue_ready_i            ( issue_ready            ),
      .issue_rsp_i              ( issue_rsp              ),
      .resp_i                   ( resp                   ),
      .resp_valid_i             ( resp_valid             ),
      .resp_ready_o             ( resp_ready             ),
      // Memory interface
`ifdef MEMPOOL_SPATZ
      .fp_lsu_mem_req_valid_o   ( fp_lsu_mem_req_valid_o ),
      .fp_lsu_mem_req_ready_i   ( fp_lsu_mem_req_ready_i ),
      .fp_lsu_mem_rsp_valid_i   ( fp_lsu_mem_rsp_valid_i ),
      .fp_lsu_mem_rsp_ready_o   ( fp_lsu_mem_rsp_ready_o ),
`endif
      .fp_lsu_mem_req_o         ( fp_lsu_mem_req_o       ),
      .fp_lsu_mem_rsp_i         ( fp_lsu_mem_rsp_i       ),
      .fp_lsu_mem_finished_o    ( fp_lsu_mem_finished    ),
      .fp_lsu_mem_str_finished_o( fp_lsu_mem_str_finished),
      // Spatz VLSU side channel
      .spatz_mem_finished_i     ( spatz_mem_finished     ),
      .spatz_mem_str_finished_i ( spatz_mem_str_finished )
    );
  end: gen_fpu_sequencer

  /////////
  // VRF //
  /////////

  // Write ports
  vrf_addr_t [NrWritePorts-1:0] vrf_waddr, vrf_waddr_buf;
  vrf_data_t [NrWritePorts-1:0] vrf_wdata, vrf_wdata_buf;
  logic      [NrWritePorts-1:0] vrf_we;
  vrf_be_t   [NrWritePorts-1:0] vrf_wbe, vrf_wbe_buf;
  logic      [NrWritePorts-1:0] vrf_wvalid;
`ifdef VENTAGLIO
  logic      [NrWritePorts-1:0] vrf_vtl_redirect_write;
`endif
  // Read ports
  vrf_addr_t [NrReadPorts-1:0]  vrf_raddr;
  logic      [NrReadPorts-1:0]  vrf_re;
  vrf_data_t [NrReadPorts-1:0]  vrf_rdata;
  logic      [NrReadPorts-1:0]  vrf_rvalid;
`ifdef VENTAGLIO
  logic      [NrReadPorts-1:0]  vrf_vtl_redirect_read;

  // Per-vreg "writer in flight" — sourced from controller, consumed by Ventaglio
  // for prefetch gating. Combinational from controller's write_table_q.valid.
  logic      [NRVREG-1:0]       vreg_write_pending;

  // VTL-VRF forwarding path
  vrf_addr_t                    vrf_vtl_waddr;
  vrf_data_t                    vrf_vtl_wdata;
  logic                         vrf_vtl_we;
  vrf_be_t                      vrf_vtl_wbe;
  logic                         vrf_vtl_wvalid;
  logic                         vrf_vtl_wscatter_en;
  // Read ports
  vrf_addr_t                    vrf_vtl_raddr;
  logic                         vrf_vtl_re;
  vrf_data_t                    vrf_vtl_rdata;
  logic                         vrf_vtl_rvalid;
  logic                         vrf_vtl_rgather_en;
`endif

`ifdef VME

  // ---------------------------------------------------------------------------
  // Scoreboard signals
  // ---------------------------------------------------------------------------

  logic      [NrReadPorts-1:0]              sb_re;
  logic      [NrWritePorts-1:0]             sb_we, sb_we_buf;
  spatz_id_t [NrReadPorts+NrWritePorts-1:0] sb_id, sb_buf_id;

  // ---------------------------------------------------------------------------
  // shared VRF signals
  // ---------------------------------------------------------------------------

  // VFU: 3 read IDs + 1 write ID
  vrf_addr_t [2:0] vfu_raddr_s;
  logic      [2:0] vfu_re_s;
  spatz_id_t [3:0] vfu_id_s;

  vrf_addr_t vfu_waddr_s;
  vrf_data_t vfu_wdata_s;
  vrf_be_t   vfu_wbe_s;
  logic      vfu_we_s;

  // VME shares the three VFU read ports and the VFU write port. MAC uses
  // VS2/VS1 while vector-to-tile moves use the otherwise free VD read port.
  vrf_addr_t [2:0] vme_raddr_s;
  logic      [2:0] vme_re_s;
  spatz_id_t [3:0] vme_id_s;

  vrf_addr_t vme_waddr_s;
  vrf_data_t vme_wdata_s;
  vrf_be_t   vme_wbe_s;
  logic      vme_we_s;

  vrf_addr_t [NumVLSUInterfaces-1:0][1:0] vlsu_raddr_s;
  logic      [NumVLSUInterfaces-1:0][1:0] vlsu_re_s;
  vrf_data_t [NumVLSUInterfaces-1:0][1:0] vlsu_rdata_s;
  logic      [NumVLSUInterfaces-1:0][1:0] vlsu_rvalid_s;
  spatz_id_t [NumVLSUInterfaces-1:0][2:0] vlsu_id_s;

  // ---------------------------------------------------------------------------
  // Shared VRF arbitration
  // ---------------------------------------------------------------------------

  typedef struct packed {
    vrf_addr_t addr;
    logic      re;
    spatz_id_t id;
  } shared_vrf_read_t;
  typedef struct packed {
    shared_vrf_read_t vs2;
    shared_vrf_read_t vs1;
  } shared_vrf_operand_read_t;
  typedef struct packed {
    vrf_addr_t addr;
    vrf_data_t data;
    vrf_be_t   be;
    spatz_id_t id;
    logic      we;
  } shared_vrf_write_t;

  shared_vrf_operand_read_t [1:0] shared_operand_rd_in;
  shared_vrf_operand_read_t shared_operand_rd_out;
  vrf_addr_t vme_move_addr_q;
  spatz_id_t vme_move_id_q;
  shared_vrf_write_t shared_wr_out;
  logic [1:0] shared_operand_rd_req, shared_operand_rd_gnt;
  logic [1:0] shared_move_rd_req, shared_move_rd_gnt;
  logic [1:0] shared_wr_req;
  logic shared_operand_rd_valid, shared_move_rd_valid, shared_wr_valid;
  logic [2:0] shared_rd_vfu_gnt, shared_rd_vme_gnt;
  logic [2:0] shared_rd_vme_accept;
  logic vme_move_rd_pending_d, vme_move_rd_pending_q;
  logic vme_move_rd_capture;
  logic shared_wr_vfu_gnt, shared_wr_vme_gnt;
  logic vme_wr_turn_d, vme_wr_turn_q;
  logic vfu_wr_active_d, vfu_wr_active_q;

`ifdef BUF_FPU
  // Buffering of VFU writes to VRF to hide shared write-port conflicts.
  logic vfu_buf_en, vfu_buf_push, vfu_buf_pop, vrf_vfu_wvalid, vfu_buf_full, vfu_buf_empty;
`endif

  // VS2 and VS1 form one atomic operand request. A source receives both ports
  // together, while the VD move port remains independent.
  assign shared_operand_rd_in[0] = '{
    vs2: '{addr: vfu_raddr_s[0], re: vfu_re_s[0], id: vfu_id_s[0]},
    vs1: '{addr: vfu_raddr_s[1], re: vfu_re_s[1], id: vfu_id_s[1]}
  };
  assign shared_operand_rd_in[1] = '{
    vs2: '{addr: vme_raddr_s[0], re: vme_re_s[0], id: vme_id_s[0]},
    vs1: '{addr: vme_raddr_s[1], re: vme_re_s[1], id: vme_id_s[1]}
  };
  assign shared_operand_rd_req = {|vme_re_s[1:0], |vfu_re_s[1:0]};

  // Round-robin between VFU [0] and VME [1], always ready downstream.
  // Same decisions as a 2-input rr stream_arbiter, written out so that only
  // one select level sits between the VFU read enable and the operand mux.
  logic shared_operand_rd_sel, shared_operand_rd_turn_d, shared_operand_rd_turn_q;
  assign shared_operand_rd_sel    = !shared_operand_rd_req[0] ||
                                    (shared_operand_rd_req[1] && shared_operand_rd_turn_q);
  assign shared_operand_rd_gnt    = {shared_operand_rd_sel, !shared_operand_rd_sel};
  assign shared_operand_rd_valid  = |shared_operand_rd_req;
  assign shared_operand_rd_out    = shared_operand_rd_sel ? shared_operand_rd_in[1] :
                                                            shared_operand_rd_in[0];
  assign shared_operand_rd_turn_d = shared_operand_rd_valid ?
      (shared_operand_rd_req[1] && !(shared_operand_rd_req[0] && shared_operand_rd_turn_q)) :
      shared_operand_rd_turn_q;
  `FF(shared_operand_rd_turn_q, shared_operand_rd_turn_d, 1'b0)

  assign shared_move_rd_req   = {vme_re_s[2], vfu_re_s[2]};

  // Round-robin with lock-in between VFU [0] and VME [1] for the VD read port.
  // Same decisions as a 2-input rr stream_arbiter (LockIn, fair), written out
  // to keep only one select level in front of the address mux.
  logic [1:0] shared_move_rd_req_d, shared_move_rd_req_q;
  logic       shared_move_rd_lock_q, shared_move_rd_turn_q, shared_move_rd_turn_d;
  logic       shared_move_rd_sel, shared_move_rd_ready;
  assign shared_move_rd_ready  = !vme_move_rd_pending_q;
  assign shared_move_rd_req_d  =
      shared_move_rd_lock_q ? shared_move_rd_req_q : shared_move_rd_req;
  assign shared_move_rd_sel    = !shared_move_rd_req_d[0] ||
                                 (shared_move_rd_req_d[1] && shared_move_rd_turn_q);
  assign shared_move_rd_valid  = |shared_move_rd_req_d;
  assign shared_move_rd_gnt =
      {2{shared_move_rd_ready}} & {shared_move_rd_sel, !shared_move_rd_sel};
  assign shared_move_rd_turn_d = (shared_move_rd_valid && shared_move_rd_ready) ?
      (shared_move_rd_req_d[1] && !(shared_move_rd_req_d[0] && shared_move_rd_turn_q)) :
      shared_move_rd_turn_q;
  `FF(shared_move_rd_req_q, shared_move_rd_req_d, '0)
  `FF(shared_move_rd_lock_q, shared_move_rd_valid && !shared_move_rd_ready, 1'b0)
  `FF(shared_move_rd_turn_q, shared_move_rd_turn_d, 1'b0)

  assign shared_rd_vfu_gnt[1:0] =
      {2{shared_operand_rd_req[0] && shared_operand_rd_gnt[0]}} & vfu_re_s[1:0];
  assign shared_rd_vme_gnt[1:0] =
      {2{shared_operand_rd_req[1] && shared_operand_rd_gnt[1]}} & vme_re_s[1:0];
  assign vme_move_rd_capture = shared_move_rd_req[1] && shared_move_rd_gnt[1];
  assign shared_rd_vfu_gnt[2] = !vme_move_rd_pending_q &&
                                 shared_move_rd_req[0] && shared_move_rd_gnt[0];
  assign shared_rd_vme_gnt[2] = vme_move_rd_pending_q;
  assign shared_rd_vme_accept = {vme_move_rd_capture,
      {2{shared_operand_rd_req[1] && shared_operand_rd_gnt[1]}} & vme_re_s[1:0]};

  // Only the mover needs to hold its address and ID until the VRF responds.
  assign vme_move_rd_pending_d = vme_move_rd_capture ||
      (vme_move_rd_pending_q && !vrf_rvalid[VFU_VD_RD]);
  `FFLNR(vme_move_addr_q, vme_raddr_s[2], vme_move_rd_capture, clk_i)
  `FFLNR(vme_move_id_q, vme_id_s[2], vme_move_rd_capture, clk_i)
  `FF(vme_move_rd_pending_q, vme_move_rd_pending_d, 1'b0)

`ifdef BUF_FPU
  assign shared_wr_req = {vme_we_s, vfu_we_s || !vfu_buf_empty};
`else
  assign shared_wr_req = {vme_we_s, vfu_we_s};
`endif
  assign vfu_wr_active_d = shared_wr_req[0];
  assign vme_wr_turn_d = (shared_wr_req == 2'b11) ? !shared_wr_vme_gnt : vme_wr_turn_q;
  `FF(vfu_wr_active_q, vfu_wr_active_d, 1'b0)
  `FF(vme_wr_turn_q, vme_wr_turn_d, 1'b0)

  assign shared_wr_vme_gnt = vme_we_s && (vme_wr_turn_q || !vfu_wr_active_q);
  assign shared_wr_vfu_gnt = shared_wr_req[0] && !shared_wr_vme_gnt;
  assign shared_wr_valid = shared_wr_vme_gnt || shared_wr_vfu_gnt;

  // One-hot AND-OR of the three write sources (one mux level). The selects
  // are computed in parallel from the VME grant and the buffer state.
  shared_vrf_write_t shared_wr_vfu_in, shared_wr_buf_in, shared_wr_vme_in;
  logic shared_wr_sel_vfu, shared_wr_sel_buf, shared_wr_sel_vme;
  assign shared_wr_vfu_in = '{addr: vfu_waddr_s, data: vfu_wdata_s,
                              be: vfu_wbe_s, id: vfu_id_s[3], we: vfu_we_s};
  assign shared_wr_vme_in = '{addr: vme_waddr_s, data: vme_wdata_s,
                              be: vme_wbe_s, id: vme_id_s[3], we: vme_we_s};
`ifdef BUF_FPU
  assign shared_wr_buf_in  = '{addr: vfu_buf_data.waddr, data: vfu_buf_data.wdata,
                               be: vfu_buf_data.wbe, id: vfu_buf_data.wid, we: 1'b1};
  assign shared_wr_sel_buf = !shared_wr_vme_gnt && !vfu_buf_empty;
  assign shared_wr_sel_vfu = !shared_wr_vme_gnt && vfu_buf_empty;
`else
  assign shared_wr_buf_in  = '0;
  assign shared_wr_sel_buf = 1'b0;
  assign shared_wr_sel_vfu = !shared_wr_vme_gnt;
`endif
  assign shared_wr_sel_vme = shared_wr_vme_gnt;
  assign shared_wr_out = ({$bits(shared_vrf_write_t){shared_wr_sel_vfu}} & shared_wr_vfu_in) |
                         ({$bits(shared_vrf_write_t){shared_wr_sel_buf}} & shared_wr_buf_in) |
                         ({$bits(shared_vrf_write_t){shared_wr_sel_vme}} & shared_wr_vme_in);

  // ---------------------------------------------------------------------------
  // Shared read-port MUX
  // ---------------------------------------------------------------------------

  always_comb begin
    vrf_raddr[VFU_VS2_RD] = vrf_addr_t'(0);
    vrf_raddr[VFU_VS1_RD] = vrf_addr_t'(0);
    vrf_raddr[VFU_VD_RD]  = vrf_addr_t'(0);
    sb_re[VFU_VS2_RD] = 1'b0;
    sb_re[VFU_VS1_RD] = 1'b0;
    sb_re[VFU_VD_RD]  = 1'b0;
    sb_id[SB_VFU_VS2_RD] = spatz_id_t'(0);
    sb_id[SB_VFU_VS1_RD] = spatz_id_t'(0);
    sb_id[SB_VFU_VD_RD]  = spatz_id_t'(0);

    if (shared_operand_rd_valid) begin
      vrf_raddr[VFU_VS2_RD] = shared_operand_rd_out.vs2.addr;
      sb_re[VFU_VS2_RD] = shared_operand_rd_out.vs2.re;
      sb_id[SB_VFU_VS2_RD] = shared_operand_rd_out.vs2.id;
      vrf_raddr[VFU_VS1_RD] = shared_operand_rd_out.vs1.addr;
      sb_re[VFU_VS1_RD] = shared_operand_rd_out.vs1.re;
      sb_id[SB_VFU_VS1_RD] = shared_operand_rd_out.vs1.id;
    end
    if (vme_move_rd_pending_q) begin
      vrf_raddr[VFU_VD_RD] = vme_move_addr_q;
      sb_re[VFU_VD_RD] = 1'b1;
      sb_id[SB_VFU_VD_RD] = vme_move_id_q;
    end else if (shared_move_rd_valid && shared_move_rd_gnt[0]) begin
      vrf_raddr[VFU_VD_RD] = vfu_raddr_s[2];
      sb_re[VFU_VD_RD] = vfu_re_s[2];
      sb_id[SB_VFU_VD_RD] = vfu_id_s[2];
    end
  end

  // ---------------------------------------------------------------------------
  // Shared write-port MUX
  // ---------------------------------------------------------------------------

  always_comb begin
    vrf_waddr[VFU_VD_WD]    = shared_wr_out.addr;
    vrf_wdata[VFU_VD_WD]    = shared_wr_out.data;
    vrf_wbe  [VFU_VD_WD]    = shared_wr_out.be;
    sb_we    [VFU_VD_WD]    = shared_wr_valid && shared_wr_out.we;
    sb_id    [SB_VFU_VD_WD] = shared_wr_out.id;
  end

`ifdef DOUBLE_BW
  always_comb begin : vlsu_read_ports
    vrf_raddr[VLSU_VD_RD0]  = vlsu_raddr_s[0][0];
    vrf_raddr[VLSU_VS2_RD0] = vlsu_raddr_s[0][1];
    vrf_raddr[VLSU_VD_RD1]  = vlsu_raddr_s[1][0];
    vrf_raddr[VLSU_VS2_RD1] = vlsu_raddr_s[1][1];

    sb_re[VLSU_VD_RD0]      = vlsu_re_s[0][0];
    sb_re[VLSU_VS2_RD0]     = vlsu_re_s[0][1];
    sb_re[VLSU_VD_RD1]      = vlsu_re_s[1][0];
    sb_re[VLSU_VS2_RD1]     = vlsu_re_s[1][1];

    sb_id[SB_VLSU_VD_RD0]   = vlsu_id_s[0][0];
    sb_id[SB_VLSU_VS2_RD0]  = vlsu_id_s[0][1];
    sb_id[SB_VLSU_VD_RD1]   = vlsu_id_s[1][0];
    sb_id[SB_VLSU_VS2_RD1]  = vlsu_id_s[1][1];
    sb_id[SB_VLSU_VD_WD0]   = vlsu_id_s[0][2];
    sb_id[SB_VLSU_VD_WD1]   = vlsu_id_s[1][2];

    vlsu_rdata_s[0][0]      = vrf_rdata[VLSU_VD_RD0];
    vlsu_rdata_s[0][1]      = vrf_rdata[VLSU_VS2_RD0];
    vlsu_rdata_s[1][0]      = vrf_rdata[VLSU_VD_RD1];
    vlsu_rdata_s[1][1]      = vrf_rdata[VLSU_VS2_RD1];

    vlsu_rvalid_s[0][0]     = vrf_rvalid[VLSU_VD_RD0];
    vlsu_rvalid_s[0][1]     = vrf_rvalid[VLSU_VS2_RD0];
    vlsu_rvalid_s[1][0]     = vrf_rvalid[VLSU_VD_RD1];
    vlsu_rvalid_s[1][1]     = vrf_rvalid[VLSU_VS2_RD1];

  end
`endif

`endif
  spatz_vrf #(
    .NrReadPorts (NrReadPorts ),
    .NrWritePorts(NrWritePorts),
    .FpuBufDepth (FpuBufDepth )
  ) i_vrf (
    .clk_i           (clk_i         ),
    .rst_ni          (rst_ni        ),
    .testmode_i      (testmode_i    ),
    // Write Ports
    .waddr_i         (vrf_waddr_buf ),
    .wdata_i         (vrf_wdata_buf ),
    .we_i            (vrf_we        ),
    .wbe_i           (vrf_wbe_buf   ),
    .wvalid_o        (vrf_wvalid    ),
  `ifdef BUF_FPU
    .fpu_buf_usage_i (vfu_buf_usage ),
  `endif
    // Read Ports
    .raddr_i         (vrf_raddr     ),
    .re_i            (vrf_re        ),
    .rdata_o         (vrf_rdata     ),
    .rvalid_o        (vrf_rvalid    )
`ifdef VENTAGLIO
    ,
    .vtl_redirect_write_i (vrf_vtl_redirect_write),
    .vtl_redirect_read_i  (vrf_vtl_redirect_read ),
    // master ports to VTL (write side)
    .waddr_o        (vrf_vtl_waddr),
    .wdata_o        (vrf_vtl_wdata),
    .we_o           (vrf_vtl_we),
    .wbe_o          (vrf_vtl_wbe),
    .wvalid_i       (vrf_vtl_wvalid),
    .wscatter_en_o  (vrf_vtl_wscatter_en),
    // master ports to VTL (read side)
    .raddr_o        (vrf_vtl_raddr),
    .re_o           (vrf_vtl_re),
    .rdata_i        (vrf_vtl_rdata),
    .rvalid_i       (vrf_vtl_rvalid),
    .rgather_en_o   (vrf_vtl_rgather_en)
`endif
  );

  ////////////////
  // Controller //
  ////////////////

`ifndef VME
  // Scoreboard read enable and write enable input signals
  logic      [NrReadPorts-1:0]              sb_re;
  logic      [NrWritePorts-1:0]             sb_we, sb_we_buf;
  spatz_id_t [NrReadPorts+NrWritePorts-1:0] sb_id, sb_buf_id;

`endif
  spatz_controller #(
    .NrVregfilePorts  (NrReadPorts+NrWritePorts),
    .NrWritePorts     (NrWritePorts            ),
    .RegisterRsp      (RegisterRsp             ),
    .spatz_issue_req_t(spatz_issue_req_t       ),
    .spatz_issue_rsp_t(spatz_issue_rsp_t       ),
    .spatz_rsp_t      (spatz_rsp_t             )
  ) i_controller (
    .clk_i            (clk_i           ),
    .rst_ni           (rst_ni          ),
    // X-intf
    .issue_valid_i    (issue_valid     ),
    .issue_ready_o    (issue_ready     ),
    .issue_req_i      (issue_req       ),
    .issue_rsp_o      (issue_rsp       ),
    .rsp_valid_o      (resp_valid      ),
    .rsp_ready_i      (resp_ready      ),
    .rsp_o            (resp            ),
    // FPU side channel
    .fpu_rnd_mode_i   (fpu_rnd_mode_i  ),
    .fpu_fmt_mode_i   (fpu_fmt_mode_i  ),
    // Spatz request
    .spatz_req_valid_o(spatz_req_valid ),
    .spatz_req_o      (spatz_req       ),
    // VFU
    .vfu_req_ready_i  (vfu_req_ready ),
    .vfu_rsp_valid_i  (vfu_rsp_buf_valid   ),
    .vfu_rsp_ready_o  (vfu_rsp_ready       ),
    .vfu_rsp_i        (vfu_rsp_buf         ),
    .vfu_vxsat_i      (vfu_vxsat           ),
    // VLSU
    .vlsu_req_ready_i (vlsu_req_ready      ),
    .vlsu_rsp_valid_i (vlsu_rsp_buf_valid  ),
    .vlsu_rsp_i       (vlsu_rsp_buf        ),
    // VLSD
    .vsldu_req_ready_i(vsldu_req_ready ),
    .vsldu_rsp_valid_i(vsldu_rsp_valid ),
    .vsldu_rsp_i      (vsldu_rsp       ),
`ifdef VENTAGLIO
    // VTL (Ventaglio): separate admit/retire path
    .vtl_req_ready_i  (vtl_req_ready   ),
    .vtl_rsp_valid_i  (vtl_rsp_valid   ),
    .vtl_rsp_i        (vtl_rsp         ),
`endif
`ifdef VME
    // VME
    .vme_req_ready_i  (vme_req_ready ),
    .vme_rsp_valid_i  (vme_rsp_valid   ),
    .vme_rsp_ready_o  (vme_rsp_ready   ),
    .vme_rsp_i        (vme_rsp         ),
    // Scoreboard check
    .sb_id_i          (sb_buf_id         ),
    .sb_wrote_result_i(vrf_wvalid        ),
    .sb_enable_i      ({sb_we_buf, sb_re}),
    .sb_enable_o      ({vrf_we, vrf_re}  ),
    .matrix_enable_o  (matrix_enable     )
`ifdef VENTAGLIO
    .sb_vtl_redirect_read_o  (vrf_vtl_redirect_read ),
    .sb_vtl_redirect_write_o (vrf_vtl_redirect_write),
    // Per-vreg "writer in flight" feed to Ventaglio's prefetch trigger.
    .vreg_write_pending_o    (vreg_write_pending    )
`endif
`else
    // Scoreboard check
    .sb_id_i          (sb_buf_id         ),
    .sb_wrote_result_i(vrf_wvalid        ),
    .sb_enable_i      ({sb_we_buf, sb_re}),
    .sb_enable_o      ({vrf_we, vrf_re}  )
`ifdef VENTAGLIO
    ,
    .sb_vtl_redirect_read_o  (vrf_vtl_redirect_read ),
    .sb_vtl_redirect_write_o (vrf_vtl_redirect_write),
    // Per-vreg "writer in flight" feed to Ventaglio's prefetch trigger.
    .vreg_write_pending_o    (vreg_write_pending    )
`endif
`endif
  );

  /////////
  // BUF //
  /////////

`ifdef VME
`ifdef BUF_FPU
  // If a VFU result cannot write the shared port directly, put it in the buffer.
  // The buffer itself arbitrates for the shared write port through
  // shared_wr_req[0].
  assign vfu_buf_en = vfu_we_s &&
                      (!shared_wr_vfu_gnt || !vrf_wvalid[VFU_VD_WD] ||
                       !vfu_buf_empty);
  assign vfu_buf_push = vfu_buf_en && !vfu_buf_full;
  assign vfu_buf_pop = shared_wr_vfu_gnt && vrf_wvalid[VFU_VD_WD] &&
                       !vfu_buf_empty;

  // Ack 1'b1 to the VFU as long as the buffer is not full
  assign vrf_vfu_wvalid = vfu_we_s && !vfu_buf_full;

  fifo_v3 #(
    .FALL_THROUGH (1'b0        ),
    .dtype        (vfu_buf_t   ),
    .DEPTH        (FpuBufDepth )
  ) i_vfu_buf (
    .clk_i      (clk_i                   ),
    .rst_ni     (rst_ni                  ),
    .flush_i    (1'b0                    ),
    .testmode_i (1'b0                    ),
    .full_o     (vfu_buf_full            ),
    .empty_o    (vfu_buf_empty           ),
    .usage_o    (vfu_buf_usage           ),
    .data_i     ({vfu_wdata_s,
                  vfu_waddr_s,
                  vfu_wbe_s,
                  vfu_id_s[3],
                  vfu_rsp,
                  vfu_rsp_valid}         ),
    .push_i     (vfu_buf_push            ),
    .data_o     (vfu_buf_data            ),
    .pop_i      (vfu_buf_pop             )
  );

`ifdef DOUBLE_BW
  // Buffering of VLSU1 when conflicting with VLSU0
  logic vlsu_buf_en, vlsu_buf_push, vlsu_buf_pop, vrf_vlsu_wvalid, vlsu_buf_full, vlsu_buf_empty;

  assign vlsu_buf_en =  sb_we[VLSU_VD_WD1] && (!vrf_wvalid[VLSU_VD_WD1] || (vrf_wvalid[VLSU_VD_WD1] && !vlsu_buf_empty));
  assign vlsu_buf_push = vlsu_buf_en && !vlsu_buf_full;
  assign vlsu_buf_pop = vrf_wvalid[VLSU_VD_WD1] && !vlsu_buf_empty;
  assign vrf_vlsu_wvalid = sb_we[VLSU_VD_WD1] && !vlsu_buf_full;

  fifo_v3 #(
    .FALL_THROUGH (1'b0         ),
    .dtype        (vlsu_buf_t   ),
    .DEPTH        (VlsuBufDepth )
  ) i_vlsu_buf (
    .clk_i      (clk_i                    ),
    .rst_ni     (rst_ni                   ),
    .flush_i    (1'b0                     ),
    .testmode_i (1'b0                     ),
    .full_o     (vlsu_buf_full            ),
    .empty_o    (vlsu_buf_empty           ),
    .usage_o    (vlsu_buf_usage           ),
    .data_i     ({vrf_wdata[VLSU_VD_WD1],
                  vrf_waddr[VLSU_VD_WD1],
                  vrf_wbe  [VLSU_VD_WD1],
                  sb_id [SB_VLSU_VD_WD1],
                  vlsu_rsp_t'('0), 1'b0}  ),
    .push_i     (vlsu_buf_push            ),
    .data_o     (vlsu_buf_data            ),
    .pop_i      (vlsu_buf_pop             )
  );

`endif
`endif
`else
`ifdef BUF_FPU
  // Buffering of FPU writes to VRF to hide the conflicts
  // This feature allows to not stall the FPU and achieve high FPU utilizations
  logic vfu_buf_en, vfu_buf_push, vfu_buf_pop, vrf_vfu_wvalid, vfu_buf_full, vfu_buf_empty;

  // If cannot write to VRF for a valid VFU result, enable the buffer
  assign vfu_buf_en =  sb_we[VFU_VD_WD] && (!vrf_wvalid[VFU_VD_WD] || (vrf_wvalid[VFU_VD_WD] && !vfu_buf_empty));
  assign vfu_buf_push = vfu_buf_en && !vfu_buf_full;
  assign vfu_buf_pop = vrf_wvalid[VFU_VD_WD] && !vfu_buf_empty;

  // Ack 1'b1 to the VFU as long as the buffer is not full
  assign vrf_vfu_wvalid = sb_we[VFU_VD_WD] && !vfu_buf_full;

  fifo_v3 #(
    .FALL_THROUGH (1'b0        ),
    .dtype        (vfu_buf_t   ),
    .DEPTH        (FpuBufDepth )
  ) i_vfu_buf (
    .clk_i      (clk_i                   ),
    .rst_ni     (rst_ni                  ),
    .flush_i    (1'b0                    ),
    .testmode_i (1'b0                    ),
    .full_o     (vfu_buf_full            ),
    .empty_o    (vfu_buf_empty           ),
    .usage_o    (vfu_buf_usage           ),
    .data_i     ({vrf_wdata[VFU_VD_WD],
                  vrf_waddr[VFU_VD_WD],
                  vrf_wbe  [VFU_VD_WD],
                  sb_id [SB_VFU_VD_WD],
                  vfu_rsp,
                  vfu_rsp_valid}         ),
    .push_i     (vfu_buf_push            ),
    .data_o     (vfu_buf_data            ),
    .pop_i      (vfu_buf_pop             )
  );

`ifdef DOUBLE_BW
  // Buffering of VLSU1 when conflicting with VLSU0
  logic vlsu_buf_en, vlsu_buf_push, vlsu_buf_pop, vrf_vlsu_wvalid, vlsu_buf_full, vlsu_buf_empty;

  assign vlsu_buf_en =  sb_we[VLSU_VD_WD1] && (!vrf_wvalid[VLSU_VD_WD1] || (vrf_wvalid[VLSU_VD_WD1] && !vlsu_buf_empty));
  assign vlsu_buf_push = vlsu_buf_en && !vlsu_buf_full;
  assign vlsu_buf_pop = vrf_wvalid[VLSU_VD_WD1] && !vlsu_buf_empty;
  assign vrf_vlsu_wvalid = sb_we[VLSU_VD_WD1] && !vlsu_buf_full;

  fifo_v3 #(
    .FALL_THROUGH (1'b0         ),
    .dtype        (vlsu_buf_t   ),
    .DEPTH        (VlsuBufDepth )
  ) i_vlsu_buf (
    .clk_i      (clk_i                    ),
    .rst_ni     (rst_ni                   ),
    .flush_i    (1'b0                     ),
    .testmode_i (1'b0                     ),
    .full_o     (vlsu_buf_full            ),
    .empty_o    (vlsu_buf_empty           ),
    .usage_o    (vlsu_buf_usage           ),
    .data_i     ({vrf_wdata[VLSU_VD_WD1],
                  vrf_waddr[VLSU_VD_WD1],
                  vrf_wbe  [VLSU_VD_WD1],
                  sb_id [SB_VLSU_VD_WD1],
                  vlsu_rsp,
                  vlsu_rsp_valid}         ),
    .push_i     (vlsu_buf_push            ),
    .data_o     (vlsu_buf_data            ),
    .pop_i      (vlsu_buf_pop             )
  );

`endif
`endif
`endif

  always_comb begin
    // Default assignments
    sb_we_buf = sb_we;
    vrf_wdata_buf = vrf_wdata;
    vrf_waddr_buf = vrf_waddr;
    vrf_wbe_buf = vrf_wbe;
    sb_buf_id = sb_id;
    // Responses
    vfu_rsp_buf = vfu_rsp;
    vfu_rsp_buf_valid = vfu_rsp_valid;
`ifdef VME

    // If the buffering feature is used for the FPU or VLSU,
    // Use the metadata to commit the data to the VRF
`ifdef BUF_FPU
    if (shared_wr_vfu_gnt && !vfu_buf_empty) begin
      vfu_rsp_buf = vfu_buf_data.rsp;
      vfu_rsp_buf_valid = vfu_buf_data.rsp_valid & vrf_wvalid[VFU_VD_WD];
    end else begin
      // If the buffer is being enabled in this cycle, don't send the response now
      if (vfu_buf_en) begin
        vfu_rsp_buf_valid = 1'b0;
      end
    end

`ifdef DOUBLE_BW
    if (!vlsu_buf_empty) begin
      sb_we_buf    [VLSU_VD_WD1] = 1'b1;
      vrf_wdata_buf[VLSU_VD_WD1] = vlsu_buf_data.wdata;
      vrf_waddr_buf[VLSU_VD_WD1] = vlsu_buf_data.waddr;
      vrf_wbe_buf  [VLSU_VD_WD1] = vlsu_buf_data.wbe;
      sb_buf_id    [SB_VLSU_VD_WD1] = vlsu_buf_data.wid;
    end
`endif
`endif
`else
    vlsu_rsp_buf = vlsu_rsp;
    vlsu_rsp_buf_valid = vlsu_rsp_valid;

    // If the buffering feature is used for the FPU or VLSU,
    // Use the metadata to commit the data to the VRF
`ifdef BUF_FPU
    if (!vfu_buf_empty) begin
      sb_we_buf    [VFU_VD_WD] = 1'b1;
      vrf_wdata_buf[VFU_VD_WD] = vfu_buf_data.wdata;
      vrf_waddr_buf[VFU_VD_WD] = vfu_buf_data.waddr;
      vrf_wbe_buf  [VFU_VD_WD] = vfu_buf_data.wbe;
      sb_buf_id    [SB_VFU_VD_WD] = vfu_buf_data.wid;
      vfu_rsp_buf = vfu_buf_data.rsp;
      vfu_rsp_buf_valid = vfu_buf_data.rsp_valid & vrf_wvalid[VFU_VD_WD];
    end else begin
      // If the buffer is being enabled in this cycle, don't send the response now
      if (vfu_buf_en) begin
        vfu_rsp_buf_valid = 1'b0;
      end
    end

`ifdef DOUBLE_BW
    // VLSU1 buffering
    // Check if interface 1 response is being buffered, if so do not send response now
    if (vlsu_rsp_valid && (vlsu_rsp.intf_id == 1'b1) && vlsu_buf_push)
      vlsu_rsp_buf_valid = 1'b0;

    if (!vlsu_buf_empty) begin
      sb_we_buf    [VLSU_VD_WD1] = 1'b1;
      vrf_wdata_buf[VLSU_VD_WD1] = vlsu_buf_data.wdata;
      vrf_waddr_buf[VLSU_VD_WD1] = vlsu_buf_data.waddr;
      vrf_wbe_buf  [VLSU_VD_WD1] = vlsu_buf_data.wbe;
      sb_buf_id    [SB_VLSU_VD_WD1] = vlsu_buf_data.wid;
      if (vlsu_buf_data.rsp_valid) begin
        vlsu_rsp_buf = vlsu_buf_data.rsp;
        vlsu_rsp_buf_valid = vrf_wvalid[VLSU_VD_WD1];
      end
    end else begin
      // If the buffer is being enabled in this cycle, don't send the response now
      if (vlsu_buf_en) begin
        vlsu_rsp_buf_valid = 1'b0;
      end
    end
`endif
`endif
`endif
  end // always_comb

  /////////
  // VFU //
  /////////

`ifdef VENTAGLIO
  logic vfu_vtl_req_ready;
`endif

  spatz_vfu #(
    .FPUImplementation(FPUImplementation)
  ) i_vfu (
    .clk_i            (clk_i                                                   ),
    .rst_ni           (rst_ni                                                  ),
    .hart_id_i        (hart_id_i                                               ),
    // Request
`ifdef VME
    .spatz_req_i      (spatz_req                                               ),
    .spatz_req_valid_i(spatz_req_valid && (spatz_req.ex_unit == VFU)),
    .spatz_req_ready_o(vfu_req_ready),
`else
    .spatz_req_i         (spatz_req                                            ),
    .spatz_req_valid_i   (spatz_req_valid                                      ),
    .spatz_req_ready_o   (vfu_req_ready                                        ),
`endif
`ifdef VENTAGLIO
    .vfu_vtl_req_ready_o (vfu_vtl_req_ready                                    ),
`endif
    // Response
    .vfu_rsp_valid_o  (vfu_rsp_valid                                           ),
    .vfu_rsp_ready_i  (vfu_rsp_ready                                           ),
    .vfu_rsp_o        (vfu_rsp                                                 ),
    // VRF
`ifdef VME
    .vrf_waddr_o      (vfu_waddr_s                                             ),
    .vrf_wdata_o      (vfu_wdata_s                                             ),
    .vrf_we_o         (vfu_we_s                                                ),
    .vrf_wbe_o        (vfu_wbe_s                                               ),
`ifdef BUF_FPU
    .vrf_wvalid_i     (vrf_vfu_wvalid                                          ),
`else
    .vrf_wvalid_i     ((shared_wr_vfu_gnt && vfu_we_s) && vrf_wvalid[VFU_VD_WD]),
`endif
    .vrf_id_o         (vfu_id_s                                                ),
    .vrf_raddr_o      (vfu_raddr_s                                             ),
    .vrf_re_o         (vfu_re_s                                                ),
    .vrf_rdata_i      (vrf_rdata[VFU_VD_RD:VFU_VS2_RD]                         ),
    .vrf_rvalid_i     (shared_rd_vfu_gnt & vrf_rvalid[VFU_VD_RD:VFU_VS2_RD]),
    // FPU side-channel
    .fpu_status_o     (fpu_status_o                                            ),
    .vxsat_o          (vfu_vxsat                                               )
  );

  /////////
  // VME //
  /////////

  spatz_vme #(
    .NrMemPorts      (NrMemPorts),
    .spatz_mem_req_t (spatz_mem_req_t),
    .spatz_mem_rsp_t (spatz_mem_rsp_t)
  ) i_vme (
    .clk_i            (clk_i                                                    ),
    .rst_ni           (rst_ni                                                   ),
    // Request
    .spatz_req_i      (spatz_req                                                ),
    .spatz_req_valid_i(spatz_req_valid && (spatz_req.ex_unit == VME)),
    .spatz_req_ready_o(vme_req_ready                                            ),
    .matrix_enable_i  (matrix_enable                                            ),
    // Response
    .vme_rsp_valid_o  (vme_rsp_valid                                            ),
    .vme_rsp_ready_i  (vme_rsp_ready                                            ),
    .vme_rsp_o        (vme_rsp                                                  ),
    // VRF one write port: Tile->Vector Move
    .vrf_waddr_o      (vme_waddr_s                                             ),
    .vrf_wdata_o      (vme_wdata_s                                             ),
    .vrf_we_o         (vme_we_s                                                ),
    .vrf_wbe_o        (vme_wbe_s                                               ),
    .vrf_wvalid_i     ((shared_wr_vme_gnt && vme_we_s) && vrf_wvalid[VFU_VD_WD]),
    // VRF three read ports: [0]=MAC vs2, [1]=MAC vs1, [2]=Vector->Tile Move
    .vrf_raddr_o      (vme_raddr_s                                             ),
    .vrf_re_o         (vme_re_s                                                ),
    .vrf_rgnt_i       (shared_rd_vme_accept                                    ),
    .vrf_rdata_i      (vrf_rdata[VFU_VD_RD:VFU_VS2_RD]                         ),
    .vrf_rvalid_i     (shared_rd_vme_gnt & vrf_rvalid[VFU_VD_RD:VFU_VS2_RD]),
    .vrf_id_o         (vme_id_s                                                ),
    .tile_mem_req_o          (tile_mem_req          ),
    .tile_mem_req_valid_o    (tile_mem_req_valid    ),
    .tile_mem_req_ready_i    (tile_mem_req_ready    ),
    .tile_mem_rsp_i          (tile_mem_rsp          ),
    .tile_mem_rsp_valid_i    (tile_mem_rsp_valid    ),
    .tile_mem_finished_o     (tile_mem_finished     ),
    .tile_mem_store_finished_o(tile_mem_store_finished)
`else
    .vrf_waddr_o      (vrf_waddr[VFU_VD_WD]                                    ),
    .vrf_wdata_o      (vrf_wdata[VFU_VD_WD]                                    ),
    .vrf_we_o         (sb_we[VFU_VD_WD]                                        ),
    .vrf_wbe_o        (vrf_wbe[VFU_VD_WD]                                      ),
`ifdef BUF_FPU
    .vrf_wvalid_i     (vrf_vfu_wvalid                                          ),
`else
    .vrf_wvalid_i     (vrf_wvalid[VFU_VD_WD]                                   ),
`endif
    .vrf_raddr_o      (vrf_raddr[VFU_VD_RD:VFU_VS2_RD]                         ),
    .vrf_re_o         (sb_re[VFU_VD_RD:VFU_VS2_RD]                             ),
    .vrf_rdata_i      (vrf_rdata[VFU_VD_RD:VFU_VS2_RD]                         ),
    .vrf_rvalid_i     (vrf_rvalid[VFU_VD_RD:VFU_VS2_RD]                        ),
    .vrf_id_o         ({sb_id[SB_VFU_VD_WD], sb_id[SB_VFU_VD_RD:SB_VFU_VS2_RD]}),
    // FPU side-channel
    .fpu_status_o     (fpu_status_o                                            ),
    .vxsat_o          (vfu_vxsat                                               )
`endif
  );

  //////////
  // VLSU //
  //////////

`ifdef VME
`ifdef DOUBLE_BW
  spatz_doublebw_vlsu #(
    .NrMemPorts      (NrMemPorts      ),
    .spatz_mem_req_t (spatz_mem_req_t ),
    .spatz_mem_rsp_t (spatz_mem_rsp_t )
  ) i_vlsu (
    .clk_i                   (clk_i                                                ),
    .rst_ni                  (rst_ni                                               ),
    .hart_id_i               (hart_id_i                                            ),
    // Request
    .spatz_req_i             (spatz_req                                            ),
    .spatz_req_valid_i       (spatz_req_valid                                      ),
    .spatz_req_ready_o       (vlsu_req_ready                                       ),
    // Response
    .vlsu_rsp_valid_o        (vlsu_rsp_valid                                       ),
    .vlsu_rsp_o              (vlsu_rsp                                             ),
    .vlsu_buf_full_i         (vlsu_buf_full                                        ),
    // A same-cycle interface-1 enqueue is pending even while the FIFO's
    // registered empty flag is still high. Keep load retirement behind that
    // write so the controller never releases a VRF dependency early.
    .vlsu_buf_empty_i        (vlsu_buf_empty && !vlsu_buf_push                     ),
    // VRF
    .vrf_wvalid_i            ({vrf_vlsu_wvalid, vrf_wvalid[VLSU_VD_WD0]}           ),
    .vrf_waddr_o             (vrf_waddr[VLSU_VD_WD1:VLSU_VD_WD0]                   ),
    .vrf_wdata_o             (vrf_wdata[VLSU_VD_WD1:VLSU_VD_WD0]                   ),
    .vrf_we_o                (sb_we[VLSU_VD_WD1:VLSU_VD_WD0]                       ),
    .vrf_wbe_o               (vrf_wbe[VLSU_VD_WD1:VLSU_VD_WD0]                     ),
    // Read from VRF
    .vrf_raddr_o             (vlsu_raddr_s                                         ),
    .vrf_re_o                (vlsu_re_s                                            ),
    .vrf_rdata_i             (vlsu_rdata_s                                         ),
    .vrf_rvalid_i            (vlsu_rvalid_s                                        ),
    .vrf_id_o                (vlsu_id_s                                            ),
    // Interface Memory
    .spatz_mem_req_o         (vlsu_mem_req                                          ),
    .spatz_mem_req_valid_o   (vlsu_mem_req_valid                                    ),
    .spatz_mem_req_ready_i   (vlsu_mem_req_ready                                    ),
    .spatz_mem_rsp_i         (vlsu_mem_rsp                                          ),
    .spatz_mem_rsp_valid_i   (vlsu_mem_rsp_valid                                    ),
    .spatz_mem_finished_o    (vlsu_mem_finished                                    ),
    .spatz_mem_str_finished_o(vlsu_mem_str_finished                                )
  );

  // Each port has one round-robin bit. On a stall it remembers the selected
  // client, so a late contender cannot displace an outstanding request.
  // The owner FIFO routes in-order responses independently of the next grant.
  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_vme_mem_arbiter
    logic owner_empty, owner_full, owner_head;
    logic selected_tile, request_fire, tile_turn_d, tile_turn_q;

    assign selected_tile = tile_mem_req_valid[port] &&
                           (!vlsu_mem_req_valid[port] || tile_turn_q);
    assign spatz_mem_req_o[port] = selected_tile ? tile_mem_req[port] :
                                                   vlsu_mem_req[port];
    assign spatz_mem_req_valid_o[port] = !owner_full &&
        (tile_mem_req_valid[port] || vlsu_mem_req_valid[port]);
    assign request_fire = spatz_mem_req_valid_o[port] &&
                          spatz_mem_req_ready_i[port];
    assign tile_turn_d = spatz_mem_req_valid_o[port] ?
                         (selected_tile ^ request_fire) : tile_turn_q;
    `FF(tile_turn_q, tile_turn_d, 1'b1)

    assign tile_mem_req_ready[port] = selected_tile && !owner_full &&
                                      spatz_mem_req_ready_i[port];
    assign vlsu_mem_req_ready[port] = !selected_tile && !owner_full &&
                                      spatz_mem_req_ready_i[port];

    // Newest owner at bit zero. A response retires the oldest entry by
    // decreasing the depth. Simultaneous push/pop keeps the depth constant.
    logic [7:0] owners_q;
    logic [3:0] depth_d, depth_q;
    logic response_fire;

    assign owner_empty = depth_q == '0;
    assign owner_full = depth_q[3];
    assign owner_head = owners_q[depth_q[2:0] - 3'd1];
    assign response_fire = spatz_mem_rsp_valid_i[port] && !owner_empty;
    assign depth_d = (request_fire == response_fire) ? depth_q :
                     request_fire ? depth_q + 4'd1 : depth_q - 4'd1;
    `FF(depth_q, depth_d, '0)
    `FFLNR(owners_q, {owners_q[6:0], selected_tile}, request_fire, clk_i)

    assign tile_mem_rsp[port] = spatz_mem_rsp_i[port];
    assign vlsu_mem_rsp[port] = spatz_mem_rsp_i[port];
    assign tile_mem_rsp_valid[port] = spatz_mem_rsp_valid_i[port] &&
                                      !owner_empty && owner_head;
    assign vlsu_mem_rsp_valid[port] = spatz_mem_rsp_valid_i[port] &&
                                      !owner_empty && !owner_head;
  end
`else
  spatz_vlsu #(
    .NrMemPorts      (NrMemPorts      ),
    .spatz_mem_req_t (spatz_mem_req_t ),
    .spatz_mem_rsp_t (spatz_mem_rsp_t )
  ) i_vlsu (
    .clk_i                   (clk_i                                                ),
    .rst_ni                  (rst_ni                                               ),
    .hart_id_i               (hart_id_i                                            ),
    // Request
    .spatz_req_i             (spatz_req                                            ),
    .spatz_req_valid_i       (spatz_req_valid                                      ),
    .spatz_req_ready_o       (vlsu_req_ready                                       ),
    // Response
    .vlsu_rsp_valid_o        (vlsu_rsp_valid                                       ),
    .vlsu_rsp_o              (vlsu_rsp                                             ),
    // VRF
    .vrf_waddr_o             (vrf_waddr[VLSU_VD_WD]                                ),
    .vrf_wdata_o             (vrf_wdata[VLSU_VD_WD]                                ),
    .vrf_we_o                (sb_we[VLSU_VD_WD]                                    ),
    .vrf_wbe_o               (vrf_wbe[VLSU_VD_WD]                                  ),
    .vrf_wvalid_i            (vrf_wvalid[VLSU_VD_WD]                               ),
    .vrf_raddr_o             ({vrf_raddr[VLSU_VS2_RD],  vrf_raddr[VLSU_VD_RD] }    ),
    .vrf_re_o                ({sb_re[VLSU_VS2_RD],      sb_re[VLSU_VD_RD]     }    ),
    .vrf_rdata_i             ({vrf_rdata[VLSU_VS2_RD],  vrf_rdata[VLSU_VD_RD] }    ),
    .vrf_rvalid_i            ({vrf_rvalid[VLSU_VS2_RD], vrf_rvalid[VLSU_VD_RD]}    ),
    .vrf_id_o                ({sb_id[SB_VLSU_VD_WD],    sb_id[SB_VLSU_VS2_RD],    sb_id[SB_VLSU_VD_RD]}),
    // Interface Memory
    .spatz_mem_req_o         (spatz_mem_req_o                                      ),
    .spatz_mem_req_valid_o   (spatz_mem_req_valid_o                                ),
    .spatz_mem_req_ready_i   (spatz_mem_req_ready_i                                ),
    .spatz_mem_rsp_i         (spatz_mem_rsp_i                                      ),
    .spatz_mem_rsp_valid_i   (spatz_mem_rsp_valid_i                                ),
    .spatz_mem_finished_o    (vlsu_mem_finished                                    ),
    .spatz_mem_str_finished_o(vlsu_mem_str_finished                                )
  );
`endif
`else
`ifdef DOUBLE_BW
  spatz_doublebw_vlsu #(
    .NrMemPorts      (NrMemPorts      ),
    .spatz_mem_req_t (spatz_mem_req_t ),
    .spatz_mem_rsp_t (spatz_mem_rsp_t )
  ) i_vlsu (
    .clk_i                   (clk_i                                                ),
    .rst_ni                  (rst_ni                                               ),
    .hart_id_i               (hart_id_i                                            ),
    // Request
    .spatz_req_i             (spatz_req                                            ),
    .spatz_req_valid_i       (spatz_req_valid                                      ),
    .spatz_req_ready_o       (vlsu_req_ready                                       ),
    // Response
    .vlsu_rsp_valid_o        (vlsu_rsp_valid                                       ),
    .vlsu_rsp_o              (vlsu_rsp                                             ),
    .vlsu_buf_full_i         (vlsu_buf_full                                        ),
    .vlsu_buf_empty_i        (vlsu_buf_empty                                       ),
    // VRF
    .vrf_wvalid_i            ({vrf_vlsu_wvalid, vrf_wvalid[VLSU_VD_WD0]}           ),
    .vrf_waddr_o             (vrf_waddr[VLSU_VD_WD1:VLSU_VD_WD0]                   ),
    .vrf_wdata_o             (vrf_wdata[VLSU_VD_WD1:VLSU_VD_WD0]                   ),
    .vrf_we_o                (sb_we[VLSU_VD_WD1:VLSU_VD_WD0]                       ),
    .vrf_wbe_o               (vrf_wbe[VLSU_VD_WD1:VLSU_VD_WD0]                     ),
    // Read from VRF
    .vrf_raddr_o             (vrf_raddr[VLSU_VS2_RD1:VLSU_VD_RD0]                  ),
    .vrf_re_o                (sb_re[VLSU_VS2_RD1:VLSU_VD_RD0]                      ),
    .vrf_rdata_i             (vrf_rdata[VLSU_VS2_RD1:VLSU_VD_RD0]                  ),
    .vrf_rvalid_i            (vrf_rvalid[VLSU_VS2_RD1:VLSU_VD_RD0]                 ),
    .vrf_id_o                ({sb_id[SB_VLSU_VD_WD1], sb_id[SB_VLSU_VS2_RD1], sb_id[SB_VLSU_VD_RD1],   // VLSU Interface-1
                               sb_id[SB_VLSU_VD_WD0], sb_id[SB_VLSU_VS2_RD0], sb_id[SB_VLSU_VD_RD0]}), // VLSU Interface-0
    // Interface Memory
    .spatz_mem_req_o         (spatz_mem_req_o                                      ),
    .spatz_mem_req_valid_o   (spatz_mem_req_valid_o                                ),
    .spatz_mem_req_ready_i   (spatz_mem_req_ready_i                                ),
    .spatz_mem_rsp_i         (spatz_mem_rsp_i                                      ),
    .spatz_mem_rsp_valid_i   (spatz_mem_rsp_valid_i                                ),
    .spatz_mem_finished_o    (spatz_mem_finished                                   ),
    .spatz_mem_str_finished_o(spatz_mem_str_finished                               )
  );
`else
  spatz_vlsu #(
    .NrMemPorts      (NrMemPorts      ),
    .spatz_mem_req_t (spatz_mem_req_t ),
    .spatz_mem_rsp_t (spatz_mem_rsp_t )
  ) i_vlsu (
    .clk_i                   (clk_i                                                ),
    .rst_ni                  (rst_ni                                               ),
    .hart_id_i               (hart_id_i                                            ),
    // Request
    .spatz_req_i             (spatz_req                                            ),
    .spatz_req_valid_i       (spatz_req_valid                                      ),
    .spatz_req_ready_o       (vlsu_req_ready                                       ),
    // Response
    .vlsu_rsp_valid_o        (vlsu_rsp_valid                                       ),
    .vlsu_rsp_o              (vlsu_rsp                                             ),
    // VRF
    .vrf_waddr_o             (vrf_waddr[VLSU_VD_WD]                                ),
    .vrf_wdata_o             (vrf_wdata[VLSU_VD_WD]                                ),
    .vrf_we_o                (sb_we[VLSU_VD_WD]                                    ),
    .vrf_wbe_o               (vrf_wbe[VLSU_VD_WD]                                  ),
    .vrf_wvalid_i            (vrf_wvalid[VLSU_VD_WD]                               ),
    .vrf_raddr_o             ({vrf_raddr[VLSU_VS2_RD],  vrf_raddr[VLSU_VD_RD] }    ),
    .vrf_re_o                ({sb_re[VLSU_VS2_RD],      sb_re[VLSU_VD_RD]     }    ),
    .vrf_rdata_i             ({vrf_rdata[VLSU_VS2_RD],  vrf_rdata[VLSU_VD_RD] }    ),
    .vrf_rvalid_i            ({vrf_rvalid[VLSU_VS2_RD], vrf_rvalid[VLSU_VD_RD]}    ),
    .vrf_id_o                ({sb_id[SB_VLSU_VD_WD],    sb_id[VLSU_VS2_RD],    sb_id[VLSU_VD_RD]}),
    // Interface Memory
    .spatz_mem_req_o         (spatz_mem_req_o                                      ),
    .spatz_mem_req_valid_o   (spatz_mem_req_valid_o                                ),
    .spatz_mem_req_ready_i   (spatz_mem_req_ready_i                                ),
    .spatz_mem_rsp_i         (spatz_mem_rsp_i                                      ),
    .spatz_mem_rsp_valid_i   (spatz_mem_rsp_valid_i                                ),
    .spatz_mem_finished_o    (spatz_mem_finished                                   ),
    .spatz_mem_str_finished_o(spatz_mem_str_finished                               )
  );
`endif
`endif

  /////////////////
  // VSLDU + VTL //
  /////////////////
  //
  // With Ventaglio compiled in (`ifdef VENTAGLIO), VSLDU and VTL share the
  // physical VRF write/read slot (VSLDU_VD_WD / VSLDU_VS2_RD) through a
  // priority mux (VTL wins). The two units have separate admit/retire
  // handshakes to the controller (vsldu_* and vtl_*).
  //
  // Without Ventaglio, only VSLDU exists; it wires directly to the slot
  // and the cluster is vanilla Spatz.

`ifdef VENTAGLIO
  // Per-unit master signals that feed the priority arbiter below.
  vrf_addr_t mst_vtl_waddr,  mst_vsldu_waddr;
  vrf_data_t mst_vtl_wdata,  mst_vsldu_wdata;
  logic      mst_vtl_we,     mst_vsldu_we;
  vrf_be_t   mst_vtl_wbe,    mst_vsldu_wbe;
  logic      mst_vtl_wvalid, mst_vsldu_wvalid;
  spatz_id_t mst_vtl_wid,    mst_vsldu_wid;

  vrf_addr_t mst_vtl_raddr,  mst_vsldu_raddr;
  logic      mst_vtl_re,     mst_vsldu_re;
  vrf_data_t mst_vtl_rdata,  mst_vsldu_rdata;
  logic      mst_vtl_rvalid, mst_vsldu_rvalid;
  spatz_id_t mst_vtl_rid,    mst_vsldu_rid;

  always_comb begin : proc_arbitrate_vtl_vsldu_write
    sb_we[VSLDU_VD_WD]     = 1'b0; // default disable
    vrf_waddr[VSLDU_VD_WD] = '0;
    vrf_wdata[VSLDU_VD_WD] = '0;
    vrf_wbe[VSLDU_VD_WD]   = '0;
    mst_vtl_wvalid         = '0;
    mst_vsldu_wvalid       = '0;
    sb_id[SB_VSLDU_VD_WD]  = '0;
    // VTL issues write requests with priority
    if (mst_vtl_we) begin
      vrf_waddr[VSLDU_VD_WD] = mst_vtl_waddr;
      vrf_wdata[VSLDU_VD_WD] = mst_vtl_wdata;
      sb_we[VSLDU_VD_WD]     = 1'b1;
      vrf_wbe[VSLDU_VD_WD]   = mst_vtl_wbe;
      mst_vtl_wvalid         = vrf_wvalid[VSLDU_VD_WD];
      sb_id[SB_VSLDU_VD_WD]  = mst_vtl_wid;
    end else if (mst_vsldu_we) begin
      vrf_waddr[VSLDU_VD_WD] = mst_vsldu_waddr;
      vrf_wdata[VSLDU_VD_WD] = mst_vsldu_wdata;
      sb_we[VSLDU_VD_WD]     = 1'b1;
      vrf_wbe[VSLDU_VD_WD]   = mst_vsldu_wbe;
      mst_vsldu_wvalid       = vrf_wvalid[VSLDU_VD_WD];
      sb_id[SB_VSLDU_VD_WD]  = mst_vsldu_wid;
    end
  end

  always_comb begin : proc_arbitrate_vtl_vsldu_read
    vrf_raddr[VSLDU_VS2_RD] = '0;
    sb_re[VSLDU_VS2_RD]     = 1'b0;
    mst_vtl_rdata           = '0;
    mst_vtl_rvalid          = '0;
    mst_vsldu_rdata         = '0;
    mst_vsldu_rvalid        = '0;
    sb_id[SB_VSLDU_VS2_RD]  = '0;
    if (mst_vtl_re) begin
      vrf_raddr[VSLDU_VS2_RD] = mst_vtl_raddr;
      sb_re[VSLDU_VS2_RD]     = 1'b1;
      mst_vtl_rdata           = vrf_rdata[VSLDU_VS2_RD];
      mst_vtl_rvalid          = vrf_rvalid[VSLDU_VS2_RD];
      sb_id[SB_VSLDU_VS2_RD]  = mst_vtl_rid;
    end else if (mst_vsldu_re) begin
      vrf_raddr[VSLDU_VS2_RD] = mst_vsldu_raddr;
      sb_re[VSLDU_VS2_RD]     = 1'b1;
      mst_vsldu_rdata         = vrf_rdata[VSLDU_VS2_RD];
      mst_vsldu_rvalid        = vrf_rvalid[VSLDU_VS2_RD];
      sb_id[SB_VSLDU_VS2_RD]  = mst_vsldu_rid;
    end
  end

  ventaglio #(
    .NarrowDataWidth  (VRFWordWidth ),
    .WideDataWidth    (VRFWordWidth * VENTAGLIO_WFACTOR)
  ) i_vtl (
    .clk_i            (clk_i             ),
    .rst_ni           (rst_ni            ),
    .testmode_i       (testmode_i        ),

    // Request
    .spatz_req_i          (spatz_req                                      ),
    .spatz_req_valid_i    (spatz_req_valid                                ),
    // VTL has its own admit handshake to the controller. Ventaglio drives
    // vtl_req_ready high when its spill is free to accept the next
    // use_vtl op (vventclr or vfx); the controller gates vtl_stall on it.
    .vtl_req_ready_o      (vtl_req_ready                                  ),
    // req_ready signal from VFU
    .spatz_vfu_req_ready_i(vfu_vtl_req_ready                              ),
    // Response — VTL retirement path, distinct from VSLDU.
    // Only fires for vventclr; vfxmacc/vfxmul retire via vfu_rsp.
    .vtl_rsp_valid_o  (vtl_rsp_valid                                  ),
    .vtl_rsp_o        (vtl_rsp                                        ),
    // from VFU
    .vfu_rsp_valid_i  (vfu_rsp_valid    ),
    .vfu_rsp_i        (vfu_rsp          ),

    // slave ports from VRF
    .waddr_i          (vrf_vtl_waddr     ),
    .wdata_i          (vrf_vtl_wdata     ),
    .we_i             (vrf_vtl_we        ),
    .wbe_i            (vrf_vtl_wbe       ),
    .wvalid_o         (vrf_vtl_wvalid    ),
    .wscatter_en_i    (vrf_vtl_wscatter_en),

    .raddr_i          (vrf_vtl_raddr     ),
    .re_i             (vrf_vtl_re        ),
    .rdata_o          (vrf_vtl_rdata     ),
    .rvalid_o         (vrf_vtl_rvalid    ),
    .rgather_en_i     (vrf_vtl_rgather_en),
    // master ports to VRF (routed through the arbiter above)
    .vrf_waddr_o      (mst_vtl_waddr       ),
    .vrf_wdata_o      (mst_vtl_wdata       ),
    .vrf_we_o         (mst_vtl_we          ),
    .vrf_wbe_o        (mst_vtl_wbe         ),
    .vrf_wvalid_i     (mst_vtl_wvalid      ),
    .vrf_raddr_o      (mst_vtl_raddr       ),
    .vrf_re_o         (mst_vtl_re          ),
    .vrf_rdata_i      (mst_vtl_rdata       ),
    .vrf_rvalid_i     (mst_vtl_rvalid      ),
    .vrf_id_o         ({mst_vtl_wid, mst_vtl_rid})
  );

  spatz_vsldu i_vsldu (
    .clk_i            (clk_i                                          ),
    .rst_ni           (rst_ni                                         ),
    // Request
    .spatz_req_i      (spatz_req                                      ),
    .spatz_req_valid_i(spatz_req_valid                                ),
    .spatz_req_ready_o(vsldu_req_ready                                ),
    // Response
    .vsldu_rsp_valid_o(vsldu_rsp_valid                                ),
    .vsldu_rsp_o      (vsldu_rsp                                      ),
    // VRF (master ports; routed through proc_arbitrate_vtl_vsldu_* muxes)
    .vrf_waddr_o      (mst_vsldu_waddr                                ),
    .vrf_wdata_o      (mst_vsldu_wdata                                ),
    .vrf_we_o         (mst_vsldu_we                                   ),
    .vrf_wbe_o        (mst_vsldu_wbe                                  ),
    .vrf_wvalid_i     (mst_vsldu_wvalid                               ),
    .vrf_raddr_o      (mst_vsldu_raddr                                ),
    .vrf_re_o         (mst_vsldu_re                                   ),
    .vrf_rdata_i      (mst_vsldu_rdata                                ),
    .vrf_rvalid_i     (mst_vsldu_rvalid                               ),
    .vrf_id_o         ({mst_vsldu_wid, mst_vsldu_rid}                 )
  );

`else // !VENTAGLIO — vanilla Spatz: VSLDU wires directly to its slot.

  spatz_vsldu i_vsldu (
    .clk_i            (clk_i                                          ),
    .rst_ni           (rst_ni                                         ),
    // Request
    .spatz_req_i      (spatz_req                                      ),
    .spatz_req_valid_i(spatz_req_valid                                ),
    .spatz_req_ready_o(vsldu_req_ready                                ),
    // Response
    .vsldu_rsp_valid_o(vsldu_rsp_valid                                ),
    .vsldu_rsp_o      (vsldu_rsp                                      ),
    // VRF (direct connection to the VSLDU slot)
    .vrf_waddr_o      (vrf_waddr[VSLDU_VD_WD]                         ),
    .vrf_wdata_o      (vrf_wdata[VSLDU_VD_WD]                         ),
    .vrf_we_o         (sb_we[VSLDU_VD_WD]                             ),
    .vrf_wbe_o        (vrf_wbe[VSLDU_VD_WD]                           ),
    .vrf_wvalid_i     (vrf_wvalid[VSLDU_VD_WD]                        ),
    .vrf_raddr_o      (vrf_raddr[VSLDU_VS2_RD]                        ),
    .vrf_re_o         (sb_re[VSLDU_VS2_RD]                            ),
    .vrf_rdata_i      (vrf_rdata[VSLDU_VS2_RD]                        ),
    .vrf_rvalid_i     (vrf_rvalid[VSLDU_VS2_RD]                       ),
    .vrf_id_o         ({sb_id[SB_VSLDU_VD_WD], sb_id[SB_VSLDU_VS2_RD]})
  );
`endif // VENTAGLIO

  ////////////////
  // Assertions //
  ////////////////

  if (spatz_pkg::N_IPU == 0)
    $error("[spatz] Each Spatz needs at least one IPU");

  if (spatz_pkg::N_FU != 2**$clog2(spatz_pkg::N_FU))
    $error("[spatz] The number of FUs needs to be a power of two");

  if (spatz_pkg::VLEN != 2**$clog2(spatz_pkg::VLEN))
    $error("[spatz] The vector length needs to be a power of two");

  if (spatz_pkg::ELEN*spatz_pkg::N_FU > spatz_pkg::VLEN)
    $error("[spatz] VLEN needs a min size of N_FU*%d.", spatz_pkg::ELEN);

  if (NrMemPorts == 0)
    $error("[spatz] Spatz requires at least one memory port.");

endmodule : spatz
