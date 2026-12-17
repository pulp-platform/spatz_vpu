// Copyright 2023 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Matheus Cavalcante, ETH Zurich
//
// The controller contains all of the CSR registers, the instruction decoder,
// the operation issuer, the register scoreboard, and the result write back to
// the main core.

module spatz_controller
  import spatz_pkg::*;
  import rvv_pkg::*;
  import fpnew_pkg::roundmode_e;
  import fpnew_pkg::fmt_mode_t;
  #(
    parameter int  unsigned NrVregfilePorts   = 1,
    parameter int  unsigned NrWritePorts      = 1,
    parameter bit           RegisterRsp       = 0,
    parameter type          spatz_issue_req_t = logic,
    parameter type          spatz_issue_rsp_t = logic,
    parameter type          spatz_rsp_t       = logic
  ) (
    input  logic                                   clk_i,
    input  logic                                   rst_ni,
    // Snitch Issue
    input  logic                                   issue_valid_i,
    output logic                                   issue_ready_o,
    input  spatz_issue_req_t                       issue_req_i,
    output spatz_issue_rsp_t                       issue_rsp_o,
    output logic                                   rsp_valid_o,
    input  logic                                   rsp_ready_i,
    output spatz_rsp_t                             rsp_o,
    // FPU untimed sidechannel
    input  roundmode_e                             fpu_rnd_mode_i,
    input  fmt_mode_t                              fpu_fmt_mode_i,
    // Spatz request
    output logic                                   spatz_req_valid_o,
    output spatz_req_t                             spatz_req_o,
    // VFU
    input  logic                                   vfu_req_ready_i,
    input  logic                                   vfu_rsp_valid_i,
    output logic                                   vfu_rsp_ready_o,
    input  vfu_rsp_t                               vfu_rsp_i,
    // VLSU
    input  logic                                   vlsu_req_ready_i,
    input  logic                                   vlsu_rsp_valid_i,
    input  vlsu_rsp_t                              vlsu_rsp_i,
    // VSLDU
    input  logic                                   vsldu_req_ready_i,
    input  logic                                   vsldu_rsp_valid_i,
    input  vsldu_rsp_t                             vsldu_rsp_i,
    // VRF Scoreboard
    input  logic             [NrVregfilePorts-1:0] sb_enable_i,
    input  logic             [NrWritePorts-1:0]    sb_wrote_result_i,
    output logic             [NrVregfilePorts-1:0] sb_enable_o,
    input  spatz_id_t        [NrVregfilePorts-1:0] sb_id_i
  );

// Include FF
`include "common_cells/registers.svh"

  /////////////
  // Signals //
  /////////////

  // Spatz request
  spatz_req_t spatz_req;
  logic       spatz_req_valid;
  logic       spatz_req_illegal;

  // A vl=0 op retires with no response, so tracking it would never clear
  logic spatz_req_tracked;
  assign spatz_req_tracked = spatz_req.ex_unit != CON && (spatz_req.vl != '0 || spatz_req.op_arith.is_reduction);

  //////////
  // CSRs //
  //////////

  // CSR registers
  vlen_t  vstart_d, vstart_q;
  vlen_t  vl_d, vl_q;
  vtype_t vtype_d, vtype_q;

  `FF(vstart_q, vstart_d, '0)
  `FF(vl_q, vl_d, '0)
  `FF(vtype_q, vtype_d, '{vill: 1'b1, vsew: EW_8, vlmul: LMUL_1, default: '0})

  always_comb begin : proc_vcsr
    automatic logic [$clog2(MAXVL):0] vlmax = 0;

    vstart_d = vstart_q;
    vl_d     = vl_q;
    vtype_d  = vtype_q;

    if (spatz_req_valid) begin
      // Reset vstart to zero if we have a new non CSR operation
      if (spatz_req.op_cfg.reset_vstart)
        vstart_d = '0;

      // Set new vstart if we have a VCSR instruction
      // that accesses the vstart register.
      if (spatz_req.op == VCSR) begin
        if (spatz_req.op_cfg.write_vstart) begin
          vstart_d = vlen_t'(spatz_req.rs1);
        end else if (spatz_req.op_cfg.set_vstart) begin
          vstart_d = vstart_q | vlen_t'(spatz_req.rs1);
        end else if (spatz_req.op_cfg.clear_vstart) begin
          vstart_d = vstart_q & ~vlen_t'(spatz_req.rs1);
        end
      end

      // Change vtype and vl if we have a config instruction
      if (spatz_req.op == VCFG) begin
        // Check if vtype is valid
        if ((spatz_req.vtype.vsew > MAXEW) || (spatz_req.vtype.vlmul inside {LMUL_RES, LMUL_F8}) || (signed'(spatz_req.vtype.vlmul) + signed'($clog2(ELEN)) < signed'(spatz_req.vtype.vsew))) begin
          // Invalid
          vtype_d = '{vill: 1'b1, vsew: EW_8, vlmul: LMUL_1, default: '0};
          vl_d    = '0;
        end else begin
          // Valid

          // Set new vtype
          vtype_d = spatz_req.vtype;
          if (!spatz_req.op_cfg.keep_vl) begin
            // Normal stripmining mode or set to MAXVL
            vlmax = VLENB >> spatz_req.vtype.vsew;

            unique case (spatz_req.vtype.vlmul)
              LMUL_F2: vlmax >>= 1;
              LMUL_F4: vlmax >>= 2;
              LMUL_1 : vlmax <<= 0;
              LMUL_2 : vlmax <<= 1;
              LMUL_4 : vlmax <<= 2;
              LMUL_8 : vlmax <<= 3;
              default: vlmax = vlmax;
            endcase

            vl_d = (int'(vlmax) < spatz_req.rs1) ? vlmax : spatz_req.rs1;
          end else begin
            // Keep vl mode

            // If new vtype changes ration, mark as illegal
            if (($signed(spatz_req.vtype.vsew) - $signed(vtype_q.vsew)) != ($signed(spatz_req.vtype.vlmul) - $signed(vtype_q.vlmul))) begin
              vtype_d = '{vill: 1'b1, vsew: EW_8, vlmul: LMUL_1, default: '0};
              vl_d    = '0;
            end
          end
        end
      end // spatz_req.op == VCFG
    end // spatz_req_valid
  end

  //////////////
  // Decoding //
  //////////////

  // Decoder req
  decoder_req_t decoder_req;
  logic         decoder_req_valid;
  // Decoder rsp
  decoder_rsp_t decoder_rsp;
  logic         decoder_rsp_valid;

  spatz_decoder i_decoder (
    .clk_i              (clk_i            ),
    .rst_ni             (rst_ni           ),
    // Request
    .decoder_req_i      (decoder_req      ),
    .decoder_req_valid_i(decoder_req_valid),
    // Response
    .decoder_rsp_o      (decoder_rsp      ),
    .decoder_rsp_valid_o(decoder_rsp_valid),
    // FPU untimed sidechannel
    .fpu_rnd_mode_i     (fpu_rnd_mode_i   ),
    .fpu_fmt_mode_i     (fpu_fmt_mode_i   )
  );

  // Decode new instruction if new request arrives
  always_comb begin : proc_decode
    decoder_req       = '0;
    decoder_req_valid = 1'b0;

    // Decode new instruction if one is received and spatz is ready
    if (issue_valid_i && issue_ready_o) begin
      decoder_req.instr = issue_req_i.data_op;
      decoder_req.rs1   = issue_req_i.data_arga;
      decoder_req.rs2   = issue_req_i.data_argb;
      decoder_req.rsd   = issue_req_i.data_argc;
      decoder_req.rd    = issue_req_i.id;
      decoder_req.vtype = vtype_q;
      decoder_req_valid = 1'b1;
    end
  end // proc_decode

  ////////////////////
  // Request Buffer //
  ////////////////////

  // Spatz request
  spatz_req_t buffer_spatz_req;
  // Buffer state signals
  logic       req_buffer_ready, req_buffer_valid, req_buffer_pop;

  // One element wide instruction buffer
  fall_through_register #(
    .T(spatz_req_t)
  ) i_req_buffer (
    .clk_i     (clk_i                ),
    .rst_ni    (rst_ni               ),
    .clr_i     (1'b0                 ),
    .testmode_i(1'b0                 ),
    .ready_o   (req_buffer_ready     ),
    .valid_o   (req_buffer_valid     ),
    .data_i    (decoder_rsp.spatz_req),
    .valid_i   (decoder_rsp_valid    ),
    .data_o    (buffer_spatz_req     ),
    .ready_i   (req_buffer_pop       )
  );

  ////////////////
  // Scoreboard //
  ////////////////

  // Which instruction is writing to each vector register? Is it the first register of its group?
  typedef struct packed {
    spatz_id_t id;
    logic valid;
    logic base;
  } [NRVREG-1:0] write_table_t;
  write_table_t write_table_d, write_table_q;

  // Which instructions are reading each vector register, as the first or as another register of a group?
  logic [NRVREG-1:0][NrParallelInstructions-1:0] read_base_d, read_base_q, read_inner_d, read_inner_q;

  `FF(read_base_q, read_base_d, '0)
  `FF(read_inner_q, read_inner_d, '0)
  `FF(write_table_q, write_table_d, '{default: '0})

  // Registers of the group starting at base. A group with a fractional EMUL takes one register
  function automatic logic [NRVREG-1:0] vreg_group(vreg_t base, int log2_emul);
    return NRVREG'((1 << (1 << (log2_emul > 0 ? log2_emul : 0))) - 1) << base;
  endfunction

  // Register groups of the operands of the instruction being issued
  logic [NRVREG-1:0] group_vs1, group_vs2, group_vd;
  always_comb begin : proc_groups
    automatic int emul_vs1 = signed'(vtype_q.vlmul);
    automatic int emul_vs2 = signed'(vtype_q.vlmul);
    automatic int emul_vd  = signed'(vtype_q.vlmul);

    if (spatz_req.ex_unit == LSU) begin
      emul_vd  += int'(spatz_req.vtype.vsew) - int'(vtype_q.vsew);
      emul_vs2 += int'(spatz_req.op_mem.ew) - int'(vtype_q.vsew);
    end else begin
      if (spatz_req.op_arith.widen_vs1 || spatz_req.op_arith.widen_vs2) begin
        emul_vd++;
        if (!spatz_req.op_arith.widen_vs1) emul_vs1++;
        if (!spatz_req.op_arith.widen_vs2) emul_vs2++;
      end
      if (spatz_req.op_arith.is_narrowing) emul_vs2++;

      // Masks, scalars and reduction results take one register
      if (spatz_req.op inside {[VMSEQ:VMXNOR], VFCMP} || spatz_req.op_arith.is_scalar || spatz_req.op_arith.is_reduction)
        emul_vd = 0;
      if (spatz_req.op inside {[VMANDNOT:VMXNOR]} || spatz_req.op_arith.is_scalar || spatz_req.op_arith.is_reduction)
        emul_vs1 = 0;
      if (spatz_req.op inside {[VMANDNOT:VMXNOR]} || spatz_req.op_arith.is_scalar)
        emul_vs2 = 0;
    end

    group_vs1 = spatz_req.use_vs1 ? vreg_group(spatz_req.vs1, emul_vs1) : '0;
    group_vs2 = spatz_req.use_vs2 ? vreg_group(spatz_req.vs2, emul_vs2) : '0;
    group_vd  = spatz_req.use_vd || spatz_req.vd_is_src ? vreg_group(spatz_req.vd, emul_vd) : '0;
  end : proc_groups

  // Port scoreboard. Keeps track of the dependencies of this instruction with other instructions
  typedef struct packed {
    logic [NrParallelInstructions-1:0] deps;
    logic prevent_chaining; // Prevent chaining with some "risky" instructions
  } scoreboard_metadata_t;

  scoreboard_metadata_t [NrParallelInstructions-1:0] scoreboard_q, scoreboard_d;
  `FF(scoreboard_q, scoreboard_d, '0)

  // Did the instruction write to the VRF in the previous cycle?
`ifdef DOUBLE_BW
  logic [NumVLSUInterfaces-1:0] [NrParallelInstructions-1:0] wrote_result_q, wrote_result_d;

  // Following counters are used only by DOUBLE_BW for tracking
  logic [NumVLSUInterfaces-1:0] [NrParallelInstructions-1:0] done_result_q, done_result_d;

  // Counter to track the vlen completed for each instruction
  vlen_t [NrParallelInstructions-1:0] vl_cnt_d, vl_cnt_q, vl_max_d, vl_max_q;
  // Bytes of a vector handled by the first VLSU interface: half of it rounded up to two VRF
  // words, as the VLSU splits it, or all of it if smaller
  function automatic vlen_t intf0_bytes(vlen_t bytes);
    automatic vlen_t half = ((bytes + 2*VRFWordBWidth - 1) / (2*VRFWordBWidth)) * VRFWordBWidth;
    return (bytes < half) ? bytes : half;
  endfunction

  // VLSU interfaces write independently and in parallel (unlike VFU/VSLDU,
  // which share a single sequential vl_cnt progress counter), so each
  // interface's own completion progress must be tracked separately.
  vlen_t [NumVLSUInterfaces-1:0] [NrParallelInstructions-1:0] vlsu_vl_cnt_d, vlsu_vl_cnt_q;

  // Is this instruction a narrowing instruction?
  logic [NrParallelInstructions-1:0] narrow_q, narrow_d;

  `FF(done_result_q, done_result_d, '0)
  `FF(vl_cnt_q, vl_cnt_d, '0)
  `FF(vl_max_q, vl_max_d, '0)
  // Bytes of each instruction's vector, to check that chained instructions split it alike
  vlen_t [NrParallelInstructions-1:0] vl_bytes_d, vl_bytes_q;
  `FF(vl_bytes_q, vl_bytes_d, '0)
  `FF(vlsu_vl_cnt_q, vlsu_vl_cnt_d, '0)
  `FF(narrow_q, narrow_d, '0)
`else
  logic [NrParallelInstructions-1:0] wrote_result_q, wrote_result_d;
`endif

  `FF(wrote_result_q, wrote_result_d, '0)

  // Is this instruction a narrowing or widening instruction?
  logic [NrParallelInstructions-1:0] narrow_wide_q, narrow_wide_d;
  `FF(narrow_wide_q, narrow_wide_d, '0)

  // Did this narrowing instruction write to the VRF in the previous cycle?
  logic [NrParallelInstructions-1:0] wrote_result_narrowing_q, wrote_result_narrowing_d;
  `FF(wrote_result_narrowing_q, wrote_result_narrowing_d, '0)

  always_comb begin : scoreboard
    // Maintain stated
    read_base_d              = read_base_q;
    read_inner_d             = read_inner_q;
    write_table_d            = write_table_q;
    scoreboard_d             = scoreboard_q;
    narrow_wide_d            = narrow_wide_q;
    wrote_result_narrowing_d = wrote_result_narrowing_q;

    // Nobody wrote to the VRF yet
    wrote_result_d = '0;
    sb_enable_o    = '0;

`ifdef DOUBLE_BW
    done_result_d        = done_result_q;
    narrow_d             = narrow_q;
    vl_cnt_d             = vl_cnt_q;
    vl_max_d             = vl_max_q;
    vl_bytes_d           = vl_bytes_q;
    vlsu_vl_cnt_d         = vlsu_vl_cnt_q;
`endif

    for (int unsigned port = 0; port < NrVregfilePorts; port++) begin
`ifdef DOUBLE_BW
      // Calculate the load-store interface id to use here for chaining
      automatic logic intID;

      // For vlsu ports use the write status of the corresponding interface
      if (port inside {SB_VLSU_VS2_RD0, SB_VLSU_VD_RD0, SB_VLSU_VD_WD0}) begin
        intID = 0;
      end else if (port inside {SB_VLSU_VS2_RD1, SB_VLSU_VD_RD1, SB_VLSU_VD_WD1}) begin
        intID = 1;
      // For non vlsu ports, use the vector length to find the interface id for write status checks
      end else begin
        intID = (vl_cnt_q[sb_id_i[port]] < vl_max_d[sb_id_i[port]]) ? 0 : 1;
      end

      // Enable the VRF port if the dependant instructions wrote in the previous cycle.
      // Gate on BOTH DOUBLE_BW halves of the dependency, not just intID (this
      // port's own half): intID is derived from THIS instruction's own
      // vl_cnt/vl_max ratio, which has no relation to which half of the
      // DEPENDENCY's data this instruction actually needs (e.g. a narrow
      // vl=1 consumer like vmv.x.s always computes intID=0 for itself, so
      // checking only half 0 of a wide producer's completion status lets a
      // read of that producer's half-1 elements through before half 1 has
      // actually finished writing).
      sb_enable_o[port] = sb_enable_i[port] && &(~scoreboard_q[sb_id_i[port]].deps | (wrote_result_q[0] | done_result_q[0]) & (wrote_result_q[1] | done_result_q[1])) && (!(|scoreboard_q[sb_id_i[port]].deps) || !scoreboard_q[sb_id_i[port]].prevent_chaining);
`else
      sb_enable_o[port] = sb_enable_i[port] && &(~scoreboard_q[sb_id_i[port]].deps | wrote_result_q) && (!(|scoreboard_q[sb_id_i[port]].deps) || !scoreboard_q[sb_id_i[port]].prevent_chaining);
`endif
    end

`ifdef DOUBLE_BW
    // Store the decisions
    for (int unsigned port = 0; port < NrVregfilePorts; port++) begin
      automatic int unsigned port_idx = port - SB_VFU_VD_WD;
      if (sb_enable_o[port]) begin
        // VFU and VSLDU: intID derived from vl_cnt progress, vl_cnt updated every successful write
        if (port inside {SB_VFU_VD_WD, SB_VSLDU_VD_WD}) begin
          automatic logic  intID  = (vl_cnt_q[sb_id_i[port]] < vl_max_d[sb_id_i[port]]) ? 0 : 1;
          automatic int VRFWriteSize = narrow_q[sb_id_i[port]] ? VRFWordBWidth >> 1 : VRFWordBWidth;

          // Update vl_cnt if actually written into the VRF
          if (sb_wrote_result_i[port_idx])
            vl_cnt_d[sb_id_i[port]] += VRFWriteSize;

          wrote_result_narrowing_d[sb_id_i[port]] = sb_wrote_result_i[port_idx] ^ narrow_wide_q[sb_id_i[port]];
          wrote_result_d[intID][sb_id_i[port]]    = sb_wrote_result_i[port_idx] && (!narrow_wide_q[sb_id_i[port]] || wrote_result_narrowing_q[sb_id_i[port]]);
          if ((vl_cnt_q[sb_id_i[port]] + VRFWriteSize) >= (intID ? vl_bytes_q[sb_id_i[port]] : vl_max_d[sb_id_i[port]]))
            done_result_d[intID][sb_id_i[port]] = wrote_result_d[intID][sb_id_i[port]];
        end
        // VLSU: intID is fixed per interface (0 for WD0, 1 for WD1)
        if (port inside {SB_VLSU_VD_WD0, SB_VLSU_VD_WD1}) begin
          automatic int unsigned intID  = port - SB_VLSU_VD_WD0;
          wrote_result_narrowing_d[sb_id_i[port]] = sb_wrote_result_i[port_idx] ^ narrow_wide_q[sb_id_i[port]];
          wrote_result_d[intID][sb_id_i[port]]    = sb_wrote_result_i[port_idx] && (!narrow_wide_q[sb_id_i[port]] || wrote_result_narrowing_q[sb_id_i[port]]);

          // Track this interface's own write progress (VLSU interfaces
          // write independently/in parallel, not sequentially like
          // VFU/VSLDU's shared vl_cnt) and latch a sticky "done" once this
          // interface has written its full share. Without this, a chained
          // consumer's read gate could only ever pass by coinciding with
          // the single-cycle wrote_result_q pulse, which is not guaranteed
          // to align with when the consumer's read is actually evaluated
          if (sb_wrote_result_i[port_idx])
            vlsu_vl_cnt_d[intID][sb_id_i[port]] += VRFWordBWidth;
          // Written as cnt+size >= max rather than cnt >= max-size: vl_max_d
          // can be smaller than a single VRFWordBWidth write (e.g. a tiny
          // vl=4,e32 request), and max-size would underflow in that case.
          if ((vlsu_vl_cnt_q[intID][sb_id_i[port]] + VRFWordBWidth) >=
              (intID ? vl_bytes_q[sb_id_i[port]] - vl_max_d[sb_id_i[port]] : vl_max_d[sb_id_i[port]]))
            done_result_d[intID][sb_id_i[port]] = wrote_result_d[intID][sb_id_i[port]];
        end
      end
    end
`else
    // Store the decisions for all write-destination ports: VFU, VLSU, VSLDU
    for (int unsigned port = 0; port < NrVregfilePorts; port++) begin
      if (sb_enable_o[port] && (port inside {SB_VFU_VD_WD, SB_VLSU_VD_WD, SB_VSLDU_VD_WD})) begin
        automatic int unsigned port_idx = port - SB_VFU_VD_WD;
        wrote_result_narrowing_d[sb_id_i[port]] = sb_wrote_result_i[port_idx] ^ narrow_wide_q[sb_id_i[port]];
        wrote_result_d[sb_id_i[port]]           = sb_wrote_result_i[port_idx] && (!narrow_wide_q[sb_id_i[port]] || wrote_result_narrowing_q[sb_id_i[port]]);
      end
    end
`endif

    // A unit has finished its VRF access. Reset the scoreboard. For each instruction, check
    // if a dependency existed. If so, invalidate it.
    if (vfu_rsp_valid_i) begin
      for (int unsigned vreg = 0; vreg < NRVREG; vreg++) begin
        read_base_d[vreg][vfu_rsp_i.id]  = 1'b0;
        read_inner_d[vreg][vfu_rsp_i.id] = 1'b0;
        if (write_table_q[vreg].id == vfu_rsp_i.id && write_table_q[vreg].valid)
          write_table_d[vreg] = '0;
      end

      scoreboard_d[vfu_rsp_i.id]             = '0;
      narrow_wide_d[vfu_rsp_i.id]            = 1'b0;
      wrote_result_narrowing_d[vfu_rsp_i.id] = 1'b0;
`ifdef DOUBLE_BW
      narrow_d[vfu_rsp_i.id]                 = 1'b0;
      wrote_result_d[0][vfu_rsp_i.id]        = 1'b0;
      wrote_result_d[1][vfu_rsp_i.id]        = 1'b0;
      done_result_d[0][vfu_rsp_i.id]         = 1'b0;
      done_result_d[1][vfu_rsp_i.id]         = 1'b0;
      vl_cnt_d[vfu_rsp_i.id]                 = '0;
`endif
      for (int unsigned insn = 0; insn < NrParallelInstructions; insn++)
        scoreboard_d[insn].deps[vfu_rsp_i.id] = 1'b0;
    end
    if (vlsu_rsp_valid_i) begin
      for (int unsigned vreg = 0; vreg < NRVREG; vreg++) begin
        read_base_d[vreg][vlsu_rsp_i.id]  = 1'b0;
        read_inner_d[vreg][vlsu_rsp_i.id] = 1'b0;
        if (write_table_q[vreg].id == vlsu_rsp_i.id && write_table_q[vreg].valid)
          write_table_d[vreg] = '0;
      end

      scoreboard_d[vlsu_rsp_i.id]             = '0;
      narrow_wide_d[vlsu_rsp_i.id]            = 1'b0;
      wrote_result_narrowing_d[vlsu_rsp_i.id] = 1'b0;
`ifdef DOUBLE_BW
      narrow_d[vlsu_rsp_i.id]                 = 1'b0;
      wrote_result_d[0][vlsu_rsp_i.id]        = 1'b0;
      wrote_result_d[1][vlsu_rsp_i.id]        = 1'b0;
      done_result_d[0][vlsu_rsp_i.id]         = 1'b0;
      done_result_d[1][vlsu_rsp_i.id]         = 1'b0;
      vl_cnt_d[vlsu_rsp_i.id]                 = '0;
      vlsu_vl_cnt_d[0][vlsu_rsp_i.id]         = '0;
      vlsu_vl_cnt_d[1][vlsu_rsp_i.id]         = '0;
`endif
      for (int unsigned insn = 0; insn < NrParallelInstructions; insn++)
        scoreboard_d[insn].deps[vlsu_rsp_i.id] = 1'b0;
    end
    if (vsldu_rsp_valid_i) begin
      for (int unsigned vreg = 0; vreg < NRVREG; vreg++) begin
        read_base_d[vreg][vsldu_rsp_i.id]  = 1'b0;
        read_inner_d[vreg][vsldu_rsp_i.id] = 1'b0;
        if (write_table_q[vreg].id == vsldu_rsp_i.id && write_table_q[vreg].valid)
          write_table_d[vreg] = '0;
      end

      scoreboard_d[vsldu_rsp_i.id]             = '0;
      narrow_wide_d[vsldu_rsp_i.id]            = 1'b0;
      wrote_result_narrowing_d[vsldu_rsp_i.id] = 1'b0;
`ifdef DOUBLE_BW
      narrow_d[vsldu_rsp_i.id]                 = 1'b0;
      wrote_result_d[0][vsldu_rsp_i.id]        = 1'b0;
      wrote_result_d[1][vsldu_rsp_i.id]        = 1'b0;
      done_result_d[0][vsldu_rsp_i.id]         = 1'b0;
      done_result_d[1][vsldu_rsp_i.id]         = 1'b0;
      vl_cnt_d[vsldu_rsp_i.id]                 = '0;
`endif
      for (int unsigned insn = 0; insn < NrParallelInstructions; insn++)
        scoreboard_d[insn].deps[vsldu_rsp_i.id] = 1'b0;
    end

    // Initialize the scoreboard metadata if we have a new instruction issued.
    if (spatz_req_valid && spatz_req_tracked) begin
      for (int unsigned vreg = 0; vreg < NRVREG; vreg++) begin
        automatic logic is_vs1 = vreg == spatz_req.vs1;
        automatic logic is_vs2 = vreg == spatz_req.vs2;
        automatic logic is_vd  = vreg == spatz_req.vd;

        // RAW and WAW hazards. Chaining follows the words of a group in order, so it needs both
        // groups to start at the same register
        if (write_table_d[vreg].valid && (group_vs1[vreg] || group_vs2[vreg] || group_vd[vreg])) begin
          scoreboard_d[spatz_req.id].deps[write_table_d[vreg].id] = 1'b1;
          if ((group_vs1[vreg] && is_vs1 != write_table_d[vreg].base) ||
              (group_vs2[vreg] && is_vs2 != write_table_d[vreg].base) ||
              (group_vd[vreg]  && is_vd  != write_table_d[vreg].base))
            scoreboard_d[spatz_req.id].prevent_chaining = 1'b1;
        end

        // WAR hazard
        if (spatz_req.use_vd && group_vd[vreg]) begin
          scoreboard_d[spatz_req.id].deps |= read_base_d[vreg] | read_inner_d[vreg];
          if (|(is_vd ? read_inner_d[vreg] : read_base_d[vreg]))
            scoreboard_d[spatz_req.id].prevent_chaining = 1'b1;
        end

        // Track the registers of this instruction
        read_base_d[vreg][spatz_req.id]  = (group_vs1[vreg] && is_vs1) || (group_vs2[vreg] && is_vs2) ||
                                           (spatz_req.vd_is_src && group_vd[vreg] && is_vd);
        read_inner_d[vreg][spatz_req.id] = (group_vs1[vreg] && !is_vs1) || (group_vs2[vreg] && !is_vs2) ||
                                           (spatz_req.vd_is_src && group_vd[vreg] && !is_vd);
      end

      // tackling v0 RAW hazard: only masked vector instructions read v0. Loads and stores keep
      // their vm bit in op_mem; op_arith.vm stays 0 for them and for scalar ops
      if (spatz_req.ex_unit == LSU ? !spatz_req.op_mem.vm
                                   : !spatz_req.op_arith.vm && !spatz_req.op_arith.is_scalar) begin
        scoreboard_d[spatz_req.id].deps[write_table_d[0].id] |= write_table_d[0].valid;
        read_base_d[0][spatz_req.id] = 1'b1;
      end

      if (spatz_req.use_vd)
        for (int unsigned vreg = 0; vreg < NRVREG; vreg++)
          if (group_vd[vreg])
            write_table_d[vreg] = '{id: spatz_req.id, valid: 1'b1, base: vreg == spatz_req.vd};

      // Loads can expose a VRF write one cycle before a chained consumer
      // can safely observe the data on the shared read ports.
      if (spatz_req.op inside {VLE, VSLIDEUP, VLSE, VLXE, VSSE, VSXE})
        scoreboard_d[spatz_req.id].prevent_chaining = 1'b1;

      // A slide down by a VRF word or more reads ahead of the word its source is writing
      if (spatz_req.op == VSLIDEDOWN && !spatz_req.op_sld.insert && spatz_req.rs1 >= (VRFWordBWidth >> spatz_req.vtype.vsew))
        scoreboard_d[spatz_req.id].prevent_chaining = 1'b1;

      // Is this a narrowing or widening instruction?
      if (spatz_req.op_arith.is_narrowing || spatz_req.op_arith.widen_vs1 || spatz_req.op_arith.widen_vs2)
        narrow_wide_d[spatz_req.id] = 1'b1;

`ifdef DOUBLE_BW
      // Chaining follows each VLSU interface's part of a register, and the VLSU splits a
      // register by vl: only chain to instructions with the same vl in bytes
      for (int unsigned insn = 0; insn < NrParallelInstructions; insn++)
        if (insn != spatz_req.id && scoreboard_d[spatz_req.id].deps[insn] && vl_bytes_q[insn] != vlen_t'(spatz_req.vl << spatz_req.vtype.vsew))
          scoreboard_d[spatz_req.id].prevent_chaining = 1'b1;
      vl_bytes_d[spatz_req.id] = spatz_req.vl << spatz_req.vtype.vsew;

      narrow_d[spatz_req.id] = spatz_req.op_arith.is_narrowing;

      // Track request vl for vector chaining, used only for DOUBLE_BW
      // Default spatz uses 1-bit credit counter using wrote_result_q for chaining
      // Bytes before the second VLSU interface's part of the vector (same split as the VLSU)
      vl_max_d[spatz_req.id]      = intf0_bytes(spatz_req.vl << spatz_req.vtype.vsew);
      vl_cnt_d[spatz_req.id]      = '0;
      vlsu_vl_cnt_d[0][spatz_req.id] = '0;
      vlsu_vl_cnt_d[1][spatz_req.id] = '0;
`endif
    end

    // An instruction never depends on itself
    for (int insn = 0; insn < NrParallelInstructions; insn++)
      scoreboard_d[insn].deps[insn] = 1'b0;
  end

  /////////////
  // Issuing //
  /////////////

  // Retire CSR instruction and write back result to main core.
  logic retire_csr;

  // Response channel to the core is ready
  logic rsp_ready_d;

  // We stall issuing a new instruction if the corresponding execution unit is
  // not ready yet. Or we have a change in LMUL, for which we need to let all the
  // units finish first before scheduling a new operation (to avoid running into
  // issues with the socreboard).
  logic stall, vfu_stall, vlsu_stall, vsldu_stall, vtl_stall, csr_stall;
  assign stall       = (vfu_stall | vlsu_stall | vsldu_stall | vtl_stall | csr_stall)
                       & req_buffer_valid;
  assign vfu_stall   = ~vfu_req_ready_i & (spatz_req.ex_unit == VFU);
  assign vlsu_stall  = ~vlsu_req_ready_i & (spatz_req.ex_unit == LSU);
  // The CSR response has no other backpressure
  assign csr_stall   = ~rsp_ready_d & (spatz_req.ex_unit == CON);
`ifdef VENTAGLIO
  // VSLDU stalls only for true SLD-routed non-VTL ops (the VTL/VSLDU
  // shared-port arbiter routes use_vtl ops through ventaglio instead).
  assign vsldu_stall = ~vsldu_req_ready_i &
                       (spatz_req.ex_unit == SLD && !spatz_req.op_vtl.use_vtl);
  // VTL stalls for ANY use_vtl op (vventclr = SLD-routed, vfx = VFU-routed)
  // so vfxmacc/vfxmul wait for vventclr (and other in-flight VTL ops) to
  // drain ventaglio's spill register before admitting.
  assign vtl_stall   = ~vtl_req_ready_i & spatz_req.op_vtl.use_vtl;
`else
  assign vsldu_stall = ~vsldu_req_ready_i & (spatz_req.ex_unit == SLD);
  assign vtl_stall   = 1'b0;
`endif

  // Running instructions
  logic      [NrParallelInstructions-1:0] running_insn_d, running_insn_q;
  spatz_id_t                              next_insn_id;
  logic                                   running_insn_full;
  `FF(running_insn_q, running_insn_d, '0)

  find_first_one #(
    .WIDTH(NrParallelInstructions)
  ) i_ffo_next_insn_id (
    .in_i       (~running_insn_q  ),
    .first_one_o(next_insn_id     ),
    .no_ones_o  (running_insn_full)
  );

  // Pop the buffer if we do not have a unit stall
  assign req_buffer_pop = ~stall & req_buffer_valid && !running_insn_full;

  // Issue new operation to execution units
  always_comb begin : ex_issue
    retire_csr = 1'b0;

    // Define new spatz request
    spatz_req         = buffer_spatz_req;
    spatz_req.id      = next_insn_id;
    spatz_req_illegal = decoder_rsp_valid ? decoder_rsp.instr_illegal : 1'b0;
    spatz_req_valid   = req_buffer_pop && !spatz_req_illegal && !running_insn_full;

    // We have a new instruction and there is no stall.
    if (spatz_req_valid) begin
      case (spatz_req.ex_unit)
        VFU: begin
          // Overwrite all csrs in request
          spatz_req.vtype  = vtype_q;
          spatz_req.vl     = spatz_req.op_arith.widen_vs1 || spatz_req.op_arith.widen_vs2 ? vl_q * 2 : vl_q;
          spatz_req.vstart = vstart_q;

          // Is this a scalar request?
          if (spatz_req.op_arith.is_scalar) begin
            spatz_req.vtype  = buffer_spatz_req.vtype;
            spatz_req.vl     = 1;
            spatz_req.vstart = '0;
          end

          // Cap vl for mask instructions
          if (spatz_req.op inside {VMAND, VMANDNOT, VMOR, VMXOR,
                                   VMORNOT, VMNAND, VMNOR, VMXNOR}) begin
            spatz_req.vl     = (vl_q + (8 << int'(spatz_req.vtype.vsew)) - 1) >> (int'(spatz_req.vtype.vsew) + 3);
            spatz_req.vstart = '0;
          end
        end

        LSU: begin
          // Overwrite vl and vstart in request (preserve vtype with vsew)
          spatz_req.vl     = vl_q;
          spatz_req.vstart = vstart_q;
        end

        SLD: begin
          // Overwrite all csrs in request
          spatz_req.vtype  = vtype_q;
          spatz_req.vl     = vl_q;
          spatz_req.vstart = vstart_q;

          // Is this a scalar request?
          if (spatz_req.op_arith.is_scalar) begin
            spatz_req.vl     = 1;
            spatz_req.vstart = '0;
          end
        end

        default: begin
          // Do not overwrite csrs, but retire new csr information
          retire_csr = 1'b1;
        end
      endcase
    end
  end // ex_issue

  always_comb begin: proc_next_insn_id
    // Maintain state
    running_insn_d = running_insn_q;

    // New instruction!
    if (spatz_req_valid && spatz_req_tracked)
      running_insn_d[next_insn_id] = 1'b1;

    // Finished a instruction
    if (vfu_rsp_valid_i)
      running_insn_d[vfu_rsp_i.id] = 1'b0;
    if (vlsu_rsp_valid_i)
      running_insn_d[vlsu_rsp_i.id] = 1'b0;
    if (vsldu_rsp_valid_i)
      running_insn_d[vsldu_rsp_i.id] = 1'b0;
  end: proc_next_insn_id

  // Respond to core about the decoded instruction.
  always_comb begin : acc_issue_resp
    issue_rsp_o = '0;

    // Is there something running on Spatz? If so, prevent Snitch from reading the fcsr register
    issue_rsp_o.isfloat = |running_insn_q;

    // We have a new valid instruction
    if (decoder_rsp_valid && !decoder_rsp.instr_illegal) begin
      // Accept the new instruction
      issue_rsp_o.accept = 1'b1;

      case (decoder_rsp.spatz_req.ex_unit)
        CON: begin
          // The instruction being issued, not the one currently leaving the request buffer
          issue_rsp_o.writeback = decoder_rsp.spatz_req.use_rd;
        end
        VFU: begin
          // Scalar results such as vmv.x.s are written back to the core
          issue_rsp_o.writeback = decoder_rsp.spatz_req.use_rd;
          // Scalar FP ops use the VFU path but do not depend on the vector vtype CSR.
          if (vtype_q.vill && !decoder_rsp.spatz_req.op_arith.is_scalar) begin
            issue_rsp_o.accept = 1'b0;
            issue_rsp_o.exception = 1'b1;
          end
        end
        LSU: begin
          issue_rsp_o.loadstore = 1'b1;
          if (vtype_q.vill) begin
            issue_rsp_o.accept = 1'b0;
            issue_rsp_o.exception = 1'b1;
          end
        end
        SLD: begin
          if (vtype_q.vill) begin
            issue_rsp_o.accept = 1'b0;
            issue_rsp_o.exception = 1'b1;
          end
        end
        default:;
      endcase // Operation type
    // The decoding resulted in an illegal instruction
    end else if (decoder_rsp_valid && decoder_rsp.instr_illegal) begin
      // Do not accept it
      issue_rsp_o.accept = 1'b0;
      issue_rsp_o.exception = 1'b1;
    end
  end // acc_issue_resp

  //////////////
  // Retiring //
  //////////////

  vfu_rsp_t vfu_rsp;
  logic     vfu_rsp_valid;
  logic     vfu_rsp_ready;

  spill_register #(
    .T(vfu_rsp_t)
  ) i_vfu_scalar_response (
    .clk_i  (clk_i                          ),
    .rst_ni (rst_ni                         ),
    .data_i (vfu_rsp_i                      ),
    .valid_i(vfu_rsp_valid_i && vfu_rsp_i.wb),
    .ready_o(vfu_rsp_ready_o                ),
    .data_o (vfu_rsp                        ),
    .valid_o(vfu_rsp_valid                  ),
    .ready_i(vfu_rsp_ready                  )
  );

  logic       rsp_valid_d;
  spatz_rsp_t rsp_d;
  // Never bypassed, the CSR issue stall needs a registered ready
  spill_register #(
    .T     (spatz_rsp_t),
    .Bypass(1'b0       )
  ) i_spatz_rsp_register (
    .clk_i  (clk_i       ),
    .rst_ni (rst_ni      ),
    .data_i (rsp_d       ),
    .valid_i(rsp_valid_d ),
    .ready_o(rsp_ready_d ),
    .data_o (rsp_o       ),
    .valid_o(rsp_valid_o ),
    .ready_i(rsp_ready_i )
  );

  // Retire an operation/instruction and write back result to core
  // if necessary.
  always_comb begin : retire
    rsp_d       = '0;
    rsp_valid_d = '0;

    vfu_rsp_ready = 1'b0;

    if (retire_csr) begin
`ifdef MEMPOOL_SPATZ
      rsp_d.write = 1'b1;
`endif
      // Read CSR and write back to cpu
      if (spatz_req.op == VCSR) begin
        if (spatz_req.use_rd) begin
          unique case (spatz_req.op_csr.addr)
            riscv_instr::CSR_VSTART: rsp_d.data = elen_t'(vstart_q);
            riscv_instr::CSR_VL    : rsp_d.data = elen_t'(vl_q);
            riscv_instr::CSR_VTYPE : rsp_d.data = elen_t'(vtype_q);
            riscv_instr::CSR_VLENB : rsp_d.data = elen_t'(VLENB);
            riscv_instr::CSR_VXSAT : rsp_d.data = '0;
            riscv_instr::CSR_VXRM  : rsp_d.data = '0;
            riscv_instr::CSR_VCSR  : rsp_d.data = '0;
            default: rsp_d.data                 = '0;
          endcase
        end
        rsp_d.id    = spatz_req.rd;
        rsp_valid_d = 1'b1;
      end else begin
        // Change configuration and send back vl
        rsp_d.id    = spatz_req.rd;
        rsp_d.data  = elen_t'(vl_d);
        rsp_valid_d = 1'b1;
      end
    end else if (vfu_rsp_valid) begin
      rsp_d.id      = vfu_rsp.rd;
      rsp_d.data    = vfu_rsp.result;
`ifdef MEMPOOL_SPATZ
      rsp_d.write   = 1'b1;
`endif
      rsp_valid_d   = 1'b1;
      vfu_rsp_ready = rsp_ready_d;
    end
  end // retire

  // Signal to core that Spatz is ready for a new instruction
  assign issue_ready_o = req_buffer_ready;

  // Send request off to execution units
  assign spatz_req_o       = spatz_req;
  assign spatz_req_valid_o = spatz_req_valid;

endmodule : spatz_controller
