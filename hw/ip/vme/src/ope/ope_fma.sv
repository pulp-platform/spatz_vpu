// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Danilo Cammarata, ETH Zürich
// Author: Pei-Yu Lin, ETH Zürich

`include "common_cells/registers.svh"

module ope_fma #(
  parameter fpnew_pkg::fp_format_e   FpFormat    = fpnew_pkg::fp_format_e'(0),
  parameter int unsigned             NumPipeRegs = 0,
  parameter fpnew_pkg::pipe_config_t PipeConfig  = fpnew_pkg::BEFORE,
  parameter logic                    Stallable   = 1'b0,
  parameter bit SharedInputStage = 1'b0,
  parameter bit SharedProduct = 1'b0,
  parameter bit GatedPipeline = 1'b0,

  localparam int unsigned WIDTH = fpnew_pkg::FP_ENCODINGS[FpFormat].exp_bits +
                                 fpnew_pkg::FP_ENCODINGS[FpFormat].man_bits + 1 // do not change
) (
  input logic                      clk_i,
  input logic                      rst_ni,
  // Input signals
  input logic [1:0][WIDTH-1:0]     operands_i, // multiplicands, both encoded as FpFormat
  input logic [WIDTH-1:0]          addend_i,   // accumulator/addend, always FpFormat
  input  logic                     valid_i,
  output logic                     ready_o,
  input logic                      reg_enable_i,
  // Output signals
  output logic                     result_valid_o,
  input  logic                     result_ready_i,
  output logic [WIDTH-1:0]         result_o,
  input logic [47:0] product_i
);

  // ----------
  // Constants
  // ----------
  localparam int unsigned EXP_BITS = fpnew_pkg::FP_ENCODINGS[FpFormat].exp_bits;
  localparam int unsigned MAN_BITS = fpnew_pkg::FP_ENCODINGS[FpFormat].man_bits;
  localparam int unsigned BIAS     = 2**(EXP_BITS-1)-1;
  // Precision bits 'p' include the implicit bit
  localparam int unsigned PRECISION_BITS = MAN_BITS + 1;
  // The lower 2p+3 bits of the internal FMA result will be needed for leading-zero detection
  localparam int unsigned LOWER_SUM_WIDTH  = 2 * PRECISION_BITS + 3;
  localparam int unsigned LZC_RESULT_WIDTH = $clog2(LOWER_SUM_WIDTH);
  // Internal exponent width of FMA must accomodate all meaningful exponent values in order to avoid
  // datapath leakage. This is either given by the exponent bits or the width of the LZC result.
  // In most reasonable FP formats the internal exponent will be wider than the LZC result.
  localparam int unsigned EXP_WIDTH = (EXP_BITS + 2 > LZC_RESULT_WIDTH) ? EXP_BITS + 2 : LZC_RESULT_WIDTH;
  // Shift amount width: maximum internal mantissa size is 3p+3 bits
  localparam int unsigned SHIFT_AMOUNT_WIDTH = $clog2(3 * PRECISION_BITS + 3);
  // Pipelines
  localparam NUM_INP_REGS = PipeConfig == fpnew_pkg::BEFORE
                            ? NumPipeRegs
                            : (PipeConfig == fpnew_pkg::DISTRIBUTED
                               ? ((NumPipeRegs + 1) / 3) // Second to get distributed regs
                               : 0); // no regs here otherwise
  localparam NUM_MID_REGS = PipeConfig == fpnew_pkg::INSIDE
                          ? NumPipeRegs
                          : (PipeConfig == fpnew_pkg::DISTRIBUTED
                             ? ((NumPipeRegs + 2) / 3) // First to get distributed regs
                             : 0); // no regs here otherwise
  localparam NUM_OUT_REGS = PipeConfig == fpnew_pkg::AFTER
                            ? NumPipeRegs
                            : (PipeConfig == fpnew_pkg::DISTRIBUTED
                               ? (NumPipeRegs / 3) // Last to get distributed regs
                               : 0); // no regs here otherwise

  localparam int unsigned PIPE_LATENCY = NUM_INP_REGS + NUM_MID_REGS + NUM_OUT_REGS;

  logic pipe_enable;
  logic [2:0][WIDTH-1:0] operands_wide;

  assign operands_wide[1:0] = operands_i;
  assign operands_wide[2] = addend_i;

  if (PIPE_LATENCY == 0) begin : gen_zero_latency_valid
    assign ready_o        = result_ready_i;
    assign result_valid_o = valid_i;
    assign pipe_enable    = 1'b1;
  end else begin : gen_pipelined_valid
    logic [PIPE_LATENCY-1:0] valid_pipe_d;
    logic [PIPE_LATENCY-1:0] valid_pipe_q;

    assign ready_o        = Stallable ? (result_ready_i || !valid_pipe_q[PIPE_LATENCY-1]) : 1'b1;
    // The array clocks this pipeline while its operation tags are in flight.
    assign pipe_enable    = GatedPipeline || !Stallable || reg_enable_i;
    assign result_valid_o = valid_pipe_q[PIPE_LATENCY-1];

    always_comb begin
      valid_pipe_d = valid_pipe_q;

      if (pipe_enable) begin
        if (PIPE_LATENCY == 1) begin
          valid_pipe_d = valid_i & ready_o;
        end else begin
          valid_pipe_d = {valid_pipe_q[PIPE_LATENCY-2:0], valid_i & ready_o};
        end
      end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni) begin
        valid_pipe_q <= '0;
      end else begin
        valid_pipe_q <= valid_pipe_d;
      end
    end
  end

  // ----------------
  // Type definition
  // ----------------
  typedef struct packed {
    logic                sign;
    logic [EXP_BITS-1:0] exponent;
    logic [MAN_BITS-1:0] mantissa;
  } fp_t;

  // ---------------
  // Input pipeline
  // ---------------
  // Input pipeline signals, index i holds signal after i register stages
  logic                  [0:NUM_INP_REGS][2:0][WIDTH-1:0] inp_pipe_operands_q;

  // Input stage: First element of pipeline is taken from inputs
  assign inp_pipe_operands_q[0] = operands_wide;
  // Generate the register stages
  for (genvar i = 0; i < NUM_INP_REGS; i++) begin : gen_input_pipeline
    // Internal register enable for this stage
    logic reg_ena;
    if (Stallable) begin : gen_inp_stallable
      assign reg_ena = pipe_enable;
    end else begin : gen_inp_non_stallable
      assign reg_ena = 1'b0;
    end
    // Generate the pipeline registers within the stages, use enable-registers
    if (SharedInputStage && i == 0) begin : gen_shared
      assign inp_pipe_operands_q[i+1][1:0] = inp_pipe_operands_q[i][1:0];
      `FFLNR(inp_pipe_operands_q[i+1][2], inp_pipe_operands_q[i][2], reg_ena, clk_i)
    end else begin : gen_local
      `FFL(inp_pipe_operands_q[i+1], inp_pipe_operands_q[i], reg_ena, '0)
    end
  end

  // -----------------
  // Input processing
  // -----------------
  fpnew_pkg::fp_info_t [2:0] info_q;

  // Classify input
  fpnew_classifier #(
    .FpFormat    ( FpFormat ),
    .NumOperands ( 3        )
    ) i_class_inputs (
    .operands_i ( inp_pipe_operands_q[NUM_INP_REGS] ),
    .is_boxed_i ( '1                                ),
    .info_o     ( info_q                            )
  );

  fp_t                 operand_a, operand_b, operand_c;
  fpnew_pkg::fp_info_t info_a,    info_b,    info_c;

  // Operation selection and operand adjustment
  // | \c op_q  | \c op_mod_q | Operation Adjustment
  // |:--------:|:-----------:|---------------------
  // | FMADD    | \c 0        | FMADD: none
  // | FMADD    | \c 1        | FMSUB: Invert sign of operand C
  // | FNMSUB   | \c 0        | FNMSUB: Invert sign of operand A
  // | FNMSUB   | \c 1        | FNMADD: Invert sign of operands A and C
  // | ADD      | \c 0        | ADD: Set operand A to +1.0
  // | ADD      | \c 1        | SUB: Set operand A to +1.0, invert sign of operand C
  // | MUL      | \c 0        | MUL: Set operand C to +0.0
  // | *others* | \c -        | *invalid*
  // \note \c op_mod_q always inverts the sign of the addend.
  always_comb begin : op_select

    // Default assignments - packing-order-agnostic
    operand_a = inp_pipe_operands_q[NUM_INP_REGS][0];
    operand_b = inp_pipe_operands_q[NUM_INP_REGS][1];
    operand_c = inp_pipe_operands_q[NUM_INP_REGS][2];
    info_a    = info_q[0];
    info_b    = info_q[1];
    info_c    = info_q[2];

  end

  // ---------------------
  // Input classification
  // ---------------------
  logic any_operand_inf;
  logic any_operand_nan;
  logic effective_subtraction;
  logic tentative_sign;

  // Reduction for special case handling
  assign any_operand_inf = (| {info_a.is_inf,        info_b.is_inf,        info_c.is_inf});
  assign any_operand_nan = (| {info_a.is_nan,        info_b.is_nan,        info_c.is_nan});
  // Effective subtraction in FMA occurs when product and addend signs differ
  assign effective_subtraction = operand_a.sign ^ operand_b.sign ^ operand_c.sign;
  // The tentative sign of the FMA shall be the sign of the product
  assign tentative_sign = operand_a.sign ^ operand_b.sign;

  // ----------------------
  // Special case handling
  // ----------------------
  fp_t                special_result;
  logic               result_is_special;

  always_comb begin : special_cases
    // Default assignments
    special_result    = '{sign: 1'b0, exponent: '1, mantissa: 2**(MAN_BITS-1)}; // canonical qNaN
    result_is_special = 1'b0;

    // Handle potentially mixed nan & infinity input => important for the case where infinity and
    // zero are multiplied and added to a qnan.
    // RISC-V mandates raising the NV exception in these cases:
    // (inf * 0) + c or (0 * inf) + c INVALID, no matter c (even quiet NaNs)
    if ((info_a.is_inf && info_b.is_zero) || (info_a.is_zero && info_b.is_inf)) begin
      result_is_special = 1'b1; // bypass FMA, output is the canonical qNaN
    // NaN Inputs cause canonical quiet NaN at the output and maybe invalid OP
    end else if (any_operand_nan) begin
      result_is_special = 1'b1;           // bypass FMA, output is the canonical qNaN
    // Special cases involving infinity
    end else if (any_operand_inf) begin
      result_is_special = 1'b1; // bypass FMA
      // Effective addition of opposite infinities (±inf - ±inf) is invalid!
      if ((info_a.is_inf || info_b.is_inf) && info_c.is_inf && effective_subtraction)
        special_result    = '{sign: 1'b0, exponent: '1, mantissa: 2**(MAN_BITS-1)}; // canonical qNaN
      // Handle cases where output will be inf because of inf product input
      else if (info_a.is_inf || info_b.is_inf) begin
        // Result is infinity with the sign of the product
        special_result    = '{sign: operand_a.sign ^ operand_b.sign, exponent: '1, mantissa: '0};
      // Handle cases where the addend is inf
      end else if (info_c.is_inf) begin
        // Result is inifinity with sign of the addend (= operand_c)
        special_result    = '{sign: operand_c.sign, exponent: '1, mantissa: '0};
      end
    end
  end

  // ---------------------------
  // Initial exponent data path
  // ---------------------------
  logic signed [EXP_WIDTH-1:0] exponent_a, exponent_b, exponent_c;
  logic signed [EXP_WIDTH-1:0] exponent_addend, exponent_product, exponent_difference;

  // Zero-extend exponents into signed container - implicit width extension
  assign exponent_a = signed'({1'b0, operand_a.exponent});
  assign exponent_b = signed'({1'b0, operand_b.exponent});
  assign exponent_c = signed'({1'b0, operand_c.exponent});

  // Calculate internal exponents from encoded values. Real exponents are (ex = Ex - bias + 1 - nx)
  // with Ex the encoded exponent and nx the implicit bit. Internal exponents stay biased.
  assign exponent_addend = signed'(exponent_c + $signed({1'b0, ~info_c.is_normal})); // 0 as subnorm
  // Biased product exponent is the sum of encoded exponents minus the bias.
  assign exponent_product = (info_a.is_zero || info_b.is_zero)
                            ? 2 - signed'(BIAS) // in case the product is zero, set minimum exp.
                            : signed'(exponent_a + info_a.is_subnormal
                                      + exponent_b + info_b.is_subnormal
                                      - signed'(BIAS));
  // Exponent difference is the addend exponent minus the product exponent
  assign exponent_difference = exponent_addend - exponent_product;

  // Shift amount for addend based on exponents (unsigned as only right shifts)
  logic [SHIFT_AMOUNT_WIDTH-1:0] addend_shamt;

  always_comb begin : addend_shift_amount
    // Product-anchored case, saturated shift (addend is only in the sticky bit)
    if (exponent_difference <= signed'(-2 * PRECISION_BITS - 1))
      addend_shamt = 3 * PRECISION_BITS + 4;
    // Addend and product will have mutual bits to add
    else if (exponent_difference <= signed'(PRECISION_BITS + 2))
      addend_shamt = unsigned'(signed'(PRECISION_BITS) + 3 - exponent_difference);
    // Addend-anchored case, saturated shift (product is only in the sticky bit)
    else
      addend_shamt = 0;
  end

  // ------------------
  // Product data path
  // ------------------
  logic [PRECISION_BITS-1:0]   mantissa_a, mantissa_b, mantissa_c;
  logic [2*PRECISION_BITS-1:0] product;             // the p*p product is 2p bits wide
  logic [3*PRECISION_BITS+3:0] product_shifted;     // addends are 3p+4 bit wide (including G/R)

  // Add implicit bits to mantissae
  assign mantissa_a = {info_a.is_normal, operand_a.mantissa};
  assign mantissa_b = {info_b.is_normal, operand_b.mantissa};
  assign mantissa_c = {info_c.is_normal, operand_c.mantissa};

  // Mantissa multiplier (a*b)
  if (SharedProduct) begin : gen_shared_product
    assign product = product_i;
  end else begin : gen_local_product
    assign product = mantissa_a * mantissa_b;
  end

  // Product is placed into a 3p+4 bit wide vector, padded with 2 bits for round and sticky:
  // | 000...000 | product | RS |
  //  <-  p+2  -> <-  2p -> < 2>
  assign product_shifted = product << 2; // constant shift

  // -----------------
  // Addend data path
  // -----------------
  logic [3*PRECISION_BITS+3:0] addend_after_shift;  // upper 3p+4 bits are needed to go on
  logic                        sticky_before_add;   // OR of discarded bits
  logic [3*PRECISION_BITS+3:0] addend_shifted;      // addends are 3p+4 bit wide (including G/R)
  logic                        inject_carry_in;     // inject carry for subtractions if needed

  localparam int unsigned AddendPad = 2*PRECISION_BITS + 4;
  logic [PRECISION_BITS-1:0] prefix;
  localparam int unsigned StickyEntries = 1 << SHIFT_AMOUNT_WIDTH;
  logic [StickyEntries-1:0] sticky_table;
  assign prefix[0] = mantissa_c[0];
  for (genvar k = 1; k < PRECISION_BITS; k++) begin : gen_sticky
    if (k % 8 == 0) assign prefix[k] = |mantissa_c[k:0];
    else assign prefix[k] = prefix[k-1] | mantissa_c[k];
  end
  // Shifts beyond the mantissa discard every bit. Trim to the shift index range.
  assign sticky_table = StickyEntries'({{StickyEntries{prefix[PRECISION_BITS-1]}},
                                        prefix, {(AddendPad+1){1'b0}}});
  assign addend_after_shift = (mantissa_c << AddendPad) >> addend_shamt;
  assign sticky_before_add = sticky_table[addend_shamt];

  // In case of a subtraction, the addend is inverted
  assign addend_shifted  = (effective_subtraction) ? ~addend_after_shift : addend_after_shift;
  assign inject_carry_in = effective_subtraction & ~sticky_before_add;

  // ------
  // Adder
  // ------
  logic [3*PRECISION_BITS+4:0] sum_raw;   // added one bit for the carry
  logic                        sum_carry; // observe carry bit from sum for sign fixing
  logic [3*PRECISION_BITS+3:0] sum;       // discard carry as sum won't overflow
  logic                        final_sign;

  // The product has two low padding bits. Insert the carry before addition.
  assign sum_raw = (product_shifted | inject_carry_in) + addend_shifted;
  assign sum_carry = sum_raw[3*PRECISION_BITS+4];

  logic negative_sum;
  assign negative_sum = effective_subtraction && !sum_carry;
  assign sum = negative_sum ? -sum_raw : sum_raw;
  assign final_sign = tentative_sign ^ negative_sum;

  // ---------------
  // Internal pipeline
  // ---------------
  // Pipeline output signals as non-arrays
  logic                          effective_subtraction_q;
  logic signed [EXP_WIDTH-1:0]   norm_base_q;
  logic                          use_lzc_q;
  logic [SHIFT_AMOUNT_WIDTH-1:0] addend_shamt_q;
  logic                          sticky_before_add_q;
  logic [3*PRECISION_BITS+3:0]   sum_q;
  logic                          final_sign_q;
  logic                          result_is_special_q;
  fp_t                           special_result_q;
  // Internal pipeline signals, index i holds signal after i register stages
  logic                  [0:NUM_MID_REGS]                         mid_pipe_eff_sub_q;
  logic                  [0:NUM_MID_REGS]                         mid_pipe_use_lzc_q;
  logic signed           [0:NUM_MID_REGS][EXP_WIDTH-1:0]          mid_pipe_norm_base_q;
  logic                  [0:NUM_MID_REGS][SHIFT_AMOUNT_WIDTH-1:0] mid_pipe_add_shamt_q;
  logic                  [0:NUM_MID_REGS]                         mid_pipe_sticky_q;
  logic                  [0:NUM_MID_REGS][3*PRECISION_BITS+3:0]   mid_pipe_sum_q;
  logic                  [0:NUM_MID_REGS]                         mid_pipe_final_sign_q;
  logic                  [0:NUM_MID_REGS]                         mid_pipe_res_is_spec_q;
  fp_t                   [0:NUM_MID_REGS]                         mid_pipe_spec_res_q;

  // Input stage: First element of pipeline is taken from upstream logic
  assign mid_pipe_eff_sub_q[0]     = effective_subtraction;
  // Carry only the exponent selected by the normalization path.
  assign mid_pipe_use_lzc_q[0] = (exponent_difference <= 0) ||
                                 (effective_subtraction && exponent_difference <= 2);
  assign mid_pipe_norm_base_q[0] = mid_pipe_use_lzc_q[0] ? exponent_product : exponent_addend;
  assign mid_pipe_add_shamt_q[0]   = addend_shamt;
  assign mid_pipe_sticky_q[0]      = sticky_before_add;
  assign mid_pipe_sum_q[0]         = sum;
  assign mid_pipe_final_sign_q[0]  = final_sign;
  assign mid_pipe_res_is_spec_q[0] = result_is_special;
  assign mid_pipe_spec_res_q[0]    = special_result;

  // Generate the register stages
  for (genvar i = 0; i < NUM_MID_REGS; i++) begin : gen_inside_pipeline
    // Internal register enable for this stage
    logic reg_ena;
    if (Stallable) begin : gen_mid_stallable
      assign reg_ena = pipe_enable;
    end else begin : gen_mid_non_stallable
      assign reg_ena = 1'b0;
    end
    // The array resets the shared valid tags before any result can retire.
    if (SharedInputStage) begin : gen_tagged_data
      `FFLNR(mid_pipe_eff_sub_q[i+1],     mid_pipe_eff_sub_q[i],     reg_ena, clk_i)
      `FFLNR(mid_pipe_norm_base_q[i+1], mid_pipe_norm_base_q[i], reg_ena, clk_i)
      `FFLNR(mid_pipe_use_lzc_q[i+1],    mid_pipe_use_lzc_q[i],    reg_ena, clk_i)
      `FFLNR(mid_pipe_add_shamt_q[i+1],   mid_pipe_add_shamt_q[i],   reg_ena, clk_i)
      `FFLNR(mid_pipe_sticky_q[i+1],      mid_pipe_sticky_q[i],      reg_ena, clk_i)
      `FFLNR(mid_pipe_sum_q[i+1],         mid_pipe_sum_q[i],         reg_ena, clk_i)
      `FFLNR(mid_pipe_final_sign_q[i+1],  mid_pipe_final_sign_q[i],  reg_ena, clk_i)
      `FFLNR(mid_pipe_res_is_spec_q[i+1], mid_pipe_res_is_spec_q[i], reg_ena, clk_i)
      `FFLNR(mid_pipe_spec_res_q[i+1],    mid_pipe_spec_res_q[i],    reg_ena, clk_i)
    end else begin : gen_reset_data
      `FFL(mid_pipe_eff_sub_q[i+1],     mid_pipe_eff_sub_q[i],     reg_ena, '0)
      `FFL(mid_pipe_norm_base_q[i+1], mid_pipe_norm_base_q[i], reg_ena, '0)
      `FFL(mid_pipe_use_lzc_q[i+1],    mid_pipe_use_lzc_q[i],    reg_ena, 1'b1)
      `FFL(mid_pipe_add_shamt_q[i+1],   mid_pipe_add_shamt_q[i],   reg_ena, '0)
      `FFL(mid_pipe_sticky_q[i+1],      mid_pipe_sticky_q[i],      reg_ena, '0)
      `FFL(mid_pipe_sum_q[i+1],         mid_pipe_sum_q[i],         reg_ena, '0)
      `FFL(mid_pipe_final_sign_q[i+1],  mid_pipe_final_sign_q[i],  reg_ena, '0)
      `FFL(mid_pipe_res_is_spec_q[i+1], mid_pipe_res_is_spec_q[i], reg_ena, '0)
      `FFL(mid_pipe_spec_res_q[i+1],    mid_pipe_spec_res_q[i],    reg_ena, '0)
    end
  end
  // Output stage: assign selected pipe outputs to signals for later use
  assign effective_subtraction_q = mid_pipe_eff_sub_q[NUM_MID_REGS];
  assign norm_base_q             = mid_pipe_norm_base_q[NUM_MID_REGS];
  assign use_lzc_q               = mid_pipe_use_lzc_q[NUM_MID_REGS];
  assign addend_shamt_q          = mid_pipe_add_shamt_q[NUM_MID_REGS];
  assign sticky_before_add_q     = mid_pipe_sticky_q[NUM_MID_REGS];
  assign sum_q                   = mid_pipe_sum_q[NUM_MID_REGS];
  assign final_sign_q            = mid_pipe_final_sign_q[NUM_MID_REGS];
  assign result_is_special_q     = mid_pipe_res_is_spec_q[NUM_MID_REGS];
  assign special_result_q        = mid_pipe_spec_res_q[NUM_MID_REGS];

  // --------------
  // Normalization
  // --------------
  logic        [LOWER_SUM_WIDTH-1:0]  sum_lower;              // lower 2p+3 bits of sum are searched
  logic        [LZC_RESULT_WIDTH-1:0] leading_zero_count;     // the number of leading zeroes
  logic signed [LZC_RESULT_WIDTH:0]   leading_zero_count_sgn; // signed leading-zero count
  logic                               lzc_zeroes;             // in case only zeroes found

  logic        [SHIFT_AMOUNT_WIDTH-1:0] norm_shamt; // Normalization shift amount
  logic signed [EXP_WIDTH-1:0]          normalized_exponent;

  logic [3*PRECISION_BITS+4:0] sum_shifted;       // result after first normalization shift
  logic [PRECISION_BITS:0]     final_mantissa;    // final mantissa before rounding with round bit
  logic                        sticky_after_norm; // sticky bit after normalization

  logic signed [EXP_WIDTH-1:0] final_exponent;

  assign sum_lower = sum_q[LOWER_SUM_WIDTH-1:0];

  // Leading zero counter for cancellations
  lzc #(
    .WIDTH ( LOWER_SUM_WIDTH ),
    .MODE  ( 1               ) // MODE = 1 counts leading zeroes
  ) i_lzc (
    .in_i    ( sum_lower          ),
    .cnt_o   ( leading_zero_count ),
    .empty_o ( lzc_zeroes         )
  );

  assign leading_zero_count_sgn = signed'({1'b0, leading_zero_count});

  // Normalization shift amount based on exponents and LZC (unsigned as only left shifts)
  always_comb begin : norm_shift_amount
    // Product-anchored case or cancellations require LZC
    if (use_lzc_q) begin
      // Normal result (biased exponent > 0 and not a zero)
      if ((norm_base_q - leading_zero_count_sgn + 1 >= 0) && !lzc_zeroes) begin
        // Undo initial product shift, remove the counted zeroes
        norm_shamt          = PRECISION_BITS + 2 + leading_zero_count;
        normalized_exponent = norm_base_q - leading_zero_count_sgn + 1; // account for shift
      // Subnormal result
      end else begin
        // Cap the shift distance to align mantissa with minimum exponent
        norm_shamt          = unsigned'(signed'(PRECISION_BITS) + 2 + norm_base_q);
        normalized_exponent = 0; // subnormals encoded as 0
      end
    // Addend-anchored case
    end else begin
      normalized_exponent = norm_base_q;
      norm_shamt          = addend_shamt_q; // Undo the initial shift
    end
  end

  // Do the large normalization shift
  assign sum_shifted       = sum_q << norm_shamt;

  // Only one sticky bit reaches rounding. Both one-bit corrections
  // share the low window, so only its two boundary bits are selected.
  localparam int unsigned StickyWidth = 2*PRECISION_BITS + 3;
  logic carry, shift_left, sticky_low;
  assign carry = sum_shifted[3*PRECISION_BITS+4];
  assign shift_left = !carry && !sum_shifted[3*PRECISION_BITS+3] && normalized_exponent > 1;
  assign sticky_low = |sum_shifted[StickyWidth-2:0];
  assign sticky_after_norm = sticky_before_add_q || sticky_low ||
      (!shift_left && sum_shifted[StickyWidth-1]) || (carry && sum_shifted[StickyWidth]);
  always_comb begin : small_norm
    if (carry) begin
      final_mantissa = sum_shifted[StickyWidth+1 +: PRECISION_BITS+1];
      final_exponent = normalized_exponent + 1;
    end else if (shift_left) begin
      final_mantissa = sum_shifted[StickyWidth-1 +: PRECISION_BITS+1];
      final_exponent = normalized_exponent - 1;
    end else begin
      final_mantissa = sum_shifted[StickyWidth +: PRECISION_BITS+1];
      final_exponent = sum_shifted[3*PRECISION_BITS+3] ? normalized_exponent : '0;
    end
  end

  // ----------------------------
  // Rounding and classification
  // ----------------------------
  logic                         pre_round_sign;
  logic [EXP_BITS-1:0]          pre_round_exponent;
  logic [MAN_BITS-1:0]          pre_round_mantissa;
  logic [EXP_BITS+MAN_BITS-1:0] pre_round_abs; // absolute value of result before rounding
  logic [1:0]                   round_sticky_bits;

  logic of_before_round, of_after_round; // overflow
  logic uf_before_round, uf_after_round; // underflow
  logic result_zero;

  logic                         rounded_sign;
  logic [EXP_BITS+MAN_BITS-1:0] rounded_abs; // absolute value of result after rounding

  // Classification before round. RISC-V mandates checking underflow AFTER rounding!
  assign of_before_round = final_exponent >= 2**(EXP_BITS)-1; // infinity exponent is all ones
  assign uf_before_round = final_exponent == 0;               // exponent for subnormals capped to 0

  // Assemble result before rounding. In case of overflow, the largest normal value is set.
  assign pre_round_sign     = final_sign_q;
  assign pre_round_exponent = (of_before_round) ? 2**EXP_BITS-2 : unsigned'(final_exponent[EXP_BITS-1:0]);
  assign pre_round_mantissa = (of_before_round) ? '1 : final_mantissa[MAN_BITS:1]; // bit 0 is R bit
  assign pre_round_abs      = {pre_round_exponent, pre_round_mantissa};

  // In case of overflow, the round and sticky bits are set for proper rounding
  assign round_sticky_bits  = (of_before_round) ? 2'b11 : {final_mantissa[0], sticky_after_norm};

  // Perform the rounding
  fpnew_rounding #(
    .AbsWidth ( EXP_BITS + MAN_BITS )
  ) i_fpnew_rounding (
    .clk_i,
    .rst_ni,
    .id_i                       ( '0                      ),
    .en_rsr_i                   ( '0                      ),
    .abs_value_i                ( pre_round_abs           ),
    .sign_i                     ( pre_round_sign          ),
    .round_sticky_bits_i        ( round_sticky_bits       ),
    .stochastic_rounding_bits_i ( '0                      ),
    .rnd_mode_i                 ( fpnew_pkg::RNE          ),
    .effective_subtraction_i    ( effective_subtraction_q ),
    .abs_rounded_o              ( rounded_abs             ),
    .sign_o                     ( rounded_sign            ),
    .exact_zero_o               ( result_zero             )
  );

  // Classification after rounding
  assign uf_after_round = rounded_abs[EXP_BITS+MAN_BITS-1:MAN_BITS] == '0; // exponent = 0
  assign of_after_round = rounded_abs[EXP_BITS+MAN_BITS-1:MAN_BITS] == '1; // exponent all ones

  // -----------------
  // Result selection
  // -----------------
  logic [WIDTH-1:0]     regular_result;

  // Assemble regular result
  assign regular_result    = {rounded_sign, rounded_abs};

  // Final results for output pipeline
  fp_t                result_d;

  // Select output depending on special case detection
  assign result_d = result_is_special_q ? special_result_q : regular_result;

  // ----------------
  // Output Pipeline
  // ----------------
  // Output pipeline signals, index i holds signal after i register stages
  fp_t                [0:NUM_OUT_REGS] out_pipe_result_q;

  // Input stage: First element of pipeline is taken from inputs
  assign out_pipe_result_q[0] = result_d;
  // Generate the register stages
  for (genvar i = 0; i < NUM_OUT_REGS; i++) begin : gen_output_pipeline
    // Internal register enable for this stage
    logic reg_ena;
    // Enable register if pipleine ready and a valid data item is present
    if (Stallable) begin : gen_out_stallable
      assign reg_ena = pipe_enable;
    end else begin : gen_out_non_stallable
      assign reg_ena = 1'b0;
    end
    // The array resets the shared valid tags before any result can retire.
    if (SharedInputStage) begin : gen_tagged_data
      `FFLNR(out_pipe_result_q[i+1], out_pipe_result_q[i],   reg_ena, clk_i)
    end else begin : gen_reset_data
      `FFL(out_pipe_result_q[i+1], out_pipe_result_q[i],   reg_ena, '0)
    end
  end
  // Output stage: assign module outputs
  assign result_o        = out_pipe_result_q[NUM_OUT_REGS];
endmodule: ope_fma
