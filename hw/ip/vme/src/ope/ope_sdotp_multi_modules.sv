// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE_HW for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Luca Bertaccini, ETH Zürich
// Author: Stefan Mach, ETH Zürich
// Author: Gianna Paulin, ETH Zürich
//
// Combinational helpers for ope_sdotp_multi.
// All pipeline register banks remain in the top module.

// ---------------------------------------------------------------------------
// Product data path: adds implicit bits to the source mantissae and computes
// the two p*p mantissa products (a*b, c*d).
// ---------------------------------------------------------------------------
module ope_sdotp_product #(
  parameter fpnew_pkg::fmt_logic_t SrcDotpFpFmtConfig = '1,
  // Do not change
  localparam fpnew_pkg::fp_encoding_t SUPER_FORMAT = fpnew_pkg::super_format(SrcDotpFpFmtConfig),
  localparam int unsigned SUPER_EXP_BITS = SUPER_FORMAT.exp_bits,
  localparam int unsigned SUPER_MAN_BITS = SUPER_FORMAT.man_bits,
  // Precision bits 'p' include the implicit bit
  localparam int unsigned PRECISION_BITS = SUPER_MAN_BITS + 1
) (
  // fp_src_t operands (sign, exponent, mantissa packed)
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0] operand_a_i,
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0] operand_b_i,
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0] operand_c_i,
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0] operand_d_i,
  input  fpnew_pkg::fp_info_t                    info_a_i,
  input  fpnew_pkg::fp_info_t                    info_b_i,
  input  fpnew_pkg::fp_info_t                    info_c_i,
  input  fpnew_pkg::fp_info_t                    info_d_i,
  output logic [2*PRECISION_BITS-1:0]            product_x_o,
  output logic [2*PRECISION_BITS-1:0]            product_y_o
);

  typedef struct packed {
    logic                      sign;
    logic [SUPER_EXP_BITS-1:0] exponent;
    logic [SUPER_MAN_BITS-1:0] mantissa;
  } fp_src_t;

  fp_src_t             operand_a_q2, operand_b_q2, operand_c_q2, operand_d_q2;
  fpnew_pkg::fp_info_t info_a_q2, info_b_q2, info_c_q2, info_d_q2;

  assign operand_a_q2 = operand_a_i;
  assign operand_b_q2 = operand_b_i;
  assign operand_c_q2 = operand_c_i;
  assign operand_d_q2 = operand_d_i;
  assign info_a_q2    = info_a_i;
  assign info_b_q2    = info_b_i;
  assign info_c_q2    = info_c_i;
  assign info_d_q2    = info_d_i;

  logic     [PRECISION_BITS-1:0] mantissa_a, mantissa_b, mantissa_c, mantissa_d;
  logic   [2*PRECISION_BITS-1:0] product_x, product_y;  // the p*p product is 2p-bit wide

  // Add implicit bits to mantissae
  assign mantissa_a = {info_a_q2.is_normal, operand_a_q2.mantissa};
  assign mantissa_b = {info_b_q2.is_normal, operand_b_q2.mantissa};
  assign mantissa_c = {info_c_q2.is_normal, operand_c_q2.mantissa};
  assign mantissa_d = {info_d_q2.is_normal, operand_d_q2.mantissa};
  // Mantissa multiplier (a*b)
  assign product_x = mantissa_a * mantissa_b;
  // Mantissa multiplier (c*d)
  assign product_y = mantissa_c * mantissa_d;

  assign product_x_o = product_x;
  assign product_y_o = product_y;

endmodule

// ---------------------------------------------------------------------------
// Normalization 1: build the LZC search vector from the second sum and count
// its leading zeroes (cancellation detection).
// ---------------------------------------------------------------------------
module ope_sdotp_norm_lzc #(
  parameter fpnew_pkg::fmt_logic_t SrcDotpFpFmtConfig = '1,
  parameter fpnew_pkg::fmt_logic_t DstDotpFpFmtConfig = '1,
  // Do not change
  localparam fpnew_pkg::fp_encoding_t SUPER_FORMAT = fpnew_pkg::super_format(SrcDotpFpFmtConfig),
  localparam fpnew_pkg::fp_encoding_t SUPER_DST_FORMAT = fpnew_pkg::super_format(DstDotpFpFmtConfig),
  localparam int unsigned SUPER_MAN_BITS = SUPER_FORMAT.man_bits,
  localparam int unsigned SUPER_DST_MAN_BITS = (fpnew_pkg::maximum(SUPER_DST_FORMAT.man_bits, 2*SUPER_MAN_BITS + 1)
      + ((SrcDotpFpFmtConfig == 6'h02 && DstDotpFpFmtConfig == 6'h20)
          ? 2*SUPER_MAN_BITS : 0)),
  // Precision bits 'p' include the implicit bit
  localparam int unsigned PRECISION_BITS = SUPER_MAN_BITS + 1,
  localparam int unsigned DST_PRECISION_BITS = SUPER_DST_MAN_BITS + 1,
  // The leading-zero counter operates on LZC_SUM_WIDTH bits
  localparam int unsigned LZC_SUM_WIDTH  = 2*DST_PRECISION_BITS + PRECISION_BITS + 5,
  localparam int unsigned LZC_RESULT_WIDTH = $clog2(LZC_SUM_WIDTH)
) (
  input  logic [2*DST_PRECISION_BITS+PRECISION_BITS+3:0] sum_z_i,
  input  logic                                           sum_carry_z_i,
  input  logic                                           effective_subtraction_z_i,
  output logic [LZC_SUM_WIDTH-1:0]                       sum_lower_o,
  output logic [LZC_RESULT_WIDTH-1:0]                    leading_zero_count_o,
  output logic                                           lzc_zeroes_o
);

  logic [2*DST_PRECISION_BITS+PRECISION_BITS+3:0] sum_z_q;
  logic                                           sum_carry_z_q;
  logic                                           effective_subtraction_z_q;

  assign sum_z_q                   = sum_z_i;
  assign sum_carry_z_q             = sum_carry_z_i;
  assign effective_subtraction_z_q = effective_subtraction_z_i;

  logic        [LZC_SUM_WIDTH-1:0]    sum_lower;              // LZC_SUM_WIDTH bits of sum are searched
  logic        [LZC_RESULT_WIDTH-1:0] leading_zero_count;     // the number of leading zeroes
  logic                               lzc_zeroes;             // in case only zeroes found

  assign sum_lower = {(~effective_subtraction_z_q && sum_carry_z_q), sum_z_q};

  // Leading zero counter for cancellations
  lzc #(
    .WIDTH ( LZC_SUM_WIDTH   ),
    .MODE  ( 1               ) // MODE = 1 counts leading zeroes
  ) i_lzc (
    .in_i    ( sum_lower          ),
    .cnt_o   ( leading_zero_count ),
    .empty_o ( lzc_zeroes         )
  );

  assign sum_lower_o          = sum_lower;
  assign leading_zero_count_o = leading_zero_count;
  assign lzc_zeroes_o         = lzc_zeroes;

endmodule

// ---------------------------------------------------------------------------
// Second step of the three-way adder: W + Z with first-sum-zero bypass,
// effective-subtraction detection for Z, and final sign resolution.
// ---------------------------------------------------------------------------
module ope_sdotp_three_way_add2 #(
  parameter fpnew_pkg::fmt_logic_t SrcDotpFpFmtConfig = '1,
  parameter fpnew_pkg::fmt_logic_t DstDotpFpFmtConfig = '1,
  // Do not change
  localparam fpnew_pkg::fp_encoding_t SUPER_FORMAT = fpnew_pkg::super_format(SrcDotpFpFmtConfig),
  localparam fpnew_pkg::fp_encoding_t SUPER_DST_FORMAT = fpnew_pkg::super_format(DstDotpFpFmtConfig),
  localparam int unsigned SUPER_MAN_BITS = SUPER_FORMAT.man_bits,
  localparam int unsigned SUPER_DST_EXP_BITS = SUPER_DST_FORMAT.exp_bits,
  localparam int unsigned SUPER_DST_MAN_BITS = (fpnew_pkg::maximum(SUPER_DST_FORMAT.man_bits, 2*SUPER_MAN_BITS + 1)
      + ((SrcDotpFpFmtConfig == 6'h02 && DstDotpFpFmtConfig == 6'h20)
          ? 2*SUPER_MAN_BITS : 0)),
  // Precision bits 'p' include the implicit bit
  localparam int unsigned PRECISION_BITS = SUPER_MAN_BITS + 1,
  localparam int unsigned DST_PRECISION_BITS = SUPER_DST_MAN_BITS + 1,
  // The leading-zero counter operates on LZC_SUM_WIDTH bits
  localparam int unsigned LZC_SUM_WIDTH  = 2*DST_PRECISION_BITS + PRECISION_BITS + 5,
  localparam int unsigned LZC_RESULT_WIDTH = $clog2(LZC_SUM_WIDTH),
  localparam int unsigned DST_EXP_WIDTH = unsigned'(fpnew_pkg::maximum(SUPER_DST_EXP_BITS + 2, LZC_RESULT_WIDTH))
) (
  input  logic                                           sum_carry_i,
  input  logic                                           bypass_w_i,
  input  logic                                           addend_min_sign_i,
  input  logic                                           effective_subtraction_first_i,
  input  logic signed [DST_EXP_WIDTH-1:0]                exponent_w_i,
  input  logic                                           sticky_before_add_z_i,
  input  logic [2*DST_PRECISION_BITS+PRECISION_BITS+3:0] addend_min_after_shift_i,
  input  logic signed [DST_EXP_WIDTH-1:0]                exponent_min_i,
  input  logic [2*DST_PRECISION_BITS+2:0]                sum_i,
  input  logic                                           final_sign_i,
  output logic signed [DST_EXP_WIDTH-1:0]                final_tentative_exponent_o,
  output logic                                           effective_subtraction_z_o,
  output logic [2*DST_PRECISION_BITS+PRECISION_BITS+3:0] sum_z_o,
  output logic                                           sum_carry_z_o,
  output logic                                           final_sign_z_o
);

  localparam int unsigned FrameWidth = 2*DST_PRECISION_BITS + PRECISION_BITS + 6;
  logic neg_w, invert_min, carry_in, frame_sign, result_neg;
  logic [FrameWidth-1:0] aligned_w, aligned_min, frame_sum;
  logic [FrameWidth-2:0] magnitude;

  // Exponent preparation already selected the minimum sign. It advances
  // with the same enable as the first sum, including stalls and reset.
  assign neg_w = effective_subtraction_first_i && !sum_carry_i;
  assign invert_min = addend_min_sign_i ^ final_sign_i;
  assign frame_sign = bypass_w_i ? addend_min_sign_i : final_sign_i;
  assign effective_subtraction_z_o = (invert_min && !bypass_w_i) ^ neg_w;
  assign final_tentative_exponent_o = bypass_w_i ? exponent_min_i : exponent_w_i;

  // The low padding bit carries the subtraction correction into the adder.
  assign aligned_w = {{2{neg_w}}, sum_carry_i ^ effective_subtraction_first_i,
                      sum_i, {PRECISION_BITS{1'b0}}};
  assign aligned_min = FrameWidth'(addend_min_after_shift_i) ^ {FrameWidth{invert_min}};
  assign carry_in = sticky_before_add_z_i ? neg_w : invert_min;
  assign frame_sum = (aligned_w | FrameWidth'(carry_in)) + aligned_min;

  // On exact cancellation the bypassed minimum needs no sign correction.
  assign result_neg = frame_sum[FrameWidth-1] ^ (bypass_w_i && invert_min);
  assign magnitude = (frame_sum[FrameWidth-2:0] ^ {(FrameWidth-1){frame_sum[FrameWidth-1]}})
                     + result_neg;
  assign {sum_carry_z_o, sum_z_o} = magnitude;
  assign final_sign_z_o = frame_sign ^ result_neg;
endmodule

// ---------------------------------------------------------------------------
// Normalize the SDOTP sum and combine discarded bits for rounding.
// ---------------------------------------------------------------------------
module ope_sdotp_normalization #(
  parameter fpnew_pkg::fmt_logic_t SrcDotpFpFmtConfig = '1,
  parameter fpnew_pkg::fmt_logic_t DstDotpFpFmtConfig = '1,
  // Do not change
  localparam fpnew_pkg::fp_encoding_t SUPER_FORMAT = fpnew_pkg::super_format(SrcDotpFpFmtConfig),
  localparam fpnew_pkg::fp_encoding_t SUPER_DST_FORMAT = fpnew_pkg::super_format(DstDotpFpFmtConfig),
  localparam int unsigned SUPER_MAN_BITS = SUPER_FORMAT.man_bits,
  localparam int unsigned SUPER_DST_EXP_BITS = SUPER_DST_FORMAT.exp_bits,
  localparam int unsigned SUPER_DST_MAN_BITS = (fpnew_pkg::maximum(SUPER_DST_FORMAT.man_bits, 2*SUPER_MAN_BITS + 1)
      + ((SrcDotpFpFmtConfig == 6'h02 && DstDotpFpFmtConfig == 6'h20)
          ? 2*SUPER_MAN_BITS : 0)),
  // Precision bits 'p' include the implicit bit
  localparam int unsigned PRECISION_BITS = SUPER_MAN_BITS + 1,
  localparam int unsigned DST_PRECISION_BITS = SUPER_DST_MAN_BITS + 1,
  // The leading-zero counter operates on LZC_SUM_WIDTH bits
  localparam int unsigned LZC_SUM_WIDTH  = 2*DST_PRECISION_BITS + PRECISION_BITS + 5,
  localparam int unsigned LZC_RESULT_WIDTH = $clog2(LZC_SUM_WIDTH),
  localparam int unsigned DST_EXP_WIDTH = unsigned'(fpnew_pkg::maximum(SUPER_DST_EXP_BITS + 2, LZC_RESULT_WIDTH))
) (
  input  logic                                         lzc_zeroes_i,
  input  logic [LZC_RESULT_WIDTH-1:0]                  leading_zero_count_i,
  input  logic signed [DST_EXP_WIDTH-1:0]              final_tentative_exponent_i,
  input  logic [LZC_SUM_WIDTH-1:0]                     sum_lower_i,
  input  logic                                         sticky_before_add_z_i,
  input  logic                                         bypass_w_i,
  input  logic                                         sticky_before_add_i,
  input  logic                                         effective_subtraction_first_i,
  input  logic                                         effective_subtraction_z_i,
  input  logic                                         info_min_is_zero_i,
  output logic [DST_PRECISION_BITS:0]                  final_mantissa_o,
  output logic [DST_PRECISION_BITS+PRECISION_BITS+2:0] sum_sticky_bits_o,
  output logic signed [DST_EXP_WIDTH-1:0]              final_exponent_o,
  output logic                                         sticky_after_norm_o
);

  localparam int unsigned StickyWidth = LZC_SUM_WIDTH - DST_PRECISION_BITS - 1;
  logic [LZC_RESULT_WIDTH-1:0] shift;
  logic [LZC_SUM_WIDTH-1:0] shifted;
  logic large_norm, sticky_any, cancel_sticky;

  // For FP16 products accumulated in FP32, the nonzero biased exponents
  // are positive. Cap the normalization shift at the available exponent.
  assign large_norm = !lzc_zeroes_i &&
      ((|final_tentative_exponent_i[DST_EXP_WIDTH-2:LZC_RESULT_WIDTH]) ||
       leading_zero_count_i <= final_tentative_exponent_i[LZC_RESULT_WIDTH-1:0]);
  assign shift = large_norm ? leading_zero_count_i :
                              final_tentative_exponent_i[LZC_RESULT_WIDTH-1:0];
  assign shifted = sum_lower_i << shift;
  assign final_mantissa_o = {1'b0, shifted[LZC_SUM_WIDTH-2 -: DST_PRECISION_BITS]};
  assign final_exponent_o = large_norm ?
      final_tentative_exponent_i + 1 - signed'({1'b0, leading_zero_count_i}) : '0;

  // The common shift includes the subnormal correction. Bit zero is
  // outside the sticky window in both cases. Keep the unused bus low.
  assign sum_sticky_bits_o = '0;
  assign sticky_any = |shifted[StickyWidth-1:1];
  // Opposite subtraction decisions can cancel the first sticky bit.
  assign cancel_sticky = (effective_subtraction_first_i ^ effective_subtraction_z_i) &&
                         !sticky_before_add_z_i && !info_min_is_zero_i;
  assign sticky_after_norm_o = sticky_any || (sticky_before_add_z_i && !bypass_w_i) ||
                               (sticky_before_add_i && !cancel_sticky);
endmodule

// ---------------------------------------------------------------------------
// Rounding and result assembly: pre-round packing per format, fpnew_rounding,
// sign injection, status flags, and special-case result selection.
// ---------------------------------------------------------------------------
module ope_sdotp_rounding_assembly #(
  parameter fpnew_pkg::fmt_logic_t   SrcDotpFpFmtConfig = '1,
  parameter fpnew_pkg::fmt_logic_t   DstDotpFpFmtConfig = '1,
  parameter fpnew_pkg::rsr_impl_t    StochasticRndImplementation = fpnew_pkg::DEFAULT_NO_RSR,
  // Do not change
  localparam int unsigned DST_WIDTH = fpnew_pkg::max_fp_width(DstDotpFpFmtConfig),
  localparam int unsigned NUM_FORMATS = fpnew_pkg::NUM_FP_FORMATS,
  localparam fpnew_pkg::fp_encoding_t SUPER_FORMAT = fpnew_pkg::super_format(SrcDotpFpFmtConfig),
  localparam fpnew_pkg::fp_encoding_t SUPER_DST_FORMAT = fpnew_pkg::super_format(DstDotpFpFmtConfig),
  localparam int unsigned SUPER_MAN_BITS = SUPER_FORMAT.man_bits,
  localparam int unsigned SUPER_DST_EXP_BITS = SUPER_DST_FORMAT.exp_bits,
  localparam int unsigned SUPER_DST_MAN_BITS = (fpnew_pkg::maximum(SUPER_DST_FORMAT.man_bits, 2*SUPER_MAN_BITS + 1)
      + ((SrcDotpFpFmtConfig == 6'h02 && DstDotpFpFmtConfig == 6'h20)
          ? 2*SUPER_MAN_BITS : 0)),
  // Precision bits 'p' include the implicit bit
  localparam int unsigned PRECISION_BITS = SUPER_MAN_BITS + 1,
  localparam int unsigned DST_PRECISION_BITS = SUPER_DST_MAN_BITS + 1,
  // Stochastic rounding implementation
  localparam logic        ENABLE_RSR         = StochasticRndImplementation.EnableRSR,
  localparam int unsigned RSR_PRECISION_BITS = StochasticRndImplementation.RsrPrecision,
  localparam int unsigned LFSR_WIDTH         = StochasticRndImplementation.LfsrInternalPrecision,
  // The leading-zero counter operates on LZC_SUM_WIDTH bits
  localparam int unsigned LZC_SUM_WIDTH  = 2*DST_PRECISION_BITS + PRECISION_BITS + 5,
  localparam int unsigned LZC_RESULT_WIDTH = $clog2(LZC_SUM_WIDTH),
  localparam int unsigned DST_EXP_WIDTH = unsigned'(fpnew_pkg::maximum(SUPER_DST_EXP_BITS + 2, LZC_RESULT_WIDTH))
) (
  input  logic                                            clk_i,
  input  logic                                            rst_ni,
  input  logic [33:0]                                     sdotp_hart_id_i,
  input  logic [DST_PRECISION_BITS:0]                     final_mantissa_i,
  input  logic [DST_PRECISION_BITS+PRECISION_BITS+2:0]    sum_sticky_bits_i,
  input  logic signed [DST_EXP_WIDTH-1:0]                 final_exponent_i,
  input  logic                                            sticky_after_norm_i,
  input  logic                                            final_sign_z_i,
  input  fpnew_pkg::roundmode_e                           rnd_mode_i,
  input  fpnew_pkg::fp_format_e                           dst_fmt_i,
  input  logic                                            effective_subtraction_z_i,
  input  logic                                            enable_rsr_i,
  input  logic                                            result_is_special_i,
  // fp_dst_t special result (sign, exponent, mantissa packed)
  input  logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS:0]  special_result_i,
  input  fpnew_pkg::status_t                              special_status_i,
  output logic [DST_WIDTH-1:0]                            result_o,
  output fpnew_pkg::status_t                              status_o
);

  logic [DST_PRECISION_BITS:0]                    final_mantissa;
  logic [DST_PRECISION_BITS+PRECISION_BITS+2:0]   sum_sticky_bits;
  logic signed [DST_EXP_WIDTH-1:0]                final_exponent;
  logic                                           sticky_after_norm;
  logic                                           final_sign_z_q;
  fpnew_pkg::roundmode_e                          rnd_mode_q2;
  fpnew_pkg::fp_format_e                          dst_fmt_q2;
  logic                                           effective_subtraction_z_q2;
  logic                                           enable_rsr;
  logic                                           result_is_special_q;
  logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS:0] special_result_q;
  fpnew_pkg::status_t                             special_status_q;

  assign final_mantissa             = final_mantissa_i;
  assign sum_sticky_bits            = sum_sticky_bits_i;
  assign final_exponent             = final_exponent_i;
  assign sticky_after_norm          = sticky_after_norm_i;
  assign final_sign_z_q             = final_sign_z_i;
  assign rnd_mode_q2                = rnd_mode_i;
  assign dst_fmt_q2                 = dst_fmt_i;
  assign effective_subtraction_z_q2 = effective_subtraction_z_i;
  assign enable_rsr                 = enable_rsr_i;
  assign result_is_special_q        = result_is_special_i;
  assign special_result_q           = special_result_i;
  assign special_status_q           = special_status_i;

  // ----------------------------
  // Rounding and classification
  // ----------------------------
  logic                                             pre_round_sign;
  logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS-1:0] pre_round_abs; // absolute value of result before rounding
  logic [1:0]                                       round_sticky_bits;
  logic [RSR_PRECISION_BITS-1:0]                    stochastic_rounding_bits; // bits for RSR rounding mode

  logic of_before_round, of_after_round; // overflow
  logic uf_before_round, uf_after_round; // underflow

  logic [NUM_FORMATS-1:0][SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS-1:0] fmt_pre_round_abs; // per format
  logic [NUM_FORMATS-1:0][1:0]                                       fmt_round_sticky_bits;
  logic [NUM_FORMATS-1:0][RSR_PRECISION_BITS-1:0]                    fmt_stochastic_rounding_bits;// bits for RSR rounding mode

  logic [NUM_FORMATS-1:0]                           fmt_of_after_round;
  logic [NUM_FORMATS-1:0]                           fmt_uf_after_round;

  logic                                             rounded_sign;
  logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS-1:0] rounded_abs; // absolute value of result after rounding
  logic                                             result_zero;

  // Classification before round. RISC-V mandates checking underflow AFTER rounding
  // Compare against the overflow threshold for each enabled format.
  logic [NUM_FORMATS-1:0] fmt_overflow;
  assign of_before_round = fmt_overflow[dst_fmt_q2];
  assign uf_before_round = final_exponent == 0;               // exponent for subnormals capped to 0

  // Pack exponent and mantissa into proper rounding form
  for (genvar fmt = 0; fmt < int'(NUM_FORMATS); fmt++) begin : gen_res_assemble
    // Set up some constants
    localparam int unsigned EXP_BITS = fpnew_pkg::exp_bits(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned MAN_BITS = fpnew_pkg::man_bits(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned ALL_EXTRA_BITS = fpnew_pkg::maximum(SUPER_DST_MAN_BITS-MAN_BITS+1+DST_PRECISION_BITS+PRECISION_BITS+2+1, 1);

    logic [EXP_BITS-1:0] pre_round_exponent;
    logic [MAN_BITS-1:0] pre_round_mantissa;
    logic [ALL_EXTRA_BITS-1:0] pre_round_all_extra_bits;

    if (DstDotpFpFmtConfig[fmt]) begin : active_dst_format

      assign fmt_overflow[fmt] = final_exponent >= 2**EXP_BITS - 1;
      assign pre_round_exponent = (of_before_round) ? 2**EXP_BITS-2 : final_exponent[EXP_BITS-1:0];
      assign pre_round_mantissa = (of_before_round) ? '1 : final_mantissa[SUPER_DST_MAN_BITS-:MAN_BITS];
      // Assemble result before rounding. In case of overflow, the largest normal value is set.
      assign fmt_pre_round_abs[fmt] = {pre_round_exponent, pre_round_mantissa}; // 0-extend

      // Round bit is after mantissa (1 in case of overflow for rounding)
      assign fmt_round_sticky_bits[fmt][1] = final_mantissa[SUPER_DST_MAN_BITS-MAN_BITS] |
                                             of_before_round;
      assign pre_round_all_extra_bits = {final_mantissa[SUPER_DST_MAN_BITS-MAN_BITS:0], sum_sticky_bits};
      assign fmt_stochastic_rounding_bits[fmt] = (of_before_round) ? '1
                                                  : pre_round_all_extra_bits[(ALL_EXTRA_BITS-1)-:RSR_PRECISION_BITS];

      // remaining bits in mantissa to sticky (1 in case of overflow for rounding)
      if (MAN_BITS < SUPER_DST_MAN_BITS) begin : narrow_sticky
        assign fmt_round_sticky_bits[fmt][0] = (| final_mantissa[SUPER_DST_MAN_BITS-MAN_BITS-1:0]) |
                                               sticky_after_norm | of_before_round;
      end else begin : normal_sticky
        assign fmt_round_sticky_bits[fmt][0] = sticky_after_norm | of_before_round;
      end
    end else begin : inactive_format
      assign fmt_overflow[fmt] = 1'b0;
      assign fmt_pre_round_abs[fmt] = '{default: fpnew_pkg::DONT_CARE};
      assign fmt_round_sticky_bits[fmt] = '{default: fpnew_pkg::DONT_CARE};
      assign fmt_stochastic_rounding_bits[fmt] = '{default: fpnew_pkg::DONT_CARE};
    end
  end

  // Assemble result before rounding. In case of overflow, the largest normal value is set.
  assign pre_round_abs      = fmt_pre_round_abs[dst_fmt_q2];

  // In case of overflow, the round and sticky bits are set for proper rounding
  assign stochastic_rounding_bits = fmt_stochastic_rounding_bits[dst_fmt_q2];
  assign round_sticky_bits  = fmt_round_sticky_bits[dst_fmt_q2];
  // The second adder already supplies the sign for exact zero.
  assign pre_round_sign     = final_sign_z_q;

  // Perform the rounding
  fpnew_rounding #(
    .AbsWidth     ( SUPER_DST_EXP_BITS + SUPER_DST_MAN_BITS ),
    .EnableRSR    ( ENABLE_RSR         ),
    .RsrPrecision ( RSR_PRECISION_BITS ),
    .LfsrWidth    ( LFSR_WIDTH         )
  ) i_fpnew_rounding (
    .clk_i                      ( clk_i                      ),
    .rst_ni                     ( rst_ni                     ),
    .id_i                       ( sdotp_hart_id_i            ),
    .abs_value_i                ( pre_round_abs              ),
    .en_rsr_i                   ( enable_rsr                 ),
    .sign_i                     ( pre_round_sign             ),
    .round_sticky_bits_i        ( round_sticky_bits          ),
    .stochastic_rounding_bits_i ( stochastic_rounding_bits   ),
    .rnd_mode_i                 ( rnd_mode_q2                ),
    .effective_subtraction_i    ( effective_subtraction_z_q2 ),
    .abs_rounded_o              ( rounded_abs                ),
    .sign_o                     ( rounded_sign               ),
    .exact_zero_o               ( result_zero                )
  );

  logic [NUM_FORMATS-1:0][DST_WIDTH-1:0] fmt_result;

  for (genvar fmt = 0; fmt < int'(NUM_FORMATS); fmt++) begin : gen_sign_inject
    // Set up some constants
    localparam int unsigned FP_WIDTH = fpnew_pkg::fp_width(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned EXP_BITS = fpnew_pkg::exp_bits(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned MAN_BITS = fpnew_pkg::man_bits(fpnew_pkg::fp_format_e'(fmt));

    if (DstDotpFpFmtConfig[fmt]) begin : active_dst_format
      always_comb begin : post_process
        // detect of / uf
        fmt_uf_after_round[fmt] = rounded_abs[EXP_BITS+MAN_BITS-1:MAN_BITS] == '0; // denormal
        fmt_of_after_round[fmt] = rounded_abs[EXP_BITS+MAN_BITS-1:MAN_BITS] == '1; // inf exp.

        // Assemble regular result, nan box short ones.
        fmt_result[fmt]               = '1;
        fmt_result[fmt][FP_WIDTH-1:0] = {rounded_sign, rounded_abs[EXP_BITS+MAN_BITS-1:0]};
      end
    end else begin : inactive_format
      assign fmt_uf_after_round[fmt] = fpnew_pkg::DONT_CARE;
      assign fmt_of_after_round[fmt] = fpnew_pkg::DONT_CARE;
      assign fmt_result[fmt]         = '{default: fpnew_pkg::DONT_CARE};
    end
  end

  // Classification after rounding select by destination format
  assign uf_after_round = fmt_uf_after_round[dst_fmt_q2];
  assign of_after_round = fmt_of_after_round[dst_fmt_q2];

  // -----------------
  // Result selection
  // -----------------
  logic [DST_WIDTH-1:0] regular_result;
  fpnew_pkg::status_t   regular_status;

  // Assemble regular result
  assign regular_result    = fmt_result[dst_fmt_q2];
  assign regular_status.NV = 1'b0; // only valid cases are handled in regular path
  assign regular_status.DZ = 1'b0; // no divisions
  assign regular_status.OF = of_before_round | of_after_round;   // rounding can introduce overflow
  assign regular_status.UF = uf_after_round & regular_status.NX; // only inexact results raise UF
  assign regular_status.NX = (| round_sticky_bits) | of_before_round | of_after_round;

  // Final results for output pipeline
  logic [DST_WIDTH-1:0] result_d;
  fpnew_pkg::status_t   status_d;

  // Select output depending on special case detection
  assign result_d = result_is_special_q ? special_result_q : regular_result;
  assign status_d = result_is_special_q ? special_status_q : regular_status;

  assign result_o = result_d;
  assign status_o = status_d;

endmodule

// ---------------------------------------------------------------------------
// First shift/add stage: addend sorting, alignment shift of the intermediate
// addend, first two-term adder (max + int), second-shift preparation of the
// minimum addend, and all-zero sign resolution.
// ---------------------------------------------------------------------------
module ope_sdotp_first_shift_add #(
  parameter fpnew_pkg::fmt_logic_t SrcDotpFpFmtConfig = '1,
  parameter fpnew_pkg::fmt_logic_t DstDotpFpFmtConfig = '1,
  parameter bit SdotpOnly = 1'b0,
  // Do not change
  localparam fpnew_pkg::fp_encoding_t SUPER_FORMAT = fpnew_pkg::super_format(SrcDotpFpFmtConfig),
  localparam fpnew_pkg::fp_encoding_t SUPER_DST_FORMAT = fpnew_pkg::super_format(DstDotpFpFmtConfig),
  localparam int unsigned SUPER_MAN_BITS = SUPER_FORMAT.man_bits,
  localparam int unsigned SUPER_DST_EXP_BITS = SUPER_DST_FORMAT.exp_bits,
  localparam int unsigned SUPER_DST_MAN_BITS = (fpnew_pkg::maximum(SUPER_DST_FORMAT.man_bits, 2*SUPER_MAN_BITS + 1)
      + ((SrcDotpFpFmtConfig == 6'h02 && DstDotpFpFmtConfig == 6'h20)
          ? 2*SUPER_MAN_BITS : 0)),
  // Precision bits 'p' include the implicit bit
  localparam int unsigned PRECISION_BITS = SUPER_MAN_BITS + 1,
  localparam int unsigned DST_PRECISION_BITS = SUPER_DST_MAN_BITS + 1,
  localparam int unsigned ADDITIONAL_PRECISION_BITS = fpnew_pkg::maximum(DST_PRECISION_BITS - 2 * PRECISION_BITS, 0),
  // The leading-zero counter operates on LZC_SUM_WIDTH bits
  localparam int unsigned LZC_SUM_WIDTH  = 2*DST_PRECISION_BITS + PRECISION_BITS + 5,
  localparam int unsigned LZC_RESULT_WIDTH = $clog2(LZC_SUM_WIDTH),
  localparam int unsigned DST_EXP_WIDTH = unsigned'(fpnew_pkg::maximum(SUPER_DST_EXP_BITS + 2, LZC_RESULT_WIDTH)),
  // Shift amount width: maximum internal mantissa size is 2*DST_PRECISION_BITS+3 bits
  localparam int unsigned SHIFT_AMOUNT_WIDTH = $clog2(2*DST_PRECISION_BITS+PRECISION_BITS+4),
  localparam int unsigned DST_SHIFT_AMOUNT_WIDTH = $clog2(2*DST_PRECISION_BITS+PRECISION_BITS+5)
) (
  input  fpnew_pkg::operation_e                          op_i,
  input  logic [2*PRECISION_BITS-1:0]                    product_x_i,
  input  logic [2*PRECISION_BITS-1:0]                    product_y_i,
  input  logic [DST_PRECISION_BITS-1:0]                  mantissa_e_i,
  input  logic [DST_PRECISION_BITS-1:0]                  mantissa_a_vsum_i,
  input  logic [DST_PRECISION_BITS-1:0]                  mantissa_c_vsum_i,
  input  logic [SHIFT_AMOUNT_WIDTH-1:0]                  addend_shamt_i,
  input  logic                                           effective_subtraction_first_i,
  input  logic                                           tentative_sign_i,
  input  logic signed [DST_EXP_WIDTH-1:0]                tentative_exponent_i,
  input  logic signed [DST_EXP_WIDTH-1:0]                exponent_min_i,
  input  logic                                           info_min_is_zero_i,
  input  logic [2:0]                                     exponent_cmp_i,
  input  fpnew_pkg::roundmode_e                          rnd_mode_i,
  output logic                                           sticky_before_add_o,
  output logic [2*DST_PRECISION_BITS+2:0]                sum_o,
  output logic                                           sum_carry_o,
  output logic                                           final_sign_o,
  output logic                                           bypass_w_o,
  output logic signed [DST_EXP_WIDTH-1:0]                exponent_w_o,
  output logic [2*DST_PRECISION_BITS+PRECISION_BITS+3:0] addend_min_after_shift_o,
  output logic                                           sticky_before_add_z_o
);

  logic   [2*PRECISION_BITS-1:0]   product_x_q, product_y_q;
  logic   [DST_PRECISION_BITS-1:0] mantissa_e;
  logic   [DST_PRECISION_BITS-1:0] mantissa_a_vsum, mantissa_c_vsum;
  logic   [SHIFT_AMOUNT_WIDTH-1:0] addend_shamt_q;
  logic                            effective_subtraction_first_q;
  logic                            tentative_sign_q;
  logic signed [DST_EXP_WIDTH-1:0] tentative_exponent_q;
  logic signed [DST_EXP_WIDTH-1:0] exponent_min_q;
  logic                            info_min_is_zero_q;
  logic [2:0]                      exponent_cmp_q;
  fpnew_pkg::roundmode_e           rnd_mode_q;

  assign product_x_q                   = product_x_i;
  assign product_y_q                   = product_y_i;
  assign mantissa_e                    = mantissa_e_i;
  assign mantissa_a_vsum               = mantissa_a_vsum_i;
  assign mantissa_c_vsum               = mantissa_c_vsum_i;
  assign addend_shamt_q                = addend_shamt_i;
  assign effective_subtraction_first_q = effective_subtraction_first_i;
  assign tentative_sign_q              = tentative_sign_i;
  assign tentative_exponent_q          = tentative_exponent_i;
  assign exponent_min_q                = exponent_min_i;
  assign info_min_is_zero_q            = info_min_is_zero_i;
  assign exponent_cmp_q                = exponent_cmp_i;
  assign rnd_mode_q                    = rnd_mode_i;

  // ==========================================================================
  // ELABORATION-TIME EXPONENT-RANGE FACT
  //
  //   ADDEND_EXP_POSITIVE == 1  <=>  at EVERY (src_fmt, dst_fmt) pair this
  //   elaboration admits, a NON-ZERO addend's biased destination exponent is
  //   >= 1, while a ZERO product's is 2 - bias_dst < 1.
  //
  // exponent_prep builds the three addend exponents as
  //     product : (a.is_zero | b.is_zero) ? 2 - bias_dst
  //                                       : e_a + sub_a + e_b + sub_b
  //                                         - 2*bias_src + bias_dst + 1
  //     accum   : e_e + ~e.is_normal
  // Each of (e_a + sub_a) and (e_b + sub_b) is >= 1 (a normal has e >= 1 and
  // sub = 0; a sub-normal has e = 0 and sub = 1), so a NON-ZERO product is
  // >= 3 + bias_dst - 2*bias_src, and the accumulator term is >= 1 for every
  // encoding (e = 0 forces is_normal = 0, hence the +1).  The condition below
  // is therefore exactly "3 + bias_dst - 2*bias_src >= 1 for all enabled
  // pairs", evaluated on the worst pair (largest source bias, smallest
  // destination bias).
  //
  // At the measured FP16 -> FP32 build: bias_src = 15, bias_dst = 127, so a
  // non-zero product lands in [100, 160], a zero product at -125 and the
  // accumulator in [1, 256].  ADDEND_EXP_POSITIVE = 1.
  // ==========================================================================
  // The VME SDOTP datapath is fixed to FP16 products accumulated in FP32.
  // Its non-zero addend exponent is always positive after rebiasing.
  localparam bit ADDEND_EXP_POSITIVE = 1'b1;

  // ------------------
  // Shift data path
  // ------------------
  // The three addends are DST_PRECISION_BITS-wide since they might contain a product, which is
  // expressed with 2*PRECISION_BITS (< DST_PRECISION_BITS), or the accumulator which is expressed
  // with DST_PRECISION_BITS. In the case of non-expanding VSUM, all the operands are
  // DST_PRECISION_BITS-wide, if the largest format allowed is selected, or boxed into
  // DST_PRECISION_BITS, if a narrower format is selected.
  logic   [DST_PRECISION_BITS-1:0] addend_x, addend_y, addend_z;
  logic   [DST_PRECISION_BITS-1:0] addend_max, addend_int, addend_min;
  logic [2*DST_PRECISION_BITS+2:0] addend_max_shifted;
  logic [2*DST_PRECISION_BITS+2:0] addend_int_after_shift;
  logic                            sticky_before_add;
  logic [2*DST_PRECISION_BITS+2:0] addend_int_shifted;
  logic                            inject_carry_in;     // inject carry for subtractions if needed

  // Bypass the multipliers in case of non-expanding VSUM
  // Place the products in the upper part of the addend in case of expanding operations (The addend
  // uses DST_PRECISION_BITS while 2*PRECISION_BITS might be narrower)
  assign addend_x = (!SdotpOnly && op_i == fpnew_pkg::VSUM)
                      ? mantissa_a_vsum : product_x_q << ADDITIONAL_PRECISION_BITS;
  assign addend_y = (!SdotpOnly && op_i == fpnew_pkg::VSUM)
                      ? mantissa_c_vsum : product_y_q << ADDITIONAL_PRECISION_BITS;
  assign addend_z = mantissa_e;

  // Order X and Y once, then insert Z above, between or below them.
  // The comparison bits are {X >= Y, X >= Z, Y >= Z}.
  logic [DST_PRECISION_BITS-1:0] larger_xy, smaller_xy;
  assign larger_xy  = exponent_cmp_q[2] ? addend_x : addend_y;
  assign smaller_xy = exponent_cmp_q[2] ? addend_y : addend_x;
  assign addend_max = (|exponent_cmp_q[1:0]) ? larger_xy : addend_z;
  assign addend_min = (&exponent_cmp_q[1:0]) ? addend_z : smaller_xy;
  assign addend_int = (&exponent_cmp_q[1:0]) ? smaller_xy :
                      (|exponent_cmp_q[1:0]) ? addend_z : larger_xy;


  localparam int unsigned IntPad = DST_PRECISION_BITS + 3;
  localparam int unsigned MinPad = DST_PRECISION_BITS + PRECISION_BITS + 4;
  assign addend_max_shifted = addend_max << IntPad;
  assign addend_int_after_shift = (addend_int << IntPad) >> addend_shamt_q;

  // In case of a subtraction, the addend is inverted
  assign addend_int_shifted  = (effective_subtraction_first_q) ? ~addend_int_after_shift : addend_int_after_shift;
  assign inject_carry_in = effective_subtraction_first_q & ~sticky_before_add;

  // ------
  // Adder
  // ------
  logic [2*DST_PRECISION_BITS+3:0] sum_raw;   // added one bit for the carry
  logic                            sum_carry; // observe carry bit from sum for sign fixing
  logic [2*DST_PRECISION_BITS+2:0] sum;       // discard carry
  logic                            final_sign;
  logic                            sum_exact_zero;

  // Mantissa adder (addend_max + addend_int)
  // Same identity as in three_way_add2: addend_max_shifted is addend_max shifted
  // up by DST_PRECISION_BITS+3, so its low bit is structurally 0 and the
  // carry-in rides in it.  Deletes the second of the two DW01_adds DC
  // elaborates for a three-operand sum (add_1033_2, 61.5 units at width 52).
  assign sum_raw = (addend_max_shifted | inject_carry_in) + addend_int_shifted;
  assign sum_carry = sum_raw[2*DST_PRECISION_BITS+3];

  // The first sum leaves this module in TWO'S-COMPLEMENT form relative to the
  // max addend's sign frame -- {sum_carry_o, sum_o} is sum_raw verbatim -- instead
  // of sign-magnitude.  three_way_add2 rebuilds the signed value with two XORs and
  // absorbs the sign fix into the conditional negate it already performs on its own
  // result, so this 51-bit conditional negate disappears from the serial spine.
  assign sum        = sum_raw[2*DST_PRECISION_BITS+2:0];

  // Exact cancellation requires equal high fields and no discarded bits.
  logic int_low_any;
  assign int_low_any = (| addend_int_after_shift[DST_PRECISION_BITS+2:0]) | sticky_before_add;

  assign sum_exact_zero = effective_subtraction_first_q && !int_low_any
                          && (addend_int_after_shift[2*DST_PRECISION_BITS+2:DST_PRECISION_BITS+3]
                              == addend_max);
  // The original final_sign is `tentative_sign_q ^ (eff_sub_first & ~sum_carry)`,
  // overridden by the round mode on an exact zero.  Only the SIGN FRAME -- the
  // first factor -- is exported now; three_way_add2 re-applies the
  // `eff_sub_first & ~sum_carry` term itself (it already has both signals), which
  // is what lets its effective-subtraction decision be made before the first adder
  // resolves.  This output is now free of the adder.
  assign final_sign = sum_exact_zero ? (rnd_mode_q == fpnew_pkg::RDN) : tentative_sign_q;

  // -------------
  // Second Shift
  // -------------
  logic signed [DST_EXP_WIDTH-1:0] exponent_difference_z;
  logic signed [DST_EXP_WIDTH-1:0] exponent_w;

  // W comes from the first addition. Adding +1 to take into account the following shift
  assign exponent_w = signed'(tentative_exponent_q + 1);
  // Compute the alignment distance independently of the exponent incrementer.
  assign exponent_difference_z = signed'(tentative_exponent_q - exponent_min_q + 1);

  // Shift amount for addend based on exponents (unsigned as only right shifts)
  logic [DST_SHIFT_AMOUNT_WIDTH-1:0] addend_shamt_z;
  logic   [2*DST_PRECISION_BITS+PRECISION_BITS+3:0] addend_min_after_shift;
  logic                              sticky_before_add_z;   // shifted-out bits, compressed
  logic                              bypass_w;              // first sum is an exact zero

  // ------------------------------------------------------------------------
  // THE SECOND SHIFT AMOUNT SATURATES BY OR-ING, NOT BY COMPARING.
  //
  // exponent_difference_z = exponent_max + 1 - exponent_min >= 1 (the sort
  // guarantees exponent_min <= exponent_max, and ADDEND_EXP_POSITIVE bounds
  // exponent_max + 1 inside the positive half of the signed container), so the
  // value is NON-NEGATIVE and the clamp limit MIN_FULL_SHIFT is exactly
  // 2**DST_SHIFT_AMOUNT_WIDTH - 1 at this parameterisation.  `x > limit' is then
  // just `any high bit set', and `x > limit ? limit : x' is an OR with the
  // replicated flag -- in place of the DST_EXP_WIDTH-bit signed compare against
  // a constant and the DST_SHIFT_AMOUNT_WIDTH-bit mux the parent built in front
  // of the minimum addend's barrel shifter.
  // ------------------------------------------------------------------------
  if (ADDEND_EXP_POSITIVE &&
      (2*DST_PRECISION_BITS + PRECISION_BITS + 4 == (2**DST_SHIFT_AMOUNT_WIDTH) - 1))
  begin : gen_shamt_z_or
    assign addend_shamt_z =
        exponent_difference_z[DST_SHIFT_AMOUNT_WIDTH-1:0]
        | {DST_SHIFT_AMOUNT_WIDTH{|exponent_difference_z[DST_EXP_WIDTH-1:DST_SHIFT_AMOUNT_WIDTH]}};
  end else begin : gen_shamt_z_cmp
    always_comb begin : addend_shift_amount_z
      if (exponent_difference_z <= signed'(2 * DST_PRECISION_BITS + PRECISION_BITS + 4)) begin
        addend_shamt_z = unsigned'(signed'(exponent_difference_z));
      end else begin
        addend_shamt_z = 2 * DST_PRECISION_BITS + PRECISION_BITS + 4;
      end
    end
  end

  // Restart the prefix OR at byte boundaries to shorten the chain.
  logic [DST_PRECISION_BITS-1:0] int_prefix, min_prefix;
  assign int_prefix[0] = addend_int[0];
  assign min_prefix[0] = addend_min[0];
  for (genvar k = 1; k < DST_PRECISION_BITS; k++) begin : gen_prefix
    if (k % 8 == 0) begin : gen_boundary
      assign int_prefix[k] = |addend_int[k:0];
      assign min_prefix[k] = |addend_min[k:0];
    end else begin : gen_inner
      assign int_prefix[k] = int_prefix[k-1] | addend_int[k];
      assign min_prefix[k] = min_prefix[k-1] | addend_min[k];
    end
  end
  // A shift by pad + k + 1 discards bits [k:0]. Constant padding
  // covers empty windows and shifts beyond the entire significand.
  localparam int unsigned IntEntries = 1 << SHIFT_AMOUNT_WIDTH;
  localparam int unsigned MinEntries = 1 << DST_SHIFT_AMOUNT_WIDTH;
  logic [IntEntries-1:0] int_table;
  logic [MinEntries-1:0] min_table;
  assign int_table = {{(IntEntries-DST_PRECISION_BITS-IntPad-1){int_prefix[DST_PRECISION_BITS-1]}},
                      int_prefix, {(IntPad+1){1'b0}}};
  assign min_table = {{(MinEntries-DST_PRECISION_BITS-MinPad-1){min_prefix[DST_PRECISION_BITS-1]}},
                      min_prefix, {(MinPad+1){1'b0}}};
  assign sticky_before_add = int_table[addend_shamt_q];
  assign sticky_before_add_z = min_table[addend_shamt_z];

  // A nonzero FP16 product has positive biased FP32 exponent. If the
  // first sum cancels and alignment lost bits, restore the unshifted term.
  logic [2*DST_PRECISION_BITS+PRECISION_BITS+3:0] addend_min_pre;
  assign bypass_w = sum_exact_zero && sticky_before_add_z;
  assign addend_min_pre = addend_min << MinPad;
  assign addend_min_after_shift = bypass_w ? addend_min_pre : addend_min_pre >> addend_shamt_z;

  assign sticky_before_add_o      = sticky_before_add;
  assign sum_o                    = sum;
  assign sum_carry_o              = sum_carry;
  assign final_sign_o             = final_sign;
  assign bypass_w_o               = bypass_w;
  assign exponent_w_o             = exponent_w;
  assign addend_min_after_shift_o = addend_min_after_shift;
  assign sticky_before_add_z_o    = sticky_before_add_z;

endmodule

// ---------------------------------------------------------------------------
// Special case handling: NaN/inf detection and per-format special result,
// status and bypass selection.
// ---------------------------------------------------------------------------
module ope_sdotp_special_case #(
  parameter fpnew_pkg::fmt_logic_t SrcDotpFpFmtConfig = '1,
  parameter fpnew_pkg::fmt_logic_t DstDotpFpFmtConfig = '1,
  // Do not change
  localparam int unsigned DST_WIDTH = fpnew_pkg::max_fp_width(DstDotpFpFmtConfig),
  localparam int unsigned NUM_FORMATS = fpnew_pkg::NUM_FP_FORMATS,
  localparam fpnew_pkg::fp_encoding_t SUPER_FORMAT = fpnew_pkg::super_format(SrcDotpFpFmtConfig),
  localparam fpnew_pkg::fp_encoding_t SUPER_DST_FORMAT = fpnew_pkg::super_format(DstDotpFpFmtConfig),
  localparam int unsigned SUPER_EXP_BITS = SUPER_FORMAT.exp_bits,
  localparam int unsigned SUPER_MAN_BITS = SUPER_FORMAT.man_bits,
  localparam int unsigned SUPER_DST_EXP_BITS = SUPER_DST_FORMAT.exp_bits,
  localparam int unsigned SUPER_DST_MAN_BITS = (fpnew_pkg::maximum(SUPER_DST_FORMAT.man_bits, 2*SUPER_MAN_BITS + 1)
      + ((SrcDotpFpFmtConfig == 6'h02 && DstDotpFpFmtConfig == 6'h20)
          ? 2*SUPER_MAN_BITS : 0))
) (
  input  fpnew_pkg::fp_info_t                            info_a_i,
  input  fpnew_pkg::fp_info_t                            info_b_i,
  input  fpnew_pkg::fp_info_t                            info_c_i,
  input  fpnew_pkg::fp_info_t                            info_d_i,
  input  fpnew_pkg::fp_info_t                            info_e_i,
  input  logic                                           a_sign_i,
  input  logic                                           c_sign_i,
  // fp_src_t / fp_dst_t operands (sign, exponent, mantissa packed)
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]         operand_b_i,
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]         operand_d_i,
  input  logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS:0] operand_e_i,
  input  logic                                           any_operand_inf_i,
  input  logic                                           any_operand_nan_i,
  input  logic                                           signalling_nan_i,
  input  logic [2:0]                                     effective_subtraction_i,
  input  fpnew_pkg::fp_format_e                          dst_fmt_i,
  output logic [DST_WIDTH-1:0]                           special_result_o,
  output fpnew_pkg::status_t                             special_status_o,
  output logic                                           result_is_special_o
);

  typedef struct packed {
    logic                      sign;
    logic [SUPER_EXP_BITS-1:0] exponent;
    logic [SUPER_MAN_BITS-1:0] mantissa;
  } fp_src_t;
  typedef struct packed {
    logic                          sign;
    logic [SUPER_DST_EXP_BITS-1:0] exponent;
    logic [SUPER_DST_MAN_BITS-1:0] mantissa;
  } fp_dst_t;

  fp_src_t             operand_b, operand_d;
  fp_dst_t             operand_e;
  fpnew_pkg::fp_info_t info_a, info_b, info_c, info_d, info_e;
  logic                a_sign, c_sign;
  logic                any_operand_inf;
  logic                any_operand_nan;
  logic                signalling_nan;
  logic [2:0]          effective_subtraction;
  fpnew_pkg::fp_format_e dst_fmt_q;

  assign operand_b             = operand_b_i;
  assign operand_d             = operand_d_i;
  assign operand_e             = operand_e_i;
  assign info_a                = info_a_i;
  assign info_b                = info_b_i;
  assign info_c                = info_c_i;
  assign info_d                = info_d_i;
  assign info_e                = info_e_i;
  assign a_sign                = a_sign_i;
  assign c_sign                = c_sign_i;
  assign any_operand_inf       = any_operand_inf_i;
  assign any_operand_nan       = any_operand_nan_i;
  assign signalling_nan        = signalling_nan_i;
  assign effective_subtraction = effective_subtraction_i;
  assign dst_fmt_q             = dst_fmt_i;

  // ----------------------
  // Special case handling
  // ----------------------
  logic [DST_WIDTH-1:0] special_result;
  fpnew_pkg::status_t   special_status;
  logic                 result_is_special;

  logic               [NUM_FORMATS-1:0][DST_WIDTH-1:0] fmt_special_result;
  fpnew_pkg::status_t [NUM_FORMATS-1:0]                fmt_special_status;
  logic               [NUM_FORMATS-1:0]                fmt_result_is_special;

  for (genvar fmt = 0; fmt < int'(NUM_FORMATS); fmt++) begin : gen_special_results
    // Set up some constants
    localparam int unsigned FP_WIDTH = fpnew_pkg::fp_width(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned EXP_BITS = fpnew_pkg::exp_bits(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned MAN_BITS = fpnew_pkg::man_bits(fpnew_pkg::fp_format_e'(fmt));

    localparam logic [EXP_BITS-1:0] QNAN_EXPONENT = '1;
    localparam logic [MAN_BITS-1:0] QNAN_MANTISSA = 2**(MAN_BITS-1);
    localparam logic [MAN_BITS-1:0] ZERO_MANTISSA = '0;

    if (DstDotpFpFmtConfig[fmt]) begin : active_format
      always_comb begin : special_cases
        logic [FP_WIDTH-1:0] special_res;

        // Default assignment
        special_res                = {1'b0, QNAN_EXPONENT, QNAN_MANTISSA}; // qNaN
        fmt_special_status[fmt]    = '0;
        fmt_result_is_special[fmt] = 1'b0;

        // Handle potentially mixed nan & infinity input => important for the case where infinity and
        // zero are multiplied and added to a qNaN.
        // RISC-V mandates raising the NV exception in these cases:
        // (inf * 0) + c or (0 * inf) + c INVALID, no matter c (even quiet NaNs)
        if (  ((info_a.is_inf && info_b.is_zero) || (info_a.is_zero && info_b.is_inf))
           || ((info_c.is_inf && info_d.is_zero) || (info_c.is_zero && info_d.is_inf)) ) begin
          fmt_result_is_special[fmt] = 1'b1; // bypass DOTP, output is the canonical qNaN
          fmt_special_status[fmt].NV = 1'b1; // invalid operation
        // NaN Inputs cause canonical quiet NaN at the output and maybe invalid OP
        end else if (any_operand_nan) begin
          fmt_result_is_special[fmt] = 1'b1;           // bypass DOTP, output is the canonical qNaN
          fmt_special_status[fmt].NV = signalling_nan; // raise the invalid operation flag if signalling
        // Special cases involving infinity
        end else if (any_operand_inf) begin
          fmt_result_is_special[fmt] = 1'b1; // bypass DOTP
          // Effective addition of opposite infinities (±inf - ±inf) is invalid!
          if ((info_a.is_inf || info_b.is_inf) && (info_c.is_inf || info_d.is_inf) && effective_subtraction[2]) begin
            fmt_special_status[fmt].NV = 1'b1; // invalid operation
          end else if (((info_a.is_inf || info_b.is_inf) && info_e.is_inf && effective_subtraction[0])
             || ((info_c.is_inf || info_d.is_inf) && info_e.is_inf && effective_subtraction[1])) begin
            fmt_special_status[fmt].NV = 1'b1; // invalid operation
          // Handle cases where output will be inf because of inf product input
          end else if (info_a.is_inf || info_b.is_inf) begin
            // Result is infinity with the sign of the first product
            special_res = {a_sign ^ operand_b.sign, QNAN_EXPONENT, ZERO_MANTISSA};
          // Handle cases where the second product is inf
          end else if (info_c.is_inf || info_d.is_inf) begin
            // Result is infinity with sign of the second product
            special_res    = {c_sign ^ operand_d.sign, QNAN_EXPONENT, ZERO_MANTISSA};
          end else if (info_e.is_inf) begin
            // Result is infinity with sign of the accumulator
            special_res    = {operand_e.sign, QNAN_EXPONENT, ZERO_MANTISSA};
          end
        end
        // Initialize special result with ones (NaN-box)
        fmt_special_result[fmt]               = '1;
        fmt_special_result[fmt][FP_WIDTH-1:0] = special_res;
      end
    end else begin : inactive_format
      assign fmt_special_result[fmt] = '{default: fpnew_pkg::DONT_CARE};
      assign fmt_special_status[fmt] = '0;
      assign fmt_result_is_special[fmt] = 1'b0;
    end
  end

  // Detect special case from source format
  assign result_is_special = fmt_result_is_special[dst_fmt_q];
  // Signalling input NaNs raise invalid flag, otherwise no flags set
  assign special_status = fmt_special_status[dst_fmt_q];
  // Assemble result according to destination format
  assign special_result = fmt_special_result[dst_fmt_q];

  assign special_result_o    = special_result;
  assign special_status_o    = special_status;
  assign result_is_special_o = result_is_special;

endmodule

// ---------------------------------------------------------------------------
// Initial exponent data path: product/addend exponent computation, three-way
// exponent compare/sort, tentative sign/exponent and first alignment shift
// amount.
// ---------------------------------------------------------------------------
module ope_sdotp_exponent_prep #(
  parameter fpnew_pkg::fmt_logic_t SrcDotpFpFmtConfig = '1,
  parameter fpnew_pkg::fmt_logic_t DstDotpFpFmtConfig = '1,
  parameter bit SdotpOnly = 1'b0,
  // Do not change
  localparam fpnew_pkg::fp_encoding_t SUPER_FORMAT = fpnew_pkg::super_format(SrcDotpFpFmtConfig),
  localparam fpnew_pkg::fp_encoding_t SUPER_DST_FORMAT = fpnew_pkg::super_format(DstDotpFpFmtConfig),
  localparam int unsigned SUPER_EXP_BITS = SUPER_FORMAT.exp_bits,
  localparam int unsigned SUPER_MAN_BITS = SUPER_FORMAT.man_bits,
  localparam int unsigned SUPER_DST_EXP_BITS = SUPER_DST_FORMAT.exp_bits,
  localparam int unsigned SUPER_DST_MAN_BITS = (fpnew_pkg::maximum(SUPER_DST_FORMAT.man_bits, 2*SUPER_MAN_BITS + 1)
      + ((SrcDotpFpFmtConfig == 6'h02 && DstDotpFpFmtConfig == 6'h20)
          ? 2*SUPER_MAN_BITS : 0)),
  // Precision bits 'p' include the implicit bit
  localparam int unsigned PRECISION_BITS = SUPER_MAN_BITS + 1,
  localparam int unsigned DST_PRECISION_BITS = SUPER_DST_MAN_BITS + 1,
  // The leading-zero counter operates on LZC_SUM_WIDTH bits
  localparam int unsigned LZC_SUM_WIDTH  = 2*DST_PRECISION_BITS + PRECISION_BITS + 5,
  localparam int unsigned LZC_RESULT_WIDTH = $clog2(LZC_SUM_WIDTH),
  localparam int unsigned EXP_WIDTH = unsigned'(fpnew_pkg::maximum(SUPER_EXP_BITS + 2, LZC_RESULT_WIDTH)),
  localparam int unsigned DST_EXP_WIDTH = unsigned'(fpnew_pkg::maximum(SUPER_DST_EXP_BITS + 2, LZC_RESULT_WIDTH)),
  // Shift amount width: maximum internal mantissa size is 2*DST_PRECISION_BITS+3 bits
  localparam int unsigned SHIFT_AMOUNT_WIDTH = $clog2(2*DST_PRECISION_BITS+PRECISION_BITS+4)
) (
  // fp_src_t / fp_dst_t operands (sign, exponent, mantissa packed)
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]         operand_a_i,
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]         operand_b_i,
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]         operand_c_i,
  input  logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]         operand_d_i,
  input  logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS:0] operand_e_i,
  input  logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS:0] operand_a_vsum_i,
  input  logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS:0] operand_c_vsum_i,
  input  fpnew_pkg::fp_info_t                            info_a_i,
  input  fpnew_pkg::fp_info_t                            info_b_i,
  input  fpnew_pkg::fp_info_t                            info_c_i,
  input  fpnew_pkg::fp_info_t                            info_d_i,
  input  fpnew_pkg::fp_info_t                            info_e_i,
  input  logic                                           a_sign_i,
  input  logic                                           c_sign_i,
  input  fpnew_pkg::operation_e                          op_i,
  input  fpnew_pkg::fp_format_e                          src_fmt_i,
  input  fpnew_pkg::fp_format_e                          dst_fmt_i,
  input  logic [2:0]                                     effective_subtraction_i,
  output logic [2:0]                                     exponent_cmp_o,
  output logic                                           tentative_sign_o,
  output logic                                           effective_subtraction_first_o,
  output logic                                           info_min_is_zero_o,
  output logic                                           addend_min_sign_o,
  output logic signed [DST_EXP_WIDTH-1:0]                tentative_exponent_o,
  output logic signed [DST_EXP_WIDTH-1:0]                exponent_min_o,
  output logic [SHIFT_AMOUNT_WIDTH-1:0]                  addend_shamt_o
);

  typedef struct packed {
    logic                      sign;
    logic [SUPER_EXP_BITS-1:0] exponent;
    logic [SUPER_MAN_BITS-1:0] mantissa;
  } fp_src_t;
  typedef struct packed {
    logic                          sign;
    logic [SUPER_DST_EXP_BITS-1:0] exponent;
    logic [SUPER_DST_MAN_BITS-1:0] mantissa;
  } fp_dst_t;

  fp_src_t             operand_a, operand_b, operand_c, operand_d;
  fp_dst_t             operand_e;
  fp_dst_t             operand_a_vsum, operand_c_vsum;
  fpnew_pkg::fp_info_t info_a, info_b, info_c, info_d, info_e;
  logic                a_sign, c_sign;
  logic [2:0]          effective_subtraction;
  fpnew_pkg::fp_format_e src_fmt_q, dst_fmt_q;

  assign operand_a             = operand_a_i;
  assign operand_b             = operand_b_i;
  assign operand_c             = operand_c_i;
  assign operand_d             = operand_d_i;
  assign operand_e             = operand_e_i;
  assign operand_a_vsum        = operand_a_vsum_i;
  assign operand_c_vsum        = operand_c_vsum_i;
  assign info_a                = info_a_i;
  assign info_b                = info_b_i;
  assign info_c                = info_c_i;
  assign info_d                = info_d_i;
  assign info_e                = info_e_i;
  assign a_sign                = a_sign_i;
  assign c_sign                = c_sign_i;
  assign effective_subtraction = effective_subtraction_i;
  assign src_fmt_q             = src_fmt_i;
  assign dst_fmt_q             = dst_fmt_i;

  // ---------------------------
  // Initial exponent data path
  // ---------------------------
  // Decode format biases from elaboration-time constants.
  localparam int unsigned BiasEntries = 1 << fpnew_pkg::FP_FORMAT_BITS;
  logic [BiasEntries-1:0][DST_EXP_WIDTH-1:0] format_bias;
  logic [DST_EXP_WIDTH-1:0] bias_src_v, bias_dst_v;
  for (genvar fmt = 0; fmt < fpnew_pkg::NUM_FP_FORMATS; fmt++) begin : gen_bias
    assign format_bias[fmt] = DST_EXP_WIDTH'(fpnew_pkg::bias(fpnew_pkg::fp_format_e'(fmt)));
  end
  // Reserved format codes have no FPnew encoding. Keep the table fully
  // indexed and match the synthesized bias for those unused entries.
  for (genvar fmt = fpnew_pkg::NUM_FP_FORMATS; fmt < BiasEntries; fmt++) begin : gen_unused_bias
    assign format_bias[fmt] = '1;
  end
  assign bias_src_v = format_bias[src_fmt_q];
  assign bias_dst_v = format_bias[dst_fmt_q];

  logic signed [EXP_WIDTH-1:0]     exponent_a, exponent_b, exponent_c, exponent_d;
  logic signed [DST_EXP_WIDTH-1:0] exponent_e;
  logic signed [DST_EXP_WIDTH-1:0] exponent_a_vsum, exponent_c_vsum;
  logic signed [DST_EXP_WIDTH-1:0] exponent_addend_x, exponent_addend_y, exponent_addend_z;
  logic signed [DST_EXP_WIDTH-1:0] exponent_product_x, exponent_product_y, exponent_difference;
  logic signed [DST_EXP_WIDTH-1:0] exponent_max, exponent_int, exponent_min;
  logic [2:0]                      exponent_cmp;
  logic                            effective_subtraction_first;
  logic                            info_min_is_zero;
  logic                            addend_min_sign;
  logic                            tentative_sign;

  logic zero_x, zero_y;

  // Zero-extend exponents into signed container - implicit width extension
  assign exponent_a = signed'({1'b0, operand_a.exponent});
  assign exponent_a_vsum = signed'({1'b0, operand_a_vsum.exponent});
  assign exponent_b = signed'({1'b0, operand_b.exponent});
  assign exponent_c = signed'({1'b0, operand_c.exponent});
  assign exponent_c_vsum = signed'({1'b0, operand_c_vsum.exponent});
  assign exponent_d = signed'({1'b0, operand_d.exponent});
  assign exponent_e = signed'({1'b0, operand_e.exponent});

  // Both products use the same format conversion and zero exponent.
  logic signed [DST_EXP_WIDTH-1:0] product_bias, zero_exponent;
  assign zero_x = info_a.is_zero || info_b.is_zero;
  assign zero_y = info_c.is_zero || info_d.is_zero;
  assign product_bias = signed'(bias_dst_v) - 2*signed'(bias_src_v) + 1;
  assign zero_exponent = 2 - signed'(bias_dst_v);
  assign exponent_product_x = zero_x ? zero_exponent :
      exponent_a + exponent_b + info_a.is_subnormal + info_b.is_subnormal + product_bias;
  assign exponent_product_y = zero_y ? zero_exponent :
      exponent_c + exponent_d + info_c.is_subnormal + info_d.is_subnormal + product_bias;
  assign exponent_addend_y = (!SdotpOnly && op_i == fpnew_pkg::VSUM)
                             ? signed'(exponent_c_vsum + $signed({1'b0, ~info_c.is_normal}))
                             : exponent_product_y;
  assign exponent_addend_x = (!SdotpOnly && op_i == fpnew_pkg::VSUM)
                             ? signed'(exponent_a_vsum + $signed({1'b0, ~info_a.is_normal}))
                             : exponent_product_x;
  assign exponent_addend_z = signed'(exponent_e + $signed({1'b0, ~info_e.is_normal})); // 0 as subnorm

  // Order X and Y first, then insert Z using the two remaining comparisons.
  // Equal exponents keep X ahead of Y and both products ahead of Z.
  logic signed [DST_EXP_WIDTH-1:0] larger_xy, smaller_xy;
  logic x_ge_y, z_first, z_last;
  logic sign_x, sign_y;

  assign x_ge_y = exponent_addend_x >= exponent_addend_y;
  assign exponent_cmp[2] = x_ge_y;
  assign exponent_cmp[1] = exponent_addend_x >= exponent_addend_z;
  assign exponent_cmp[0] = exponent_addend_y >= exponent_addend_z;
  assign z_first = ~|exponent_cmp[1:0];
  assign z_last  = &exponent_cmp[1:0];

  assign larger_xy  = x_ge_y ? exponent_addend_x : exponent_addend_y;
  assign smaller_xy = x_ge_y ? exponent_addend_y : exponent_addend_x;
  assign exponent_max = z_first ? exponent_addend_z : larger_xy;
  assign exponent_min = z_last  ? exponent_addend_z : smaller_xy;
  assign exponent_int = z_first ? larger_xy : z_last ? smaller_xy : exponent_addend_z;

  // Reuse the same ordering for the signs, zero flag and first subtraction.
  assign sign_x = a_sign ^ operand_b.sign;
  assign sign_y = c_sign ^ operand_d.sign;
  assign tentative_sign = z_first ? operand_e.sign : (x_ge_y ? sign_x : sign_y);
  assign addend_min_sign = z_last ? operand_e.sign : (x_ge_y ? sign_y : sign_x);
  assign info_min_is_zero = z_last ? info_e.is_zero : (x_ge_y ? zero_y : zero_x);
  assign effective_subtraction_first = z_last ? effective_subtraction[2] :
      (x_ge_y ? effective_subtraction[0] : effective_subtraction[1]);

  // Align the middle term to the largest exponent.
  assign exponent_difference = exponent_max - exponent_int;

  logic [SHIFT_AMOUNT_WIDTH-1:0] addend_shamt;
  // ------------------------------------------------------------------------
  // THE FIRST SHIFT AMOUNT SATURATES BY OR-ING, NOT BY COMPARING.
  //
  // exponent_difference = exponent_max - exponent_int, and the sort above puts
  // the LARGER of the two exponents in exponent_max on every reachable
  // exponent_cmp code, so the difference is NON-NEGATIVE (the parent already
  // relies on this: its `unsigned'(signed'(.))' cast would truncate a negative
  // value into garbage).
  //
  // first_shift_add reads addend_shamt in exactly three places and every one of
  // them is CONSTANT for all s >= 2*p_dst+3, i.e. the parent's clamp limit:
  //
  //   addend_int_after_shift = (addend_int << (2*p_dst+3-p_dst)) >> s
  //        addend_int's top bit sits at 2*p_dst+2, so the vector is all-zero
  //        for every s >= 2*p_dst+3;
  //   int_drop_mask[k] = (s >= k + 2*p_dst+4-p_dst),  k < p_dst
  //        all-ones already at s = 2*p_dst+3, since k+p_dst+4 <= 2*p_dst+3
  //        for k <= p_dst-1 (p_dst >= 1);
  //   int_low_mask[k]  = (s >  k),  k < p_dst
  //        all-ones already at s = 2*p_dst+3 >= p_dst.
  //
  // So SATURATING AT 2**SHIFT_AMOUNT_WIDTH-1 instead of at 2*p_dst+3 feeds the
  // consumers exactly the same three values -- and saturation at an all-ones
  // limit is an OR with the replicated `any high bit set' flag, in place of the
  // DST_EXP_WIDTH-bit signed compare against a constant and the
  // SHIFT_AMOUNT_WIDTH-bit 2:1 mux the parent built here.  (This is the same
  // rewrite `shz' already applies to the SECOND shift amount in
  // first_shift_add; nobody had applied it to the first.)
  //
  // The guard is a pure WIDTH fact about this parameterisation -- it does not
  // use the format-range argument at all -- so a parameterisation whose shift
  // amount is too narrow to reach the clamp keeps the parent's comparator.
  // At the measured FP16 -> FP32 build SHIFT_AMOUNT_WIDTH = 6 and
  // 2*p_dst+3 = 51 <= 63, so the OR form is taken.
  // ------------------------------------------------------------------------
  if (((2**SHIFT_AMOUNT_WIDTH) - 1) >= (2*DST_PRECISION_BITS + 3))
  begin : gen_shamt_or
    assign addend_shamt =
        exponent_difference[SHIFT_AMOUNT_WIDTH-1:0]
        | {SHIFT_AMOUNT_WIDTH{|exponent_difference[DST_EXP_WIDTH-1:SHIFT_AMOUNT_WIDTH]}};
  end else begin : gen_shamt_cmp
    always_comb begin : addend_shift_amount
      // The maximum addend and the intermediate addends have mutual bits to add
      if (exponent_difference <= signed'(2*DST_PRECISION_BITS + 3)) begin
        addend_shamt = unsigned'(signed'(exponent_difference));
      // The intermediate addend is only in the sticky bits
      end else begin
        addend_shamt = 2*DST_PRECISION_BITS + 3;
      end
    end
  end

  assign exponent_cmp_o                = exponent_cmp;
  assign tentative_sign_o              = tentative_sign;
  assign effective_subtraction_first_o = effective_subtraction_first;
  assign info_min_is_zero_o            = info_min_is_zero;
  // These legacy outputs have no consumers in the VME rounding path.
  assign addend_min_sign_o             = addend_min_sign;
  assign tentative_exponent_o          = exponent_max;
  assign exponent_min_o                = exponent_min;
  assign addend_shamt_o                = addend_shamt;

endmodule

// ---------------------------------------------------------------------------
// Input processing: per-format unpacking and classification of the source,
// VSUM and destination operands, operation-dependent operand adjustment
// (op_select), and input classification reductions.
// ---------------------------------------------------------------------------
module ope_sdotp_input_prep #(
  parameter fpnew_pkg::fmt_logic_t SrcDotpFpFmtConfig = '1,
  parameter fpnew_pkg::fmt_logic_t DstDotpFpFmtConfig = '1,
  parameter bit SdotpOnly = 1'b0,
  // Do not change
  localparam int unsigned SRC_WIDTH = fpnew_pkg::max_fp_width(SrcDotpFpFmtConfig),
  localparam int unsigned DST_WIDTH = fpnew_pkg::max_fp_width(DstDotpFpFmtConfig),
  localparam int unsigned NUM_FORMATS = fpnew_pkg::NUM_FP_FORMATS,
  localparam fpnew_pkg::fp_encoding_t SUPER_FORMAT = fpnew_pkg::super_format(SrcDotpFpFmtConfig),
  localparam fpnew_pkg::fp_encoding_t SUPER_DST_FORMAT = fpnew_pkg::super_format(DstDotpFpFmtConfig),
  localparam int unsigned SUPER_EXP_BITS = SUPER_FORMAT.exp_bits,
  localparam int unsigned SUPER_MAN_BITS = SUPER_FORMAT.man_bits,
  localparam int unsigned SUPER_DST_EXP_BITS = SUPER_DST_FORMAT.exp_bits,
  localparam int unsigned SUPER_DST_MAN_BITS = (fpnew_pkg::maximum(SUPER_DST_FORMAT.man_bits, 2*SUPER_MAN_BITS + 1)
      + ((SrcDotpFpFmtConfig == 6'h02 && DstDotpFpFmtConfig == 6'h20)
          ? 2*SUPER_MAN_BITS : 0))
) (
  input  logic [DST_WIDTH-1:0]                            operand_a_q_i,
  input  logic [SRC_WIDTH-1:0]                            operand_b_q_i,
  input  logic [DST_WIDTH-1:0]                            operand_c_q_i,
  input  logic [SRC_WIDTH-1:0]                            operand_d_q_i,
  input  logic [DST_WIDTH-1:0]                            dst_operands_q_i,
  input  logic [NUM_FORMATS-1:0][4:0]                     is_boxed_i,
  input  fpnew_pkg::fp_format_e                           src_fmt_i,
  input  fpnew_pkg::fp_format_e                           dst_fmt_i,
  input  fpnew_pkg::operation_e                           op_i,
  input  logic                                            op_mod_i,
  // fp_src_t / fp_dst_t operands (sign, exponent, mantissa packed)
  output logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]          operand_a_o,
  output logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]          operand_b_o,
  output logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]          operand_c_o,
  output logic [SUPER_EXP_BITS+SUPER_MAN_BITS:0]          operand_d_o,
  output logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS:0]  operand_e_o,
  output logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS:0]  operand_a_vsum_o,
  output logic [SUPER_DST_EXP_BITS+SUPER_DST_MAN_BITS:0]  operand_c_vsum_o,
  output fpnew_pkg::fp_info_t                             info_a_o,
  output fpnew_pkg::fp_info_t                             info_b_o,
  output fpnew_pkg::fp_info_t                             info_c_o,
  output fpnew_pkg::fp_info_t                             info_d_o,
  output fpnew_pkg::fp_info_t                             info_e_o,
  output logic                                            a_sign_o,
  output logic                                            c_sign_o,
  output logic                                            any_operand_inf_o,
  output logic                                            any_operand_nan_o,
  output logic                                            signalling_nan_o,
  output logic [2:0]                                      effective_subtraction_o
);

  typedef struct packed {
    logic                      sign;
    logic [SUPER_EXP_BITS-1:0] exponent;
    logic [SUPER_MAN_BITS-1:0] mantissa;
  } fp_src_t;
  typedef struct packed {
    logic                          sign;
    logic [SUPER_DST_EXP_BITS-1:0] exponent;
    logic [SUPER_DST_MAN_BITS-1:0] mantissa;
  } fp_dst_t;

  logic [DST_WIDTH-1:0]  operand_a_q;
  logic [SRC_WIDTH-1:0]  operand_b_q;
  logic [DST_WIDTH-1:0]  operand_c_q;
  logic [SRC_WIDTH-1:0]  operand_d_q;
  logic [DST_WIDTH-1:0]  dst_operands_q;
  fpnew_pkg::fp_format_e src_fmt_q;
  fpnew_pkg::fp_format_e dst_fmt_q;

  assign operand_a_q    = operand_a_q_i;
  assign operand_b_q    = operand_b_q_i;
  assign operand_c_q    = operand_c_q_i;
  assign operand_d_q    = operand_d_q_i;
  assign dst_operands_q = dst_operands_q_i;
  assign src_fmt_q      = src_fmt_i;
  assign dst_fmt_q      = dst_fmt_i;

  logic [3:0][SRC_WIDTH-1:0] operands_post_inp_pipe;
  // vivado fix: loop is here to make it work on vivado
  for (genvar i = 0; i < SRC_WIDTH; i++) begin : gen_op_assign
    assign operands_post_inp_pipe[3][i] = operand_d_q[i];
    assign operands_post_inp_pipe[2][i] = operand_c_q[i];
    assign operands_post_inp_pipe[1][i] = operand_b_q[i];
    assign operands_post_inp_pipe[0][i] = operand_a_q[i];
  end

  // -----------------
  // Input processing
  // -----------------

  // -----------------
  // Source operands
  // -----------------
  logic        [NUM_FORMATS-1:0][3:0]                     fmt_sign;
  logic signed [NUM_FORMATS-1:0][3:0][SUPER_EXP_BITS-1:0] fmt_exponent;
  logic        [NUM_FORMATS-1:0][3:0][SUPER_MAN_BITS-1:0] fmt_mantissa;

  fpnew_pkg::fp_info_t [NUM_FORMATS-1:0][4:0] info_q;
  fpnew_pkg::fp_info_t [NUM_FORMATS-1:0][1:0] info_vsum_q;

  // FP Input initialization (Src)
  for (genvar fmt = 0; fmt < int'(NUM_FORMATS); fmt++) begin : fmt_src_init_inputs
    // Set up some constants
    localparam int unsigned FP_WIDTH = fpnew_pkg::fp_width(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned EXP_BITS = fpnew_pkg::exp_bits(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned MAN_BITS = fpnew_pkg::man_bits(fpnew_pkg::fp_format_e'(fmt));

    if (SrcDotpFpFmtConfig[fmt]) begin : active_src_format
      logic [3:0][FP_WIDTH-1:0] trimmed_ops;

      // Classify input
      fpnew_classifier #(
        .FpFormat    ( fpnew_pkg::fp_format_e'(fmt) ),
        .NumOperands ( 4                            )
      ) i_fpnew_classifier (
        .operands_i  ( trimmed_ops                                 ),
        .is_boxed_i  ( is_boxed_i[fmt][3:0]                        ),
        .info_o      ( info_q[fmt][3:0]                            )
      );
      for (genvar op = 0; op < 4; op++) begin : gen_operands
        assign trimmed_ops[op]       = operands_post_inp_pipe[op][FP_WIDTH-1:0];
        assign fmt_sign[fmt][op]     = operands_post_inp_pipe[op][FP_WIDTH-1];
        assign fmt_exponent[fmt][op] = signed'({1'b0, operands_post_inp_pipe[op][MAN_BITS+:EXP_BITS]});
        assign fmt_mantissa[fmt][op] = {info_q[fmt][op].is_normal, operands_post_inp_pipe[op][MAN_BITS-1:0]} <<
                                       (SUPER_MAN_BITS - MAN_BITS); // move to left of mantissa
      end
    end else begin : inactive_src_format
      assign info_q[fmt][3:0]  = '{default: fpnew_pkg::DONT_CARE}; // format disabled
      assign fmt_sign[fmt]     = fpnew_pkg::DONT_CARE;             // format disabled
      assign fmt_exponent[fmt] = '{default: fpnew_pkg::DONT_CARE}; // format disabled
      assign fmt_mantissa[fmt] = '{default: fpnew_pkg::DONT_CARE}; // format disabled
    end
  end

  // ----------------------------
  // Non-expanding VSUM operands
  // ----------------------------
  logic        [NUM_FORMATS-1:0][1:0]                         fmt_vsum_sign;
  logic signed [NUM_FORMATS-1:0][1:0][SUPER_DST_EXP_BITS-1:0] fmt_vsum_exponent;
  logic        [NUM_FORMATS-1:0][1:0][SUPER_DST_MAN_BITS-1:0] fmt_vsum_mantissa;

  // FP Input initialization (Src)
  for (genvar fmt = 0; fmt < int'(NUM_FORMATS); fmt++) begin : fmt_vsum_init_inputs
    // Set up some constants
    localparam int unsigned FP_WIDTH = fpnew_pkg::fp_width(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned EXP_BITS = fpnew_pkg::exp_bits(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned MAN_BITS = fpnew_pkg::man_bits(fpnew_pkg::fp_format_e'(fmt));

    if (!SdotpOnly && DstDotpFpFmtConfig[fmt]) begin : active_vsum_format
      logic [1:0][FP_WIDTH-1:0] trimmed_vsum_ops;
      logic [1:0]               vsum_ops_is_boxed;

      assign vsum_ops_is_boxed = {is_boxed_i[fmt][2],
                                  is_boxed_i[fmt][0]};

      // Classify input
      fpnew_classifier #(
        .FpFormat    ( fpnew_pkg::fp_format_e'(fmt) ),
        .NumOperands ( 2                            )
      ) i_fpnew_classifier (
        .operands_i  ( trimmed_vsum_ops  ),
        .is_boxed_i  ( vsum_ops_is_boxed ),
        .info_o      ( info_vsum_q[fmt]  )
      );
      assign trimmed_vsum_ops          = {operand_c_q[FP_WIDTH-1:0], operand_a_q[FP_WIDTH-1:0]};
      assign fmt_vsum_sign[fmt]        = {operand_c_q[FP_WIDTH-1], operand_a_q[FP_WIDTH-1]};
      assign fmt_vsum_exponent[fmt][1] = signed'({1'b0, operand_c_q[MAN_BITS+:EXP_BITS]});
      assign fmt_vsum_exponent[fmt][0] = signed'({1'b0, operand_a_q[MAN_BITS+:EXP_BITS]});
      assign fmt_vsum_mantissa[fmt][1] = {info_vsum_q[fmt][1].is_normal, operand_c_q[MAN_BITS-1:0]}
                                         << (SUPER_DST_MAN_BITS - MAN_BITS);
      assign fmt_vsum_mantissa[fmt][0] = {info_vsum_q[fmt][0].is_normal, operand_a_q[MAN_BITS-1:0]}
                                         << (SUPER_DST_MAN_BITS - MAN_BITS);
    end else begin : inactive_dst_format
      assign info_vsum_q[fmt]       = '{default: fpnew_pkg::DONT_CARE}; // format disabled
      assign fmt_vsum_sign[fmt]     = fpnew_pkg::DONT_CARE;             // format disabled
      assign fmt_vsum_exponent[fmt] = '{default: fpnew_pkg::DONT_CARE}; // format disabled
      assign fmt_vsum_mantissa[fmt] = '{default: fpnew_pkg::DONT_CARE}; // format disabled
    end
  end

  // -------------------
  // Destination operand
  // -------------------
  logic        [NUM_FORMATS-1:0]                         fmt_dst_sign;
  logic signed [NUM_FORMATS-1:0][SUPER_DST_EXP_BITS-1:0] fmt_dst_exponent;
  logic        [NUM_FORMATS-1:0][SUPER_DST_MAN_BITS-1:0] fmt_dst_mantissa;

  // FP Input initialization (Src)
  for (genvar fmt = 0; fmt < int'(NUM_FORMATS); fmt++) begin : fmt_dst_init_inputs
    // Set up some constants
    localparam int unsigned FP_WIDTH = fpnew_pkg::fp_width(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned EXP_BITS = fpnew_pkg::exp_bits(fpnew_pkg::fp_format_e'(fmt));
    localparam int unsigned MAN_BITS = fpnew_pkg::man_bits(fpnew_pkg::fp_format_e'(fmt));

    if (DstDotpFpFmtConfig[fmt]) begin : active_dst_format
      logic [FP_WIDTH-1:0] trimmed_dst_ops;

      // Classify input
      fpnew_classifier #(
        .FpFormat    ( fpnew_pkg::fp_format_e'(fmt) ),
        .NumOperands ( 1                            )
      ) i_fpnew_classifier (
        .operands_i ( trimmed_dst_ops                           ),
        .is_boxed_i ( is_boxed_i[fmt][4]                        ),
        .info_o     ( info_q[fmt][4]                            )
      );
      assign trimmed_dst_ops       = dst_operands_q[FP_WIDTH-1:0];
      assign fmt_dst_sign[fmt]     = dst_operands_q[FP_WIDTH-1];
      assign fmt_dst_exponent[fmt] = signed'({1'b0, dst_operands_q[MAN_BITS+:EXP_BITS]});
      assign fmt_dst_mantissa[fmt] = {info_q[fmt][4].is_normal, dst_operands_q[MAN_BITS-1:0]}
                                      << (SUPER_DST_MAN_BITS - MAN_BITS); // move to left of mantissa
    end else begin : inactive_dst_format
      assign info_q[fmt][4]        = '{default: fpnew_pkg::DONT_CARE}; // format disabled
      assign fmt_dst_sign[fmt]     = fpnew_pkg::DONT_CARE;             // format disabled
      assign fmt_dst_exponent[fmt] = '{default: fpnew_pkg::DONT_CARE}; // format disabled
      assign fmt_dst_mantissa[fmt] = '{default: fpnew_pkg::DONT_CARE}; // format disabled
    end
  end

  // -------------------------------------------
  // Operation selection and operand adjustment
  // -------------------------------------------
  fp_src_t             operand_a, operand_b, operand_c, operand_d;
  fp_dst_t             operand_e;
  fp_dst_t             operand_a_vsum, operand_c_vsum;
  fpnew_pkg::fp_info_t info_a, info_b, info_c, info_d, info_e;
  logic                a_sign, c_sign;

  // | \c op_q  | \c op_mod_q | Operation Adjustment
  // |:--------:|:-----------:|---------------------
  // | SDOTP    | \c 0        | SDOTP:  none
  // | SDOTP    | \c 1        | SDOTPN: Invert the sign of the first and second products (accumulator - dotp)
  // | EXVSUM   | \c 0        | EXVSUM: none
  // | EXVSUM   | \c 1        | EXVSUM: Invert the sign of the first and second addends
  // | VSUM     | \c 0        | VSUM:   none
  // | VSUM     | \c 1        | VSUM:   Invert the sign of the first and second addends
  // | *others* | \c -        | *invalid*
  // \note \c op_mod_q always inverts the sign of the addend.
  always_comb begin : op_select
    // Default assignments - packing-order-agnostic
    operand_a = {fmt_sign[src_fmt_q][0], fmt_exponent[src_fmt_q][0], fmt_mantissa[src_fmt_q][0]};
    operand_b = {fmt_sign[src_fmt_q][1], fmt_exponent[src_fmt_q][1], fmt_mantissa[src_fmt_q][1]};
    operand_c = {fmt_sign[src_fmt_q][2], fmt_exponent[src_fmt_q][2], fmt_mantissa[src_fmt_q][2]};
    operand_d = {fmt_sign[src_fmt_q][3], fmt_exponent[src_fmt_q][3], fmt_mantissa[src_fmt_q][3]};
    operand_e = {fmt_dst_sign[dst_fmt_q], fmt_dst_exponent[dst_fmt_q], fmt_dst_mantissa[dst_fmt_q]};
    operand_a_vsum = {fmt_vsum_sign[src_fmt_q][0], fmt_vsum_exponent[src_fmt_q][0], fmt_vsum_mantissa[src_fmt_q][0]};
    operand_c_vsum = {fmt_vsum_sign[src_fmt_q][1], fmt_vsum_exponent[src_fmt_q][1], fmt_vsum_mantissa[src_fmt_q][1]};
    info_a    = info_q[src_fmt_q][0];
    info_b    = info_q[src_fmt_q][1];
    info_c    = info_q[src_fmt_q][2];
    info_d    = info_q[src_fmt_q][3];
    info_e    = info_q[dst_fmt_q][4];

    // op_mod_q inverts sign of operand A and C, thus inverting the sign of the dot product
    operand_a.sign = operand_a.sign ^ (!SdotpOnly && op_mod_i);
    operand_c.sign = operand_c.sign ^ (!SdotpOnly && op_mod_i);
    a_sign    = operand_a.sign;
    c_sign    = operand_c.sign;
    // op_mod_q inverts sign of operand A and C, thus inverting the sign of the vsum
    operand_a_vsum.sign = operand_a_vsum.sign ^ (!SdotpOnly && op_mod_i);
    operand_c_vsum.sign = operand_c_vsum.sign ^ (!SdotpOnly && op_mod_i);

    unique case (SdotpOnly ? fpnew_pkg::SDOTP : op_i)
      fpnew_pkg::SDOTP:  ; // do nothing
      fpnew_pkg::VSUM: begin // Set multiplicands coming from rs1 to +1
        operand_b = '{sign: 1'b0, exponent: fpnew_pkg::bias(src_fmt_q), mantissa: '0};
        operand_d = '{sign: 1'b0, exponent: fpnew_pkg::bias(src_fmt_q), mantissa: '0};
        info_b    = '{is_normal: 1'b1, is_boxed: 1'b1, default: 1'b0}; //normal, boxed value.
        info_d    = '{is_normal: 1'b1, is_boxed: 1'b1, default: 1'b0}; //normal, boxed value.
        info_a    = info_vsum_q[dst_fmt_q][0];
        info_c    = info_vsum_q[dst_fmt_q][1];
        a_sign    = operand_a_vsum.sign;
        c_sign    = operand_c_vsum.sign;
      end
      fpnew_pkg::EXVSUM: begin // Set multiplicands coming from rs1 to +1
        operand_b = '{sign: 1'b0, exponent: fpnew_pkg::bias(src_fmt_q), mantissa: '0};
        operand_d = '{sign: 1'b0, exponent: fpnew_pkg::bias(src_fmt_q), mantissa: '0};
        info_b    = '{is_normal: 1'b1, is_boxed: 1'b1, default: 1'b0}; //normal, boxed value.
        info_d    = '{is_normal: 1'b1, is_boxed: 1'b1, default: 1'b0}; //normal, boxed value.
      end
      default: begin // propagate don't cares
        operand_a  = '{default: fpnew_pkg::DONT_CARE};
        operand_b  = '{default: fpnew_pkg::DONT_CARE};
        operand_c  = '{default: fpnew_pkg::DONT_CARE};
        info_a     = '{default: fpnew_pkg::DONT_CARE};
        info_b     = '{default: fpnew_pkg::DONT_CARE};
        info_c     = '{default: fpnew_pkg::DONT_CARE};
      end
    endcase
  end

  // ---------------------
  // Input classification
  // ---------------------
  logic       any_operand_inf;
  logic       any_operand_nan;
  logic       signalling_nan;
  logic [2:0] effective_subtraction;

  // Reduction for special case handling
  assign any_operand_inf = (| {info_a.is_inf, info_b.is_inf, info_c.is_inf, info_d.is_inf, info_e.is_inf});
  assign any_operand_nan = (| {info_a.is_nan, info_b.is_nan, info_c.is_nan, info_d.is_nan, info_e.is_nan});
  assign signalling_nan  = (| {info_a.is_signalling, info_b.is_signalling, info_c.is_signalling,
                               info_d.is_signalling, info_e.is_signalling});
  // Effective subtractions in the three-term addition
  assign effective_subtraction[0] = (a_sign ^ operand_b.sign) ^ operand_e.sign;
  assign effective_subtraction[1] = (c_sign ^ operand_d.sign) ^ operand_e.sign;
  assign effective_subtraction[2] = (a_sign ^ operand_b.sign) ^ (c_sign ^ operand_d.sign);

  assign operand_a_o             = operand_a;
  assign operand_b_o             = operand_b;
  assign operand_c_o             = operand_c;
  assign operand_d_o             = operand_d;
  assign operand_e_o             = operand_e;
  assign operand_a_vsum_o        = operand_a_vsum;
  assign operand_c_vsum_o        = operand_c_vsum;
  assign info_a_o                = info_a;
  assign info_b_o                = info_b;
  assign info_c_o                = info_c;
  assign info_d_o                = info_d;
  assign info_e_o                = info_e;
  assign a_sign_o                = a_sign;
  assign c_sign_o                = c_sign;
  assign any_operand_inf_o       = any_operand_inf;
  assign any_operand_nan_o       = any_operand_nan;
  assign signalling_nan_o        = signalling_nan;
  assign effective_subtraction_o = effective_subtraction;

endmodule
