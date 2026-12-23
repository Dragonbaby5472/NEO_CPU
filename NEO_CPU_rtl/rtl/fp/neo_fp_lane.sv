// =====================================================================
// File        : neo_fp_lane.sv
// Author      : Neo Tsai
// Description : Six arithmetic register boundaries: command, exact product, exponent
//               alignment, signed magnitude add, normalization/GRS extraction,
//               rounding/encoding.
// Interface   : one decoded command in, one answer out six advances later.
// Note        : No reset; the pipe only moves on advance_i.
//               PRECISION sets the multiplier width (53 D, 24 S, 11 H).
// =====================================================================
module neo_fp_lane #(
    parameter int PRECISION = 53
) (
    // ========== Clock / Reset ==========
    input  logic                           clk_i,
    input  logic                           rst_ni,

    // ========== Command / Answer ==========
    input  logic                           advance_i,
    input  neo_fp_decode_pkg::fp_command_t command_i,
    output neo_fp_math_pkg::fp_answer_t    answer_o
);

    import neo_fp_math_pkg::*;
    import neo_fp_decode_pkg::*;

    fp_command_t            command_q;
    fp_terms_t              product_q;
    fp_aligned_t            aligned_q;
    fp_sum_t                sum_q;
    fp_round_t              round_q;
    fp_answer_t             answer_q;
    logic [2*PRECISION-1:0] exact_product;
    assign exact_product = command_q.a.sig[PRECISION-1:0] * command_q.b.sig[PRECISION-1:0];
    assign answer_o      = answer_q;

    always_ff @(posedge clk_i)
        if(advance_i) begin
            command_q <= command_i;
            product_q <= multiply_terms(command_q, 106'(exact_product)); //s2
            aligned_q <= align_terms(product_q);
            sum_q     <= add_terms(aligned_q);
            round_q   <= normalize(sum_q);
            answer_q  <= round_pack(round_q);
        end

endmodule
