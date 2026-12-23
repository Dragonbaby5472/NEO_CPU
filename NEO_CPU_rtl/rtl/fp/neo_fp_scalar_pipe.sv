// =====================================================================
// File        : neo_fp_scalar_pipe.sv
// Author      : Neo Tsai
// Description : Scalar FP execution pipe with a fixed latency and no stall, for the
//               scheduler's wake-ahead and bypass. The arithmetic is the same chain of
//               neo_fp_math/decode functions as neo_fp_lane (bit-identical results);
//               only the register boundaries differ. Latency is counted from the issue
//               (select) cycle c to the first cycle a dependent may issue: the operand
//               register s0 is written at the end of c, the final stage's result is
//               formed combinationally in cycle c+LAT (bypass0, the late bypass into a
//               dependent's operand register) and held in the result register during
//               c+LAT+1 (bypass1, also the value the scheduler captures and the FPR
//               write uses).
//               KIND 0  FMA   fmadd/fmsub/fnmadd/fnmsub/fmul   LAT 4: s0 operands | s1
//               decode | s2 multiply, terms | s3 align, add | normalize, round KIND 1
//               FADD  fadd/fsub, fcvt fp<->fp, fround, fcvt from integer  LAT 3: s0
//               operands | s1 decode, terms, align | s2 add | normalize, round KIND 2
//               MISC  sign injection, min/max, compare, classify, moves, fcvt to
//               integer, fli  LAT 2: s0 operands | s1 decode answer | format
//               wake_o names the destination one cycle before bypass0 (the op is in
//               stage LAT-2). The unit never stalls: the cluster issues only when a
//               completion slot is reserved for the result.
// Interface   : issue op and operands in, early wake / wake / bypass0 / result out,
//               busy and inflight count.
// Note        : KIND 0 FMA (LAT 4), 1 FADD (LAT FADD_LAT), 2 MISC (LAT 2).
//               Never stalls: the cluster issues only with a reserved
//               completion slot.
//               The issue_late_i / issue_late_u_i / late_data_i defaults
//               exist only outside SYNTHESIS.
// =====================================================================
module neo_fp_scalar_pipe #(
    parameter int KIND     = 0,
    // FADD_LAT (2026-12-07): 2 merges the FADD decode/align stage with the add stage (s1: decode, terms, align, add |
    // normalize, round), so a dependent FADD issues two cycles after its producer; 3 is the original split
    parameter int FADD_LAT = 2,
    // LATE_ADD (2026-12-11, FMA only): late accumulator forwarding as in Arm's FP pipes. A fused multiply-add whose addend
    // comes from an FMA pipe may issue one cycle before that producer's normal wake (issue_late_i): it then takes the
    // addend in its multiply stage s1 from the producer's result register (late_data_i[issue_late_u_i], valid in exactly
    // that cycle), unpacked beside the multiplier instead of in s0. wake_early_* names the destination one cycle before
    // wake_*. FMA -> FMA through the addend: 3 cycles instead of 4.
    parameter bit LATE_ADD = 0
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,

    // ========== Issue ==========
    input  logic                                         issue_valid_i,
    input  neo_contract_types_pkg::neo_uop_t             issue_op_i,
    input  logic [63:0]                                  issue_operand_i[0:2],
    input  logic                                         issue_late_i
`ifndef SYNTHESIS
        = 1'b0
`endif
    ,
    input  logic                                  issue_late_u_i
`ifndef SYNTHESIS
        = 1'b0
`endif
    ,
    input  logic [63:0]                           late_data_i[0:1]
`ifndef SYNTHESIS
        = '{default: '0}
`endif
    ,

    // ========== Wake / Bypass ==========
    output logic                                         wake_early_valid_o,
    output neo_contract_types_pkg::neo_phys_ref_t        wake_early_dst_o,

    output logic                                         wake_valid_o,
    output neo_contract_types_pkg::neo_phys_ref_t        wake_dst_o,
    output logic                                         bypass0_valid_o,
    output neo_contract_types_pkg::neo_phys_ref_t        bypass0_dst_o,
    output logic [63:0]                                  bypass0_data_o,

    // ========== Result / Busy ==========
    output logic                                         result_valid_o,
    output neo_contract_types_pkg::neo_result_t          result_bits_o,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] busy_o,
    output logic [2:0]                                   inflight_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_fp_math_pkg::*;
    import neo_fp_decode_pkg::*;

    localparam int LAT = (KIND == 0)? 4 : (KIND == 1 ? FADD_LAT : 2); //4 / FADD_LAT / 2

    // ========== Stage Control ==========
    logic         v_q[0:LAT-1];
    logic         k_q[0:LAT-1];         // killed, only canceled at the output
    neo_uop_t     op_q[0:LAT-1];
    logic         illegal_q[0:LAT-1];
    logic         late_q[0:LAT-1];
    logic         lu_q[0:LAT-1];
    // ========== Datapath ==========
    logic [63:0]  opd_q[0:2];
    fp_command_t  cmd_now;
    fp_command_t  cmd_q;                // FMA s1
    fp_command_t  cmd_s1;               // FMA s1, with the late addend
    logic [63:0]  late_c;
    fp_terms_t    terms_q;              // FMA s2
    fp_aligned_t  align_q;              // FADD s1
    fp_sum_t      sum_q;                // FMA s3, FADD s2
    fp_answer_t   misc_q;               // MISC s1
    // ========== Result ==========
    neo_uop_t     last_op;
    logic         last_fpr;             // writes an FPR
    fp_answer_t   ans_now;
    neo_result_t  res_now;
    logic         res_v_q;
    neo_result_t  res_q;

    function automatic logic dead(input neo_uop_t op);
        return killed(op.id.arch, ctrl_flush_i[op.id.arch.hart], ctrl_flush_valid_i[op.id.arch.hart]);
    endfunction

    // ========== Stage Control ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < LAT; s++) v_q[s] <= 0;
        else begin
            v_q[0] <= issue_valid_i;
            for (int s = 1; s < LAT; s++) v_q[s] <= v_q[s-1];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < LAT; s++) op_q[s] <= '0;
        else begin
            if(issue_valid_i) op_q[0] <= issue_op_i;
            for (int s = 1; s < LAT; s++) if(v_q[s-1]) op_q[s] <= op_q[s-1];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < LAT; s++) k_q[s] <= 0;
        else begin
            k_q[0] <= issue_valid_i && dead(issue_op_i);
            for (int s = 1; s < LAT; s++) k_q[s] <= v_q[s-1] && (k_q[s-1] || dead(op_q[s-1]));
        end
    end

    // known after decode, so stage 0 is always 0
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < LAT; s++) illegal_q[s] <= 0;
        else begin
            illegal_q[0] <= 0;
            for (int s = 1; s < LAT; s++) illegal_q[s] <= (s == 1)? cmd_now.illegal : illegal_q[s-1];
        end
    end

    // late addend : comes at s1, lu_q = which FMA pipe
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < LAT; s++) late_q[s] <= 0;
        else begin
            late_q[0] <= LATE_ADD && issue_valid_i && issue_late_i;
            for (int s = 1; s < LAT; s++) late_q[s] <= v_q[s-1] && late_q[s-1];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < LAT; s++) lu_q[s] <= 0;
        else begin
            lu_q[0] <= issue_late_u_i;
            for (int s = 1; s < LAT; s++) lu_q[s] <= lu_q[s-1];
        end
    end

    // ========== s0 Operand / Decode ==========
    always_ff @(posedge clk_i) begin
        if(issue_valid_i) for (int i = 0; i < 3; i++) opd_q[i] <= issue_operand_i[i];
    end

    always_comb begin
        cmd_now = decode_fp(op_q[0].insn, 1'b0, 64'b0, op_q[0].insn[14:12], opd_q[0], opd_q[1], opd_q[2]);
    end

    // ========== Datapath ==========
    // register沒有reset
    // FMA  : cmd -> multiply -> align + add
    // FADD : LAT 2 = all in one stage, LAT 3 = align -> add
    // MISC : decoder has the answer already
    always_comb begin
        late_c = unbox(late_data_i[lu_q[1]], int'(cmd_q.fmt), 1'b1);
        cmd_s1 = cmd_q;
        if(KIND == 0 && LATE_ADD && late_q[1]) begin
            cmd_s1.raw_c = late_c;
            cmd_s1.c     = unpack(late_c, int'(cmd_q.fmt));
        end
    end

    always_ff @(posedge clk_i) begin
        if(KIND == 0 && v_q[0]) cmd_q <= cmd_now;
    end

    always_ff @(posedge clk_i) begin
        if(KIND == 0 && v_q[1]) terms_q <= multiply_terms(cmd_s1, 106'(cmd_q.a.sig * cmd_q.b.sig));
    end

    always_ff @(posedge clk_i) begin
        if(KIND == 1 && LAT != 2 && v_q[0]) align_q <= align_terms(multiply_terms(cmd_now, 106'b0));
    end

    if(KIND == 0) begin : g_sum_fma
        always_ff @(posedge clk_i) if(v_q[2]) sum_q <= add_terms(align_terms(terms_q));
    end
    else if(KIND == 1 && LAT == 2) begin : g_sum_fadd2
        always_ff @(posedge clk_i) if(v_q[0]) sum_q <= add_terms(align_terms(multiply_terms(cmd_now, 106'b0)));
    end
    else if(KIND == 1) begin : g_sum_fadd3
        always_ff @(posedge clk_i) if(v_q[1]) sum_q <= add_terms(align_q);
    end

    always_ff @(posedge clk_i) begin
        if(KIND == 2 && v_q[0]) misc_q <= cmd_now.answer;
    end

    // ========== Last Stage ==========
    assign last_op  = op_q[LAT-1];
    assign last_fpr = last_op.dst.valid && last_op.dst.file == NEO_REGFILE_FPR;

    always_comb begin
        if(KIND == 2) ans_now = misc_q;
        else          ans_now = round_pack(normalize(sum_q));
    end

    always_comb begin
        res_now                        = '0;
        res_now.id                     = last_op.id;
        res_now.dst                    = last_op.dst;
        res_now.last_part              = last_op.last_part;
        res_now.architectural_terminal = 1;
        res_now.data[63:0]             = (last_op.dst.file == NEO_REGFILE_FPR)?
            boxed(ans_now.bits, int'(last_op.insn[26:25])) : ans_now.bits;
        if(k_q[LAT-1] || dead(last_op)) res_now.status = NEO_STATUS_CANCELED;
        else if(illegal_q[LAT-1]) begin
            res_now.status      = NEO_STATUS_FAULT;
            res_now.fault.valid = 1;
            res_now.fault.cause = 2;
            res_now.fault.tval  = 64'(last_op.insn);
        end
        else begin
            res_now.status      = NEO_STATUS_OK;
            res_now.byte_enable = 32'hff;
            res_now.fflags      = ans_now.flags;
        end
    end

    // ========== Wake / Bypass ==========
    assign wake_valid_o = v_q[LAT-2] && !k_q[LAT-2] && op_q[LAT-2].dst.valid && op_q[LAT-2].dst.file == NEO_REGFILE_FPR;
    assign wake_dst_o   = op_q[LAT-2].dst;

    // one cycle before wake, only for a late addend
    if(KIND == 0 && LATE_ADD) begin : g_early
        assign wake_early_valid_o = v_q[LAT-3] && !k_q[LAT-3] && op_q[LAT-3].dst.valid &&
            op_q[LAT-3].dst.file == NEO_REGFILE_FPR;
        assign wake_early_dst_o   = op_q[LAT-3].dst;
    end
    else begin : g_no_early
        assign wake_early_valid_o = 0;
        assign wake_early_dst_o   = '0;
    end

    assign bypass0_valid_o = v_q[LAT-1] && res_now.status == NEO_STATUS_OK && last_fpr;
    assign bypass0_dst_o   = last_op.dst;
    assign bypass0_data_o  = res_now.data[63:0];

    // ========== Result ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) res_v_q <= 0;
        else        res_v_q <= v_q[LAT-1];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)         res_q <= '0;
        else if(v_q[LAT-1]) res_q <= res_now;
    end

    assign result_valid_o = res_v_q;
    assign result_bits_o  = res_q;

    always_comb begin
        busy_o = '0;
        for (int s = 0; s < LAT; s++) if(v_q[s]) busy_o[op_q[s].id.arch.hart] = 1;
        if(res_v_q) busy_o[res_q.id.arch.hart] = 1;
    end

    always_comb begin
        inflight_o = '0;
        for (int s = 0; s < LAT; s++) if(v_q[s]) inflight_o++;
        if(res_v_q) inflight_o++;
    end
`ifndef SYNTHESIS
    initial assert (KIND >= 0 && KIND <= 2);
    // a late addend only on a fused multiply-add (operation 3)
    always @(posedge clk_i) if(rst_ni && KIND == 0 && LATE_ADD && late_q[0] && !cmd_now.illegal) assert (cmd_now.operation == 3)
        else $fatal(1, "late addend on a non-fused FMA-pipe operation: %h", op_q[0].insn);
    // the MISC pipe only carries operations whose answer the decoder forms directly
    if(KIND == 2) begin : g_misc_check
        always @(posedge clk_i) if(rst_ni && v_q[0] && !cmd_now.illegal) assert (cmd_now.bypass)
            else $fatal(1, "MISC pipe received an arithmetic FP operation: %h", op_q[0].insn);
    end
`endif

endmodule
