// =====================================================================
// File        : neo_fp_vec_fma.sv
// Author      : Neo Tsai
// Description : Vector / scalar FP multiply-add unit: 16 FP lanes (neo_fp_lane) with
//               vfrec7 / vfrsqrt7 estimate lanes, 32 integer multiply lanes and the
//               fixed-point datapath behind one 6-stage pipe.
// Interface   : one vector / scalar op in, one result out after 6 stages.
// Note        : Also carries the heavy integer ops (neo_vector_int_lane x32)
//               and fixed-point ops (neo_vec_fixed_datapath).
//               b, l, offset, bit_index, w, e and the b_tmp counters are
//               function-level temps reused by the loops.
// =====================================================================
module neo_fp_vec_fma (
    // ========== Clock / Reset ==========
    input  logic                                     clk_i,
    input  logic                                     rst_ni,

    // ========== Control / Init ==========
    input  logic [3:0]                               ctrl_quiesce_req_i,
    output logic [3:0]                               ctrl_quiescent_o,
    output logic                                     init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t       ctrl_flush_i[0:3],
    input  logic [3:0]                               ctrl_flush_valid_i,
    output logic [3:0]                               ctrl_flush_ack_o,

    // ========== Execute / Result ==========
    input  logic                                     execute_valid_i,
    input  neo_contract_types_pkg::neo_vector_exec_t execute_bits_i,
    output logic                                     execute_ready_o,
    output logic                                     result_valid_o,
    output neo_contract_types_pkg::neo_result_t      result_bits_o,
    input  logic                                     result_ready_i
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_fp_math_pkg::*;
    import neo_fp_decode_pkg::*;
    import neo_vector_math_pkg::*;

    localparam int STAGES = 6; //跟fp_lane一樣

    // ========== Pipe ==========
    logic [STAGES-1:0] valid_q;
    neo_vector_exec_t  meta_q[0:STAGES-1];
    neo_result_t       base_q[0:STAGES-1];
    logic              arithmetic_q[0:STAGES-1];
    logic              cancel_q[0:STAGES-1];
    logic              advance;
    // ========== Decode ==========
    logic [31:0]       insn;
    logic [5:0]        funct6;
    logic [2:0]        vsew;
    logic              vector_mode;
    logic              arithmetic;
    logic              heavy_integer;       // integer multiply
    logic [6:0]        integer_width;
    int                heavy_dw;            // destination width
    logic              byte_cvt;            // convert to / from 8 bit integer
    int                in_fmt;
    int                in_width;
    logic [1:0]        estimate_fmt;
    logic              vtype_bad;
    logic              narrow_bad;
    logic              lane_bad;
    neo_result_t       incoming;
    // ========== Lanes ==========
    logic [63:0]       int_a[0:31];
    logic [63:0]       int_b[0:31];
    logic [63:0]       int_c[0:31];
    logic [63:0]       int_answer[0:31];
    fp_command_t       cmd[0:15];
    fp_answer_t        ans[0:15];
    fp_answer_t        lane_ans[0:15];
    fp_answer_t        estimate_ans[0:15];
    logic [63:0]       estimate_raw[0:15];
    logic [255:0]      fixed_data;
    logic [31:0]       fixed_sat;
    // ========== Last Stage ==========
    neo_vector_exec_t  last;
    logic [5:0]        last_funct6;
    logic              last_scalar;
    logic              last_estimate;
    logic              last_heavy;
    logic              last_compare;        // answer is a mask
    int                last_fmt;
    int                last_width;
    int                last_int_width;
    neo_result_t       fp_result;
    neo_result_t       int_result;
    // ========== Status ==========
    logic [3:0]        busy;
    logic [3:0]        blocked;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack #(.N(4)) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );

    // ========== Lanes ==========
    for (genvar l = 0; l < 16; l++) begin : g_lane
        neo_fp_lane #(
            .PRECISION (l % 4 == 0 ? 53 : (l % 2 == 0 ? 24 : 11))
        ) lane (
            .clk_i,
            .rst_ni,
            .advance_i (advance),
            .command_i (cmd[l]),
            .answer_o  (lane_ans[l])
        );

        neo_fp_estimate_lane est (
            .clk_i,
            .advance_i (advance),
            .raw_i     (estimate_raw[l]),
            .fmt_i     (estimate_fmt),
            .sqrt_i    (insn[19:15] == 4),
            .rm_i      (execute_bits_i.rounding),
            .answer_o  (estimate_ans[l])
        );

        assign ans[l] = (last_estimate)? estimate_ans[l] : lane_ans[l];
    end

    for (genvar l = 0; l < 32; l++) begin : g_integer_lane
        localparam int MW = (l % 8 == 0)? 64 : (l % 4 == 0 ? 32 : (l % 2 == 0 ? 16 : 8));
        neo_vector_int_lane #(
            .WIDTH (MW)
        ) lane (
            .clk_i,
            .advance_i   (advance),
            .a_i         (int_a[l]),
            .b_i         (int_b[l]),
            .c_i         (int_c[l]),
            .sew_i       (integer_width),
            .operation_i (funct6),
            .result_o    (int_answer[l])
        );
    end

    neo_vec_fixed_datapath u_fixed (
        .clk_i,
        .advance_i (advance),
        .execute_i (execute_bits_i),
        .vxrm_i    (execute_bits_i.vxrm),
        .data_o    (fixed_data),
        .sat_o     (fixed_sat)
    );

    // vmul / vmacc family
    function automatic logic is_multiply(input logic [31:0] i);
        return (i[14:12] inside {3'd2, 3'd6}) &&
            (i[31:26] inside {6'd36, 6'd37, 6'd38, 6'd39, 6'd41, 6'd43, 6'd45, 6'd47, 6'd56, 6'd58, 6'd59, 6'd60,
                              6'd61, 6'd62, 6'd63});
    endfunction

    // vfcvt narrow, 8 bit side
    function automatic logic is_byte_cvt(input logic [31:0] i, input logic [2:0] sew);
        return sew == 0 && i[31:26] == 18 && (i[19:15] inside {16, 17, 22, 23});
    endfunction

    // ========== Decode ==========
    assign advance         = !valid_q[STAGES-1] || result_ready_i;
    assign execute_ready_o = init_done_o && advance && !ctrl_quiesce_req_i[execute_bits_i.op.id.arch.hart];
    assign insn            = execute_bits_i.op.insn;
    assign funct6          = insn[31:26];
    assign vsew            = execute_bits_i.vtype[5:3];
    assign vector_mode     = execute_bits_i.op.fu != NEO_FU_FP;
    assign arithmetic      = !vector_mode || (insn[14:12] inside {3'd1, 3'd5});
    assign heavy_integer   = !arithmetic && is_multiply(insn);
    assign integer_width   = 7'(8 << int'(vsew));
    assign heavy_dw        = (funct6 >= 48)? 2 * integer_width : integer_width; //>= 48 是 widening
    assign byte_cvt        = arithmetic && execute_bits_i.op.fu == NEO_FU_VEC && is_byte_cvt(insn, vsew);

    always_comb begin
        estimate_fmt = 2'(fp_format(output_width(insn, execute_bits_i.vtype)));
        in_fmt       = (vector_mode)? fp_format(output_width(insn, execute_bits_i.vtype)) : int'(insn[26:25]);
        in_width     = width_bits(in_fmt);
    end

    // ========== Integer Operands ==========
    // only the lanes at a destination element start
    always_comb begin
        int idx;
        idx = 0;
        for (int l = 0; l < 32; l++) begin
            int_a[l] = 0;
            int_b[l] = 0;
            int_c[l] = 0;
            if(heavy_integer && integer_width <= 64 && ((l * 8) & (heavy_dw - 1)) == 0) begin
                idx = (int'(execute_bits_i.element_base) + ((l * 8) >> width_shift(heavy_dw))) &
                    ((256 >> width_shift(32'(integer_width))) - 1);
                int_a[l] = (insn[14:12] == 6 ? execute_bits_i.operand[0][63:0] :
                    vextract(execute_bits_i.operand[0], idx, 32'(integer_width))) & vmask(32'(integer_width));
                int_b[l] = vextract(execute_bits_i.operand[1], idx, 32'(integer_width)) & vmask(32'(integer_width));
                int_c[l] = 64'(execute_bits_i.operand[2] >> (l * 8)) & vmask(heavy_dw);
            end
        end
    end

    // ========== FP Command ==========
    always_comb begin
        logic [63:0] a;
        logic [63:0] b;
        logic [63:0] c;
        int          offset;
        int          element;
        int          index;
        int          wa;
        int          wb;
        logic        off;           // lane not used
        wa = source_width(insn, execute_bits_i.vtype, 0);
        wb = source_width(insn, execute_bits_i.vtype, 1);
        for (int l = 0; l < 16; l++) begin
            offset  = (byte_cvt)? ((execute_bits_i.phase[0] ? 16 : 0) + l) : l * 2;
            element = (byte_cvt)? offset : (l * 16) >> width_shift(in_width);
            a       = 64'(execute_bits_i.operand[0] >> (16 * l));
            b       = 64'(execute_bits_i.operand[1] >> (16 * l));
            c       = 64'(execute_bits_i.operand[2] >> (16 * l));
            index   = int'(execute_bits_i.element_base) + element;
            if(vector_mode && insn[14:12] == 5) a = execute_bits_i.operand[0][63:0];
            else if(vector_mode && wa <= 64)    a = vextract(execute_bits_i.operand[0], index, wa);
            if(vector_mode && wb <= 64)         b = vextract(execute_bits_i.operand[1], index, wb);
            estimate_raw[l] = b;
            cmd[l]          = decode_fp(insn, vector_mode, execute_bits_i.vtype, execute_bits_i.rounding, a, b, c);
            // vfmerge : mask 0 takes vs2
            if(vector_mode && funct6 == 23 && !insn[25] &&
               !execute_bits_i.operand[3][$unsigned(8'(int'(execute_bits_i.element_base)+((l*16)>>width_shift(in_width))))])
                cmd[l].answer.bits = b;
            if(!arithmetic)       off = 1;
            else if(!vector_mode) off = l != 0;
            else                  off = (!byte_cvt && ((l * 16) & (in_width - 1)) != 0) ||
                                        !execute_bits_i.active_bytes[offset[4:0]];
            if(off) begin
                cmd[l]        = '0;
                cmd[l].bypass = 1;
            end
        end
    end

    // ========== Base Result ==========
    always_comb begin
        lane_bad = 0;
        for (int l = 0; l < 16; l++) if(arithmetic && cmd[l].illegal) lane_bad = 1;
    end

    assign vtype_bad = execute_bits_i.op.fu == NEO_FU_VEC &&
        (execute_bits_i.vtype[63] || vsew > 3 || execute_bits_i.vtype[2:0] == 4 ||
         (heavy_integer && funct6 >= 48 && integer_width > 32));

    // narrowing : one source register per part, so it can not fill both halves
    always_comb begin
        int   outw;
        int   srcw;
        logic lower;
        logic upper;
        outw  = output_width(insn, execute_bits_i.vtype);
        srcw  = source_width(insn, execute_bits_i.vtype, 1);
        lower = 0;
        upper = 0;
        for (int b = 0; b < 32; b++)
            if(execute_bits_i.active_bytes[b]) begin
                if(b < 32 >> (width_shift(srcw) - width_shift(outw))) lower = 1;
                else                                                  upper = 1;
            end
        narrow_bad = arithmetic && execute_bits_i.op.fu == NEO_FU_VEC && funct6 == 18 && insn[19:15] >= 16 &&
            lower && upper;
    end

    // simple integer ops are done here, the pipe only carries them
    always_comb begin
        incoming                        = '0;
        incoming.id                     = execute_bits_i.op.id;
        incoming.dst                    = execute_bits_i.op.dst;
        incoming.status                 = NEO_STATUS_OK;
        incoming.last_part              = execute_bits_i.op.last_part;
        incoming.architectural_terminal = !vector_mode;
        if(!arithmetic && !heavy_integer && !is_fixed(execute_bits_i)) incoming = integer_chunk(execute_bits_i);
        if(lane_bad || vtype_bad || narrow_bad) begin
            incoming.status      = NEO_STATUS_FAULT;
            incoming.fault.valid = 1;
            incoming.fault.cause = 2;
            incoming.fault.tval  = 64'(insn);
        end
    end

    // ========== Pipe ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      valid_q <= 0;
        else if(advance) valid_q <= {valid_q[STAGES-2:0], execute_valid_i && execute_ready_o};
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < STAGES; s++) begin
                meta_q[s]       <= '0;
                base_q[s]       <= '0;
                arithmetic_q[s] <= 0;
            end
        else if(advance) begin
            meta_q[0]       <= execute_bits_i;
            base_q[0]       <= incoming;
            arithmetic_q[0] <= arithmetic;
            for (int s = 1; s < STAGES; s++) begin
                meta_q[s]       <= meta_q[s-1];
                base_q[s]       <= base_q[s-1];
                arithmetic_q[s] <= arithmetic_q[s-1];
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < STAGES; s++) cancel_q[s] <= 0;
        else if(advance) begin
            cancel_q[0] <= killed(execute_bits_i.op.id.arch, ctrl_flush_i[execute_bits_i.op.id.arch.hart],
                ctrl_flush_valid_i[execute_bits_i.op.id.arch.hart]);
            for (int s = 1; s < STAGES; s++)
                cancel_q[s] <= cancel_q[s-1] || killed(meta_q[s-1].op.id.arch, ctrl_flush_i[meta_q[s-1].op.id.arch.hart],
                    ctrl_flush_valid_i[meta_q[s-1].op.id.arch.hart]);
        end
    end

    // ========== Last Stage ==========
    assign last           = meta_q[STAGES-1];
    assign last_funct6    = last.op.insn[31:26];
    assign last_scalar    = last.op.fu == NEO_FU_FP;
    assign last_estimate  = last.op.fu == NEO_FU_VEC && last_funct6 == 19 && (last.op.insn[19:15] inside {4, 5});
    assign last_heavy     = !arithmetic_q[STAGES-1] && is_multiply(last.op.insn);
    assign last_compare   = last_funct6 inside {6'd24, 6'd25, 6'd27, 6'd28, 6'd29, 6'd31};
    assign last_int_width = (last_funct6 >= 48)? 2 * (8 << int'(last.vtype[5:3])) : 8 << int'(last.vtype[5:3]);

    always_comb begin
        last_fmt   = (last_scalar)? int'(last.op.insn[26:25]) : fp_format(output_width(last.op.insn, last.vtype));
        last_width = (!last_scalar && is_byte_cvt(last.op.insn, last.vtype[5:3]))? 8 : width_bits(last_fmt);
    end

    always_comb begin
        int offset;
        int bit_index;
        offset    = 0;
        bit_index = 0;
        fp_result = base_q[STAGES-1];
        if(last_scalar) begin
            fp_result.data        = 256'b0;
            fp_result.data[63:0]  = (last.op.dst.file == NEO_REGFILE_FPR)? boxed(ans[0].bits, last_fmt) : ans[0].bits;
            fp_result.byte_enable = 32'hff;
            fp_result.fflags      = ans[0].flags;
        end
        else begin
            fp_result.data = last.operand[2];
            for (int l = 0; l < 16; l++) begin
                offset    = (last_width == 8)? ((last.phase[0] ? 16 : 0) + l) : l * 2;
                bit_index = int'(last.element_base) + ((l * 16) >> width_shift(last_width));
                if(((l * 16) & (last_width - 1)) == 0 && last.active_bytes[offset[4:0]]) begin
                    fp_result.fflags |= ans[l].flags;
                    if(last_compare) begin
                        fp_result.data[bit_index[7:0]]                   = ans[l].bits[0];
                        fp_result.byte_enable[$unsigned(5'(bit_index/8))] = 1;
                    end
                    else
                        for (int b = 0; b < 8; b++)
                            if(b < last_width / 8 && last.active_bytes[$unsigned(5'(offset+b))]) begin
                                fp_result.data[(offset+b)*8+:8]              = ans[l].bits[b*8+:8];
                                fp_result.byte_enable[$unsigned(5'(offset+b))] = 1;
                            end
                end
            end
        end
    end

    // byte b belongs to the element starting at e
    always_comb begin
        int e;
        e               = 0;
        int_result      = base_q[STAGES-1];
        int_result.data = last.operand[2];
        for (int b = 0; b < 32; b++) begin
            e = b & ~(last_int_width / 8 - 1);
            if(last.active_bytes[b]) begin
                int_result.data[b*8+:8]   = int_answer[e[4:0]][(b-e)*8+:8];
                int_result.byte_enable[b] = 1;
            end
        end
    end

    assign result_valid_o = init_done_o && valid_q[STAGES-1];

    always_comb begin
        if(!valid_q[STAGES-1])          result_bits_o = '0;
        else if(is_fixed(last))         result_bits_o = fixed_chunk(last, fixed_data, fixed_sat);
        else if(arithmetic_q[STAGES-1]) result_bits_o = fp_result;
        else if(last_heavy)             result_bits_o = int_result;
        else                            result_bits_o = base_q[STAGES-1];
        if(valid_q[STAGES-1] && cancel_q[STAGES-1]) begin
            result_bits_o.status = NEO_STATUS_CANCELED;
            result_bits_o.fault  = '0;
        end
        if(result_bits_o.status != NEO_STATUS_OK) begin
            result_bits_o.byte_enable = 0;
            result_bits_o.fflags      = 0;
            result_bits_o.vxsat       = 0;
        end
    end

    // ========== Quiesce / Flush ==========
    always_comb begin
        busy = '0;
        for (int s = 0; s < STAGES; s++) if(valid_q[s]) busy[meta_q[s].op.id.arch.hart] = 1;
        if(execute_valid_i && execute_ready_o) busy[execute_bits_i.op.id.arch.hart] = 1;
    end

    always_comb begin
        blocked = '0;
        for (int s = 0; s < STAGES; s++)
            if(valid_q[s] && ctrl_flush_valid_i[meta_q[s].op.id.arch.hart]) blocked[meta_q[s].op.id.arch.hart] = 1;
        if(execute_valid_i) blocked[execute_bits_i.op.id.arch.hart] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy;
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_fp_vec_fma_checks.svh"
`endif
`endif

endmodule
