// =====================================================================
// File        : neo_vec_phase.sv
// Author      : Neo Tsai
// Description : Phase adapters for the public permute endpoint: neo_vec_phase_reduce
//               (wraps the int / fp group reductions for one source chunk) and
//               neo_vec_scalar_move (vmv.x.s / vfmv.f.s).
//               Public phase adapters: source chunk activity is local to operand[1].
//               Results stay private to the sequencer until its last phase/writeback
//               decision.
// Interface   : execute in, result out (same contract for both modules).
// Note        : 一個檔案兩個module
//               phase != 0 時operand[0]換成上一次的partial(operand[2])
// =====================================================================
// ========== neo_vec_phase_reduce ==========
module neo_vec_phase_reduce #(
    parameter bit FP = 0
) (
    // ========== Clock / Reset ==========
    input  logic                                     clk_i,
    input  logic                                     rst_ni,

    // ========== Init ==========
    output logic                                     init_done_o,

    // ========== Control / Flush ==========
    input  logic [3:0]                               ctrl_quiesce_req_i,
    output logic [3:0]                               ctrl_quiescent_o,
    input  neo_contract_types_pkg::neo_flush_t       ctrl_flush_i[0:3],
    input  logic [3:0]                               ctrl_flush_valid_i,
    output logic [3:0]                               ctrl_flush_ack_o,

    // ========== Execute / Result ==========
    input  logic                                     execute_valid_i,
    output logic                                     execute_ready_o,
    input  neo_contract_types_pkg::neo_vector_exec_t execute_bits_i,
    output logic                                     result_valid_o,
    input  logic                                     result_ready_i,
    output neo_contract_types_pkg::neo_result_t      result_bits_o
);
    import neo_contract_types_pkg::*;
    import neo_vector_math_pkg::*;

    int               width;
    int               per;          // elements in one register
    int               origin;       // first element of this source register
    int               remain;
    neo_vector_exec_t local_req;
    logic [255:0]     activity;

    // ========== Local Request ==========
    // one source register looks like a whole LMUL=1 reduce
    assign width  = 8 << int'(execute_bits_i.vtype[5:3]);
    assign per    = (width <= 64)? 256 >> width_shift(width) : 0;
    assign origin = int'(execute_bits_i.src_chunk) * per;

    always_comb begin
        if(int'(execute_bits_i.vl) <= origin)            remain = 0;
        else if(int'(execute_bits_i.vl) - origin < per) remain = int'(execute_bits_i.vl) - origin;
        else                                             remain = per;
    end

    // not the first phase : start from the last answer
    always_comb begin
        local_req              = execute_bits_i;
        local_req.vtype[2:0]   = 0;
        local_req.element_base = 0;
        local_req.vl           = 16'(remain);
        if(execute_bits_i.phase != 0) local_req.operand[0] = execute_bits_i.operand[2];
    end

    always_comb begin
        for (int i = 0; i < 256; i++) activity[i] = execute_bits_i.active_elements[i] && i < per;
    end

    // ========== Reduce (FP / INT) ==========
    if(FP) begin : g_fp
        neo_vec_reduce_fp u_reduce (
            .clk_i,
            .rst_ni,
            .init_done_o,
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o,
            .ctrl_flush_i,
            .ctrl_flush_valid_i,
            .ctrl_flush_ack_o,
            .execute_valid_i,
            .execute_ready_o,
            .execute_bits_i    (local_req),
            .source_group_i    ({1792'b0, execute_bits_i.operand[1]}),
            .active_elements_i (activity),
            .vstart_i          (execute_bits_i.vstart),
            .result_valid_o,
            .result_ready_i,
            .result_bits_o
        );
    end
    else begin : g_int
        neo_vec_reduce_int u_reduce (
            .clk_i,
            .rst_ni,
            .init_done_o,
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o,
            .ctrl_flush_i,
            .ctrl_flush_valid_i,
            .ctrl_flush_ack_o,
            .execute_valid_i,
            .execute_ready_o,
            .execute_bits_i    (local_req),
            .source_group_i    ({1792'b0, execute_bits_i.operand[1]}),
            .active_elements_i (activity),
            .vstart_i          (execute_bits_i.vstart),
            .result_valid_o,
            .result_ready_i,
            .result_bits_o
        );
    end

endmodule

// =====================================================================
// neo_vec_scalar_move: 3 stage, element 0 -> x / f
// =====================================================================
module neo_vec_scalar_move (
    // ========== Clock / Reset ==========
    input  logic                                     clk_i,
    input  logic                                     rst_ni,

    // ========== Init ==========
    output logic                                     init_done_o,

    // ========== Control / Flush ==========
    input  logic [3:0]                               ctrl_quiesce_req_i,
    output logic [3:0]                               ctrl_quiescent_o,
    input  neo_contract_types_pkg::neo_flush_t       ctrl_flush_i[0:3],
    input  logic [3:0]                               ctrl_flush_valid_i,
    output logic [3:0]                               ctrl_flush_ack_o,

    // ========== Execute / Result ==========
    input  logic                                     execute_valid_i,
    output logic                                     execute_ready_o,
    input  neo_contract_types_pkg::neo_vector_exec_t execute_bits_i,
    output logic                                     result_valid_o,
    input  logic                                     result_ready_i,
    output neo_contract_types_pkg::neo_result_t      result_bits_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_vector_math_pkg::*;
    import neo_fp_math_pkg::*;

    logic             advance;
    logic [2:0]       valid_q;
    logic [2:0]       cancel_q;
    neo_arch_id_t     id_q[0:2];
    neo_vector_exec_t req_q;
    logic [31:0]      insn;
    int               width;
    int               fmt;
    logic [63:0]      element;
    logic             bad;
    neo_result_t      answer;
    neo_result_t      answer_q;
    neo_result_t      out_q;
    logic [3:0]       busy;

    function automatic logic dead(input neo_arch_id_t id);
        return killed(id, ctrl_flush_i[id.hart], ctrl_flush_valid_i[id.hart]);
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack #(.N(4)) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (busy),
        .ack_o     (ctrl_flush_ack_o)
    );

    assign advance         = !valid_q[2] || result_ready_i;
    assign execute_ready_o = init_done_o && advance && !ctrl_quiesce_req_i[execute_bits_i.op.id.arch.hart];

    // ========== Pipe ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      valid_q <= 0;
        else if(advance) valid_q <= {valid_q[1:0], execute_valid_i && execute_ready_o};
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 3; s++) id_q[s] <= '0;
        else if(advance) begin
            id_q[0] <= execute_bits_i.op.id.arch;
            for (int s = 1; s < 3; s++) id_q[s] <= id_q[s-1];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) cancel_q <= 0;
        else if(advance) begin
            cancel_q[0] <= dead(execute_bits_i.op.id.arch);
            for (int s = 1; s < 3; s++) cancel_q[s] <= cancel_q[s-1] || dead(id_q[s-1]);
        end
    end

    // ========== Answer ==========
    // vmv.x.s / vfmv.f.s do not look at vl, vstart, lmul (vl = 0 also)
    assign insn    = req_q.op.insn;
    assign width   = 8 << int'(req_q.vtype[5:3]);
    assign fmt     = (width == 64)? 1 : (width == 16 ? 2 : 0);
    assign element = req_q.operand[1][63:0] & vmask(width);
    assign bad     = req_q.op.fu != NEO_FU_VEC || req_q.vtype[63] || req_q.vtype[5:3] > 3 || !insn[25] ||
        insn[31:26] != 16 || !(insn[14:12] inside {1, 2}) || insn[19:15] != 0 || (insn[14:12] == 1 && width == 8);

    always_comb begin
        answer             = '0;
        answer.id          = req_q.op.id;
        answer.dst         = req_q.op.dst;
        answer.last_part   = req_q.op.last_part;
        answer.data[63:0]  = (insn[14:12] == 1)? boxed(element, fmt) : 64'(vsigned(element, width));
        answer.status      = NEO_STATUS_OK;
        answer.byte_enable = 32'hff;
        if(bad) begin
            answer.status      = NEO_STATUS_FAULT;
            answer.fault.valid = 1;
            answer.fault.cause = 2;
            answer.fault.tval  = 64'(insn);
            answer.byte_enable = 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            req_q    <= '0;
            answer_q <= '0;
            out_q    <= '0;
        end
        else if(advance) begin
            req_q    <= execute_bits_i;
            answer_q <= answer;
            out_q    <= answer_q;
        end
    end

    assign result_valid_o = init_done_o && valid_q[2];

    always_comb begin
        result_bits_o = (result_valid_o)? out_q : '0;
        if(cancel_q[2]) begin
            result_bits_o.status      = NEO_STATUS_CANCELED;
            result_bits_o.fault       = '0;
            result_bits_o.byte_enable = 0;
        end
    end

    // ========== Quiesce / Flush ==========
    always_comb begin
        busy = 0;
        for (int s = 0; s < 3; s++) if(valid_q[s]) busy[id_q[s].hart] = 1;
        if(execute_valid_i) busy[execute_bits_i.op.id.arch.hart] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy;

endmodule
