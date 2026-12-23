// =====================================================================
// File        : neo_vec_reduce_int.sv
// Author      : Neo Tsai
// Description : Whole-group integer reductions, balanced and registered at every tree
//               level. Widening is performed before the first add. Packed intermediate
//               storage shrinks with tree depth; it is not a 256 x 64-bit register
//               array at every stage.
// Interface   : execute in + source group (2048b) + active elements + vstart, result
//               out.
// Note        : 10 stage: 0 input, 1~8 tree, 9 out
//               widening (vwredsum[u]) 在 level 1 先 sign extend
// =====================================================================
module neo_vec_reduce_int (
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

    // ========== Execute / Group In ==========
    input  logic                                     execute_valid_i,
    output logic                                     execute_ready_o,
    input  neo_contract_types_pkg::neo_vector_exec_t execute_bits_i,
    input  logic [2047:0]                            source_group_i,
    input  logic [255:0]                             active_elements_i,
    input  logic [15:0]                              vstart_i,
    // ========== Result ==========
    output logic                                     result_valid_o,
    input  logic                                     result_ready_i,
    output neo_contract_types_pkg::neo_result_t      result_bits_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_vector_math_pkg::*;

    // ========== Pipe ==========
    neo_vector_exec_t meta_q[0:8];
    logic [9:0]       valid_q;
    logic [9:0]       cancel_q;
    logic [9:0]       bad_q;
    logic             advance;
    // ========== Check ==========
    logic [5:0]       funct6;
    logic [2:0]       funct3;
    logic [2:0]       lmul;
    int               width;
    int               vlmax;
    logic             op_ok;
    logic             bad;
    // ========== Last Stage ==========
    neo_vector_exec_t last;
    int               last_width;
    logic [63:0]      total;
    neo_result_t      reply;
    neo_result_t      reply_q;
    neo_arch_id_t     out_id_q;
    // ========== Status ==========
    logic [3:0]       busy;
    logic [3:0]       blocked;

    // ========== Helpers ==========
    function automatic logic [63:0] combine(input logic [63:0] a, b, input int op, w);
        case (op)
            0, 48, 49: return (a + b) & vmask(w);
            1: return a & b;
            2: return a | b;
            3: return a ^ b;
            4: return (a < b)? a : b;
            5: return (vsigned(a, w) < vsigned(b, w))? a : b;
            6: return (a > b)? a : b;
            7: return (vsigned(a, w) > vsigned(b, w))? a : b;
            default: return 0;
        endcase
    endfunction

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
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );

    assign advance         = !valid_q[9] || result_ready_i;
    assign execute_ready_o = init_done_o && advance && !ctrl_quiesce_req_i[execute_bits_i.op.id.arch.hart];

    // ========== Check ==========
    assign funct6 = execute_bits_i.op.insn[31:26];
    assign funct3 = execute_bits_i.op.insn[14:12];
    assign lmul   = execute_bits_i.vtype[2:0];
    assign width  = 8 << int'(execute_bits_i.vtype[5:3]);

    always_comb begin
        if(width > 64)    vlmax = 0;
        else if(lmul < 4) vlmax = (256 >> width_shift(width)) << int'(lmul);
        else              vlmax = (256 >> width_shift(width)) >> (8 - int'(lmul));
    end

    // 0~7 normal, 48 49 widening
    assign op_ok = (funct3 == 2 && funct6 <= 7) || (funct3 == 0 && (funct6 == 48 || funct6 == 49) && width <= 32);
    assign bad   = execute_bits_i.op.fu != NEO_FU_VEC || execute_bits_i.vtype[63] || width > 64 || lmul == 4 ||
        vlmax == 0 || vstart_i != 0 || int'(execute_bits_i.vl) > vlmax || !op_ok;

    // ========== Pipe ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      valid_q <= 0;
        else if(advance) valid_q <= {valid_q[8:0], execute_valid_i && execute_ready_o};
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 9; s++) meta_q[s] <= '0;
        else if(advance) begin
            meta_q[0] <= execute_bits_i;
            for (int s = 1; s < 9; s++) meta_q[s] <= meta_q[s-1];
        end
    end

    // bit 9沒用
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      bad_q <= 0;
        else if(advance) bad_q[8:0] <= {bad_q[7:0], bad};
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) cancel_q <= 0;
        else if(advance) begin
            cancel_q[0] <= dead(execute_bits_i.op.id.arch);
            for (int s = 1; s < 9; s++) cancel_q[s] <= cancel_q[s-1] || dead(meta_q[s-1].op.id.arch);
        end
    end

    // ========== Reduction Tree ==========
    // every stage : 2 nodes -> 1 node. Inactive node has no value
    for (genvar s = 0; s <= 8; s++) begin : g_tree
        localparam int NODES = 256 >> s;
        localparam int BITS  = (s <= 1)? 2048 : ((2048 >> (s - 1)) > 64 ? (2048 >> (s - 1)) : 64); //越後面越窄
        logic [BITS-1:0]  data_q;
        logic [NODES-1:0] present_q;
        if(s == 0) begin : g_input
            always_ff @(posedge clk_i) begin
                if(advance) data_q <= source_group_i;
            end

            always_ff @(posedge clk_i) begin
                if(advance)
                    for (int i = 0; i < 256; i++)
                        present_q[i] <= active_elements_i[i] && i < int'(execute_bits_i.vl);
            end
        end
        else begin : g_node
            int   op;
            int   sw;       // source width
            int   dw;       // after widening
            int   iw;       // width of this stage input
            logic wide;
            assign op   = int'(meta_q[s-1].op.insn[31:26]);
            assign sw   = 8 << int'(meta_q[s-1].vtype[5:3]);
            assign wide = meta_q[s-1].op.insn[14:12] == 0;
            assign dw   = (wide)? sw * 2 : sw;
            assign iw   = (s == 1)? sw : dw;

            always_ff @(posedge clk_i) begin
                if(advance)
                    for (int i = 0; i < NODES; i++)
                        present_q[i] <= g_tree[s-1].present_q[2*i] || g_tree[s-1].present_q[2*i+1];
            end

            always_ff @(posedge clk_i) begin
                if(advance) begin
                    logic [BITS-1:0] next_data;
                    logic [63:0]     a;
                    logic [63:0]     b;
                    logic [63:0]     y;
                    next_data = 0;
                    for (int i = 0; i < NODES; i++) begin
                        a = 64'(g_tree[s-1].data_q >> ((2 * i) << width_shift(iw))) & vmask(iw);
                        b = 64'(g_tree[s-1].data_q >> ((2 * i + 1) << width_shift(iw))) & vmask(iw);
                        //signed widen
                        if(s == 1 && wide && op == 49) begin
                            a = 64'(vsigned(a, sw)) & vmask(dw);
                            b = 64'(vsigned(b, sw)) & vmask(dw);
                        end
                        if(g_tree[s-1].present_q[2*i] && g_tree[s-1].present_q[2*i+1]) y = combine(a, b, op, dw);
                        else y = (g_tree[s-1].present_q[2*i])? a : b;
                        if((i << width_shift(dw)) < BITS) next_data |= BITS'(y) << (i << width_shift(dw));
                    end
                    data_q <= next_data;
                end
            end
        end
    end

    // ========== Last Stage ==========
    assign last       = meta_q[8];
    assign last_width = (8 << int'(last.vtype[5:3])) * (last.op.insn[14:12] == 0 ? 2 : 1);

    //跟vs1[0]再合一次
    always_comb begin
        total = last.operand[0][63:0] & vmask(last_width);
        if(g_tree[8].present_q[0]) total = combine(total, g_tree[8].data_q, int'(last.op.insn[31:26]), last_width);
    end

    always_comb begin
        reply           = '0;
        reply.id        = last.op.id;
        reply.dst       = last.op.dst;
        reply.last_part = last.op.last_part;
        reply.data      = last.operand[2];
        reply.status    = NEO_STATUS_OK;
        for (int b = 0; b < 8; b++)
            if(last.vl != 0 && b < last_width / 8) begin
                reply.data[b*8+:8]   = total[b*8+:8];
                reply.byte_enable[b] = 1;
            end
        if(cancel_q[8] || dead(last.op.id.arch)) begin
            reply.status      = NEO_STATUS_CANCELED;
            reply.byte_enable = 0;
        end
        else if(bad_q[8]) begin
            reply.status      = NEO_STATUS_FAULT;
            reply.fault.valid = 1;
            reply.fault.cause = 2;
            reply.fault.tval  = 64'(last.op.insn);
            reply.byte_enable = 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            reply_q  <= '0;
            out_id_q <= '0;
        end
        else if(advance) begin
            reply_q  <= reply;
            out_id_q <= last.op.id.arch;
        end
    end

    assign result_valid_o = init_done_o && valid_q[9];
    assign result_bits_o  = (result_valid_o)? reply_q : '0;

    // ========== Quiesce / Flush ==========
    always_comb begin
        busy = 0;
        for (int s = 0; s < 9; s++) if(valid_q[s]) busy[meta_q[s].op.id.arch.hart] = 1;
        if(valid_q[9])                         busy[out_id_q.hart] = 1;
        if(execute_valid_i && execute_ready_o) busy[execute_bits_i.op.id.arch.hart] = 1;
    end

    always_comb begin
        blocked = 0;
        for (int s = 0; s < 9; s++)
            if(valid_q[s] && ctrl_flush_valid_i[meta_q[s].op.id.arch.hart]) blocked[meta_q[s].op.id.arch.hart] = 1;
        if(valid_q[9] && ctrl_flush_valid_i[out_id_q.hart]) blocked[out_id_q.hart] = 1;
        if(execute_valid_i)                                 blocked[execute_bits_i.op.id.arch.hart] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy;
`ifndef SYNTHESIS
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        result_valid_o && !result_ready_i |=> result_valid_o && $stable(result_bits_o));
`endif

endmodule
