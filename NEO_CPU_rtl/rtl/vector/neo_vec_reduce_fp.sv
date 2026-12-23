// =====================================================================
// File        : neo_vec_reduce_fp.sv
// Author      : Neo Tsai
// Description : Eight independently tracked reduction contexts, a 16-lane registered
//               add/min forest, and tagged return bookkeeping. Ordered sums obey
//               element order; unordered sums use a deterministic adjacent-pair tree.
//               No multi-add rounding.
// Interface   : execute in + source group (2048b) + active elements + vstart, result
//               out.
// Note        : ordered (fc 3, 51) 一個一個加, 其他走tree
//               tag的final_add有寫沒人讀
// =====================================================================
module neo_vec_reduce_fp (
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
    import neo_fp_math_pkg::*;
    import neo_fp_decode_pkg::*;
    import neo_vector_math_pkg::*;

    localparam int BANKS = 8, LANES = 16;

    typedef enum logic [3:0] {
        FREE,
        PREP,
        TREE,
        WAIT_TREE,
        ORDERED,
        WAIT_ORDER,
        FINAL,
        WAIT_FINAL,
        CANCEL,
        READY
    } state_t; //per context

    typedef struct packed {
        logic       valid;
        logic       present;
        logic       ordered;
        logic       final_add;
        logic [2:0] bank;
        logic [7:0] node;
    } tag_t;

    // ========== Contexts ==========
    state_t           state_q[0:BANKS-1];
    neo_vector_exec_t req_q[0:BANKS-1];
    neo_result_t      reply_q[0:BANKS-1];
    logic [2047:0]    source_q[0:BANKS-1];
    logic [255:0]     present_q[0:BANKS-1];
    logic [8:0]       count_q[0:BANKS-1];       // nodes in this level
    logic [8:0]       cursor_q[0:BANKS-1];
    logic [8:0]       pending_q[0:BANKS-1];     // adds in the lanes
    logic [6:0]       sw_q[0:BANKS-1];
    logic [6:0]       dw_q[0:BANKS-1];
    logic [63:0]      accumulator_q[0:BANKS-1]; //ordered用
    logic             first_q[0:BANKS-1];       // first level reads the source
    logic [4:0]       flags_q[0:BANKS-1];
    // 16 node banks x 4 rows for every context, bank = node % 16 = the lane that makes it
    logic [63:0]      tree_q[0:BANKS-1][0:LANES-1][0:3];
    logic             tree_present_q[0:BANKS-1][0:LANES-1][0:3];
    // ========== Context Events ==========
    logic [BANKS-1:0] dead;                     // flushed
    logic [BANKS-1:0] offered;                  // on the output now
    logic [BANKS-1:0] kill;
    logic [BANKS-1:0] start;
    logic [BANKS-1:0] work_on;                  // this one issues now
    logic [BANKS-1:0] empty_done;
    logic [BANKS-1:0] level_done;
    logic [BANKS-1:0] order_done;
    logic [BANKS-1:0] final_done;
    logic [BANKS-1:0] canceled;
    int               return_count[0:BANKS-1];
    logic [4:0]       return_flags[0:BANKS-1];
    // ========== Pick ==========
    int               alloc;
    int               chosen;
    int               work;
    logic [2:0]       alloc_rr_q;
    logic [2:0]       work_rr_q;
    logic [2:0]       offer_rr_q;
    logic [2:0]       offer_bank_q;
    logic             offer_q;
    logic             offer_go;
    // ========== Issue ==========
    logic [2:0]       wk;
    state_t           wk_state;
    int               wk_sf;                    // source format
    int               wk_df;
    int               order_index;              // next active element, -1 = none
    int               next_cursor;
    int               launched;
    fp_command_t      command[0:LANES-1];
    fp_answer_t       answer[0:LANES-1];
    tag_t             newtag[0:LANES-1];
    tag_t             tags_q[0:5][0:LANES-1];   //6 stage lane latency
    // ========== Accept ==========
    logic             take;
    logic [5:0]       funct6;
    logic [2:0]       lmul;
    int               in_sw;
    int               in_dw;
    int               vlmax;
    logic             bad;
    neo_result_t      first_reply;
    // ========== Status ==========
    logic [3:0]       busy;
    logic [3:0]       blocked;

    // ========== Helpers ==========
    function automatic logic [63:0] source_element(input logic [2047:0] data, input int index, w);
        case (w)
            16: return {48'b0, data[(index&127)*16+:16]};
            32: return {32'b0, data[(index&63)*32+:32]};
            64: return data[(index&31)*64+:64];
            default: return 0;
        endcase
    endfunction

    function automatic fp_command_t add_command(input logic [63:0] a, b, input int af, bf, df,
                                                input logic [2:0] rm, input int fc, input logic pa,
                                                pb);
        fp_command_t c;
        fp_number_t  n;
        c       = '0;
        c.fmt   = 2'(df);
        c.rm    = rm;
        c.a     = unpack(a, af);
        c.b     = unpack(b, bf);
        c.raw_a = a;
        c.raw_b = b;
        //兩個都在才真的加,只有一個就bypass
        if(pa && pb) begin
            if(fc == 5 || fc == 7)
                c = decode_fp(32'h28000053 | (32'(df) << 25) | (fc == 7 ? 32'h1000 : 0),
                    1'(0), 64'(0), rm, boxed(a, df), boxed(b, df), 64'(0));
            else begin
                c.operation = 0;
                c.bypass    = 0;
            end
        end
        else if(pa || pb) begin
            n             = (pa)? c.a : c.b;
            c.a           = n;
            c.raw_a       = (pa)? a : b;
            c.bypass      = 1;
            c.answer.bits = c.raw_a;
            if((pa ? af : bf) != df) begin
                if(n.nan) begin
                    c.answer.bits     = canonical(df);
                    c.answer.flags[4] = n.snan;
                end
                else if(n.inf) c.answer.bits = infinity(df, n.sign);
                else begin
                    c.bypass    = 0;
                    c.operation = 4;
                end
            end
        end
        else begin
            c.bypass = 1;
            c.answer = '0;
        end
        return c;
    endfunction

    // low element is new, other bits stay
    function automatic logic [63:0] insert(input logic [63:0] old, value, input logic [6:0] w);
        return (old & ~mask64(32'(w))) | (value & mask64(32'(w)));
    endfunction

    function automatic logic [31:0] low_bytes(input logic [6:0] w);
        return 32'((64'd1 << (int'(w) / 8)) - 1);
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

    // ========== Accept ==========
    always_comb begin
        int k;
        k     = 0;
        alloc = -1;
        for (int i = BANKS - 1; i >= 0; i--) begin
            k = (int'(alloc_rr_q) + i) % BANKS;
            if(state_q[k[2:0]] == FREE) alloc = k;
        end
    end

    assign execute_ready_o = init_done_o && alloc >= 0 && !ctrl_quiesce_req_i[execute_bits_i.op.id.arch.hart];
    assign take            = execute_valid_i && execute_ready_o;
    assign funct6          = execute_bits_i.op.insn[31:26];
    assign lmul            = execute_bits_i.vtype[2:0];
    assign in_sw           = 8 << int'(execute_bits_i.vtype[5:3]);
    assign in_dw           = (funct6 >= 48)? in_sw * 2 : in_sw;

    always_comb begin
        if(in_sw > 64)    vlmax = 0;
        else if(lmul < 4) vlmax = (256 >> width_shift(in_sw)) << int'(lmul);
        else              vlmax = (256 >> width_shift(in_sw)) >> (8 - int'(lmul));
    end

    assign bad = execute_bits_i.op.fu != NEO_FU_VEC || execute_bits_i.op.insn[14:12] != 1 ||
        !(funct6 inside {1, 3, 5, 7, 49, 51}) || execute_bits_i.vtype[63] || !(in_sw inside {16, 32, 64}) ||
        in_dw > 64 || lmul == 4 || vlmax == 0 || int'(execute_bits_i.vl) > vlmax || vstart_i != 0 ||
        execute_bits_i.rounding > 4;

    always_comb begin
        first_reply           = '0;
        first_reply.id        = execute_bits_i.op.id;
        first_reply.dst       = execute_bits_i.op.dst;
        first_reply.last_part = execute_bits_i.op.last_part;
        first_reply.data      = execute_bits_i.operand[2];
        first_reply.status    = NEO_STATUS_OK;
        if(bad) begin
            first_reply.status      = NEO_STATUS_FAULT;
            first_reply.fault.valid = 1;
            first_reply.fault.cause = 2;
            first_reply.fault.tval  = 64'(execute_bits_i.op.insn);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   alloc_rr_q <= 0;
        else if(take) alloc_rr_q <= 3'(alloc + 1);
    end

    // ========== Context Events ==========
    always_comb begin
        for (int k = 0; k < BANKS; k++) begin
            dead[k]    = killed(req_q[k].op.id.arch, ctrl_flush_i[req_q[k].op.id.arch.hart],
                ctrl_flush_valid_i[req_q[k].op.id.arch.hart]);
            offered[k] = offer_q && offer_bank_q == 3'(k);
            kill[k]    = state_q[k] != FREE && !offered[k] && dead[k];
            start[k]   = take && alloc[2:0] == 3'(k);
            work_on[k] = work == k && !kill[k];
        end
    end

    always_comb begin
        for (int k = 0; k < BANKS; k++) begin
            empty_done[k] = state_q[k] == PREP && !kill[k] && (present_q[k] == 0 || req_q[k].vl == 0);
            level_done[k] = state_q[k] == WAIT_TREE && !kill[k] && pending_q[k] == 0;
            order_done[k] = state_q[k] == WAIT_ORDER && !kill[k] && pending_q[k] == 0 && cursor_q[k] >= count_q[k];
            final_done[k] = state_q[k] == WAIT_FINAL && !kill[k] && return_count[k] != 0;
            canceled[k]   = (state_q[k] == CANCEL && pending_q[k] == 0) || (state_q[k] == READY && kill[k]);
        end
    end

    always_comb begin
        for (int k = 0; k < BANKS; k++) begin
            return_count[k] = 0;
            return_flags[k] = 0;
            for (int l = 0; l < LANES; l++)
                if(tags_q[5][l].valid && tags_q[5][l].bank == 3'(k)) begin
                    return_count[k]++;
                    return_flags[k] |= answer[l].flags;
                end
        end
    end

    // ========== Context State ==========
    // TREE    : one level = issue all pairs, wait, next level. 2 nodes left -> FINAL adds vs1[0]
    // ORDERED : one element at a time
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < BANKS; k++) state_q[k] <= FREE;
        else
            for (int k = 0; k < BANKS; k++) begin
                if(start[k])                                              state_q[k] <= (bad)? READY : PREP;
                else if(offered[k] && result_ready_i)                    state_q[k] <= FREE;
                else if(kill[k] && !(state_q[k] inside {READY, CANCEL})) state_q[k] <= CANCEL;
                else
                    case (state_q[k])
                        PREP: begin
                            if(empty_done[k])                                          state_q[k] <= READY;
                            else if(req_q[k].op.insn[31:26] inside {6'd3, 6'd51}) state_q[k] <= ORDERED;
                            else                                                       state_q[k] <= TREE;
                        end
                        TREE:
                            if(work_on[k] && int'(cursor_q[k]) + launched >= (int'(count_q[k]) + 1) / 2)
                                state_q[k] <= WAIT_TREE;
                        WAIT_TREE:  if(level_done[k])     state_q[k] <= (count_q[k] <= 2)? FINAL : TREE;
                        ORDERED:    if(work_on[k])        state_q[k] <= WAIT_ORDER;
                        WAIT_ORDER: if(pending_q[k] == 0) state_q[k] <= (order_done[k])? READY : ORDERED;
                        FINAL:      if(work_on[k])        state_q[k] <= WAIT_FINAL;
                        WAIT_FINAL: if(final_done[k])     state_q[k] <= READY;
                        CANCEL:     if(pending_q[k] == 0) state_q[k] <= READY;
                        default: ;
                    endcase
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < BANKS; k++) begin
                req_q[k] <= '0;
                sw_q[k]  <= 16;
                dw_q[k]  <= 16;
            end
        else
            for (int k = 0; k < BANKS; k++)
                if(start[k]) begin
                    req_q[k] <= execute_bits_i;
                    sw_q[k]  <= 7'(in_sw);
                    dw_q[k]  <= 7'(in_dw);
                end
    end

    // source / count / cursor / accumulator / first沒有reset
    always_ff @(posedge clk_i) begin
        for (int k = 0; k < BANKS; k++)
            if(rst_ni && start[k]) begin
                source_q[k]  <= source_group_i;
                present_q[k] <= active_elements_i & ((256'b1 << execute_bits_i.vl) - 1'b1);
            end
    end

    always_ff @(posedge clk_i) begin
        for (int k = 0; k < BANKS; k++) begin
            if(rst_ni && start[k])           count_q[k] <= 9'(vlmax);
            else if(rst_ni && level_done[k]) count_q[k] <= (count_q[k] + 1'b1) >> 1;
        end
    end

    always_ff @(posedge clk_i) begin
        for (int k = 0; k < BANKS; k++) begin
            if(rst_ni && start[k])                                    cursor_q[k] <= 0;
            else if(rst_ni && level_done[k])                          cursor_q[k] <= 0;
            else if(rst_ni && work_on[k] && state_q[k] == TREE)    cursor_q[k] <= cursor_q[k] + 9'(launched);
            else if(rst_ni && work_on[k] && state_q[k] == ORDERED) cursor_q[k] <= 9'(next_cursor);
        end
    end

    always_ff @(posedge clk_i) begin
        for (int k = 0; k < BANKS; k++) begin
            if(rst_ni && start[k])           first_q[k] <= 1;
            else if(rst_ni && level_done[k]) first_q[k] <= 0;
        end
    end

    always_ff @(posedge clk_i) begin
        for (int k = 0; k < BANKS; k++) begin
            if(rst_ni && start[k]) accumulator_q[k] <= execute_bits_i.operand[0][63:0] & mask64(in_dw);
            else if(rst_ni && state_q[k] != FREE)
                for (int l = 0; l < LANES; l++)
                    if(tags_q[5][l].valid && tags_q[5][l].bank == 3'(k) && tags_q[5][l].ordered)
                        accumulator_q[k] <= answer[l].bits;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < BANKS; k++) pending_q[k] <= 0;
        else
            for (int k = 0; k < BANKS; k++) begin
                if(start[k]) pending_q[k] <= 0;
                else if(state_q[k] != FREE)
                    pending_q[k] <= 9'(int'(pending_q[k]) + (work == k ? launched : 0) - return_count[k]);
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < BANKS; k++) flags_q[k] <= 0;
        else
            for (int k = 0; k < BANKS; k++) begin
                if(start[k])                 flags_q[k] <= 0;
                else if(state_q[k] != FREE) flags_q[k] <= flags_q[k] | return_flags[k];
            end
    end

    // ========== Reply ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < BANKS; k++) reply_q[k] <= '0;
        else
            for (int k = 0; k < BANKS; k++) begin
                if(start[k]) reply_q[k] <= first_reply;
                else if(empty_done[k]) begin
                    // vl 0 writes nothing, no active element gives vs1[0]
                    if(req_q[k].vl != 0)
                        reply_q[k].data[63:0] <= insert(req_q[k].operand[2][63:0], req_q[k].operand[0][63:0], dw_q[k]);
                    reply_q[k].byte_enable <= (req_q[k].vl == 0)? 32'b0 : low_bytes(dw_q[k]);
                end
                else if(order_done[k]) begin
                    reply_q[k].data[63:0]  <= insert(req_q[k].operand[2][63:0], accumulator_q[k], dw_q[k]);
                    reply_q[k].byte_enable <= low_bytes(dw_q[k]);
                    reply_q[k].fflags      <= flags_q[k];
                end
                else if(final_done[k]) begin
                    reply_q[k].data[63:0]  <= insert(req_q[k].operand[2][63:0], answer[0].bits, dw_q[k]);
                    reply_q[k].byte_enable <= low_bytes(dw_q[k]);
                    reply_q[k].fflags      <= flags_q[k] | return_flags[k];
                end
                else if(canceled[k]) begin
                    reply_q[k].status      <= NEO_STATUS_CANCELED;
                    reply_q[k].fault       <= '0;
                    reply_q[k].byte_enable <= 0;
                    reply_q[k].fflags      <= 0;
                end
            end
    end

    // ========== Work Pick ==========
    always_comb begin
        int k;
        k    = 0;
        work = -1;
        for (int i = BANKS - 1; i >= 0; i--) begin
            k = (int'(work_rr_q) + i) % BANKS;
            if((state_q[k[2:0]] inside {TREE, ORDERED, FINAL}) && !dead[k[2:0]]) work = k;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)        work_rr_q <= 0;
        else if(work >= 0) work_rr_q <= 3'(work + 1);
    end

    // ========== Issue ==========
    assign wk       = work[2:0];
    assign wk_state = state_q[wk];
    assign wk_sf    = fp_format(int'(sw_q[wk]));
    assign wk_df    = fp_format(int'(dw_q[wk]));

    always_comb begin
        order_index = -1;
        for (int i = 127; i >= 0; i--)
            if(i >= int'(cursor_q[wk]) && i < int'(count_q[wk]) && present_q[wk][i]) order_index = i;
    end

    assign next_cursor = (order_index >= 0)? order_index + 1 : int'(count_q[wk]);

    // TREE uses all lanes, lane l makes node cursor + l. ORDERED / FINAL only lane 0
    always_comb begin
        int          node;
        int          af;        // format of a / b
        int          bf;
        logic [1:0]  row;
        logic [63:0] a;
        logic [63:0] b;
        logic        pa;
        logic        pb;
        logic        issue;
        for (int l = 0; l < LANES; l++) begin
            node  = int'(cursor_q[wk]) + l;
            row   = $unsigned(2'((node>>3)&3));
            a     = 0;
            b     = 0;
            pa    = 0;
            pb    = 0;
            af    = wk_df;
            bf    = wk_df;
            issue = 0;
            if(wk_state == TREE) begin
                issue = node < (int'(count_q[wk]) + 1) / 2;
                if(first_q[wk]) begin
                    af = wk_sf;
                    bf = wk_sf;
                end
                if(issue && first_q[wk]) begin
                    a  = source_element(source_q[wk], 2 * node, int'(sw_q[wk]));
                    b  = source_element(source_q[wk], 2 * node + 1, int'(sw_q[wk]));
                    pa = present_q[wk][$unsigned(8'(2*node))];
                    pb = 2 * node + 1 < int'(count_q[wk]) && present_q[wk][$unsigned(8'(2*node+1))];
                end
                else if(issue) begin
                    a  = tree_q[wk][(2*l)%LANES][row];
                    b  = tree_q[wk][(2*l+1)%LANES][row];
                    pa = tree_present_q[wk][(2*l)%LANES][row];
                    pb = 2 * node + 1 < int'(count_q[wk]) && tree_present_q[wk][(2*l+1)%LANES][row];
                end
            end
            else if(wk_state == ORDERED && l == 0) begin
                bf    = wk_sf;
                issue = order_index >= 0;
                if(issue) begin
                    node = order_index;
                    a    = accumulator_q[wk];
                    b    = source_element(source_q[wk], order_index, int'(sw_q[wk]));
                    pa   = 1;
                    pb   = 1;
                end
            end
            else if(l == 0) begin
                issue = 1;
                node  = 0;
                a     = req_q[wk].operand[0][63:0] & mask64(int'(dw_q[wk]));
                b     = tree_q[wk][0][0] & mask64(int'(dw_q[wk]));
                pa    = 1;
                pb    = tree_present_q[wk][0][0];
            end
            command[l]        = '0;
            command[l].bypass = 1;
            if(work >= 0 && (wk_state == TREE || l == 0))
                command[l] = add_command(a, b, af, bf, wk_df, req_q[wk].rounding, int'(req_q[wk].op.insn[31:26]), pa, pb);
            newtag[l] = '0;
            if(work >= 0 && issue) begin
                newtag[l].valid     = 1;
                newtag[l].bank      = wk;
                newtag[l].node      = 8'(node);
                newtag[l].present   = pa || pb;
                newtag[l].ordered   = wk_state == ORDERED;
                newtag[l].final_add = wk_state == FINAL;
            end
        end
    end

    always_comb begin
        launched = 0;
        for (int l = 0; l < LANES; l++) if(newtag[l].valid) launched++;
    end

    // ========== FP Add Lanes x16 ==========
    for (genvar l = 0; l < LANES; l++) begin : g_lane
        neo_fp_lane #(
            .PRECISION (53)
        ) u_add (
            .clk_i,
            .rst_ni,
            .advance_i (1'b1),
            .command_i (command[l]),
            .answer_o  (answer[l])
        );
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 6; s++)
                for (int l = 0; l < LANES; l++) tags_q[s][l] <= '0;
        else
            for (int l = 0; l < LANES; l++) begin
                tags_q[0][l] <= newtag[l];
                for (int s = 1; s < 6; s++) tags_q[s][l] <= tags_q[s-1][l];
            end
    end

    // ========== Tree Node Banks ==========
    for (genvar k = 0; k < BANKS; k++) begin : g_context
        for (genvar l = 0; l < LANES; l++) begin : g_node_bank
            always_ff @(posedge clk_i) begin
                if(rst_ni && tags_q[5][l].valid && !tags_q[5][l].ordered && tags_q[5][l].bank == 3'(k)) begin
                    tree_q[k][l][tags_q[5][l].node[5:4]]         <= answer[l].bits;
                    tree_present_q[k][l][tags_q[5][l].node[5:4]] <= tags_q[5][l].present;
                end
            end
        end
    end

    // ========== Offer ==========
    always_comb begin
        int k;
        k      = 0;
        chosen = -1;
        for (int i = BANKS - 1; i >= 0; i--) begin
            k = ((offer_q && result_ready_i ? int'(offer_bank_q) + 1 : int'(offer_rr_q)) + i) % BANKS;
            if(state_q[k[2:0]] == READY && !offered[k[2:0]]) chosen = k;
        end
    end

    assign offer_go = (!offer_q || result_ready_i) && chosen >= 0;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)             offer_q <= 0;
        else if(offer_go)       offer_q <= 1;
        else if(result_ready_i) offer_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       offer_bank_q <= 0;
        else if(offer_go) offer_bank_q <= 3'(chosen);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                        offer_rr_q <= 0;
        else if(offer_q && result_ready_i) offer_rr_q <= offer_bank_q + 1'b1;
    end

    assign result_valid_o = init_done_o && offer_q;
    assign result_bits_o  = (result_valid_o)? reply_q[offer_bank_q] : '0;

    // ========== Quiesce / Flush ==========
    always_comb begin
        busy = 0;
        for (int k = 0; k < BANKS; k++) if(state_q[k] != FREE) busy[req_q[k].op.id.arch.hart] = 1;
        if(take) busy[execute_bits_i.op.id.arch.hart] = 1;
    end

    always_comb begin
        blocked = 0;
        for (int k = 0; k < BANKS; k++)
            if(state_q[k] != FREE && ctrl_flush_valid_i[req_q[k].op.id.arch.hart]) blocked[req_q[k].op.id.arch.hart] = 1;
        if(execute_valid_i) blocked[execute_bits_i.op.id.arch.hart] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy;
`ifndef SYNTHESIS
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        result_valid_o && !result_ready_i |=> result_valid_o && $stable(result_bits_o));
`endif

endmodule
