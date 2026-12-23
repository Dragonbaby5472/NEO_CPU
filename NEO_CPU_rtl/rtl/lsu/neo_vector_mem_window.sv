// =====================================================================
// File        : neo_vector_mem_window.sv
// Author      : Neo Tsai
// Description : Four independent element transactions per hart. Translation and atomic
//               offers are registered/locked independently; replies use the slot tag,
//               never arrival order. Stores arrive only after the sequencer's
//               irrevocable head grant.
// Interface   : element requests / results x2, translation x2, one atomic port, chunk
//               requests x2, cache port, NC ports x2.
// Note        : Slot tag = slot * 4 + hart; tag[30] marks an atomic, tag[9]
//               a translation.
//               Chunk paths only exist with ENABLE_CHUNKS.
// =====================================================================
module neo_vector_mem_window #(
    parameter bit ENABLE_CHUNKS = 0
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Flush / Context ==========
    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         sq_empty_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] cb_empty_i,

    // ========== Element Request / Result ==========
    input  logic                                         req_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_mem_op_t          req_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         req_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         res_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_result_t          res_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         res_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Translation ==========
    output logic                                         tr_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_tlb_req_t         tr_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         tr_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         tr_rsp_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_tlb_rsp_t         tr_rsp_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         tr_rsp_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Atomic ==========
    output logic                                         at_valid_o,
    output neo_contract_types_pkg::neo_atomic_req_t      at_bits_o,
    input  logic                                         at_ready_i,
    input  logic                                         at_rsp_valid_i,
    input  neo_contract_types_pkg::neo_data_rsp_t        at_rsp_bits_i,
    output logic                                         at_rsp_ready_o,

    // ========== Busy / Chunk ==========
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] busy_o,
    input  logic                                         chunk_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_vec_mem_req_t     chunk_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         chunk_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         chunk_response_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_vec_mem_rsp_t     chunk_response_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         chunk_response_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Cache ==========
    output logic                                         cache_valid_o,
    output neo_contract_types_pkg::neo_vec_cache_req_t   cache_bits_o,
    input  logic                                         cache_ready_i,
    input  logic                                         cache_response_valid_i,
    input  neo_contract_types_pkg::neo_vec_mem_rsp_t     cache_response_bits_i,
    output logic                                         cache_response_ready_o,

    // ========== NC ==========
    output logic                                         nc_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_device_req_t      nc_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         nc_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         nc_response_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_data_rsp_t        nc_response_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         nc_response_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int NS = 4 * NEO_HARTS; //slots of all harts, number = {hart, slot}

    typedef enum logic [3:0] {
        IDLE,
        GATE,         //wait older stores
        TRANSLATE,
        TRANS_WAIT,
        ACCESS,       //cache (chunk) or atomic port (element)
        ACCESS_WAIT,
        RESULT,
        NC_ACCESS,
        NC_WAIT
    } state_t; //per slot

    // ========== Slots ==========
    state_t               state[0:NEO_HARTS-1][0:3];
    neo_mem_op_t          op[0:NEO_HARTS-1][0:3];
    logic [55:0]          pa[0:NEO_HARTS-1][0:3];
    neo_result_t          reply_q[0:NEO_HARTS-1][0:3];
    logic                 chunk_kind[0:NEO_HARTS-1][0:3];   //1 chunk, 0 element
    logic                 dead_q[0:NEO_HARTS-1][0:3];
    neo_vec_mem_req_t     chunk_req[0:NEO_HARTS-1][0:3];
    neo_vec_mem_rsp_t     chunk_rsp[0:NEO_HARTS-1][0:3];
    logic [3:0]           is_store[0:NEO_HARTS-1];
    logic [3:0]           kill[0:NEO_HARTS-1];
    logic [3:0]           gone[0:NEO_HARTS-1];              //flushed now or before
    logic [63:0]          access_cause[0:NEO_HARTS-1][0:3]; //7 store 5 load

    // ========== New Request ==========
    logic                 free_v[0:NEO_HARTS-1];
    logic [1:0]           free_s[0:NEO_HARTS-1];
    logic                 store_busy[0:NEO_HARTS-1];
    logic                 take_chunk[0:NEO_HARTS-1];
    logic                 take_elem[0:NEO_HARTS-1];
    logic                 take[0:NEO_HARTS-1];
    neo_mem_op_t          raw_op[0:NEO_HARTS-1];
    neo_mem_op_t          new_op[0:NEO_HARTS-1];
    logic                 new_store[0:NEO_HARTS-1];
    logic                 new_kill[0:NEO_HARTS-1];
    logic                 new_misalign[0:NEO_HARTS-1];
    logic                 new_split[0:NEO_HARTS-1];
    logic                 new_end[0:NEO_HARTS-1];           //answer at once
    neo_result_t          new_reply[0:NEO_HARTS-1];

    // ========== Gate ==========
    logic [3:0]           gate_kill[0:NEO_HARTS-1];
    logic [3:0]           gate_open[0:NEO_HARTS-1];

    // ========== Translation ==========
    logic                 tr_v[0:NEO_HARTS-1];
    neo_tlb_req_t         tr_q[0:NEO_HARTS-1];
    logic [1:0]           tr_rr[0:NEO_HARTS-1];
    logic                 tr_found[0:NEO_HARTS-1];
    logic [1:0]           tr_s[0:NEO_HARTS-1];
    logic                 tr_load[0:NEO_HARTS-1];
    neo_tlb_req_t         tr_new[0:NEO_HARTS-1];
    logic [1:0]           trb_s[0:NEO_HARTS-1];             //trb = translation back
    logic                 trb_hit[0:NEO_HARTS-1];
    logic                 trb_again[0:NEO_HARTS-1];
    logic                 trb_fault[0:NEO_HARTS-1];
    logic                 trb_split[0:NEO_HARTS-1];
    state_t               trb_next[0:NEO_HARTS-1];
    neo_result_t          trb_reply[0:NEO_HARTS-1];

    // ========== Cache Port ==========
    logic                 cache_lock;
    logic [3:0]           cache_sel;
    logic [3:0]           cache_rr;
    logic                 cache_found;
    logic [3:0]           cache_pick;
    logic [1:0]           cache_h;
    logic [1:0]           cache_s;
    logic                 cache_take;
    logic [1:0]           cb_h;                             //cb = cache back
    logic [1:0]           cb_s;
    logic                 cb_hit;
    neo_result_t          cb_reply;
    neo_vec_mem_rsp_t     cb_chunk;

    // ========== Atomic Port ==========
    logic                 atomic_lock;
    logic [3:0]           atomic_sel;
    logic [3:0]           atomic_rr;
    logic                 atomic_found;
    logic [3:0]           atomic_pick;
    logic [1:0]           atomic_h;
    logic [1:0]           atomic_s;
    logic                 atomic_take;
    logic [1:0]           ab_h;                             //ab = atomic back
    logic [1:0]           ab_s;
    logic                 ab_hit;
    neo_result_t          ab_reply;

    // ========== NC Port ==========
    logic                 nc_lock[0:NEO_HARTS-1];
    logic [1:0]           nc_sel[0:NEO_HARTS-1];
    logic [1:0]           nc_rr[0:NEO_HARTS-1];
    logic                 nc_found[0:NEO_HARTS-1];
    logic [1:0]           nc_s[0:NEO_HARTS-1];
    logic                 nc_take[0:NEO_HARTS-1];
    logic [1:0]           nb_s[0:NEO_HARTS-1];              //nb = nc back
    logic                 nb_hit[0:NEO_HARTS-1];
    logic [63:0]          nb_value[0:NEO_HARTS-1];
    neo_result_t          nb_reply[0:NEO_HARTS-1];

    // ========== Result Port ==========
    logic                 out_lock[0:NEO_HARTS-1];
    logic [1:0]           out_sel[0:NEO_HARTS-1];
    logic [1:0]           out_rr[0:NEO_HARTS-1];
    logic                 out_found[0:NEO_HARTS-1];
    logic [1:0]           out_s[0:NEO_HARTS-1];
    logic                 out_take[0:NEO_HARTS-1];

    function automatic logic store(input neo_mem_op_t m);
        return m.op.fu == NEO_FU_STA;
    endfunction

    function automatic neo_result_t reply(input neo_mem_op_t m, input neo_status_t status,
                                          input logic [63:0] value, input logic [63:0] cause = 0);
        neo_result_t r;
        r            = '0;
        r.id         = m.op.id;
        r.status     = status;
        r.data[63:0] = value;
        if(status == NEO_STATUS_FAULT) begin
            r.fault.valid = 1;
            r.fault.cause = cause;
            r.fault.tval  = m.va;
        end
        return r;
    endfunction

    // ========== Slot Status ==========
    //store has the head already, flush can not kill it
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < 4; s++) begin
                is_store[h][s] = store(op[h][s]);
                kill[h][s]     = !is_store[h][s] && killed(op[h][s].op.id.arch, flush_i[op[h][s].op.id.arch.hart],
                                                           flush_valid_i[op[h][s].op.id.arch.hart]);
                gone[h][s]         = dead_q[h][s] || kill[h][s];
                access_cause[h][s] = (is_store[h][s])? 64'd7 : 64'd5;
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            busy_o[h] = tr_v[h];
            for (int s = 0; s < 4; s++) if(state[h][s] != IDLE) busy_o[h] = 1;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            store_busy[h] = 0;
            for (int s = 0; s < 4; s++) if(state[h][s] != IDLE && is_store[h][s]) store_busy[h] = 1;
        end
    end

    // ========== New Request ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            free_v[h] = 0;
            free_s[h] = 0;
            for (int s = 3; s >= 0; s--)
                if(state[h][s] == IDLE) begin
                    free_v[h] = 1;
                    free_s[h] = 2'(s);
                end
        end
    end

    //a store runs alone in its hart, chunk goes first
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            chunk_ready_o[h] = ENABLE_CHUNKS && free_v[h] && !store_busy[h] && (!chunk_bits_i[h].store || !busy_o[h]);
            req_ready_o[h]   = free_v[h] && !store_busy[h] && !(ENABLE_CHUNKS && chunk_valid_i[h]) &&
                (!store(req_bits_i[h]) || !busy_o[h]);
            take_chunk[h] = ENABLE_CHUNKS && chunk_valid_i[h] && chunk_ready_o[h];
            take_elem[h]  = req_valid_i[h] && req_ready_o[h];
            take[h]       = take_chunk[h] || take_elem[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            raw_op[h] = req_bits_i[h];
            if(take_chunk[h]) begin
                raw_op[h]             = '0;
                raw_op[h].op.id       = chunk_bits_i[h].id;
                raw_op[h].op.fu       = (chunk_bits_i[h].store)? NEO_FU_STA : NEO_FU_LOAD;
                raw_op[h].op.mem_size = chunk_bits_i[h].eew;
                raw_op[h].va          = chunk_bits_i[h].va;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            new_store[h] = store(raw_op[h]);
            new_op[h]    = raw_op[h];
            new_op[h].va = neo_mmu_pkg::mask_pointer(context_i[h], raw_op[h].va, new_store[h] ? 2'd2 : 2'd1, 1'(0), 1'(0));
        end
    end

    // split : no side effect, sequencer runs it again as single elements
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            new_kill[h] = !new_store[h] && killed(new_op[h].op.id.arch, flush_i[new_op[h].op.id.arch.hart],
                                                  flush_valid_i[new_op[h].op.id.arch.hart]);
            new_misalign[h] = (new_op[h].va & ((64'd1 << new_op[h].op.mem_size) - 1)) != 0;
            new_split[h]    = take_chunk[h] && (chunk_bits_i[h].bytes == 0 || chunk_bits_i[h].bytes > 32 ||
                int'(new_op[h].va[5:0]) + int'(chunk_bits_i[h].bytes) > 64 ||      //line
                int'(new_op[h].va[11:0]) + int'(chunk_bits_i[h].bytes) > 4096);    //page
            new_end[h] = new_kill[h] || new_misalign[h] || new_split[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(new_kill[h])          new_reply[h] = reply(new_op[h], NEO_STATUS_CANCELED, 64'(0));
            else if(new_misalign[h]) new_reply[h] = reply(new_op[h], NEO_STATUS_FAULT, 64'(0), 64'(new_store[h] ? 6 : 4));
            else                     new_reply[h] = reply(new_op[h], NEO_STATUS_OK, 64'(0));
        end
    end

    // ========== Gate ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < 4; s++) begin
                gate_kill[h][s] = state[h][s] == GATE && gone[h][s];
                gate_open[h][s] = state[h][s] == GATE && !gone[h][s] && sq_empty_i[h] && cb_empty_i[h];
            end
    end

    // ========== Translation Request ==========
    always_comb begin
        logic [1:0] s;
        for (int h = 0; h < NEO_HARTS; h++) begin
            tr_found[h] = 0;
            tr_s[h]     = 0;
            for (int off = 3; off >= 0; off--) begin
                s = tr_rr[h] + 2'(off);
                if(state[h][s] == TRANSLATE) begin
                    tr_found[h] = 1;
                    tr_s[h]     = s;
                end
            end
            tr_load[h] = tr_found[h] && (!tr_v[h] || tr_ready_i[h]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            tr_new[h]                = '0;
            tr_new[h].tag            = 32'h200 | 32'({tr_s[h], 2'(h)});
            tr_new[h].id             = op[h][tr_s[h]].op.id;
            tr_new[h].hart           = 2'(h);
            tr_new[h].va             = op[h][tr_s[h]].va;
            tr_new[h].access         = (is_store[h][tr_s[h]])? 2'd2 : 2'd1;
            tr_new[h].size           = op[h][tr_s[h]].op.mem_size;
            tr_new[h].ctx_version    = context_i[h].ctx_version;
            tr_new[h].nonspeculative = is_store[h][tr_s[h]];
            tr_new[h].drain_on_flush = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) tr_v[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(tr_load[h])         tr_v[h] <= 1;
                else if(tr_ready_i[h]) tr_v[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                tr_q[h]  <= '0;
                tr_rr[h] <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(tr_load[h]) begin
                    tr_q[h]  <= tr_new[h];
                    tr_rr[h] <= tr_s[h] + 2'd1;
                end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            tr_valid_o[h]     = tr_v[h];
            tr_bits_o[h]      = (tr_v[h])? tr_q[h] : '0;
            tr_rsp_ready_o[h] = 1;
        end
    end

    // ========== Translation Response ==========
    //pma : 0 cacheable, 2 NC, others not allowed
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            trb_s[h]     = tr_rsp_bits_i[h].tag[3:2];
            trb_hit[h]   = tr_rsp_valid_i[h] && state[h][trb_s[h]] == TRANS_WAIT;
            trb_again[h] = tr_rsp_bits_i[h].status inside {NEO_STATUS_RETRY, NEO_STATUS_STALE} ||
                tr_rsp_bits_i[h].ctx_version != context_i[h].ctx_version;
            trb_fault[h] = tr_rsp_bits_i[h].status != NEO_STATUS_OK || tr_rsp_bits_i[h].fault.valid;
            trb_split[h] = !gone[h][trb_s[h]] && !trb_again[h] && !trb_fault[h] && chunk_kind[h][trb_s[h]] &&
                (tr_rsp_bits_i[h].pma != 0 || !tr_rsp_bits_i[h].pmp_page_uniform);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(gone[h][trb_s[h]])               trb_next[h] = RESULT;
            else if(trb_again[h])               trb_next[h] = TRANSLATE;
            else if(trb_fault[h])               trb_next[h] = RESULT;
            else if(trb_split[h])               trb_next[h] = RESULT;
            else if(tr_rsp_bits_i[h].pma == 2)  trb_next[h] = NC_ACCESS;
            else if(tr_rsp_bits_i[h].pma != 0)  trb_next[h] = RESULT;
            else                                trb_next[h] = ACCESS;
        end
    end

    //only used when next state is RESULT
    always_comb begin
        neo_mem_op_t m;
        for (int h = 0; h < NEO_HARTS; h++) begin
            m = op[h][trb_s[h]];
            if(gone[h][trb_s[h]]) trb_reply[h] = reply(m, NEO_STATUS_CANCELED, 64'(0));
            else if(trb_fault[h]) begin
                trb_reply[h] = reply(m, NEO_STATUS_FAULT, 64'(0), 64'(is_store[h][trb_s[h]] ? 15 : 13));
                if(tr_rsp_bits_i[h].fault.valid) trb_reply[h].fault = tr_rsp_bits_i[h].fault;
            end
            else if(trb_split[h]) trb_reply[h] = reply(m, NEO_STATUS_OK, 64'(0));
            else                  trb_reply[h] = reply(m, NEO_STATUS_FAULT, 64'(0), access_cause[h][trb_s[h]]);
        end
    end

    // ========== Cache Port (Chunk) ==========
    //round robin over all slots, locked until it is taken
    always_comb begin
        logic [3:0] p;
        cache_found = cache_lock;
        cache_pick  = cache_sel;
        for (int off = NS - 1; off >= 0; off--) begin
            p = 4'((int'(cache_rr) + off) % NS);
            if(!cache_lock && state[p[3:2]][p[1:0]] == ACCESS && chunk_kind[p[3:2]][p[1:0]]) begin
                cache_found = 1;
                cache_pick  = p;
            end
        end
    end

    assign cache_h    = cache_pick[3:2];
    assign cache_s    = cache_pick[1:0];
    assign cache_take = cache_valid_o && cache_ready_i;

    always_comb begin
        cache_valid_o = cache_found;
        cache_bits_o  = '0;
        if(cache_found) begin
            cache_bits_o.id    = op[cache_h][cache_s].op.id;
            cache_bits_o.tag   = 32'({cache_s, cache_h});
            cache_bits_o.pa    = pa[cache_h][cache_s];
            cache_bits_o.bytes = chunk_req[cache_h][cache_s].bytes;
            cache_bits_o.store = chunk_req[cache_h][cache_s].store;
            cache_bits_o.be    = chunk_req[cache_h][cache_s].be;
            cache_bits_o.data  = chunk_req[cache_h][cache_s].data;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            cache_lock <= 0;
            cache_sel  <= 0;
            cache_rr   <= 0;
        end
        else begin
            cache_lock <= cache_valid_o && !cache_ready_i;
            if(cache_valid_o) cache_sel <= cache_pick;
            if(cache_take) cache_rr <= cache_pick + 4'd1;
        end
    end

    //answer is found by tag, not by order
    assign cache_response_ready_o = 1;
    assign cb_h   = cache_response_bits_i.tag[1:0];
    assign cb_s   = cache_response_bits_i.tag[3:2];
    assign cb_hit = ENABLE_CHUNKS && cache_response_valid_i && state[cb_h][cb_s] == ACCESS_WAIT &&
        chunk_kind[cb_h][cb_s] && cache_response_bits_i.id == op[cb_h][cb_s].op.id;

    always_comb begin
        if(gone[cb_h][cb_s]) cb_reply = reply(op[cb_h][cb_s], NEO_STATUS_CANCELED, 64'(0));
        else begin
            cb_reply       = reply(op[cb_h][cb_s], cache_response_bits_i.status, 64'(0));
            cb_reply.fault = cache_response_bits_i.fault;
        end
    end

    always_comb begin
        cb_chunk = cache_response_bits_i;
        if(gone[cb_h][cb_s]) cb_chunk.prefix_bytes = 0;
    end

    // ========== Atomic Port (Element) ==========
    always_comb begin
        logic [3:0] p;
        atomic_found = atomic_lock;
        atomic_pick  = atomic_sel;
        for (int off = NS - 1; off >= 0; off--) begin
            p = 4'((int'(atomic_rr) + off) % NS);
            if(!atomic_lock && state[p[3:2]][p[1:0]] == ACCESS && !chunk_kind[p[3:2]][p[1:0]]) begin
                atomic_found = 1;
                atomic_pick  = p;
            end
        end
    end

    assign atomic_h    = atomic_pick[3:2];
    assign atomic_s    = atomic_pick[1:0];
    assign atomic_take = at_valid_o && at_ready_i;

    //tag[30] = from here
    always_comb begin
        at_valid_o = atomic_found;
        at_bits_o  = '0;
        if(atomic_found) begin
            at_bits_o.tag  = 32'h40000000 | 32'({atomic_s, atomic_h});
            at_bits_o.id   = op[atomic_h][atomic_s].op.id;
            at_bits_o.pa   = pa[atomic_h][atomic_s];
            at_bits_o.size = op[atomic_h][atomic_s].op.mem_size[1:0];
            at_bits_o.op   = (store(op[atomic_h][atomic_s]))? 5'd26 : 5'd27; //26 st 27 ld
            at_bits_o.data = op[atomic_h][atomic_s].data[63:0];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            atomic_lock <= 0;
            atomic_sel  <= 0;
            atomic_rr   <= 0;
        end
        else begin
            atomic_lock <= at_valid_o && !at_ready_i;
            if(at_valid_o) atomic_sel <= atomic_pick;
            if(atomic_take) atomic_rr <= atomic_pick + 4'd1;
        end
    end

    assign at_rsp_ready_o = 1;
    assign ab_h   = at_rsp_bits_i.tag[1:0];
    assign ab_s   = at_rsp_bits_i.tag[3:2];
    assign ab_hit = at_rsp_valid_i && at_rsp_bits_i.tag[31:30] == 2'b01 && state[ab_h][ab_s] == ACCESS_WAIT &&
        !chunk_kind[ab_h][ab_s] && at_rsp_bits_i.id == op[ab_h][ab_s].op.id;

    always_comb begin
        if(gone[ab_h][ab_s]) ab_reply = reply(op[ab_h][ab_s], NEO_STATUS_CANCELED, 64'(0));
        else if(at_rsp_bits_i.status == NEO_STATUS_OK)
            ab_reply = reply(op[ab_h][ab_s], NEO_STATUS_OK, at_rsp_bits_i.data[63:0]);
        else ab_reply = reply(op[ab_h][ab_s], NEO_STATUS_FAULT, 64'(0), access_cause[ab_h][ab_s]);
    end

    // ========== NC Port ==========
    always_comb begin
        logic [1:0] s;
        for (int h = 0; h < NEO_HARTS; h++) begin
            nc_found[h] = nc_lock[h];
            nc_s[h]     = nc_sel[h];
            for (int off = 3; off >= 0; off--) begin
                s = nc_rr[h] + 2'(off);
                if(!nc_lock[h] && state[h][s] == NC_ACCESS) begin
                    nc_found[h] = 1;
                    nc_s[h]     = s;
                end
            end
            nc_take[h] = nc_found[h] && nc_ready_i[h];
        end
    end

    always_comb begin
        neo_mem_op_t m;
        for (int h = 0; h < NEO_HARTS; h++) begin
            m             = op[h][nc_s[h]];
            nc_valid_o[h] = nc_found[h];
            nc_bits_o[h]  = '0;
            if(nc_found[h] && store(m)) begin
                nc_bits_o[h].is_write          = 1;
                nc_bits_o[h].write.tag         = 32'({nc_s[h], 2'(h)});
                nc_bits_o[h].write.id          = m.op.id;
                nc_bits_o[h].write.pa          = pa[h][nc_s[h]];
                nc_bits_o[h].write.data        = m.data[63:0];
                nc_bits_o[h].write.byte_enable = 16'((17'd1 << (1 << m.op.mem_size)) - 1);
                nc_bits_o[h].write.attributes  = 2;
                nc_bits_o[h].write.committed   = 1;
            end
            else if(nc_found[h]) begin
                nc_bits_o[h].read.tag         = 32'({nc_s[h], 2'(h)});
                nc_bits_o[h].read.id          = m.op.id;
                nc_bits_o[h].read.pa          = pa[h][nc_s[h]];
                nc_bits_o[h].read.size        = m.op.mem_size;
                nc_bits_o[h].read.attributes  = 2;
                nc_bits_o[h].read.speculative = 1;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                nc_lock[h] <= 0;
                nc_sel[h]  <= 0;
                nc_rr[h]   <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                nc_lock[h] <= nc_valid_o[h] && !nc_ready_i[h];
                if(nc_valid_o[h]) nc_sel[h] <= nc_s[h];
                if(nc_take[h]) nc_rr[h] <= nc_s[h] + 2'd1;
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            nc_response_ready_o[h] = 1;
            nb_s[h]                = nc_response_bits_i[h].tag[3:2];
            nb_hit[h]              = nc_response_valid_i[h] && state[h][nb_s[h]] == NC_WAIT &&
                nc_response_bits_i[h].id == op[h][nb_s[h]].op.id;
        end
    end

    //zero extend by size
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            case (op[h][nb_s[h]].op.mem_size[1:0])
                2'd0:    nb_value[h] = 64'(nc_response_bits_i[h].data[7:0]);
                2'd1:    nb_value[h] = 64'(nc_response_bits_i[h].data[15:0]);
                2'd2:    nb_value[h] = 64'(nc_response_bits_i[h].data[31:0]);
                default: nb_value[h] = nc_response_bits_i[h].data[63:0];
            endcase
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(gone[h][nb_s[h]]) nb_reply[h] = reply(op[h][nb_s[h]], NEO_STATUS_CANCELED, 64'(0));
            else if(nc_response_bits_i[h].status == NEO_STATUS_OK)
                nb_reply[h] = reply(op[h][nb_s[h]], NEO_STATUS_OK, nb_value[h]);
            else nb_reply[h] = reply(op[h][nb_s[h]], NEO_STATUS_FAULT, 64'(0), access_cause[h][nb_s[h]]);
        end
    end

    // ========== Result Port ==========
    always_comb begin
        logic [1:0] s;
        for (int h = 0; h < NEO_HARTS; h++) begin
            out_found[h] = out_lock[h];
            out_s[h]     = out_sel[h];
            for (int off = 3; off >= 0; off--) begin
                s = out_rr[h] + 2'(off);
                if(!out_lock[h] && state[h][s] == RESULT) begin
                    out_found[h] = 1;
                    out_s[h]     = s;
                end
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            res_valid_o[h] = out_found[h] && !chunk_kind[h][out_s[h]];
            res_bits_o[h]  = (res_valid_o[h])? reply_q[h][out_s[h]] : '0;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            chunk_response_valid_o[h] = out_found[h] && chunk_kind[h][out_s[h]];
            chunk_response_bits_o[h]  = '0;
            if(chunk_response_valid_o[h]) begin
                chunk_response_bits_o[h]        = chunk_rsp[h][out_s[h]];
                chunk_response_bits_o[h].id     = op[h][out_s[h]].op.id;
                chunk_response_bits_o[h].status = reply_q[h][out_s[h]].status;
                chunk_response_bits_o[h].fault  = reply_q[h][out_s[h]].fault;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            out_take[h] = (res_valid_o[h] && res_ready_i[h]) || (chunk_response_valid_o[h] && chunk_response_ready_i[h]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                out_lock[h] <= 0;
                out_sel[h]  <= 0;
                out_rr[h]   <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                out_lock[h] <= out_found[h] && !out_take[h];
                if(out_found[h]) out_sel[h] <= out_s[h];
                if(out_take[h]) out_rr[h] <= out_s[h] + 2'd1;
            end
    end

    // ========== Slot Registers ==========
    // In these blocks later one wins, keep the order.
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < 4; s++) state[h][s] <= IDLE;
        else begin
            if(cache_take) state[cache_h][cache_s] <= ACCESS_WAIT;
            if(cb_hit) state[cb_h][cb_s] <= RESULT;
            if(atomic_take) state[atomic_h][atomic_s] <= ACCESS_WAIT;
            if(ab_hit) state[ab_h][ab_s] <= RESULT;
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(nc_take[h]) state[h][nc_s[h]] <= NC_WAIT;
                if(nb_hit[h]) state[h][nb_s[h]] <= RESULT;
                if(out_take[h]) state[h][out_s[h]] <= IDLE;
                if(tr_load[h]) state[h][tr_s[h]] <= TRANS_WAIT;
                if(trb_hit[h]) state[h][trb_s[h]] <= trb_next[h];
                for (int s = 0; s < 4; s++) begin
                    if(gate_kill[h][s]) state[h][s] <= RESULT;
                    else if(gate_open[h][s]) state[h][s] <= TRANSLATE;
                end
                if(take[h]) state[h][free_s[h]] <= (new_end[h])? RESULT : GATE;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < 4; s++) reply_q[h][s] <= '0;
        else begin
            if(cb_hit) reply_q[cb_h][cb_s] <= cb_reply;
            if(ab_hit) reply_q[ab_h][ab_s] <= ab_reply;
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(nb_hit[h]) reply_q[h][nb_s[h]] <= nb_reply[h];
                if(trb_hit[h] && trb_next[h] == RESULT) reply_q[h][trb_s[h]] <= trb_reply[h];
                for (int s = 0; s < 4; s++)
                    if(gate_kill[h][s]) reply_q[h][s] <= reply(op[h][s], NEO_STATUS_CANCELED, 64'(0));
                if(take[h] && new_end[h]) reply_q[h][free_s[h]] <= new_reply[h];
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < 4; s++) chunk_rsp[h][s] <= '0;
        else begin
            if(cb_hit) chunk_rsp[cb_h][cb_s] <= cb_chunk;
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(trb_hit[h] && trb_split[h]) chunk_rsp[h][trb_s[h]].split <= 1;
                if(take[h]) begin
                    chunk_rsp[h][free_s[h]]       <= '0;
                    chunk_rsp[h][free_s[h]].split <= new_split[h] && !new_kill[h] && !new_misalign[h];
                end
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < 4; s++) pa[h][s] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(trb_hit[h] && trb_next[h] inside {ACCESS, NC_ACCESS}) pa[h][trb_s[h]] <= tr_rsp_bits_i[h].pa;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < 4; s++) dead_q[h][s] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < 4; s++) begin
                    if(take[h] && free_s[h] == 2'(s))         dead_q[h][s] <= 0;
                    else if(state[h][s] != IDLE && kill[h][s]) dead_q[h][s] <= 1;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < 4; s++) begin
                    op[h][s]         <= '0;
                    chunk_kind[h][s] <= 0;
                end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(take[h]) begin
                    op[h][free_s[h]]         <= new_op[h];
                    chunk_kind[h][free_s[h]] <= take_chunk[h];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < 4; s++) chunk_req[h][s] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(take_chunk[h]) chunk_req[h][free_s[h]] <= chunk_bits_i[h];
    end

endmodule
