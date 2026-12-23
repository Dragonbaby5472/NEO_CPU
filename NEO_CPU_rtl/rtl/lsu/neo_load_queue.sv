// =====================================================================
// File        : neo_load_queue.sv
// Author      : Neo Tsai
// Description : Load queue: 64 entries per hart. Interpretation of the channels used
//               here:
//               * enqueue  : a load that has been translated (pa, byte_enable valid)
//               and is being read; the entry starts RUN.
//               * response : completion report from the load pipe. OK/FAULT -> DONE
//               (data was read and may be stale if an older store resolves later),
//               RETRY/STALE -> REPLAY (re-issued below), CANCELED -> entry dropped.
//               * issue    : the oldest REPLAY entry of each hart goes back to the
//               load pipe (lane = hart).
//               * store_resolved : an older store address became known. The oldest
//               younger RUN/DONE load of the same hart whose bytes overlap the store
//               (same 16-byte chunk) raises `replay` (redirect to the load's PC,
//               inclusive cut, MEM_REPLAY). A load that was completely satisfied by
//               forwarding is still replayed (conservative).
//               * retire   : retired loads release their entries; flush releases
//               younger/equal entries. One replay is pending per hart; a
//               store_resolved that would raise a second one waits.
// Interface   : enqueue x4, replay issue x2, load pipe responses x4, resolved stores
//               x2, replay redirect x2, nuke, retire.
// Note        : An entry is dropped by flush, retire or a CANCELED answer.
// =====================================================================
module neo_load_queue #(
    parameter int DEPTH = 64
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Enqueue / Issue / Response ==========
    input  logic                                         enqueue_valid_i[0:3],
    input  neo_contract_types_pkg::neo_mem_op_t          enqueue_bits_i[0:3],
    output logic                                         enqueue_ready_o[0:3],
    output logic                                         issue_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_mem_op_t          issue_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         issue_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         response_valid_i[0:3],
    input  neo_contract_types_pkg::neo_data_rsp_t        response_bits_i[0:3],
    output logic                                         response_ready_o[0:3],

    // ========== Store Resolved ==========
    input  logic                                         store_resolved_valid_i[0:1],
    input  neo_contract_types_pkg::neo_mem_op_t          store_resolved_bits_i[0:1],
    output logic                                         store_resolved_ready_o[0:1],

    // ========== Replay ==========
    output logic                                         replay_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_redirect_t        replay_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         replay_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // the PC of the store whose resolved address raised the replay (store-set training)
    output logic [63:0]                                  replay_store_pc_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Memory Renaming / Nuke ==========
    // with a response: a renamed load's value differed from its renamed source. The entry raises a replay (redirect to
    // the load, inclusive) once its hart has none pending; replay_mr marks such a replay (no store-set training).
    input  logic                                         response_fail_i[0:3],
    output logic                                         replay_mr_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // a load unit's deadlock breaker (see neo_load_unit): raised as this hart's replay when none is pending
    input  logic                                         nuke_valid_i[0:3],
    input  neo_contract_types_pkg::neo_redirect_t        nuke_bits_i[0:3],

    // ========== Retire / Free ==========
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [7:0]                                   free_o[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int IW = $clog2(DEPTH);
    localparam logic [1:0] S_RUN = 0, S_DONE = 1, S_REPLAY = 2; //entry state
    typedef struct packed {
        neo_uop_id_t id;
        logic [63:0] pc;
        logic [2:0]  len;
        logic [15:0] history_token;
        logic [55:0] pa;
        logic [15:0] be;
        logic [7:0]  attr;
        logic [1:0]  st;
    } entry_t;

    // ========== Entries ==========
    logic                 v_q[0:NEO_HARTS-1][0:DEPTH-1];
    entry_t               e_q[0:NEO_HARTS-1][0:DEPTH-1];
    logic [DEPTH-1:0]     mm_q[0:NEO_HARTS-1];                    //value check failed, still owes a replay
    logic [DEPTH-1:0]     older_q[0:NEO_HARTS-1][0:DEPTH-1];      //[i][j] : j goes before i (older seq, then low slot)
    logic [DEPTH-1:0]     entry_kill[0:NEO_HARTS-1];
    logic [DEPTH-1:0]     retired[0:NEO_HARTS-1];

    // ========== Enqueue ==========
    logic [1:0]           enq_h[0:3];
    logic                 enq_dead[0:3];                          //flushed now, take it and drop
    logic [3:0]           enq_earlier[0:3];                       //lower lanes that need a slot of the same hart
    logic [DEPTH-1:0]     enq_free[0:3];
    logic [DEPTH-1:0]     enq_select[0:3];
    logic                 enq_ok[0:3];
    logic                 enq_take[0:3];
    logic [IW-1:0]        enq_slot[0:3];
    logic [DEPTH-1:0]     allocation_slot[0:NEO_HARTS-1][0:3];
    logic [DEPTH-1:0]     age_write[0:NEO_HARTS-1];               //slot written now
    logic [1:0]           age_new_old[0:3][0:NEO_HARTS-1][0:DEPTH-1];
    logic [1:0]           age_new_new[0:3][0:3];

    // ========== Response ==========
    logic                 rsp_done[0:3];
    logic                 rsp_again[0:3];
    logic [DEPTH-1:0]     rsp_hit[0:3][0:NEO_HARTS-1];
    logic [DEPTH-1:0]     rsp_drop[0:NEO_HARTS-1];
    logic [DEPTH-1:0]     rsp_fail[0:NEO_HARTS-1];

    // ========== Issue Again ==========
    logic [DEPTH-1:0]     replay_candidate[0:NEO_HARTS-1];
    logic [DEPTH-1:0]     replay_select[0:NEO_HARTS-1];
    entry_t               replay_entry[0:NEO_HARTS-1];
    neo_mem_op_t          replay_op[0:NEO_HARTS-1];
    logic                 reissue[0:NEO_HARTS-1];
    logic [IW-1:0]        replay_slot[0:NEO_HARTS-1];
    logic                 iv_q[0:NEO_HARTS-1];
    neo_mem_op_t          iq_q[0:NEO_HARTS-1];

    // ========== Resolved Store ==========
    logic [1:0]           sr_h[0:1];
    logic                 sr_valid[0:1];
    logic                 sr_cross[0:1];                          //store goes over 16 byte
    logic [DEPTH-1:0]     resolved_candidate[0:1][0:NEO_HARTS-1];
    logic [DEPTH-1:0]     resolved_select[0:1][0:NEO_HARTS-1];
    entry_t               resolved_entry[0:1];
    logic                 sr_hit[0:1];
    logic                 sr_viol[0:1];

    // ========== Replay Redirect ==========
    logic [NEO_HARTS-1:0] sr_to[0:1];                             //violation of this hart
    logic                 taken_sr[0:NEO_HARTS-1];                //replay register used, up to this source
    logic                 taken_mm[0:NEO_HARTS-1];
    logic [DEPTH-1:0]     mm_ready[0:NEO_HARTS-1];
    logic [IW-1:0]        mm_slot[0:NEO_HARTS-1];
    logic                 mm_go[0:NEO_HARTS-1];
    entry_t               mm_entry[0:NEO_HARTS-1];
    logic                 nk_go[0:NEO_HARTS-1];
    neo_redirect_t        nk_r[0:NEO_HARTS-1];
    logic                 rv_q[0:NEO_HARTS-1];
    neo_redirect_t        rq_q[0:NEO_HARTS-1];
    logic [63:0]          rs_pc_q[0:NEO_HARTS-1];
    logic                 rmr_q[0:NEO_HARTS-1];

    // ========== Status ==========
    logic [DEPTH-1:0]     valid_bits[0:NEO_HARTS-1];
    int                   used[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] busy_h;
    logic [NEO_HARTS-1:0] blocked_h;

    // ========== Functions ==========
    //{a older, a younger}
    function automatic logic [1:0] compare_age(input logic [31:0] a, b);
        return {seq_younger(b,a), seq_younger(a,b)};
    endfunction

    //redirect to the load itself, the load is killed too
    function automatic neo_redirect_t load_redirect(input entry_t e);
        neo_redirect_t r;
        r                         = '0;
        r.id                      = e.id.arch;
        r.target                  = e.pc;
        r.kill_equal              = 1;
        r.reason                  = NEO_FLUSH_REASON_MEM_REPLAY;
        r.predictor.history_token = e.history_token;
        r.predictor.pc            = e.pc;
        return r;
    endfunction

    function automatic entry_t new_entry(input neo_mem_op_t m);
        entry_t e;
        e.id            = m.op.id;
        e.pc            = m.op.pc;
        e.len           = m.op.length_bytes;
        e.history_token = m.op.history_token;
        e.pa            = m.pa;
        e.be            = m.byte_enable;
        e.attr          = m.attributes;
        e.st            = S_RUN;
        return e;
    endfunction

    //j goes before i ? only used when i or j is written now
    function automatic logic goes_first(input int h, input int i, input int j);
        logic r;
        r = 0;
        for (int k = 0; k < 4; k++) begin
            //i new, j old
            if(allocation_slot[h][k][i] && !age_write[h][j])
                r |= age_new_old[k][h][j][0] || (!(|age_new_old[k][h][j]) && j < i);
            //i old, j new
            if(allocation_slot[h][k][j] && !age_write[h][i])
                r |= age_new_old[k][h][i][1] || (!(|age_new_old[k][h][i]) && j < i);
            //both new
            for (int m = 0; m < 4; m++)
                if(allocation_slot[h][k][i] && allocation_slot[h][m][j])
                    r |= age_new_new[k][m][0] || (!(|age_new_new[k][m]) && j < i);
        end
        return r;
    endfunction

    // ========== Enqueue ==========
    always_comb begin
        for (int l = 0; l < 4; l++) begin
            enq_h[l]    = enqueue_bits_i[l].op.id.arch.hart;
            enq_dead[l] = killed(enqueue_bits_i[l].op.id.arch, ctrl_flush_i[enq_h[l]], ctrl_flush_valid_i[enq_h[l]]);
        end
    end

    always_comb begin
        for (int l = 0; l < 4; l++) begin
            enq_earlier[l] = '0;
            for (int j = 0; j < l; j++) enq_earlier[l][j] = enqueue_valid_i[j] && enq_h[j] == enq_h[l] && !enq_dead[j];
        end
    end

    // lane takes the n-th free slot, n = how many lower lanes use the same hart
    always_comb begin
        for (int l = 0; l < 4; l++) begin
            for (int i = 0; i < DEPTH; i++) enq_free[l][i] = !v_q[enq_h[l]][i];
            for (int i = 0; i < DEPTH; i++)
                enq_select[l][i] = enq_free[l][i] &&
                    $countones(enq_free[l] & ((DEPTH'(1) << i) - DEPTH'(1))) == $countones(enq_earlier[l]);
        end
    end

    always_comb begin
        for (int l = 0; l < 4; l++) begin
            enq_slot[l] = '0;
            for (int i = 0; i < DEPTH; i++) enq_slot[l] |= IW'(i) & {IW{enq_select[l][i]}};
        end
    end

    // ready does not look at its own valid (load pipe offers only when it is taken)
    always_comb begin
        for (int l = 0; l < 4; l++) begin
            enq_ok[l]          = init_done_o && (|enq_select[l]) && !enq_dead[l];
            enqueue_ready_o[l] = init_done_o && ((|enq_select[l]) || enq_dead[l]);
            enq_take[l]        = enq_ok[l] && enqueue_valid_i[l];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 4; k++)
                for (int i = 0; i < DEPTH; i++)
                    allocation_slot[h][k][i] = enq_take[k] && enq_h[k] == 2'(h) && enq_slot[k] == IW'(i);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            age_write[h] = allocation_slot[h][0] | allocation_slot[h][1] | allocation_slot[h][2] | allocation_slot[h][3];
    end

    // ========== Age Matrix ==========
    always_comb begin
        for (int k = 0; k < 4; k++)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int j = 0; j < DEPTH; j++)
                    age_new_old[k][h][j] = compare_age(enqueue_bits_i[k].op.id.arch.seq, e_q[h][j].id.arch.seq);
    end

    always_comb begin
        for (int k = 0; k < 4; k++)
            for (int m = 0; m < 4; m++)
                age_new_new[k][m] = compare_age(enqueue_bits_i[k].op.id.arch.seq, enqueue_bits_i[m].op.id.arch.seq);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) older_q[h][i] <= '0;
        end
        else begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++)
                    for (int j = 0; j < DEPTH; j++)
                        if(age_write[h][i] || age_write[h][j]) older_q[h][i][j] <= i != j && goes_first(h, i, j);
        end
    end

    // ========== Response ==========
    always_comb begin
        for (int l = 0; l < 4; l++) begin
            response_ready_o[l] = init_done_o;
            rsp_done[l]         = response_bits_i[l].status inside {NEO_STATUS_OK, NEO_STATUS_FAULT};
            rsp_again[l]        = response_bits_i[l].status inside {NEO_STATUS_RETRY, NEO_STATUS_STALE};
        end
    end

    always_comb begin
        for (int l = 0; l < 4; l++)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++)
                    rsp_hit[l][h][i] = response_valid_i[l] && response_ready_o[l] && v_q[h][i] &&
                        response_bits_i[l].id.arch.hart == 2'(h) && e_q[h][i].id.arch == response_bits_i[l].id.arch;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            rsp_drop[h] = '0;
            for (int l = 0; l < 4; l++) if(!rsp_done[l] && !rsp_again[l]) rsp_drop[h] |= rsp_hit[l][h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            rsp_fail[h] = '0;
            for (int l = 0; l < 4; l++) if(response_fail_i[l]) rsp_fail[h] |= rsp_hit[l][h];
        end
    end

    // ========== Entries ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < DEPTH; i++)
                entry_kill[h][i] = killed(e_q[h][i].id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h]);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            retired[h] = '0;
            for (int k = 0; k < 8; k++)
                if(retire_valid_i[h] && k < int'(retire_bits_i[h].count))
                    for (int i = 0; i < DEPTH; i++)
                        if(e_q[h][i].id.arch == retire_bits_i[h].id[k]) retired[h][i] = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) v_q[h][i] <= 0;
        end
        else begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) begin
                    if(rsp_drop[h][i])                          v_q[h][i] <= 0;
                    else if(age_write[h][i])                    v_q[h][i] <= 1;
                    else if(entry_kill[h][i] || retired[h][i])  v_q[h][i] <= 0;
                end
        end
    end

    //order of the ifs matters, later one wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) e_q[h][i] <= '0;
        end
        else begin
            for (int l = 0; l < 4; l++) if(enq_take[l]) e_q[enq_h[l]][enq_slot[l]] <= new_entry(enqueue_bits_i[l]);
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) begin
                    for (int l = 0; l < 4; l++) begin
                        if(rsp_hit[l][h][i] && rsp_done[l])       e_q[h][i].st <= S_DONE;
                        else if(rsp_hit[l][h][i] && rsp_again[l]) e_q[h][i].st <= S_REPLAY;
                    end
                    if(reissue[h] && replay_slot[h] == IW'(i)) e_q[h][i].st <= S_RUN;
                end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) mm_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) begin
                    if(mm_go[h] && mm_slot[h] == IW'(i)) mm_q[h][i] <= 0;
                    else if(rsp_fail[h][i])              mm_q[h][i] <= 1;
                    else if(age_write[h][i])             mm_q[h][i] <= 0;
                end
    end

    // ========== Issue Again ==========
    //oldest REPLAY entry of each hart
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < DEPTH; i++) replay_candidate[h][i] = v_q[h][i] && e_q[h][i].st == S_REPLAY;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < DEPTH; i++)
                replay_select[h][i] = replay_candidate[h][i] && !(|(older_q[h][i] & replay_candidate[h]));
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            replay_slot[h] = '0;
            for (int i = 0; i < DEPTH; i++) if(replay_select[h][i]) replay_slot[h] |= IW'(i);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            replay_entry[h] = '0;
            for (int i = 0; i < DEPTH; i++) replay_entry[h] |= e_q[h][i] & {$bits(entry_t){replay_select[h][i]}};
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            replay_op[h]                  = '0;
            replay_op[h].op.id            = replay_entry[h].id;
            replay_op[h].op.pc            = replay_entry[h].pc;
            replay_op[h].op.length_bytes  = replay_entry[h].len;
            replay_op[h].op.history_token = replay_entry[h].history_token;
            replay_op[h].op.fu            = NEO_FU_LOAD;
            replay_op[h].pa               = replay_entry[h].pa;
            replay_op[h].byte_enable      = replay_entry[h].be;
            replay_op[h].attributes       = replay_entry[h].attr;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) reissue[h] = (!iv_q[h] || issue_ready_i[h]) && (|replay_select[h]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) iv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(reissue[h])            iv_q[h] <= 1;
                else if(issue_ready_i[h]) iv_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) iq_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(reissue[h]) iq_q[h] <= replay_op[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            issue_valid_o[h] = iv_q[h];
            issue_bits_o[h]  = (iv_q[h])? iq_q[h] : '0;
        end
    end

    // ========== Resolved Store ==========
    // find the oldest younger load that already read the same bytes
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            sr_h[l]     = store_resolved_bits_i[l].op.id.arch.hart;
            sr_valid[l] = store_resolved_valid_i[l] && init_done_o;
            sr_cross[l] = store_resolved_bits_i[l].op.fu == NEO_FU_STA &&
                int'(store_resolved_bits_i[l].va[3:0]) + (1 << int'(store_resolved_bits_i[l].op.mem_size)) > 16;
        end
    end

    always_comb begin
        logic same_byte;
        for (int l = 0; l < 2; l++)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) begin
                    same_byte = e_q[h][i].pa[55:4] == store_resolved_bits_i[l].pa[55:4] &&
                        (e_q[h][i].be & store_resolved_bits_i[l].byte_enable) != 0;
                    resolved_candidate[l][h][i] = sr_h[l] == 2'(h) && v_q[h][i] && e_q[h][i].st != S_REPLAY &&
                        seq_younger(e_q[h][i].id.arch.seq, store_resolved_bits_i[l].op.id.arch.seq) &&
                        (same_byte || sr_cross[l]);
                end
    end

    always_comb begin
        for (int l = 0; l < 2; l++)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++)
                    resolved_select[l][h][i] = resolved_candidate[l][h][i] && !(|(older_q[h][i] & resolved_candidate[l][h]));
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            resolved_entry[l] = '0;
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++)
                    resolved_entry[l] |= e_q[h][i] & {$bits(entry_t){resolved_select[l][h][i]}};
        end
    end

    // one replay per hart, lane 1 waits when lane 0 takes it
    always_comb begin
        sr_hit[0]  = |resolved_select[0][sr_h[0]];
        sr_hit[1]  = |resolved_select[1][sr_h[1]];
        sr_viol[0] = sr_valid[0] && sr_hit[0] && !rv_q[sr_h[0]];
        sr_viol[1] = sr_valid[1] && sr_hit[1] && !rv_q[sr_h[1]] && !(sr_viol[0] && sr_h[0] == sr_h[1]);
    end

    always_comb begin
        for (int l = 0; l < 2; l++) store_resolved_ready_o[l] = sr_valid[l] && (!sr_hit[l] || sr_viol[l]);
    end

    // ========== Replay Redirect ==========
    // order : store violation -> failed value check -> nuke
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int l = 0; l < 2; l++) sr_to[l][h] = sr_viol[l] && sr_h[l] == 2'(h);
            taken_sr[h] = rv_q[h] || sr_to[0][h] || sr_to[1][h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < DEPTH; i++) mm_ready[h][i] = mm_q[h][i] && v_q[h][i] && !entry_kill[h][i];
    end

    //lowest slot
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            mm_slot[h] = '0;
            for (int i = DEPTH - 1; i >= 0; i--) if(mm_ready[h][i]) mm_slot[h] = IW'(i);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            mm_go[h]    = (|mm_ready[h]) && !taken_sr[h];
            mm_entry[h] = e_q[h][mm_slot[h]];
            taken_mm[h] = taken_sr[h] || mm_go[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            nk_go[h] = 0;
            nk_r[h]  = '0;
            for (int u = 3; u >= 0; u--)
                if(nuke_valid_i[u] && nuke_bits_i[u].id.hart == 2'(h) && !taken_mm[h] &&
                   !killed(nuke_bits_i[u].id, ctrl_flush_i[h], ctrl_flush_valid_i[h])) begin
                    nk_go[h] = 1;
                    nk_r[h]  = nuke_bits_i[u];
                end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(sr_to[0][h] || sr_to[1][h] || mm_go[h] || nk_go[h]) rv_q[h] <= 1;
                else if(replay_ready_i[h])                             rv_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rq_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(mm_go[h])         rq_q[h] <= load_redirect(mm_entry[h]);
                else if(nk_go[h])    rq_q[h] <= nk_r[h];
                else if(sr_to[1][h]) rq_q[h] <= load_redirect(resolved_entry[1]);
                else if(sr_to[0][h]) rq_q[h] <= load_redirect(resolved_entry[0]);
            end
    end

    //PC of the store, for store set training
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rs_pc_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(sr_to[1][h])      rs_pc_q[h] <= store_resolved_bits_i[1].op.pc;
                else if(sr_to[0][h]) rs_pc_q[h] <= store_resolved_bits_i[0].op.pc;
            end
    end

    //1 : not a store violation, no training
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rmr_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(mm_go[h] || nk_go[h])            rmr_q[h] <= 1;
                else if(sr_to[0][h] || sr_to[1][h]) rmr_q[h] <= 0;
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            replay_valid_o[h]    = rv_q[h];
            replay_bits_o[h]     = (rv_q[h])? rq_q[h] : '0;
            replay_store_pc_o[h] = rs_pc_q[h];
            replay_mr_o[h]       = rmr_q[h];
        end
    end

    // ========== Status ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int i = 0; i < DEPTH; i++) valid_bits[h][i] = v_q[h][i];
            used[h]   = $countones(valid_bits[h]);
            free_o[h] = (DEPTH - used[h] > 255)? 8'd255 : 8'(DEPTH - used[h]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            busy_h[h]    = (|valid_bits[h]) || iv_q[h] || rv_q[h];
            blocked_h[h] = ctrl_flush_valid_i[h] && (iv_q[h] || rv_q[h]);
        end
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy_h;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked_h),
        .ack_o     (ctrl_flush_ack_o)
    );
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_load_queue_checks.svh"
`endif
`endif

endmodule
