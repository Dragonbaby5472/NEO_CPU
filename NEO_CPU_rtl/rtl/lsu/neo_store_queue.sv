// =====================================================================
// File        : neo_store_queue.sv
// Author      : Neo Tsai
// Description : Store queue: 32 uncommitted stores per hart.
//               * STA and STD arrive on independent lanes in any order and join on
//               {architectural id, memory_chunk}. When address and data are both
//               present (and no fault) the store reports PREPARED(head_ready). A
//               faulting address reports TERMINAL(FAULT) immediately.
//               * Head authorization (`authorize`) is accepted only for a prepared
//               store. The authorized store is handed to the committed-store buffer
//               (or `device_candidate` for non-zero PMA) in program order; only after
//               that hand-off are the single TERMINAL completion and the `authorized`
//               response sent, then the entry is freed.
//               * Forwarding: for every requested byte the youngest OLDER store of the
//               same hart that covers it supplies the data. Any older store whose
//               address is unknown, or whose matching data has not arrived, sets
//               wait_unknown. Stores already handed to the CSB are excluded (the CSB
//               forwards them). The answer is computed when the request is accepted.
//               * Flush removes younger/equal stores except an already authorized one.
//               * SENIOR: an ordinary scalar store (cacheable, one chunk, no deferred
//               dirty-bit update, not a hypervisor access) cannot fault once address
//               and data are present, so it reports TERMINAL(OK) right away instead of
//               PREPARED and retires with its group without a head service. The retire
//               bus authorizes it on the retirement edge (a senior store; rename then
//               counts it through senior_o instead of its released token); it is
//               handed to the committed-store buffer in program order like any
//               authorized store and leaves without an `authorized` response. Hand-off
//               waits until each hart's oldest store not yet handed off is authorized,
//               so a store authorized at the head never passes an older senior store
//               whose retirement has not been seen yet.
// Interface   : address / data lanes x2, forward x4, head authorize x2, committed
//               hand-off x2, device candidate x2, completions x2, dirty-bit
//               translation x2, retire.
// Note        : Entry field last is written but never read.
// =====================================================================
module neo_store_queue #(
    parameter int DEPTH             = 32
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

    // ========== Address / Data ==========
    input  logic                                         address_valid_i[0:1],
    input  neo_contract_types_pkg::neo_mem_op_t          address_bits_i[0:1],
    output logic                                         address_ready_o[0:1],
    input  logic                                         data_valid_i[0:1],
    input  neo_contract_types_pkg::neo_mem_op_t          data_bits_i[0:1],
    output logic                                         data_ready_o[0:1],

    // ========== Forward ==========
    input  logic                                         forward_valid_i[0:3],
    input  neo_contract_types_pkg::neo_forward_req_t     forward_bits_i[0:3],
    output logic                                         forward_ready_o[0:3],
    output logic                                         forwarded_valid_o[0:3],
    output neo_contract_types_pkg::neo_forward_rsp_t     forwarded_bits_o[0:3],
    input  logic                                         forwarded_ready_i[0:3],

    // ========== Authorize ==========
    input  logic                                         authorize_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_req_t        authorize_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         authorize_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         authorized_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t        authorized_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         authorized_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Committed Hand-off ==========
    output logic                                         committed_valid_o[0:1],
    output neo_contract_types_pkg::neo_data_write_req_t  committed_bits_o[0:1],
    input  logic                                         committed_ready_i[0:1],

    // ========== Dirty Bit Translation ==========
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         dirty_request_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_tlb_req_t         dirty_request_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         dirty_request_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         dirty_response_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_tlb_rsp_t         dirty_response_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         dirty_response_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Free / Empty ==========
    output logic [7:0]                                   free_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         empty_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Device Candidate ==========
    output logic                                         device_candidate_valid_o[0:1],
    output neo_contract_types_pkg::neo_mem_op_t          device_candidate_bits_o[0:1],
    input  logic                                         device_candidate_ready_i[0:1],

    // ========== Completion ==========
    output logic                                         complete_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_completion_t      complete_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         complete_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Forward Wait ==========
    // wait_unknown of the answer the forward request on this port would get now (same cycle, for the load pipelines'
    // hit decision; computed from the request, independent of its valid)
    output logic                                         forward_wait_o[0:3],
    // the youngest older store, when its matching data has not arrived (a cause of forward_wait_o), pc[16:1]: store-set
    // training of a load that was not predicted to wait (same cycle, from the request like forward_wait_o)
    output logic                                         forward_waiter_valid_o[0:3],
    output logic [15:0]                                  forward_waiter_pc_o[0:3],
    // retired instructions (SENIOR: authorizes the retired senior stores)
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // no retired store still waiting for its hand-off to the committed-store buffer (FENCE / AMO ordering)
    output logic                                         retired_empty_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // retired senior stores still held (rename counts them against its store capacity: their tokens left at retirement)
    output logic [5:0]                                   senior_o[0:neo_contract_types_pkg::NEO_HARTS-1]
);
    // Unknown older store address does not hold a load : load queue replays it if they overlap (store_resolved).
    // Completion lane : own hart has nothing -> take the next one of the partner hart (hart ^ 1), so one hart alone can
    // report 2 stores per cycle. With only 1 there is no slack, memcpy retirement stalls (ROB 65 -> 110).

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int IW = $clog2(DEPTH);

    typedef struct packed {
        neo_uop_id_t  id;
        logic [15:0]  chunk;
        logic [63:0]  pc;
        logic [2:0]   len;
        logic         a;        // address here
        logic         d;        // data here
        logic         f;        // fault
        logic         prep;     // PREPARED reported
        logic         auth;     // authorized
        logic         launched;
        logic         done;     // handed off
        logic         term;     // TERMINAL reported
        logic         authr;    // authorized response sent
        logic [55:0]  pa;
        logic [15:0]  be;
        logic [127:0] data;
        logic [7:0]   attr;
        neo_fault_t   fault;
        logic         last;     //not use
        logic         dirty;    // D bit must be checked again
        logic         hv;
        logic         split;    // crosses 16 bytes
        logic         sent0;    // first half sent
        logic         sen;      // senior
        logic [55:0]  pa2;
        logic [63:0]  va;
        logic [2:0]   size;
    } entry_t;

    // ========== Entries ==========
    logic   v_q[0:NEO_HARTS-1][0:DEPTH-1];
    entry_t e_q[0:NEO_HARTS-1][0:DEPTH-1];
    // ========== Age ==========
    // physical slot is not program order. Both directions are saved when the entry is new
    logic [DEPTH-1:0] younger_q[0:NEO_HARTS-1][0:DEPTH-1];
    logic [DEPTH-1:0] older_q[0:NEO_HARTS-1][0:DEPTH-1];
    logic             age_write[0:NEO_HARTS-1][0:DEPTH-1];
    logic [DEPTH-1:0] age_slot[0:NEO_HARTS-1][0:3];               // hart, arrival lane
    neo_uop_id_t      age_new_id[0:3];
    logic [2:0]       age_new_old[0:3][0:NEO_HARTS-1][0:DEPTH-1];
    logic [2:0]       age_new_new[0:3][0:3];
    // ========== Arrival ==========
    // lane 0,1 address, 2,3 data
    neo_mem_op_t      lane_op[0:3];
    logic             lane_v[0:3];
    logic [1:0]       lane_h[0:3];
    logic             lane_kill[0:3];
    logic [DEPTH-1:0] lane_hit[0:3];
    logic             lane_split[0:3];
    logic             arr_ok[0:3];
    logic             arr_new[0:3];
    logic [IW-1:0]    arr_slot[0:3];
    // ========== Forward ==========
    logic [15:0]      fwd_be2[0:NEO_HARTS-1][0:DEPTH-1];
    logic [127:0]     fwd_data0[0:NEO_HARTS-1][0:DEPTH-1];
    logic [127:0]     fwd_data2[0:NEO_HARTS-1][0:DEPTH-1];
    neo_forward_rsp_t forward_lookup[0:3];
    logic [16:0]      forward_waiter[0:3];
    logic             fv_q[0:3];
    neo_forward_rsp_t fq_q[0:3];
    // ========== Authorize ==========
    int               auth_pick[0:NEO_HARTS-1];      // -1 = none, same for the ones below
    logic             auth_open[0:NEO_HARTS-1];
    logic             auth_fire[0:NEO_HARTS-1];
    logic [31:0]      retire_seq[0:NEO_HARTS-1];
    logic             ret_mark[0:NEO_HARTS-1][0:DEPTH-1];
    logic             av_q[0:NEO_HARTS-1];
    neo_head_rsp_t    aq_q[0:NEO_HARTS-1];
    int               answer_pick[0:NEO_HARTS-1];
    logic             answer_go[0:NEO_HARTS-1];
    // ========== Dirty Bit ==========
    logic [1:0]       dirty_state_q[0:NEO_HARTS-1];  // 0 idle, 1 request, 2 wait
    logic [3:0]       dirty_byte_q[0:NEO_HARTS-1];
    logic [IW-1:0]    dirty_slot_q[0:NEO_HARTS-1];
    neo_tlb_req_t     dirty_req_q[0:NEO_HARTS-1];
    int               dirty_pick[0:NEO_HARTS-1];
    logic             dirty_start[0:NEO_HARTS-1];
    entry_t           dirty_e[0:NEO_HARTS-1];
    logic             dirty_rsp[0:NEO_HARTS-1];
    logic             dirty_live[0:NEO_HARTS-1];
    logic             dirty_ok[0:NEO_HARTS-1];
    logic             dirty_bad[0:NEO_HARTS-1];
    logic             dirty_more[0:NEO_HARTS-1];
    neo_fault_t       dirty_fault[0:NEO_HARTS-1];
    // ========== Hand-off ==========
    logic [1:0]          rr_q;
    logic [31:0]         ctag_q;
    logic                hand_held[0:NEO_HARTS-1];
    logic                hand_v[0:NEO_HARTS-1];
    logic [IW-1:0]       hand_i[0:NEO_HARTS-1];
    logic                hand_dev[0:NEO_HARTS-1];    // not normal memory
    logic                commit_fire[0:1];
    logic                dev_fire[0:1];
    logic [1:0]          commit_h[0:1];
    logic [IW-1:0]       commit_i[0:1];
    entry_t              commit_e[0:1];
    neo_data_write_req_t commit_req[0:1];
    neo_mem_op_t         dev_op[0:1];
    logic                second_q[0:1];
    logic                ov_q[0:1];
    neo_data_write_req_t oq_q[0:1];
    logic [1:0]          oh_q[0:1];
    logic [IW-1:0]       oi_q[0:1];
    logic                dv_q[0:1];
    neo_mem_op_t         dq_q[0:1];
    logic [1:0]          dh_q[0:1];
    logic [IW-1:0]       di_q[0:1];
    logic                commit_back[0:1];
    logic                commit_half[0:1];           // split, second half still to send
    logic                dev_back[0:1];
    // ========== Completion ==========
    logic [DEPTH-1:0]    cpl_pend[0:NEO_HARTS-1];
    logic                cpl_open[0:NEO_HARTS-1];
    int                  cpl_from[0:NEO_HARTS-1];    // which hart
    logic                cpl_go[0:NEO_HARTS-1];
    logic [IW-1:0]       cpl_i[0:NEO_HARTS-1];
    entry_t              cpl_e[0:NEO_HARTS-1];
    logic                cpl_fault[0:NEO_HARTS-1];
    logic                cpl_prep[0:NEO_HARTS-1];
    logic                cpl_sen[0:NEO_HARTS-1];
    logic                cv_q[0:NEO_HARTS-1];
    neo_completion_t     cq_q[0:NEO_HARTS-1];
    // ========== Status ==========
    logic [NEO_HARTS-1:0] busy_h;
    logic [NEO_HARTS-1:0] blocked_h;

    function automatic logic [127:0] aligned(input logic [127:0] d, input logic [55:0] pa);
        return d << (8 * int'(pa[3:0]));
    endfunction

    function automatic logic [15:0] second_be(input entry_t e);
        int n;
        n = (1 << int'(e.size)) - (16 - int'(e.va[3:0]));
        return 16'((17'd1 << n) - 1);
    endfunction

    function automatic logic [127:0] second_data(input entry_t e);
        return e.data >> (8 * (16 - int'(e.va[3:0])));
    endfunction

    // {a younger, a older, same}
    function automatic logic [2:0] compare_age(input neo_uop_id_t a, b);
        logic same_seq;
        same_seq = a.arch.seq == b.arch.seq;
        return {seq_younger(a.arch.seq, b.arch.seq) || (same_seq && a.part > b.part),
                seq_younger(b.arch.seq, a.arch.seq) || (same_seq && a.part < b.part),
                same_seq && a.part == b.part};
    endfunction

    function automatic logic only_one(input logic [DEPTH-1:0] value);
        return (|value) && !(|(value & (value - 1'b1)));
    endfunction

    // normal scalar store : cannot fault any more when address and data are here
    function automatic logic senior(input entry_t e);
        return e.chunk == 0 && e.attr == 0 && !e.dirty && !e.split && !e.hv;
    endfunction

    function automatic neo_completion_t completion(input entry_t e, input bit terminal,
                                                   input bit fault);
        neo_completion_t c;
        c         = '0;
        c.id      = e.id;
        c.id.part = e.id.part;
        if(!terminal) begin
            c.status         = NEO_STATUS_OK;
            c.kind           = NEO_COMPLETION_KIND_PREPARED;
            c.head_ready     = 1;
            c.needs_head     = 1;
            c.head_operation = NEO_HEAD_OP_STORE;
        end
        else begin
            c.kind          = NEO_COMPLETION_KIND_TERMINAL;
            c.status        = (fault)? NEO_STATUS_FAULT : NEO_STATUS_OK;
            c.fault         = (fault)? e.fault : neo_fault_t'('0);
            c.last_part     = 1;
            c.next_pc_valid = 1;
            c.next_pc       = e.pc + 64'(e.len);
        end
        return c;
    endfunction

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    // ========== Arrival ==========
    // STA and STD come in any order, find the same store by id + chunk
    always_comb begin
        for (int k = 0; k < 2; k++) begin
            lane_op[k]   = address_bits_i[k];
            lane_op[k+2] = data_bits_i[k];
            lane_v[k]    = address_valid_i[k] && init_done_o;
            lane_v[k+2]  = data_valid_i[k] && init_done_o;
        end
    end

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            lane_h[k]     = lane_op[k].op.id.arch.hart;
            lane_kill[k]  = killed(lane_op[k].op.id.arch, ctrl_flush_i[lane_h[k]], ctrl_flush_valid_i[lane_h[k]]);
            lane_split[k] = int'(lane_op[k].va[3:0]) + (1 << int'(lane_op[k].op.mem_size)) > 16;
        end
    end

    always_comb begin
        for (int k = 0; k < 4; k++)
            for (int i = 0; i < DEPTH; i++)
                lane_hit[k][i] = v_q[lane_h[k]][i] && e_q[lane_h[k]][i].id.arch == lane_op[k].op.id.arch &&
                    e_q[lane_h[k]][i].chunk == lane_op[k].op.memory_chunk;
    end

    // slot : same entry > same store new in this cycle (lane j) > free one. Later if wins
    always_comb begin
        logic [DEPTH-1:0] free_;
        for (int k = 0; k < 4; k++) begin
            arr_ok[k]   = 0;
            arr_new[k]  = 0;
            arr_slot[k] = 0;
            for (int i = 0; i < DEPTH; i++) free_[i] = !v_q[lane_h[k]][i];
            for (int j = 0; j < k; j++) if(arr_new[j] && lane_h[j] == lane_h[k]) free_[arr_slot[j]] = 0;
            for (int i = DEPTH - 1; i >= 0; i--)
                if(lane_v[k] && !lane_kill[k] && free_[i]) begin
                    arr_ok[k]   = 1;
                    arr_new[k]  = 1;
                    arr_slot[k] = IW'(i);
                end
            for (int j = k - 1; j >= 0; j--)
                if(lane_v[k] && !lane_kill[k] && arr_new[j] && lane_op[j].op.id.arch == lane_op[k].op.id.arch &&
                   lane_op[j].op.memory_chunk == lane_op[k].op.memory_chunk) begin
                    arr_ok[k]   = 1;
                    arr_new[k]  = 0;
                    arr_slot[k] = arr_slot[j];
                end
            for (int i = DEPTH - 1; i >= 0; i--)
                if(lane_v[k] && !lane_kill[k] && lane_hit[k][i]) begin
                    arr_ok[k]   = 1;
                    arr_new[k]  = 0;
                    arr_slot[k] = IW'(i);
                end
        end
    end

    // killed one is taken and dropped
    always_comb begin
        for (int k = 0; k < 2; k++) begin
            address_ready_o[k] = arr_ok[k] || (lane_v[k] && lane_kill[k]);
            data_ready_o[k]    = arr_ok[k+2] || (lane_v[k+2] && lane_kill[k+2]);
        end
    end

    // ========== Age Matrix ==========
    always_comb begin
        for (int k = 0; k < 4; k++) begin
            age_new_id[k]      = lane_op[k].op.id;
            age_new_id[k].part = 0;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 4; k++)
                for (int i = 0; i < DEPTH; i++)
                    age_slot[h][k][i] = arr_ok[k] && arr_new[k] && lane_h[k] == 2'(h) && arr_slot[k] == IW'(i);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < DEPTH; i++)
                age_write[h][i] = age_slot[h][0][i] || age_slot[h][1][i] || age_slot[h][2][i] || age_slot[h][3][i];
    end

    // compare with the arriving id, not with the picked slot (slot is late)
    always_comb begin
        for (int k = 0; k < 4; k++)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int j = 0; j < DEPTH; j++) age_new_old[k][h][j] = compare_age(age_new_id[k], e_q[h][j].id);
    end

    always_comb begin
        for (int k = 0; k < 4; k++)
            for (int m = 0; m < 4; m++) age_new_new[k][m] = compare_age(age_new_id[k], age_new_id[m]);
    end

    // [i][j] : j is younger / older than i. Three cases : i new, j new, both new
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) begin
                    younger_q[h][i] <= '0;
                    older_q[h][i]   <= '0;
                end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++)
                    for (int j = 0; j < DEPTH; j++)
                        if(age_write[h][i] || age_write[h][j]) begin
                            logic young_;
                            logic old_;
                            young_ = 0;
                            old_   = 0;
                            for (int k = 0; k < 4; k++) begin
                                if(age_slot[h][k][i] && !age_write[h][j]) begin
                                    young_ |= age_new_old[k][h][j][1] || (age_new_old[k][h][j][0] && j < i);
                                    old_   |= age_new_old[k][h][j][2] || (age_new_old[k][h][j][0] && j < i);
                                end
                                if(age_slot[h][k][j] && !age_write[h][i]) begin
                                    young_ |= age_new_old[k][h][i][2] || (age_new_old[k][h][i][0] && j < i);
                                    old_   |= age_new_old[k][h][i][1] || (age_new_old[k][h][i][0] && j < i);
                                end
                                for (int m = 0; m < 4; m++)
                                    if(age_slot[h][k][i] && age_slot[h][m][j]) begin
                                        young_ |= age_new_new[k][m][1] || (age_new_new[k][m][0] && j < i);
                                        old_   |= age_new_new[k][m][2] || (age_new_new[k][m][0] && j < i);
                                    end
                            end
                            younger_q[h][i][j] <= i != j && young_;
                            older_q[h][i][j]   <= i != j && old_;
                        end
    end

    // ========== Forward ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < DEPTH; i++) begin
                fwd_be2[h][i]   = second_be(e_q[h][i]);
                fwd_data0[h][i] = aligned(e_q[h][i].data, e_q[h][i].pa);
                fwd_data2[h][i] = second_data(e_q[h][i]);
            end
    end

    // each byte : the youngest older store that has it. Data not here / dirty store -> wait
    function automatic neo_forward_rsp_t lookup(input neo_forward_req_t q);
        neo_forward_rsp_t r;
        logic [DEPTH-1:0] older;
        logic [DEPTH-1:0] dirty;
        logic [DEPTH-1:0] same2;        // second half of a split store
        logic [DEPTH-1:0] match0;
        logic [DEPTH-1:0] match2;
        logic [DEPTH-1:0] need_;
        logic [DEPTH-1:0] have;
        logic [DEPTH-1:0] winner;
        logic [DEPTH-1:0] win_any;
        logic [127:0]     data_[0:DEPTH-1];
        r    = '0;
        r.id = q.id;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int i = 0; i < DEPTH; i++) begin
                older[i]  = q.id.arch.hart == 2'(h) && v_q[h][i] && !e_q[h][i].done &&
                    seq_younger(q.id.arch.seq, e_q[h][i].id.arch.seq);
                dirty[i]  = older[i] && e_q[h][i].dirty;
                same2[i]  = e_q[h][i].split && e_q[h][i].pa2[55:4] == q.pa[55:4];
                match0[i] = older[i] && !e_q[h][i].f && e_q[h][i].a && e_q[h][i].pa[55:4] == q.pa[55:4];
                match2[i] = older[i] && !e_q[h][i].f && e_q[h][i].a && same2[i] && !e_q[h][i].dirty;
                data_[i]  = (same2[i])? fwd_data2[h][i] : fwd_data0[h][i];
            end
            r.wait_unknown |= |dirty;
            win_any        = '0;
            for (int b = 0; b < 16; b++) begin
                for (int i = 0; i < DEPTH; i++) begin
                    need_[i] = q.byte_enable[b] &&
                        ((match0[i] && e_q[h][i].be[b]) || (match2[i] && fwd_be2[h][i][b]));
                    have[i]  = need_[i] && e_q[h][i].d;
                end
                for (int i = 0; i < DEPTH; i++) begin
                    winner[i]      = have[i] && !(|(have & younger_q[h][i]));
                    r.data[b*8+:8] |= data_[i][b*8+:8] & {8{winner[i]}};
                end
                r.wait_unknown  |= |(need_ & ~have);
                r.byte_valid[b] |= |winner;
                win_any         |= winner;
            end
            // all bytes from one store : tell which one (memory renaming check)
            if(q.id.arch.hart == 2'(h) && (|q.byte_enable) && only_one(win_any) &&
               (r.byte_valid & q.byte_enable) == q.byte_enable) begin
                r.supplier_valid = 1;
                for (int i = 0; i < DEPTH; i++) if(win_any[i]) r.supplier_seq = e_q[h][i].id.arch.seq[15:0];
            end
        end
        return r;
    endfunction

    // store set training : {valid, pc}. Only the youngest older store, when it covers a byte but has no data.
    // Waiting for a farther one is not trained, that is not the last store of the set
    function automatic logic [16:0] waiter(input neo_forward_req_t q);
        logic [16:0]      w;
        logic [DEPTH-1:0] older;
        logic             hit0;
        logic             hit2;
        w = '0;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int i = 0; i < DEPTH; i++)
                older[i] = v_q[h][i] && !e_q[h][i].done && seq_younger(q.id.arch.seq, e_q[h][i].id.arch.seq);
            for (int i = 0; i < DEPTH; i++) begin
                hit0 = e_q[h][i].pa[55:4] == q.pa[55:4] && (|(e_q[h][i].be & q.byte_enable));
                hit2 = e_q[h][i].split && !e_q[h][i].dirty && e_q[h][i].pa2[55:4] == q.pa[55:4] &&
                    (|(fwd_be2[h][i] & q.byte_enable));
                if(q.id.arch.hart == 2'(h) && older[i] && !(|(older & younger_q[h][i])) && !e_q[h][i].f &&
                   e_q[h][i].a && !e_q[h][i].d && (hit0 || hit2))
                    w = {1'b1, e_q[h][i].pc[16:1]};
            end
        end
        return w;
    endfunction

    always_comb begin
        for (int f = 0; f < 4; f++) forward_lookup[f] = lookup(forward_bits_i[f]);
    end

    always_comb begin
        for (int f = 0; f < 4; f++) forward_waiter[f] = waiter(forward_bits_i[f]);
    end

    always_comb begin
        for (int f = 0; f < 4; f++) begin
            forward_ready_o[f]        = init_done_o && (!fv_q[f] || forwarded_ready_i[f]);
            forward_wait_o[f]         = forward_lookup[f].wait_unknown;
            forward_waiter_valid_o[f] = forward_waiter[f][16];
            forward_waiter_pc_o[f]    = forward_waiter[f][15:0];
            forwarded_valid_o[f]      = fv_q[f];
            forwarded_bits_o[f]       = (fv_q[f])? fq_q[f] : '0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < 4; f++) fv_q[f] <= 0;
        else
            for (int f = 0; f < 4; f++) begin
                if(forward_valid_i[f] && forward_ready_o[f]) fv_q[f] <= 1;
                else if(forwarded_ready_i[f])                fv_q[f] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < 4; f++) fq_q[f] <= '0;
        else
            for (int f = 0; f < 4; f++) if(forward_valid_i[f] && forward_ready_o[f]) fq_q[f] <= forward_lookup[f];
    end

    // ========== Authorize ==========
    // head : this store is prepared, let it go
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            auth_pick[h] = -1;
            for (int i = DEPTH - 1; i >= 0; i--)
                if(v_q[h][i] && e_q[h][i].id.arch == authorize_bits_i[h].id && e_q[h][i].prep && !e_q[h][i].auth &&
                   !e_q[h][i].f)
                    auth_pick[h] = i;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            auth_open[h]         = !av_q[h] || authorized_ready_i[h];
            auth_fire[h]         = authorize_valid_i[h] && auth_open[h] && init_done_o && auth_pick[h] >= 0;
            authorize_ready_o[h] = auth_fire[h];
        end
    end

    // senior store : authorized when it retires (not younger than the last retired one)
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            retire_seq[h] = retire_bits_i[h].id[$unsigned(
                    3'(retire_bits_i[h].count == 0 ? 0 : int'(retire_bits_i[h].count) - 1))].seq;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < DEPTH; i++)
                ret_mark[h][i] = retire_valid_i[h] && retire_bits_i[h].count != 0 && v_q[h][i] && e_q[h][i].sen &&
                    !e_q[h][i].auth && !seq_younger(e_q[h][i].id.arch.seq, retire_seq[h]);
    end

    // answer to the head after the hand-off
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            answer_pick[h] = -1;
            for (int i = DEPTH - 1; i >= 0; i--)
                if(v_q[h][i] && e_q[h][i].done && !e_q[h][i].authr) answer_pick[h] = i;
            answer_go[h] = auth_open[h] && answer_pick[h] >= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) av_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(auth_open[h]) av_q[h] <= answer_go[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) aq_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(answer_go[h]) begin
                    aq_q[h]        <= '0;
                    aq_q[h].id     <= e_q[h][answer_pick[h][IW-1:0]].id.arch;
                    aq_q[h].status <= (e_q[h][answer_pick[h][IW-1:0]].f)? NEO_STATUS_FAULT : NEO_STATUS_OK;
                    aq_q[h].fault  <= e_q[h][answer_pick[h][IW-1:0]].fault;
                end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            authorized_valid_o[h] = av_q[h];
            authorized_bits_o[h]  = (av_q[h])? aq_q[h] : '0;
        end
    end

    // ========== Dirty Bit ==========
    // only after authorize : translate again (sets D), then hand off. Split store : byte by byte
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            dirty_pick[h] = -1;
            for (int i = DEPTH - 1; i >= 0; i--)
                if(v_q[h][i] && e_q[h][i].auth && e_q[h][i].dirty && !e_q[h][i].f) dirty_pick[h] = i;
            dirty_start[h] = dirty_state_q[h] == 0 && dirty_pick[h] >= 0;
        end
    end

    // retry / stale / context changed : not live, do it again
    always_comb begin
        neo_tlb_rsp_t r;
        for (int h = 0; h < NEO_HARTS; h++) begin
            r             = dirty_response_bits_i[h];
            dirty_e[h]    = e_q[h][dirty_slot_q[h]];
            dirty_rsp[h]  = dirty_state_q[h] == 2 && dirty_response_valid_i[h];
            dirty_live[h] = dirty_rsp[h] && r.status != NEO_STATUS_RETRY && r.status != NEO_STATUS_STALE &&
                r.ctx_version == context_i[h].ctx_version;
            dirty_ok[h]   = dirty_live[h] && r.status == NEO_STATUS_OK && !r.fault.valid && !r.dirty_deferred &&
                !(dirty_e[h].split && r.pma != 0);
            dirty_bad[h]  = dirty_live[h] && !dirty_ok[h];
            dirty_more[h] = dirty_ok[h] && dirty_e[h].split && int'(dirty_byte_q[h]) + 1 < (1 << int'(dirty_e[h].size));
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            dirty_fault[h] = dirty_response_bits_i[h].fault;
            if(!dirty_response_bits_i[h].fault.valid) begin
                dirty_fault[h].valid = 1;
                dirty_fault[h].cause = (dirty_e[h].split && dirty_response_bits_i[h].pma != 0)? 64'd6 : 64'd7;
                dirty_fault[h].tval  = dirty_e[h].va + 64'(dirty_byte_q[h]);
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) dirty_state_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(dirty_start[h])                                         dirty_state_q[h] <= 1;
                else if(dirty_state_q[h] == 1 && dirty_request_ready_i[h]) dirty_state_q[h] <= 2;
                else if(dirty_rsp[h])                                      dirty_state_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) dirty_byte_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(dirty_more[h])     dirty_byte_q[h] <= dirty_byte_q[h] + 1'b1;
                else if(dirty_rsp[h]) dirty_byte_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                dirty_slot_q[h] <= 0;
                dirty_req_q[h]  <= '0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(dirty_start[h]) begin
                    entry_t e;
                    e                             = e_q[h][dirty_pick[h][IW-1:0]];
                    dirty_slot_q[h]               <= IW'(dirty_pick[h]);
                    dirty_req_q[h]                <= '0;
                    dirty_req_q[h].tag            <= 32'h400;
                    dirty_req_q[h].id             <= e.id;
                    dirty_req_q[h].hart           <= 2'(h);
                    dirty_req_q[h].va             <= e.va + 64'(dirty_byte_q[h]);
                    dirty_req_q[h].size           <= (e.split)? 3'd0 : e.size;
                    dirty_req_q[h].access         <= 2'd2;
                    dirty_req_q[h].hv             <= e.hv;
                    dirty_req_q[h].ctx_version    <= context_i[h].ctx_version;
                    dirty_req_q[h].nonspeculative <= 1;
                end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            dirty_request_valid_o[h]  = dirty_state_q[h] == 1;
            dirty_request_bits_o[h]   = (dirty_state_q[h] == 1)? dirty_req_q[h] : '0;
            dirty_response_ready_o[h] = dirty_state_q[h] == 2;
        end
    end

    // ========== Hand-off Pick ==========
    // each hart : its oldest store not sent yet, only when authorized. So the order is always program order
    always_comb begin
        logic [DEPTH-1:0] wait_;
        logic [DEPTH-1:0] win;
        for (int h = 0; h < NEO_HARTS; h++) begin
            hand_i[h] = '0;
            for (int i = 0; i < DEPTH; i++) wait_[i] = v_q[h][i] && !e_q[h][i].f && !e_q[h][i].launched;
            for (int i = 0; i < DEPTH; i++) begin
                win[i]    = wait_[i] && !(|(wait_ & older_q[h][i]));
                hand_i[h] |= IW'(i) & {IW{win[i]}};
            end
            hand_v[h]   = (|win) && e_q[h][hand_i[h]].auth && !e_q[h][hand_i[h]].dirty;
            hand_dev[h] = e_q[h][hand_i[h]].attr != 0;
        end
    end

    //一個hart同時只能有一個在output, 前一個走了才換下一個
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            hand_held[h] = 0;
            for (int o = 0; o < 2; o++) begin
                if(ov_q[o] && oh_q[o] == 2'(h) && !committed_ready_i[o])        hand_held[h] = 1;
                if(dv_q[o] && dh_q[o] == 2'(h) && !device_candidate_ready_i[o]) hand_held[h] = 1;
            end
        end
    end

    // two lanes, harts rotate, small k wins
    always_comb begin
        int h;
        h = 0;
        for (int o = 0; o < 2; o++) begin
            commit_fire[o] = 0;
            dev_fire[o]    = 0;
            commit_h[o]    = 0;
            commit_i[o]    = 0;
            for (int k = NEO_HARTS - 1; k >= 0; k--) begin
                h = (int'(rr_q) + k) % NEO_HARTS;
                if(hand_v[h] && !hand_held[h] && !(o == 1 && (commit_fire[0] || dev_fire[0]) && int'(commit_h[0]) == h) &&
                   (hand_dev[h] ? (!dv_q[o] || device_candidate_ready_i[o]) : (!ov_q[o] || committed_ready_i[o]))) begin
                    commit_fire[o] = !hand_dev[h];
                    dev_fire[o]    = hand_dev[h];
                    commit_h[o]    = 2'(h);
                    commit_i[o]    = hand_i[h];
                end
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rr_q <= 0;
        else
            for (int o = 0; o < 2; o++) if(commit_fire[o] || dev_fire[o]) rr_q <= neo_hart_next(commit_h[o]);
    end

    // ========== Committed Lanes ==========
    always_comb begin
        for (int o = 0; o < 2; o++) begin
            commit_e[o]               = e_q[commit_h[o]][commit_i[o]];
            commit_req[o]             = '0;
            commit_req[o].tag         = ctag_q + 32'(o);
            commit_req[o].id          = commit_e[o].id;
            commit_req[o].attributes  = commit_e[o].attr;
            commit_req[o].committed   = 1;
            commit_req[o].pa          = commit_e[o].pa;
            commit_req[o].data        = aligned(commit_e[o].data, commit_e[o].pa);
            commit_req[o].byte_enable = commit_e[o].be;
            if(commit_e[o].split && commit_e[o].sent0) begin
                commit_req[o].pa          = commit_e[o].pa2;
                commit_req[o].data        = second_data(commit_e[o]);
                commit_req[o].byte_enable = second_be(commit_e[o]);
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ctag_q <= 1;
        else        ctag_q <= ctag_q + 32'd2;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int o = 0; o < 2; o++) ov_q[o] <= 0;
        else
            for (int o = 0; o < 2; o++) begin
                if(commit_fire[o])            ov_q[o] <= 1;
                else if(committed_ready_i[o]) ov_q[o] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int o = 0; o < 2; o++) begin
                second_q[o] <= 0;
                oq_q[o]     <= '0;
                oh_q[o]     <= 0;
                oi_q[o]     <= 0;
            end
        else
            for (int o = 0; o < 2; o++)
                if(commit_fire[o]) begin
                    second_q[o] <= commit_e[o].sent0;
                    oq_q[o]     <= commit_req[o];
                    oh_q[o]     <= commit_h[o];
                    oi_q[o]     <= commit_i[o];
                end
    end

    always_comb begin
        for (int o = 0; o < 2; o++) begin
            committed_valid_o[o] = ov_q[o];
            committed_bits_o[o]  = (ov_q[o])? oq_q[o] : '0;
            commit_back[o]       = ov_q[o] && committed_ready_i[o];
            commit_half[o]       = commit_back[o] && e_q[oh_q[o]][oi_q[o]].split && !second_q[o];
        end
    end

    // ========== Device Lanes ==========
    always_comb begin
        for (int o = 0; o < 2; o++) begin
            dev_op[o]                 = '0;
            dev_op[o].op.id           = commit_e[o].id;
            dev_op[o].op.pc           = commit_e[o].pc;
            dev_op[o].op.fu           = NEO_FU_STA;
            dev_op[o].op.length_bytes = commit_e[o].len;
            dev_op[o].op.head_only    = 1;
            dev_op[o].pa              = commit_e[o].pa;
            dev_op[o].data            = aligned(commit_e[o].data, commit_e[o].pa);
            dev_op[o].byte_enable     = commit_e[o].be;
            dev_op[o].attributes      = commit_e[o].attr;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int o = 0; o < 2; o++) dv_q[o] <= 0;
        else
            for (int o = 0; o < 2; o++) begin
                if(dev_fire[o])                      dv_q[o] <= 1;
                else if(device_candidate_ready_i[o]) dv_q[o] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int o = 0; o < 2; o++) begin
                dq_q[o] <= '0;
                dh_q[o] <= 0;
                di_q[o] <= 0;
            end
        else
            for (int o = 0; o < 2; o++)
                if(dev_fire[o]) begin
                    dq_q[o] <= dev_op[o];
                    dh_q[o] <= commit_h[o];
                    di_q[o] <= commit_i[o];
                end
    end

    always_comb begin
        for (int o = 0; o < 2; o++) begin
            device_candidate_valid_o[o] = dv_q[o];
            device_candidate_bits_o[o]  = (dv_q[o])? dq_q[o] : '0;
            dev_back[o]                 = dv_q[o] && device_candidate_ready_i[o];
        end
    end

    // ========== Completion ==========
    // still to report : fault terminal, done terminal, prepared
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < DEPTH; i++)
                cpl_pend[h][i] = v_q[h][i] && ((e_q[h][i].a && e_q[h][i].f && !e_q[h][i].term) ||
                    (e_q[h][i].done && !e_q[h][i].term) ||
                    (e_q[h][i].a && e_q[h][i].d && !e_q[h][i].f && !e_q[h][i].prep));
    end

    // oldest of my hart. My hart is empty -> partner's oldest, or its second oldest when the partner lane takes the oldest
    always_comb begin
        logic             second;
        logic [DEPTH-1:0] pend;
        logic [DEPTH-1:0] old_;
        logic             win;
        for (int h = 0; h < NEO_HARTS; h++) cpl_open[h] = !cv_q[h] || complete_ready_i[h];
        for (int h = 0; h < NEO_HARTS; h++) begin
            cpl_from[h] = (|cpl_pend[h])? h : h ^ 1;
            second      = !(|cpl_pend[h]) && cpl_open[h^1];
            pend        = cpl_pend[cpl_from[h]];
            cpl_go[h]   = 0;
            cpl_i[h]    = '0;
            for (int i = 0; i < DEPTH; i++) begin
                old_ = pend & older_q[cpl_from[h]][i];
                win  = pend[i] && (second ? only_one(old_) : !(|old_));
                if(cpl_open[h] && win) begin
                    cpl_go[h] = 1;
                    cpl_i[h]  = IW'(i);
                end
            end
        end
    end

    // kind : fault > done > prepared
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            cpl_e[h]     = e_q[cpl_from[h]][cpl_i[h]];
            cpl_fault[h] = cpl_e[h].a && cpl_e[h].f && !cpl_e[h].term;
            cpl_prep[h]  = !cpl_fault[h] && !(cpl_e[h].done && !cpl_e[h].term);
            cpl_sen[h]   = cpl_prep[h] && senior(cpl_e[h]);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) cv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(cpl_open[h]) cv_q[h] <= cpl_go[h];
    end

    //senior直接回terminal
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) cq_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(cpl_go[h]) cq_q[h] <= completion(cpl_e[h], !cpl_prep[h] || cpl_sen[h], cpl_fault[h]);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            complete_valid_o[h] = cv_q[h];
            complete_bits_o[h]  = (cv_q[h])? cq_q[h] : '0;
        end
    end

    // ========== Entry Valid ==========
    // flush -> new -> release, later one wins. Authorized store is never flushed
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) v_q[h][i] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++)
                    if(v_q[h][i] && !e_q[h][i].auth &&
                       killed(e_q[h][i].id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h]))
                        v_q[h][i] <= 0;
            for (int k = 0; k < 4; k++) if(arr_ok[k] && arr_new[k]) v_q[lane_h[k]][arr_slot[k]] <= 1;
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++)
                    if(v_q[h][i] && ((e_q[h][i].done && e_q[h][i].term && e_q[h][i].authr) ||
                       (e_q[h][i].f && e_q[h][i].term && e_q[h][i].d && !e_q[h][i].auth)))
                        v_q[h][i] <= 0;
        end
    end

    // ========== Entry Data ==========
    // struct只能在一個always寫, 所以全部事件按順序放這裡, later one wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) e_q[h][i] <= '0;
        else begin
            // handed off
            for (int o = 0; o < 2; o++) begin
                if(commit_half[o]) begin
                    e_q[oh_q[o]][oi_q[o]].sent0    <= 1;
                    e_q[oh_q[o]][oi_q[o]].launched <= 0;
                end
                else if(commit_back[o]) e_q[oh_q[o]][oi_q[o]].done <= 1;
                if(dev_back[o]) e_q[dh_q[o]][di_q[o]].done <= 1;
            end
            // arrival : new entry is cleared first
            for (int k = 0; k < 4; k++) begin
                if(arr_ok[k] && arr_new[k]) begin
                    e_q[lane_h[k]][arr_slot[k]]         <= '0;
                    e_q[lane_h[k]][arr_slot[k]].id      <= lane_op[k].op.id;
                    e_q[lane_h[k]][arr_slot[k]].id.part <= 0; // STA part 0, STD part 1, entry uses 0
                    e_q[lane_h[k]][arr_slot[k]].chunk   <= lane_op[k].op.memory_chunk;
                end
                if(arr_ok[k]) begin
                    e_q[lane_h[k]][arr_slot[k]].pc   <= lane_op[k].op.pc;
                    e_q[lane_h[k]][arr_slot[k]].len  <= lane_op[k].op.length_bytes;
                    e_q[lane_h[k]][arr_slot[k]].last <= lane_op[k].op.last_part;
                end
                if(arr_ok[k] && k < 2) begin
                    e_q[lane_h[k]][arr_slot[k]].a     <= 1;
                    e_q[lane_h[k]][arr_slot[k]].pa    <= lane_op[k].pa;
                    e_q[lane_h[k]][arr_slot[k]].be    <= lane_op[k].byte_enable;
                    e_q[lane_h[k]][arr_slot[k]].attr  <= lane_op[k].attributes;
                    e_q[lane_h[k]][arr_slot[k]].split <= lane_split[k];
                    e_q[lane_h[k]][arr_slot[k]].dirty <= lane_op[k].dirty_deferred || lane_split[k];
                    e_q[lane_h[k]][arr_slot[k]].va    <= lane_op[k].va;
                    e_q[lane_h[k]][arr_slot[k]].size  <= lane_op[k].op.mem_size;
                    e_q[lane_h[k]][arr_slot[k]].hv    <= is_hlsv(lane_op[k].op.insn);
                end
                if(arr_ok[k] && k < 2 && lane_op[k].fault.valid) begin
                    e_q[lane_h[k]][arr_slot[k]].f     <= 1;
                    e_q[lane_h[k]][arr_slot[k]].fault <= lane_op[k].fault;
                end
                if(arr_ok[k] && k >= 2) begin
                    e_q[lane_h[k]][arr_slot[k]].d    <= 1;
                    e_q[lane_h[k]][arr_slot[k]].data <= lane_op[k].data;
                end
            end
            for (int h = 0; h < NEO_HARTS; h++) begin
                // authorize
                if(auth_fire[h]) e_q[h][auth_pick[h][IW-1:0]].auth <= 1;
                for (int i = 0; i < DEPTH; i++)
                    if(ret_mark[h][i]) begin
                        e_q[h][i].auth  <= 1;
                        e_q[h][i].authr <= 1;
                    end
                // dirty bit answer
                if(dirty_ok[h] && dirty_byte_q[h] == 0) begin
                    e_q[h][dirty_slot_q[h]].pa   <= dirty_response_bits_i[h].pa;
                    e_q[h][dirty_slot_q[h]].attr <= dirty_response_bits_i[h].pma;
                end
                if(dirty_ok[h] && dirty_e[h].split && int'(dirty_byte_q[h]) == 16 - int'(dirty_e[h].va[3:0]))
                    e_q[h][dirty_slot_q[h]].pa2 <= dirty_response_bits_i[h].pa;
                if(dirty_bad[h] || (dirty_ok[h] && !dirty_more[h])) e_q[h][dirty_slot_q[h]].dirty <= 0;
                if(dirty_bad[h]) begin
                    e_q[h][dirty_slot_q[h]].f     <= 1;
                    e_q[h][dirty_slot_q[h]].done  <= 1;
                    e_q[h][dirty_slot_q[h]].fault <= dirty_fault[h];
                end
            end
            // launch
            for (int o = 0; o < 2; o++)
                if(commit_fire[o] || dev_fire[o]) e_q[commit_h[o]][commit_i[o]].launched <= 1;
            // reported
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(cpl_go[h] && cpl_prep[h])                  e_q[cpl_from[h]][cpl_i[h]].prep       <= 1;
                if(cpl_go[h] && (!cpl_prep[h] || cpl_sen[h])) e_q[cpl_from[h]][cpl_i[h]].term       <= 1;
                if(cpl_go[h] && cpl_sen[h])                   e_q[cpl_from[h]][cpl_i[h]].sen        <= 1;
                if(answer_go[h])                              e_q[h][answer_pick[h][IW-1:0]].authr <= 1;
            end
        end
    end

    // ========== Status ==========
    always_comb begin
        int n;
        for (int h = 0; h < NEO_HARTS; h++) begin
            n = 0;
            for (int i = 0; i < DEPTH; i++) if(v_q[h][i]) n++;
            free_o[h]  = 8'(DEPTH - n);
            empty_o[h] = (n == 0);
        end
    end

    // retired senior stores still here
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            retired_empty_o[h] = 1;
            senior_o[h]        = 0;
            for (int i = 0; i < DEPTH; i++) begin
                if(v_q[h][i] && e_q[h][i].auth)                  retired_empty_o[h] = 0;
                if(v_q[h][i] && e_q[h][i].sen && e_q[h][i].auth) senior_o[h] = senior_o[h] + 1'b1;
            end
        end
    end

    // ========== Quiesce / Flush ==========
    always_comb begin
        busy_h = '0;
        for (int h = 0; h < NEO_HARTS; h++) if(!empty_o[h] || dirty_state_q[h] != 0 || cv_q[h] || av_q[h]) busy_h[h] = 1;
        for (int o = 0; o < 2; o++) begin
            if(ov_q[o]) busy_h[oh_q[o]] = 1;
            if(dv_q[o]) busy_h[dh_q[o]] = 1;
        end
        for (int f = 0; f < 4; f++) if(fv_q[f]) busy_h[fq_q[f].id.arch.hart] = 1;
    end

    // no flush ack while an output register still has this hart
    always_comb begin
        blocked_h = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            if(ctrl_flush_valid_i[h] && (dirty_state_q[h] != 0 || cv_q[h] || av_q[h])) blocked_h[h] = 1;
        for (int o = 0; o < 2; o++) begin
            if(ov_q[o] && ctrl_flush_valid_i[oh_q[o]]) blocked_h[oh_q[o]] = 1;
            if(dv_q[o] && ctrl_flush_valid_i[dh_q[o]]) blocked_h[dh_q[o]] = 1;
        end
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy_h;

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked_h),
        .ack_o     (ctrl_flush_ack_o)
    );
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_store_queue_checks.svh"
`endif
`endif

endmodule
