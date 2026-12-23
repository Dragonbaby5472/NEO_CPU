// =====================================================================
// File        : neo_l1i.sv
// Author      : Neo Tsai
// Description : L1 instruction cache: 64 KiB, 16-way, 64-byte lines, 64 sets
//               (VA[11:6], PA[55:12]), two request lanes.
//               * VIPT: it reserves a miss slot for every accepted lookup using
//               ifetch's registered global credit. Stage A never stalls. A dedicated
//               one-cycle micro-TLB result supplies PA; fast misses free their
//               reservation without a cache response. The fetch unit retries
//               translation on its general port. Replays use registered candidates;
//               SRAM/fill/response conflicts retain them in the existing miss table,
//               never in an extra handshake stage.
//               * request -> tag stage -> synchronous SRAM -> response FIFO (falls
//               through when empty: earliest hit handshake 2 cycles after accept).
//               Four 1024x128 SP SRAMs hold each 512-bit line. One line read/cycle
//               serves both lanes when they hit that line; a refill reserves all
//               banks. The four arrays work as two independently
//               addressed 32-byte halves. Disjoint halves can serve different lines
//               together; overlapping requests share only an identical line, otherwise
//               replay. A span across bit5 reserves both halves. Bank choices use q
//               metadata, tag/fast PA only qualifies final service.
//               * response_bypass/owner describe a registered SRAM return into an
//               empty response FIFO. ifetch uses this metadata to reserve a decode F
//               cell before the SRAM data arrives; no READY, response data or flush
//               enters that plan.
//               * Backend epoch cuts cancel unoffered old misses
//               through real CANCELED responses. Held lower requests and returning
//               data keep their immutable identity; leaders drain their memory
//               replies. This keeps wrong-path traffic from delaying quiescence and
//               never resets ifetch's credits on recovery.
//               * Misses use a 32-slot table. Slots for the same line merge: the first
//               slot sends one READ_SHARED (tag = its index); the answer is installed
//               and every waiting slot is re-injected into the lookup stage. A slot
//               that loses its line again before it is answered simply asks again.
//               * Error answers produce FAULT (cause 1) for every waiter, answers that
//               were overtaken by FENCE.I produce STALE (the fetch unit then asks
//               again).
//               * Probes: invalidating snoops (ReadUnique, CleanInvalid, MakeInvalid)
//               drop the line; the others leave it. Invalidation stales pending
//               cacheable fills; probes never wait for queued misses.
//               * Normal NC bypasses hits and allocation, with direct credited
//               response-FIFO delivery.
//               * FENCE.I (maintenance): flash-invalidates all lines and marks
//               outstanding misses stale.
//               * The cache never sends evictions: the directory above is allowed to
//               keep a stale sharer bit.
// Interface   : fetch requests / responses x2, line request / refill, probe, FENCE.I
//               maintenance, response bypass, micro-TLB fast result, block cut.
// =====================================================================
module neo_l1i #(
    parameter int NS                 = 32,
    parameter bit CANCEL_OLD_LOOKUPS = 1
) (
    // ========== Clock / Reset ==========
    input  logic                                          clk_i,
    input  logic                                          rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]  ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]  ctrl_quiescent_o,
    output logic                                          init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t            ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]  ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]  ctrl_flush_ack_o,

    // ========== Fetch Request / Response ==========
    input  logic                                          request_valid_i[0:1],
    input  neo_contract_types_pkg::neo_ifetch_cache_req_t request_bits_i[0:1],
    output logic                                          request_ready_o[0:1],
    output logic                                          response_valid_o[0:1],
    output neo_contract_types_pkg::neo_fetch_rsp_t        response_bits_o[0:1],
    input  logic                                          response_ready_i[0:1],
    // ========== Line Request / Refill ==========
    output logic                                          line_request_valid_o,
    output neo_contract_types_pkg::neo_line_req_t         line_request_bits_o,
    input  logic                                          line_request_ready_i,
    input  logic                                          line_response_valid_i,
    input  neo_contract_types_pkg::neo_line_rsp_t         line_response_bits_i,
    output logic                                          line_response_ready_o,
    // ========== Probe ==========
    input  logic                                          probe_valid_i,
    input  neo_contract_types_pkg::neo_probe_req_t        probe_bits_i,
    output logic                                          probe_ready_o,
    output logic                                          probe_response_valid_o,
    output neo_contract_types_pkg::neo_probe_rsp_t        probe_response_bits_o,
    input  logic                                          probe_response_ready_i,
    // ========== FENCE.I ==========
    input  logic                                          maintenance_valid_i,
    input  neo_contract_types_pkg::neo_head_req_t         maintenance_bits_i,
    output logic                                          maintenance_ready_o,
    output logic                                          maintained_valid_o,
    output neo_contract_types_pkg::neo_head_rsp_t         maintained_bits_o,
    input  logic                                          maintained_ready_i,
    // ========== Bypass / TLB / Cut ==========
    output logic                                          response_bypass_o[0:1],
    output neo_contract_types_pkg::neo_fetch_req_t        response_owner_o[0:1],
    input  neo_contract_types_pkg::neo_tlb_fast_t         fast_result_i[0:1],
    input  neo_contract_types_pkg::neo_context_t          context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_fetch_cut_t        block_cut_i
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int SETS    = 64;
    localparam int WAYS    = 16;
    localparam int TAG_W   = 44;
    localparam int SW      = (NS > 1)? $clog2(NS) : 1;
    localparam int INDEX_W = $clog2(NS);
    localparam int GEN_W   = 16 - INDEX_W;

    localparam logic [2:0] S_FREE = 0;
    localparam logic [2:0] S_NEW  = 1;      // miss, not sent yet
    localparam logic [2:0] S_SENT = 2;
    localparam logic [2:0] S_RE   = 3;      // look up again
    localparam logic [2:0] S_STG  = 4;      // in stage A
    localparam logic [2:0] S_VFY  = 5;      // tag check cycle

    // Flow
    // stage A : request + fast PA. Way predictor picks one way -> data read + tag row read
    // verify  : tag row == PA ? Right way -> data out. Other way -> train, replay. No line -> miss
    // tag RAM has two copies, one read port for each lane. Fill and probe borrow lane 1's port
    // ========== Lines ==========
    logic [WAYS-1:0]       tv_q[0:SETS-1];
    logic [43:0]           tg_q[0:SETS-1][0:WAYS-1];    // testbench view only
    logic [3:0]            rr_q[0:SETS-1];
    logic [7:0]            ut_q[0:SETS-1][0:WAYS-1];    // way predictor : va hash
    logic [WAYS-1:0]       uv_q[0:SETS-1];
    // ========== Stage A ==========
    logic                  accept[0:1];
    int                    accept_slot[0:1];
    logic                  sv_q[0:1];
    neo_ifetch_cache_req_t sq_q[0:1];
    int                    ss_q[0:1];
    neo_ifetch_cache_req_t primary[0:1];                // stage A request with its PA
    logic                  primary_clean[0:1];
    // ========== Miss Slots ==========
    logic [2:0]            ms_q[0:NS-1];                //slot state
    neo_ifetch_cache_req_t mr_q[0:NS-1];
    logic                  mx_q[0:NS-1];                // probe / FENCE.I hit it
    logic [1:0]            mf_q[0:NS-1];                // forced answer : 1 fault, 2 stale, 3 canceled
    logic                  mlead_q[0:NS-1];             // this slot sent the line request
    logic                  mlane_q[0:NS-1];
    logic [GEN_W-1:0]      mgen_q[0:NS-1];
    logic                  canceled_q[0:NS-1];
    logic                  cancel_hit[0:NS-1];
    logic                  cancel_now[0:NS-1];
    int                    free_slot[0:1];
    // ========== Replay Pick ==========
    int                    first_re[0:1];
    int                    second_re[0:1];
    neo_ifetch_cache_req_t pair_req;
    int                    pair_match;
    int                    turn[0:1];
    int                    replay[0:1];
    logic [1:0]            pair_bypass;                 // took the pair, not the rr one
    logic [1:0]            pair_bypass_q;
    logic [SW-1:0]         replay_rr_q[0:1];
    // ========== Lookup ==========
    neo_ifetch_cache_req_t qcandidate[0:1];             // before the fast PA
    neo_ifetch_cache_req_t candidate[0:1];
    int                    source_slot[0:1];
    logic                  active[0:1];
    logic [1:0]            force_code[0:1];
    logic                  forced[0:1];
    logic [5:0]            index_[0:1];
    logic [7:0]            hash_[0:1];
    logic                  pred_hit[0:1];
    logic [3:0]            way[0:1];
    logic                  tag_hit[0:1];                // can read data now
    logic                  imm_miss[0:1];               // NC, no tag check
    logic                  miss_now[0:1];
    logic                  launch[0:1];
    logic [1:0]            fault_grant;
    // ========== Tag Port ==========
    logic                  tag_busy[0:1];
    logic                  tag_re[0:1];
    logic [5:0]            tag_rset[0:1];
    logic [WAYS*TAG_W-1:0] tag_row[0:1];
    // ========== Data Banks ==========
    // bank 0 / 1 = low / high 32 bytes of a line
    logic [1:0]            read_need[0:1];
    logic                  qactive[0:1];
    logic                  qshare;                      // both lanes want the same line
    int                    bank_pick[0:1];
    logic [1:0]            data_grant;
    int                    data_pick;
    logic                  data_rr_q;
    logic [9:0]            data_bank_addr[0:1];
    logic [1:0]            data_bank_enable;
    logic [511:0]          data_out;
    // ========== Verify ==========
    logic [1:0]            data_pending_q;
    neo_ifetch_cache_req_t data_req_q[0:1];
    logic                  vv_q[0:1];
    logic [3:0]            vway_q[0:1];
    logic [SW-1:0]         vslot_q[0:1];
    logic                  vhit[0:1];
    logic [3:0]            vway[0:1];
    logic                  vok[0:1];
    logic                  vtrain[0:1];
    logic                  vmiss[0:1];
    // ========== Response ==========
    logic                  response_push[0:1];
    logic                  response_space[0:1];
    neo_fetch_rsp_t        response_data[0:1];
    logic [1:0]            response_count[0:1];
    logic                  rv_q[0:1];
    neo_fetch_rsp_t        rq_q[0:1];
    logic [1:0]            credits_q[0:1];
    // ========== Line Request ==========
    int                    line_pick;
    logic                  line_go;
    neo_ifetch_cache_req_t line_src;
    logic [SW-1:0]         line_rr_q;
    logic                  lv_q;
    neo_line_req_t         lq_q;
    // ========== Refill ==========
    logic                  arrival;
    logic                  nc_arrival;
    logic [SW-1:0]         arrival_slot;
    neo_ifetch_cache_req_t arrival_req;
    logic [49:0]           arrival_line;
    logic                  refill_done;                 // cacheable answer taken
    logic                  refill_killed;               // probe / FENCE.I at the same time
    logic                  want_fill;
    logic                  fill_row_ok;                 // tag row of this set was read
    logic                  fill_pre;
    logic                  fr_v_q;
    logic [5:0]            fr_set_q;
    logic                  fill_valid;
    logic [5:0]            fill_set;
    logic [3:0]            fill_way;
    // ========== Probe / FENCE.I ==========
    logic                  probe_go;
    logic                  probe_inval;
    logic                  pp_q;
    logic                  pp_row_q;                    // tag row is here
    neo_probe_req_t        pp_bits_q;
    logic                  pp_inval;
    logic                  probe_rd;
    logic [5:0]            probe_set;
    logic                  probe_hit;
    int                    probe_way;
    logic                  pv_q;
    neo_probe_rsp_t        pq_q;
    logic                  fence_now;
    logic                  mv_q;
    neo_head_rsp_t         mq_q;
    logic                  busy;

    // ========== Helpers ==========
    function automatic logic [7:0] va_hash(input logic [63:0] va); //way predictor hash
        return va[19:12] ^ va[27:20] ^ va[35:28];
    endfunction

    // flushed by the backend or by a fetch cut. Checked every cycle, the slot remembers it
    function automatic logic cut_request(input neo_ifetch_cache_req_t req);
        return CANCEL_OLD_LOOKUPS && ((ctrl_flush_valid_i[req.fetch.hart] &&
            req.fetch.epoch != ctrl_flush_i[req.fetch.hart].fetch_epoch) || fetch_cut_contains(req.fetch, block_cut_i));
    endfunction

    // same hart, context and 64B line, only from va
    function automatic logic same_va_line(input neo_ifetch_cache_req_t a, input neo_ifetch_cache_req_t b);
        return a.fetch.hart == b.fetch.hart && a.ctx_version == b.ctx_version && a.fetch.va[63:6] == b.fetch.va[63:6];
    endfunction

    // slot k waits for the same line already
    function automatic logic can_join(input int k, input logic [49:0] line);
        return (ms_q[k] == S_NEW || ms_q[k] == S_SENT) && mr_q[k].attributes == 0 && mr_q[k].pa[55:6] == line && !mx_q[k];
    endfunction

    // forced code of a slot when the refill comes
    function automatic logic [1:0] refill_code(input logic killed_);
        if(line_response_bits_i.status != NEO_STATUS_OK) return 2'd1;
        return (killed_ || refill_killed)? 2'd2 : 2'd0;
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack #(
        .TRACK_TRANSACTION (1)
    ) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i       (ctrl_flush_valid_i),
        .transaction_i (neo_rtl_pkg::flush_transactions(ctrl_flush_i)),
        .blocked_i     ('0),
        .ack_o         (ctrl_flush_ack_o)
    );

    // ========== Accept ==========
    // ifetch has a credit, so a slot is always free
    always_comb begin
        free_slot[0] = -1;
        free_slot[1] = -1;
        for (int s = NS - 1; s >= 0; s--)
            if(ms_q[s] == S_FREE) begin
                free_slot[1] = free_slot[0];
                free_slot[0] = s;
            end
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            request_ready_o[l] = init_done_o;
            accept[l]          = request_valid_i[l] && request_ready_o[l];
            accept_slot[l]     = (l == 1 && request_valid_i[0])? free_slot[1] : free_slot[0];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) sv_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++) sv_q[l] <= accept[l];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) begin
                sq_q[l] <= '0;
                ss_q[l] <= 0;
            end
        else
            for (int l = 0; l < 2; l++)
                if(accept[l]) begin
                    sq_q[l] <= request_bits_i[l];
                    ss_q[l] <= accept_slot[l];
                end
    end

    // virtual lookup : PA comes from the micro TLB now
    always_comb begin
        logic fast_ok;
        for (int l = 0; l < 2; l++) begin
            fast_ok = fast_result_i[l].valid && fast_result_i[l].fast_hit && fast_result_i[l].id == sq_q[l].fetch.tag &&
                fast_result_i[l].hart == sq_q[l].fetch.hart && fast_result_i[l].ctx_version == sq_q[l].ctx_version &&
                context_i[sq_q[l].fetch.hart].ctx_version == sq_q[l].ctx_version;
            primary_clean[l] = sv_q[l] && (!sq_q[l].virtual_lookup || fast_ok);
            primary[l]       = sq_q[l];
            if(sq_q[l].virtual_lookup) begin
                primary[l].pa         = fast_result_i[l].pa;
                primary[l].attributes = fast_result_i[l].attributes;
            end
            primary[l].virtual_lookup = 0;
        end
    end

    // ========== Replay Pick ==========
    // first and second waiting replay of each lane
    always_comb begin
        int s;
        s = 0;
        for (int l = 0; l < 2; l++) begin
            first_re[l]  = -1;
            second_re[l] = -1;
            for (int off = 0; off < NS; off++) begin
                s = (int'(replay_rr_q[l]) + off) % NS;
                if(ms_q[s] == S_RE && mlane_q[s] == 1'(l)) begin
                    if(first_re[l] < 0)       first_re[l]  = s;
                    else if(second_re[l] < 0) second_re[l] = s;
                end
            end
        end
    end

    // the other lane likes a replay of the same line as the pivot lane, one data read for two
    assign pair_req = (first_re[data_rr_q] >= 0)? mr_q[$unsigned(SW'(first_re[data_rr_q]))] : sq_q[data_rr_q];

    always_comb begin
        int k;
        k          = 0;
        pair_match = -1;
        for (int off = 0; off < NS; off++) begin
            k = (int'(replay_rr_q[!data_rr_q]) + off) % NS;
            if(pair_match < 0 && ms_q[k] == S_RE && mlane_q[k] == !data_rr_q && mf_q[k] == 0 && same_va_line(mr_q[k], pair_req))
                pair_match = k;
        end
    end

    // not twice in a row, or the rr one never goes
    always_comb begin
        logic other;
        other       = !data_rr_q;
        pair_bypass = 0;
        turn[0]     = first_re[0];
        turn[1]     = first_re[1];
        if(!pair_bypass_q[other] && pair_match >= 0 && first_re[other] != pair_match) begin
            turn[other]        = pair_match;
            pair_bypass[other] = 1;
        end
        else if(!pair_bypass_q[other] && pair_match < 0 && first_re[other] >= 0 && sv_q[other] &&
                same_va_line(sq_q[other], pair_req)) begin
            turn[other]        = -1;
            pair_bypass[other] = 1;
        end
    end

    // idle lane helps : takes a replay of the other lane
    always_comb begin
        int o;
        o         = 0;
        replay[0] = turn[0];
        replay[1] = turn[1];
        for (int l = 0; l < 2; l++) begin
            o = 1 - l;
            if(replay[l] < 0 && !sv_q[l] && !pair_bypass[l]) begin
                if(first_re[o] >= 0 && first_re[o] == replay[o] && !pair_bypass[o]) begin
                    replay[l] = first_re[o];
                    replay[o] = second_re[o];
                end
                else replay[l] = (first_re[o] >= 0 && first_re[o] != replay[o])? first_re[o] : second_re[o];
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) pair_bypass_q <= 0;
        else        pair_bypass_q <= pair_bypass;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) replay_rr_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++)
                if(active[l] && replay[l] >= 0 && !pair_bypass[l] && (launch[l] || fault_grant[l] || imm_miss[l]))
                    replay_rr_q[l] <= SW'(source_slot[l] + 1);
    end

    // ========== Lookup ==========
    // replay goes before the primary, the primary waits in its slot
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            source_slot[l] = (replay[l] >= 0)? replay[l] : ss_q[l];
            qcandidate[l]  = (replay[l] >= 0)? mr_q[$unsigned(SW'(replay[l]))] : sq_q[l];
            candidate[l]   = (replay[l] >= 0)? mr_q[$unsigned(SW'(replay[l]))] : primary[l];
            active[l]      = replay[l] >= 0 || primary_clean[l];
            force_code[l]  = (replay[l] >= 0)? mf_q[$unsigned(SW'(replay[l]))] : 2'd0;
            forced[l]      = force_code[l] != 0;
        end
    end

    // index and way do not wait for the fast PA
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            if(replay[l] >= 0)              index_[l] = mr_q[$unsigned(SW'(replay[l]))].pa[11:6];
            else if(sq_q[l].virtual_lookup) index_[l] = sq_q[l].fetch.va[11:6];
            else                            index_[l] = sq_q[l].pa[11:6];
            hash_[l] = va_hash(qcandidate[l].fetch.va);
        end
    end

    always_comb begin
        logic [WAYS-1:0] hit_vector;
        logic            win;
        for (int l = 0; l < 2; l++) begin
            for (int w = 0; w < WAYS; w++)
                hit_vector[w] = tv_q[index_[l]][w] && uv_q[index_[l]][w] && ut_q[index_[l]][w] == hash_[l];
            pred_hit[l] = |hit_vector;
            way[l]      = 0;
            for (int w = 0; w < WAYS; w++) begin
                win    = hit_vector[w] && !(|(hit_vector & ((WAYS'(1) << w) - WAYS'(1))));
                way[l] |= 4'(w) & {4{win}};
            end
        end
    end

    // no predicted way : only read the tags
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            tag_hit[l]  = pred_hit[l] && candidate[l].attributes == 0 && !tag_busy[l];
            imm_miss[l] = active[l] && !forced[l] && candidate[l].attributes != 0;
        end
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            launch[l]   = active[l] && !forced[l] && candidate[l].attributes == 0 && !fill_valid && !tag_busy[l] &&
                (pred_hit[l] ? data_grant[l] : 1'b1);
            miss_now[l] = imm_miss[l] && !fault_grant[l] && !launch[l];
        end
    end

    // answer known (fault / stale / canceled), no lookup
    always_comb begin
        for (int l = 0; l < 2; l++)
            fault_grant[l] = active[l] && forced[l] && credits_q[l] < 2 && !data_pending_q[l] &&
                !(nc_arrival && mlane_q[arrival_slot] == 1'(l));
    end

    // ========== Tag Port ==========
    assign tag_busy[0] = 0;
    assign tag_busy[1] = fill_pre || probe_rd;

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            tag_re[l]   = launch[l];
            tag_rset[l] = index_[l];
        end
        if(fill_pre) begin
            tag_re[1]   = 1;
            tag_rset[1] = fill_set;
        end
        else if(probe_rd) begin
            tag_re[1]   = 1;
            tag_rset[1] = pp_bits_q.pa[11:6];
        end
    end

    //tag 兩份 copy,一個lane一份
    neo_l1i_tag_ram #(
        .SETS  (SETS),
        .WAYS  (WAYS),
        .TAG_W (TAG_W)
    ) u_tags (
        .clk_i,
        .read_i      (tag_re),
        .read_set_i  (tag_rset),
        .read_row_o  (tag_row),
        .write_i     (fill_valid),
        .write_set_i (fill_set),
        .write_way_i (fill_way),
        .write_tag_i (arrival_req.pa[55:12])
    );

    // ========== Data Bank Plan ==========
    // bank choice only from registers. PA, tag hit and fill only gate the grant
    always_comb begin
        logic [5:0] offset_;
        for (int l = 0; l < 2; l++) begin
            offset_         = (qcandidate[l].virtual_lookup)? qcandidate[l].fetch.va[5:0] : qcandidate[l].pa[5:0];
            read_need[l][0] = !offset_[5];
            read_need[l][1] = offset_[5] || int'(offset_[4:0]) + int'(qcandidate[l].fetch.bytes) > 32;
            qactive[l]      = (replay[l] >= 0 || sv_q[l]) && !forced[l] && credits_q[l] < 2;
        end
    end

    assign qshare = (!qcandidate[0].virtual_lookup && !qcandidate[1].virtual_lookup &&
        qcandidate[0].pa[55:6] == qcandidate[1].pa[55:6]) || same_va_line(qcandidate[0], qcandidate[1]);

    always_comb begin
        int l;
        l = 0;
        for (int b = 0; b < 2; b++) begin
            bank_pick[b] = -1;
            for (int off = 0; off < 2; off++) begin
                l = (int'(data_rr_q) + off) % 2;
                if(bank_pick[b] < 0 && qactive[l] && read_need[l][b]) bank_pick[b] = l;
            end
        end
    end

    // owns every bank it needs, or shares the same line
    always_comb begin
        logic owns_;
        for (int l = 0; l < 2; l++) begin
            owns_ = 1;
            for (int b = 0; b < 2; b++)
                if(read_need[l][b])
                    owns_ &= bank_pick[b] == l || (bank_pick[b] >= 0 && qshare &&
                        candidate[l].pa[55:6] == candidate[bank_pick[b]].pa[55:6]);
            data_grant[l] = !fill_valid && active[l] && !forced[l] && tag_hit[l] && credits_q[l] < 2 && owns_ &&
                !(nc_arrival && mlane_q[arrival_slot] == 1'(l));
        end
    end

    always_comb begin
        if(data_grant[data_rr_q])       data_pick = int'(data_rr_q);
        else if(data_grant[!data_rr_q]) data_pick = int'(!data_rr_q);
        else                            data_pick = -1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)             data_rr_q <= 0;
        else if(data_pick >= 0) data_rr_q <= 1'(data_pick + 1);
    end

    always_comb begin
        for (int b = 0; b < 2; b++) begin
            data_bank_addr[b] = {fill_set, fill_way};
            if(!fill_valid && bank_pick[b] >= 0) data_bank_addr[b] = {index_[bank_pick[b]], way[bank_pick[b]]};
            data_bank_enable[b] = fill_valid || (data_grant[0] && read_need[0][b]) || (data_grant[1] && read_need[1][b]);
        end
    end

    for (genvar b = 0; b < 4; b++) begin : g_data
        neo_sram_sp #(
            .WORDS  (1024),
            .DATA_W (128)
        ) u_bank (
            .clk_i,
            .enable_i      (data_bank_enable[b/2]),
            .write_i       (fill_valid),
            .addr_i        (data_bank_addr[b/2]),
            .data_i        (line_response_bits_i.data[b*128+:128]),
            .byte_enable_i (16'hffff),
            .data_o        (data_out[b*128+:128])
        );
    end

    // ========== Verify ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            data_pending_q <= 0;
            for (int l = 0; l < 2; l++) begin
                vv_q[l]    <= 0;
                vway_q[l]  <= 0;
                vslot_q[l] <= 0;
            end
        end
        else begin
            data_pending_q <= data_grant;
            for (int l = 0; l < 2; l++) begin
                vv_q[l]    <= launch[l];
                vway_q[l]  <= way[l];
                vslot_q[l] <= SW'(source_slot[l]);
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) data_req_q[l] <= '0;
        else
            for (int l = 0; l < 2; l++) if(launch[l]) data_req_q[l] <= candidate[l];
    end

    always_comb begin
        logic [WAYS-1:0] hv;
        for (int l = 0; l < 2; l++) begin
            for (int w = 0; w < WAYS; w++)
                hv[w] = tv_q[data_req_q[l].pa[11:6]][w] && tag_row[l][w*TAG_W+:TAG_W] == data_req_q[l].pa[55:12];
            vhit[l] = |hv;
            vway[l] = 0;
            for (int w = WAYS - 1; w >= 0; w--) if(hv[w]) vway[l] = 4'(w);
            vok[l]    = vv_q[l] && data_pending_q[l] && vhit[l] && vway[l] == vway_q[l];
            vtrain[l] = vv_q[l] && !vok[l] && vhit[l];
            vmiss[l]  = vv_q[l] && !vok[l] && !vhit[l];
        end
    end

    // ========== Response ==========
    // SRAM data, NC refill data, or a forced answer
    always_comb begin
        logic [5:0] base;
        base = 0;
        for (int l = 0; l < 2; l++) begin
            response_push[l] = 0;
            response_data[l] = '0;
            if(data_pending_q[l]) begin
                base = data_req_q[l].pa[5:0];
                if(vok[l]) begin
                    response_push[l]         = 1;
                    response_data[l].request = data_req_q[l].fetch;
                    response_data[l].status  = NEO_STATUS_OK;
                    for (int b = 0; b < 32; b++)
                        if(b < int'(data_req_q[l].fetch.bytes)) begin
                            response_data[l].data[b*8+:8]  = data_out[(int'(base)+b)*8+:8];
                            response_data[l].byte_valid[b] = 1;
                        end
                end
            end
            else if(nc_arrival && line_response_ready_o && mlane_q[arrival_slot] == 1'(l)) begin
                base                     = arrival_req.pa[5:0];
                response_push[l]         = 1;
                response_data[l].request = arrival_req.fetch;
                response_data[l].status  = (mx_q[arrival_slot])? NEO_STATUS_STALE : line_response_bits_i.status;
                for (int b = 0; b < 32; b++)
                    if(line_response_bits_i.status == NEO_STATUS_OK && !mx_q[arrival_slot] && b < int'(arrival_req.fetch.bytes)) begin
                        response_data[l].data[b*8+:8]  = line_response_bits_i.data[(int'(base)+b)*8+:8];
                        response_data[l].byte_valid[b] = 1;
                    end
                if(line_response_bits_i.status inside {NEO_STATUS_FAULT, NEO_STATUS_FATAL}) begin
                    response_data[l].status      = NEO_STATUS_FAULT;
                    response_data[l].fault.valid = 1;
                    response_data[l].fault.cause = 1;
                    response_data[l].fault.tval  = arrival_req.fetch.va;
                end
            end
            else if(fault_grant[l]) begin
                response_push[l]         = 1;
                response_data[l].request = candidate[l].fetch;
                if(force_code[l] == 1) begin
                    response_data[l].status      = NEO_STATUS_FAULT;
                    response_data[l].fault.valid = 1;
                    response_data[l].fault.cause = 1;
                    response_data[l].fault.tval  = candidate[l].fetch.va;
                end
                else response_data[l].status = (force_code[l] == 3)? NEO_STATUS_CANCELED : NEO_STATUS_STALE;
            end
        end
    end

    for (genvar l = 0; l < 2; l++) begin : g_response
        neo_rv_fifo #(
            .WIDTH        ($bits(neo_fetch_rsp_t)),
            .DEPTH        (2),
            .FALL_THROUGH (1)
        ) u_fifo (
            .clk_i,
            .rst_ni,
            .push_valid_i (response_push[l]),
            .push_ready_o (response_space[l]),
            .push_bits_i  (response_data[l]),
            .pop_valid_o  (rv_q[l]),
            .pop_ready_i  (response_ready_i[l]),
            .pop_bits_o   (rq_q[l]),
            .count_o      (response_count[l])
        );
    end

    // bypass : SRAM data comes this cycle and the fifo is empty. Only register signals here
    for (genvar l = 0; l < 2; l++) begin : g_bypass_owner
        assign response_bypass_o[l] = data_pending_q[l] && response_count[l] == 0;
        assign response_owner_o[l]  = data_req_q[l].fetch;
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            response_valid_o[l] = rv_q[l];
            response_bits_o[l]  = (rv_q[l])? rq_q[l] : '0;
        end
    end

    // fifo places in use. Wrong way gives its place back
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) credits_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++)
                credits_q[l] <= credits_q[l] + 2'(data_grant[l] || (response_push[l] && !data_pending_q[l]))
                    - 2'(rv_q[l] && response_ready_i[l]) - 2'(data_pending_q[l] && !vok[l]);
    end

    // ========== Line Request ==========
    always_comb begin
        int s;
        s         = 0;
        line_pick = -1;
        for (int off = 0; off < NS; off++) begin
            s = (int'(line_rr_q) + off) % NS;
            if(line_pick < 0 && ms_q[s] == S_NEW) line_pick = s;
        end
    end

    assign line_src = mr_q[$unsigned(SW'(line_pick))];
    assign line_go  = (!lv_q || line_request_ready_i) && line_pick >= 0 && !canceled_q[$unsigned(SW'(line_pick))] &&
        !cut_request(line_src);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                   lv_q <= 0;
        else if(line_go)              lv_q <= 1;
        else if(line_request_ready_i) lv_q <= 0;
    end

    // tag = generation + slot, an old answer can not match
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            lq_q      <= '0;
            line_rr_q <= 0;
        end
        else if(line_go) begin
            lq_q             <= '0;
            lq_q.tag         <= {mgen_q[$unsigned(SW'(line_pick))] + GEN_W'(1), INDEX_W'(line_pick)};
            lq_q.origin_hart <= line_src.fetch.hart;
            lq_q.op          <= (line_src.attributes == 2)? NEO_LINE_OP_READ_NC : NEO_LINE_OP_READ_SHARED;
            lq_q.attributes  <= line_src.attributes;
            lq_q.pa          <= {line_src.pa[55:6], 6'b0};
            line_rr_q        <= SW'(line_pick + 1);
        end
    end

    assign line_request_valid_o = lv_q;
    assign line_request_bits_o  = (lv_q)? lq_q : '0;

    // ========== Refill ==========
    assign arrival_slot = line_response_bits_i.tag[SW-1:0];
    assign arrival_req  = mr_q[arrival_slot];
    assign arrival_line = arrival_req.pa[55:6];
    assign arrival      = line_response_valid_i && ms_q[arrival_slot] == S_SENT && mlead_q[arrival_slot] &&
        line_response_bits_i.tag[15:INDEX_W] == mgen_q[arrival_slot];
    assign nc_arrival    = arrival && arrival_req.attributes == 2;
    assign refill_done   = arrival && line_response_ready_o && !nc_arrival;
    assign refill_killed = (probe_inval && probe_bits_i.pa[55:6] == arrival_line) || fence_now;

    // before a fill, read the tag row of this set one cycle. The answer is held
    assign fill_set    = arrival_req.pa[11:6];
    assign want_fill   = arrival && !nc_arrival && line_response_bits_i.status == NEO_STATUS_OK && !mx_q[arrival_slot];
    assign fill_row_ok = fr_v_q && fr_set_q == fill_set;
    assign fill_pre    = init_done_o && want_fill && !fill_row_ok;
    assign fill_valid  = want_fill && line_response_ready_o && !refill_killed;

    always_comb begin
        line_response_ready_o = init_done_o;
        if(nc_arrival)
            line_response_ready_o = init_done_o && credits_q[mlane_q[arrival_slot]] < 2 &&
                !data_pending_q[mlane_q[arrival_slot]];
        if(want_fill && !fill_row_ok) line_response_ready_o = 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            fr_v_q   <= 0;
            fr_set_q <= 0;
        end
        else begin
            fr_v_q   <= fill_pre;
            fr_set_q <= fill_set;
        end
    end

    // way : same line first, then the lowest invalid, then round robin
    always_comb begin
        logic found;
        found    = 0;
        fill_way = rr_q[fill_set];
        for (int w = WAYS - 1; w >= 0; w--) if(!tv_q[fill_set][w]) fill_way = 4'(w);
        for (int w = 0; w < WAYS; w++)
            if(!found && tv_q[fill_set][w] && tag_row[1][w*TAG_W+:TAG_W] == arrival_req.pa[55:12]) begin
                fill_way = 4'(w);
                found    = 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < SETS; s++) rr_q[s] <= 0;
        end
        else if(fill_valid) rr_q[fill_set] <= fill_way + 4'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < SETS; s++) tv_q[s] <= 0;
        end
        else begin
            if(fill_valid)                        tv_q[fill_set][fill_way]                   <= 1;
            if(pp_row_q && probe_hit && pp_inval) tv_q[probe_set][$unsigned(4'(probe_way))] <= 0;
            for (int s = 0; s < SETS; s++) if(fence_now) tv_q[s] <= 0;
        end
    end

`ifndef SYNTHESIS
    always_ff @(posedge clk_i) begin
        if(rst_ni && fill_valid) tg_q[fill_set][fill_way] <= arrival_req.pa[55:12];
    end
`endif

    // ========== Way Predictor ==========
    // one hash only in one way. Train by verify or by a fill
    always_ff @(posedge clk_i or negedge rst_ni) begin
        logic [7:0] h;
        logic [5:0] set;
        if(!rst_ni) begin
            for (int s = 0; s < SETS; s++) uv_q[s] <= 0;
        end
        else begin
            for (int l = 0; l < 2; l++) begin
                set = data_req_q[l].pa[11:6];
                h   = va_hash(data_req_q[l].fetch.va);
                if(vtrain[l]) begin
                    for (int w = 0; w < WAYS; w++) if(ut_q[set][w] == h) uv_q[set][w] <= 0;
                    uv_q[set][vway[l]] <= 1;
                end
                else if(vmiss[l] && data_pending_q[l]) uv_q[set][vway_q[l]] <= 0;
            end
            h = va_hash(arrival_req.fetch.va);
            if(fill_valid) begin
                for (int w = 0; w < WAYS; w++) if(ut_q[fill_set][w] == h) uv_q[fill_set][w] <= 0;
                uv_q[fill_set][fill_way] <= 1;
            end
        end
    end

    // 沒有reset
    always_ff @(posedge clk_i) begin
        for (int l = 0; l < 2; l++)
            if(rst_ni && vtrain[l]) ut_q[data_req_q[l].pa[11:6]][vway[l]] <= va_hash(data_req_q[l].fetch.va);
        if(rst_ni && fill_valid) ut_q[fill_set][fill_way] <= va_hash(arrival_req.fetch.va);
    end

    // ========== Cancel ==========
    // flushed slot : answer CANCELED without memory. A leader waits for its line first
    always_comb begin
        logic resolved;
        logic stage_ok;
        for (int s = 0; s < NS; s++) begin
            resolved = 0;
            stage_ok = 0;
            for (int l = 0; l < 2; l++) begin
                if(active[l] && source_slot[l] == s && (launch[l] || fault_grant[l])) resolved = 1;
                if(vv_q[l] && int'(vslot_q[l]) == s && vok[l])                          resolved = 1;
                if(sv_q[l] && ss_q[l] == s && primary_clean[l])                         stage_ok = 1;
            end
            cancel_hit[s] = ms_q[s] != S_FREE && (canceled_q[s] || cut_request(mr_q[s]));
            cancel_now[s] = cancel_hit[s] && !resolved && (ms_q[s] == S_NEW || ms_q[s] == S_RE || ms_q[s] == S_VFY ||
                (ms_q[s] == S_SENT && !mlead_q[s]) || (ms_q[s] == S_STG && stage_ok));
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < NS; s++) canceled_q[s] <= 0;
        end
        else begin
            for (int l = 0; l < 2; l++)
                if(accept[l]) canceled_q[$unsigned(SW'(accept_slot[l]))] <= cut_request(request_bits_i[l]);
            for (int s = 0; s < NS; s++) if(cancel_hit[s]) canceled_q[s] <= 1;
        end
    end

    // ========== Miss Slot State ==========
    // later line wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        logic follow;
        if(!rst_ni) begin
            for (int s = 0; s < NS; s++) ms_q[s] <= S_FREE;
        end
        else begin
            for (int l = 0; l < 2; l++) begin
                if(sv_q[l]) ms_q[$unsigned(SW'(ss_q[l]))] <= (primary_clean[l])? S_RE : S_FREE;
                if(active[l] && fault_grant[l]) ms_q[$unsigned(SW'(source_slot[l]))] <= S_FREE;
                else if(active[l] && launch[l]) ms_q[$unsigned(SW'(source_slot[l]))] <= S_VFY;
                else if(miss_now[l]) begin
                    follow = 0;
                    for (int k = 0; k < NS; k++)
                        if(candidate[l].attributes == 0 && can_join(k, candidate[l].pa[55:6])) follow = 1;
                    if(refill_done && candidate[l].attributes == 0 && candidate[l].pa[55:6] == arrival_line)
                        ms_q[$unsigned(SW'(source_slot[l]))] <= S_RE;
                    else ms_q[$unsigned(SW'(source_slot[l]))] <= (follow)? S_SENT : S_NEW;
                end
                if(accept[l]) ms_q[$unsigned(SW'(accept_slot[l]))] <= S_STG;
            end
            // ----- verify -----
            // refill of the same line comes now -> just replay
            for (int l = 0; l < 2; l++) begin
                if(vok[l])         ms_q[vslot_q[l]] <= S_FREE;
                else if(vtrain[l]) ms_q[vslot_q[l]] <= S_RE;
                else if(vmiss[l]) begin
                    follow = 0;
                    for (int k = 0; k < NS; k++) if(can_join(k, data_req_q[l].pa[55:6])) follow = 1;
                    if(refill_done && data_req_q[l].pa[55:6] == arrival_line) ms_q[vslot_q[l]] <= S_RE;
                    else ms_q[vslot_q[l]] <= (follow)? S_SENT : S_NEW;
                end
            end
            // ----- line request, same line goes together -----
            if(line_go) begin
                ms_q[$unsigned(SW'(line_pick))] <= S_SENT;
                for (int k = 0; k < NS; k++)
                    if(ms_q[k] == S_NEW && k != line_pick && mr_q[k].attributes == 0 && line_src.attributes == 0 &&
                       mr_q[k].pa[55:6] == line_src.pa[55:6])
                        ms_q[k] <= S_SENT;
            end
            // ----- refill -----
            if(nc_arrival && line_response_ready_o) ms_q[arrival_slot] <= S_FREE;
            for (int k = 0; k < NS; k++)
                if(refill_done && ms_q[k] == S_SENT && mr_q[k].attributes == 0 && mr_q[k].pa[55:6] == arrival_line)
                    ms_q[k] <= S_RE;
            for (int s = 0; s < NS; s++) if(cancel_now[s]) ms_q[s] <= S_RE;
        end
    end

    // ========== Miss Slot Data ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < NS; s++) mr_q[s] <= '0;
        end
        else begin
            for (int l = 0; l < 2; l++) begin
                if(sv_q[l])     mr_q[$unsigned(SW'(ss_q[l]))]        <= primary[l];
                if(miss_now[l]) mr_q[$unsigned(SW'(source_slot[l]))] <= candidate[l];
                if(accept[l])   mr_q[$unsigned(SW'(accept_slot[l]))] <= request_bits_i[l];
            end
            for (int l = 0; l < 2; l++) if(vmiss[l]) mr_q[vslot_q[l]] <= data_req_q[l];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < NS; s++) mf_q[s] <= 0;
        end
        else begin
            for (int l = 0; l < 2; l++) begin
                if(sv_q[l]) mf_q[$unsigned(SW'(ss_q[l]))] <= 0;
                if(miss_now[l] && refill_done && candidate[l].attributes == 0 && candidate[l].pa[55:6] == arrival_line)
                    mf_q[$unsigned(SW'(source_slot[l]))] <= refill_code(mx_q[$unsigned(SW'(source_slot[l]))]);
                if(accept[l]) mf_q[$unsigned(SW'(accept_slot[l]))] <= 0;
            end
            for (int l = 0; l < 2; l++) begin
                if(vtrain[l]) mf_q[vslot_q[l]] <= 0;
                else if(vmiss[l] && refill_done && data_req_q[l].pa[55:6] == arrival_line)
                    mf_q[vslot_q[l]] <= refill_code(mx_q[vslot_q[l]]);
            end
            for (int k = 0; k < NS; k++)
                if(refill_done && ms_q[k] == S_SENT && mr_q[k].attributes == 0 && mr_q[k].pa[55:6] == arrival_line)
                    mf_q[k] <= (canceled_q[k] || cut_request(mr_q[k]))? 2'd3 : refill_code(mx_q[k]);
            for (int s = 0; s < NS; s++) if(cancel_now[s]) mf_q[s] <= 3;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < NS; s++) mlead_q[s] <= 0;
        end
        else begin
            for (int l = 0; l < 2; l++) begin
                if(miss_now[l]) mlead_q[$unsigned(SW'(source_slot[l]))] <= 0;
                if(accept[l])   mlead_q[$unsigned(SW'(accept_slot[l]))] <= 0;
            end
            for (int l = 0; l < 2; l++) if(vmiss[l]) mlead_q[vslot_q[l]] <= 0;
            if(line_go)                             mlead_q[$unsigned(SW'(line_pick))] <= 1;
            if(nc_arrival && line_response_ready_o) mlead_q[arrival_slot]              <= 0;
            for (int k = 0; k < NS; k++)
                if(refill_done && ms_q[k] == S_SENT && mr_q[k].attributes == 0 && mr_q[k].pa[55:6] == arrival_line)
                    mlead_q[k] <= 0;
            for (int s = 0; s < NS; s++) if(cancel_now[s]) mlead_q[s] <= 0;
        end
    end

    // probe or FENCE.I : data of this slot is old
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < NS; s++) mx_q[s] <= 0;
        end
        else begin
            for (int l = 0; l < 2; l++) if(accept[l]) mx_q[$unsigned(SW'(accept_slot[l]))] <= 0;
            for (int k = 0; k < NS; k++)
                if(ms_q[k] != S_FREE && (fence_now ||
                   (probe_inval && mr_q[k].attributes == 0 && mr_q[k].pa[55:6] == probe_bits_i.pa[55:6])))
                    mx_q[k] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < NS; s++) mlane_q[s] <= 0;
        else
            for (int l = 0; l < 2; l++) if(accept[l]) mlane_q[$unsigned(SW'(accept_slot[l]))] <= 1'(l);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < NS; s++) mgen_q[s] <= 0;
        end
        else if(line_go) mgen_q[$unsigned(SW'(line_pick))] <= mgen_q[$unsigned(SW'(line_pick))] + GEN_W'(1);
    end

    // ========== Probe ==========
    // take -> read the tag row -> answer and invalidate
    assign probe_ready_o          = init_done_o && !pv_q && !pp_q;
    assign probe_go               = probe_valid_i && probe_ready_o;
    assign probe_inval            = probe_go && (probe_bits_i.snoop inside {4'd7, 4'd9, 4'd13});
    assign pp_inval               = pp_bits_q.snoop inside {4'd7, 4'd9, 4'd13};
    assign probe_rd               = pp_q && !pp_row_q && !fill_pre && !fill_valid;
    assign probe_set              = pp_bits_q.pa[11:6];
    assign probe_response_valid_o = pv_q;
    assign probe_response_bits_o  = (pv_q)? pq_q : '0;

    always_comb begin
        probe_hit = 0;
        probe_way = 0;
        for (int w = 0; w < WAYS; w++)
            if(!probe_hit && tv_q[probe_set][w] && tag_row[1][w*TAG_W+:TAG_W] == pp_bits_q.pa[55:12]) begin
                probe_hit = 1;
                probe_way = w;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       pp_q <= 0;
        else if(pp_row_q) pp_q <= 0;
        else if(probe_go) pp_q <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       pp_row_q <= 0;
        else if(pp_row_q) pp_row_q <= 0;
        else if(probe_rd) pp_row_q <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       pp_bits_q <= '0;
        else if(probe_go) pp_bits_q <= probe_bits_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                     pv_q <= 0;
        else if(pp_row_q)               pv_q <= 1;
        else if(probe_response_ready_i) pv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) pq_q <= '0;
        else if(pp_row_q) begin
            pq_q         <= '0;
            pq_q.tag     <= pp_bits_q.tag;
            pq_q.status  <= NEO_STATUS_OK;
            pq_q.present <= probe_hit;
            pq_q.shared  <= probe_hit && !pp_inval;
        end
    end

    // ========== FENCE.I ==========
    assign maintenance_ready_o = init_done_o && !mv_q;
    assign fence_now           = maintenance_valid_i && maintenance_ready_o && maintenance_bits_i.operation == NEO_HEAD_OP_FENCE_I;
    assign maintained_valid_o  = mv_q;
    assign maintained_bits_o   = (mv_q)? mq_q : '0;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                         mv_q <= 0;
        else if(maintenance_valid_i && maintenance_ready_o) mv_q <= 1;
        else if(maintained_ready_i)                         mv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) mq_q <= '0;
        else if(maintenance_valid_i && maintenance_ready_o) begin
            mq_q           <= '0;
            mq_q.id        <= maintenance_bits_i.id;
            mq_q.status    <= NEO_STATUS_OK;
            mq_q.target_pc <= maintenance_bits_i.pc + 4;
        end
    end

    // ========== Quiesce ==========
    always_comb begin
        busy = lv_q || pv_q || mv_q || (|data_pending_q) || pp_q;
        for (int l = 0; l < 2; l++)  if(sv_q[l] || rv_q[l]) busy = 1;
        for (int s = 0; s < NS; s++) if(ms_q[s] != S_FREE)  busy = 1;
    end

    assign ctrl_quiescent_o = (busy)? '0 : ctrl_quiesce_req_i;

`ifndef SYNTHESIS
    initial assert (NS >= 4 && NS <= 128 && (NS & (NS - 1)) == 0)
        else $fatal(1, "VIPT reserved lookup slots must be a power of two in 4..128");
    always @(posedge clk_i) if(rst_ni && init_done_o) begin
        for (int l = 0; l < 2; l++) begin
            if(request_valid_i[l])
                assert (accept_slot[l] >= 0) else $fatal(1, "VIPT lookup without reserved miss-table credit");
            assert (credits_q[l] <= 2 && !(response_push[l] && !response_space[l]))
                else $fatal(1, "VIPT response reservation overrun");
            if(primary_clean[l] && sq_q[l].virtual_lookup)
                assert (primary[l].pa[11:0] == sq_q[l].fetch.va[11:0]) else $fatal(1, "VIPT translation page offset");
        end
    end
`endif
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_l1i_checks.svh"
`endif
`endif

endmodule
