// =====================================================================
// File        : neo_prefetch.sv
// Author      : Neo Tsai
// Description : Physical, non-faulting L2 prefetch interposer. No L1 allocation or
//               demand credit. Four slots: <=2 per I/D kind and <=2 per slice,
//               including held offers/replies. Accepted physical misses train a
//               registered, hart-private region detector.
// Interface   : demand line requests x6 pass through to lower x6, prefetch on lower 6,
//               PMP/PMA guard, counters.
// Note        : issued / useful / denied / rejected counter 在 hierarchy 那邊沒接
//               u_guard 只有 lane 0 有在用
// =====================================================================
module neo_prefetch #(
    parameter logic [55:0] PMA_LO[0:3]  = neo_mmu_pkg::DEFAULT_PMA_LO,
    parameter logic [55:0] PMA_HI[0:3]  = neo_mmu_pkg::DEFAULT_PMA_HI,
    parameter logic [7:0] PMA_ATTR[0:3] = neo_mmu_pkg::DEFAULT_PMA_ATTR,
    parameter logic [3:0] PMA_PERM[0:3] = neo_mmu_pkg::DEFAULT_PMA_PERM
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control / Context ==========
    input  logic                                         enable_i,
    input  logic                                         pause_i,
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] clear_i,
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [63:0]                                  pmp_config_i[0:neo_contract_types_pkg::NEO_HARTS*80-1],
    // ========== Invalidate ==========
    input  logic                                         invalidate_valid_i[0:3],
    input  logic [55:0]                                  invalidate_pa_i[0:3],
    // ========== Demand (pass through) ==========
    input  logic                                         request_valid_i[0:5],
    input  neo_contract_types_pkg::neo_line_req_t        request_i[0:5],
    output logic                                         request_ready_o[0:5],
    output logic                                         response_valid_o[0:5],
    output neo_contract_types_pkg::neo_line_rsp_t        response_o[0:5],
    input  logic                                         response_ready_i[0:5],
    // ========== Lower (6 = prefetch) ==========
    output logic                                         lower_valid_o[0:6],
    output neo_contract_types_pkg::neo_line_req_t        lower_o[0:6],
    input  logic                                         lower_ready_i[0:6],
    input  logic                                         lower_response_valid_i[0:6],
    input  neo_contract_types_pkg::neo_line_rsp_t        lower_response_i[0:6],
    output logic                                         lower_response_ready_o[0:6],
    // ========== Status / Counters ==========
    output logic                                         busy_o,
    output logic [31:0]                                  issued_o,
    output logic [31:0]                                  useful_o,
    output logic [31:0]                                  denied_o,
    output logic [31:0]                                  rejected_o
);
    import neo_contract_types_pkg::*;

    typedef enum logic [2:0] {
        FREE,
        CHECK,
        PMP_OFFER,
        PMP_WAIT,
        READY,
        OFFER,
        WAITING //等L2回
    } state_t;
    // t = {hart, kind}, kind 0 = I, 1 = D
    // ========== Slots ==========
    state_t               state_q[0:3];
    logic [49:0]          line_q[0:3];
    logic [1:0]           hart_q[0:3];
    logic                 kind_q[0:3];
    logic                 dead_q[0:3];
    logic [15:0]          version_q[0:3];
    logic [2:0]           slot_t[0:3];
    logic                 slot_bad[0:3];      // killed / dead / invalidated
    logic                 slot_demand[0:3];   // demand already asks this line
    logic                 slot_cancel[0:3];
    // ========== Context ==========
    logic [15:0]          seen_version_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] kill;
    // ========== Regions ==========
    // 8 pages / hart / kind, direct mapped. SMT harts never share
    logic                 region_valid_q[0:7][0:7];
    logic [43:0]          page_q[0:7][0:7];
    logic [5:0]           last_q[0:7][0:7];
    logic signed [6:0]    stride_q[0:7][0:7];
    logic [1:0]           confidence_q[0:7][0:7];
    logic [1:0]           score_q[0:7];
    logic [5:0]           backoff_q[0:7];
    // ========== Training ==========
    logic                 train_v_q;
    logic                 train_kind_q;
    logic [1:0]           train_hart_q;
    logic [1:0]           train_rr_q;
    logic [49:0]          train_line_q;
    logic [15:0]          train_version_q;
    int                   observe;            // -1 = none
    logic [1:0]           observe_hart;
    logic                 observe_go;
    logic                 train_go;
    logic [2:0]           tt;                 // t of training
    logic [2:0]           te;                 // page entry
    logic                 page_hit;
    logic signed [6:0]    delta;
    logic signed [8:0]    use_stride;         // 0 = no prefetch
    logic                 new_v[0:1];
    logic [1:0]           new_slot[0:1];
    logic [49:0]          new_line[0:1];
    // ========== History ==========
    // recent issued / denied lines : stop duplicates, and tell if a prefetch was useful
    logic                 history_valid_q[0:31];
    logic                 history_denied_q[0:31];
    logic [49:0]          history_line_q[0:31];
    logic [2:0]           history_owner_q[0:31];
    logic [7:0]           age_q[0:31];
    logic [4:0]           history_next_q;
    logic                 history_old[0:31];
    logic                 history_kill[0:31];
    logic                 history_useful[0:31];
    logic                 useful;
    logic                 hist_wr;
    logic                 hist_denied;
    logic [1:0]           hist_slot;
    // ========== PMP Guard ==========
    logic [1:0]           check_rr_q;
    int                   check_pick;         // -1 = none
    logic                 check_go;
    logic                 guard_v_q;
    logic [1:0]           guard_slot_q;
    neo_pmp_req_t         guard_q;
    logic                 guard_take;
    logic [1:0]           pmp_slot;
    logic                 pmp_ok;
    logic                 pmp_deny;
    logic                 gv[0:7];
    logic                 gr[0:7];
    logic                 gdv[0:7];
    logic                 gdr[0:7];
    neo_pmp_req_t         gb[0:7];
    neo_tlb_rsp_t         gdb[0:7];
    neo_flush_t           no_flush[0:NEO_HARTS-1];
    // ========== Offer ==========
    logic                 hold_q[0:1];        // one per kind
    logic [1:0]           hold_slot_q[0:1];
    logic [3:0]           cooldown_q;
    logic [1:0]           offer_rr_q;
    int                   offer_pick;         // -1 = none
    logic                 offer_go;
    logic                 any_demand;
    logic                 any_hold;
    logic                 send_go[0:1];
    logic                 send_ok[0:1];
    logic [1:0]           lower_slot;
    logic                 rsp_go;
    logic [1:0]           rsp_slot;
    logic                 rsp_bad;

    function automatic logic invalidated(input logic [49:0] line_, input logic v[0:3], input logic [55:0] pa[0:3]);
        for (int i = 0; i < 4; i++) if(v[i] && pa[i][55:6] == line_) return 1;
        return 0;
    endfunction

    // ========== Pass Through ==========
    always_comb begin
        for (int c = 0; c < 6; c++) begin
            request_ready_o[c]  = lower_ready_i[c];
            response_valid_o[c] = lower_response_valid_i[c];
            response_o[c]       = lower_response_i[c];
        end
    end

    //0~5 demand, 6 prefetch
    assign any_hold   = hold_q[0] || hold_q[1];
    assign lower_slot = hold_slot_q[hold_q[1]];

    always_comb begin
        for (int c = 0; c < 6; c++) begin
            lower_valid_o[c]          = request_valid_i[c];
            lower_o[c]                = request_i[c];
            lower_response_ready_o[c] = response_ready_i[c];
        end
        lower_valid_o[6]          = any_hold;
        lower_o[6]                = '0;
        lower_response_ready_o[6] = 1;
        if(any_hold) begin
            lower_o[6].op          = NEO_LINE_OP_PREFETCH;
            lower_o[6].client      = 4'hf; //prefetch client
            lower_o[6].tag         = 16'hf000 + 16'(lower_slot);
            lower_o[6].pa          = {line_q[lower_slot], 6'b0};
            lower_o[6].origin_hart = hart_q[lower_slot];
        end
    end

    // ========== Kill / Cancel ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) kill[h] = clear_i[h] || context_i[h].ctx_version != seen_version_q[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) seen_version_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) seen_version_q[h] <= context_i[h].ctx_version;
    end

    always_comb begin
        for (int s = 0; s < 4; s++) begin
            slot_t[s]      = {hart_q[s], kind_q[s]};
            slot_bad[s]    = kill[hart_q[s]] || dead_q[s] || invalidated(line_q[s], invalidate_valid_i, invalidate_pa_i);
            slot_demand[s] = train_v_q && train_line_q == line_q[s];
        end
    end

    // cancel never takes back an offer, and the slot is not free until the response comes
    always_comb begin
        for (int s = 0; s < 4; s++)
            slot_cancel[s] = state_q[s] != FREE && (pause_i || kill[hart_q[s]] ||
                invalidated(line_q[s], invalidate_valid_i, invalidate_pa_i) ||
                (slot_demand[s] && (state_q[s] inside {CHECK, READY})) ||
                version_q[s] != context_i[hart_q[s]].ctx_version);
    end

    // ========== Training Input ==========
    // one demand per cycle, lane 0~2 rotate (0 = I, 1,2 = D). Small offset wins
    always_comb begin
        int c;
        c       = 0;
        observe = -1;
        for (int n = 2; n >= 0; n--) begin
            c = int'(train_rr_q) + n;
            if(c >= 3) c -= 3;
            if(request_valid_i[c[2:0]] && request_ready_o[c[2:0]] && request_i[c[2:0]].attributes == 0 &&
               request_i[c[2:0]].op == NEO_LINE_OP_READ_SHARED)
                observe = c;
        end
    end

    assign observe_hart = request_i[observe[2:0]].origin_hart;
    assign observe_go   = enable_i && !pause_i && observe >= 0 && !kill[observe_hart];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) train_v_q <= 0;
        else        train_v_q <= observe_go;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            train_kind_q    <= 0;
            train_hart_q    <= 0;
            train_line_q    <= 0;
            train_version_q <= 0;
            train_rr_q      <= 0;
        end
        else if(observe_go) begin
            train_kind_q    <= observe != 0;
            train_hart_q    <= observe_hart;
            train_line_q    <= request_i[observe[2:0]].pa[55:6];
            train_version_q <= context_i[observe_hart].ctx_version;
            train_rr_q      <= (observe == 2)? 2'd0 : 2'(observe + 1);
        end
    end

    // ========== Stride ==========
    // I : always next line. D : same stride seen enough times
    assign train_go = train_v_q && !kill[train_hart_q] && train_version_q == context_i[train_hart_q].ctx_version && !pause_i;
    assign tt       = {train_hart_q, train_kind_q};
    assign te       = train_line_q[8:6];
    assign page_hit = region_valid_q[tt][te] && page_q[tt][te] == train_line_q[49:6];
    assign delta    = $signed({1'b0, train_line_q[5:0]}) - $signed({1'b0, last_q[tt][te]});

    always_comb begin
        use_stride = 0;
        if(!train_kind_q) use_stride = 1;
        else if(page_hit && delta != 0 && delta == stride_q[tt][te] && confidence_q[tt][te] >= 2)
            use_stride = {{2{delta[6]}}, delta};
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < 8; t++)
                for (int e = 0; e < 8; e++) region_valid_q[t][e] <= 0;
        else begin
            if(train_go) region_valid_q[tt][te] <= 1;
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < 2; k++)
                    for (int e = 0; e < 8; e++) if(kill[h] || pause_i) region_valid_q[h*2+k][e] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < 8; t++)
                for (int e = 0; e < 8; e++) begin
                    page_q[t][e] <= 0;
                    last_q[t][e] <= 0;
                end
        else if(train_go) begin
            page_q[tt][te] <= train_line_q[49:6];
            last_q[tt][te] <= train_line_q[5:0];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < 8; t++)
                for (int e = 0; e < 8; e++) stride_q[t][e] <= 0;
        else if(train_go && !page_hit)  stride_q[tt][te] <= 0;
        else if(train_go && delta != 0) stride_q[tt][te] <= delta;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < 8; t++)
                for (int e = 0; e < 8; e++) confidence_q[t][e] <= 0;
        else if(train_go && !page_hit)                                confidence_q[tt][te] <= 0;
        else if(train_go && delta != 0 && delta != stride_q[tt][te])  confidence_q[tt][te] <= 1;
        else if(train_go && delta != 0 && confidence_q[tt][te] != 3)  confidence_q[tt][te] <= confidence_q[tt][te] + 1'b1;
    end

    // ========== New Prefetch ==========
    // up to 2 lines (stride x1, x2). Limit : 2 per kind, 2 per slice, only in the same page
    always_comb begin
        logic              used[0:3];
        logic [49:0]       taken_line[0:3];
        int                kinds[0:1];
        int                slices[0:1];
        int                free_;
        logic signed [8:0] next_;
        logic              duplicate_;
        next_      = 0;
        free_      = -1;
        duplicate_ = 0;
        for (int k = 0; k < 2; k++) begin
            kinds[k]  = 0;
            slices[k] = 0;
        end
        for (int s = 0; s < 4; s++) begin
            used[s]       = state_q[s] != FREE;
            taken_line[s] = line_q[s];
            if(used[s]) begin
                kinds[kind_q[s]]++;
                slices[line_q[s][0]]++;
            end
        end
        for (int d = 0; d < 2; d++) begin
            next_       = $signed({3'b0, train_line_q[5:0]}) + (d == 0 ? use_stride : (use_stride <<< 1));
            new_line[d] = {train_line_q[49:6], 6'(next_)};
            free_       = -1;
            duplicate_  = 0;
            for (int s = 3; s >= 0; s--) if(!used[s]) free_ = s;
            for (int s = 0; s < 4; s++) if(used[s] && taken_line[s] == new_line[d]) duplicate_ = 1;
            for (int n = 0; n < 32; n++)
                if(history_valid_q[n] && history_owner_q[n] == tt && history_line_q[n] == new_line[d]) duplicate_ = 1;
            new_slot[d] = free_[1:0];
            new_v[d]    = train_go && use_stride != 0 && (d == 0 || score_q[tt] >= 2) && backoff_q[tt] == 0 &&
                next_ >= 0 && next_ < 64 && !invalidated(new_line[d], invalidate_valid_i, invalidate_pa_i) &&
                !duplicate_ && free_ >= 0 && kinds[train_kind_q] < 2 && slices[new_line[d][0]] < 2;
            if(new_v[d]) begin
                used[new_slot[d]]       = 1;
                taken_line[new_slot[d]] = new_line[d];
                kinds[train_kind_q]++;
                slices[new_line[d][0]]++;
            end
        end
    end

    // ========== PMP / PMA Guard ==========
    // whole 4 KiB page must be X (I) or R (D). hv=1 : no M-mode bypass for prefetch
    always_comb begin
        int s;
        s          = 0;
        check_pick = -1;
        for (int n = 3; n >= 0; n--) begin
            s = (int'(check_rr_q) + n) % 4;
            if(state_q[s[1:0]] == CHECK && !slot_bad[s[1:0]] && !slot_demand[s[1:0]]) check_pick = s;
        end
    end

    assign check_go   = !guard_v_q && check_pick >= 0 && !pause_i;
    assign guard_take = guard_v_q && gr[0];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)         guard_v_q <= 0;
        else if(check_go)   guard_v_q <= 1;
        else if(guard_take) guard_v_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            guard_q      <= '0;
            guard_slot_q <= 0;
            check_rr_q   <= 0;
        end
        else if(check_go) begin
            guard_q             <= '0;
            guard_q.tag         <= 32'(check_pick);
            guard_q.hart        <= hart_q[check_pick[1:0]];
            guard_q.pa          <= {line_q[check_pick[1:0]], 6'b0};
            guard_q.size        <= 6;
            guard_q.access      <= {1'b0, kind_q[check_pick[1:0]]};
            guard_q.hv          <= 1;
            guard_q.page_shift  <= 12;
            guard_q.ctx_version <= version_q[check_pick[1:0]];
            guard_slot_q        <= 2'(check_pick);
            check_rr_q          <= 2'(check_pick + 1);
        end
    end

    //只用lane 0
    always_comb begin
        for (int i = 0; i < 8; i++) begin
            gv[i]  = 0;
            gb[i]  = '0;
            gdr[i] = 1;
        end
        gv[0] = guard_v_q;
        gb[0] = guard_q;
        for (int h = 0; h < NEO_HARTS; h++) no_flush[h] = '0;
    end

    neo_pmp_pma #(
        .REG_LO   (PMA_LO),
        .REG_HI   (PMA_HI),
        .REG_ATTR (PMA_ATTR),
        .REG_PERM (PMA_PERM)
    ) u_guard (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i ('0),
        .ctrl_quiescent_o   (),
        .init_done_o        (),
        .ctrl_flush_i       (no_flush),
        .ctrl_flush_valid_i ('0),
        .ctrl_flush_ack_o   (),
        .request_valid_i    (gv),
        .request_bits_i     (gb),
        .request_ready_o    (gr),
        .response_valid_o   (gdv),
        .response_bits_o    (gdb),
        .response_ready_i   (gdr),
        .context_i,
        .pmp_config_i
    );

    assign pmp_slot = gdb[0].tag[1:0];
    assign pmp_ok   = gdb[0].status == NEO_STATUS_OK && gdb[0].pma == 0 && gdb[0].pmp_page_uniform &&
        gdb[0].pmp_perm[$unsigned({!kind_q[pmp_slot], 1'b0})] && !slot_bad[pmp_slot] &&
        version_q[pmp_slot] == context_i[hart_q[pmp_slot]].ctx_version && !pause_i;
    assign pmp_deny = gdv[0] && !pmp_ok;

    // ========== Offer ==========
    // never go in front of a demand
    always_comb begin
        any_demand = 0;
        for (int c = 0; c < 6; c++) if(request_valid_i[c]) any_demand = 1;
    end

    always_comb begin
        int s;
        s          = 0;
        offer_pick = -1;
        for (int n = 3; n >= 0; n--) begin
            s = (int'(offer_rr_q) + n) % 4;
            if(state_q[s[1:0]] == READY && backoff_q[slot_t[s[1:0]]] == 0 && !hold_q[kind_q[s[1:0]]] &&
               !slot_bad[s[1:0]] && !slot_demand[s[1:0]])
                offer_pick = s;
        end
    end

    assign offer_go = enable_i && !pause_i && !any_demand && !any_hold && cooldown_q == 0 && offer_pick >= 0;

    always_comb begin
        for (int c = 0; c < 2; c++) begin
            send_go[c] = hold_q[c] && lower_ready_i[6];
            send_ok[c] = send_go[c] && !slot_bad[hold_slot_q[c]];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < 2; c++) hold_q[c] <= 0;
        else begin
            if(offer_go) hold_q[kind_q[offer_pick[1:0]]] <= 1;
            for (int c = 0; c < 2; c++) if(send_go[c]) hold_q[c] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < 2; c++) hold_slot_q[c] <= 0;
        else if(offer_go) hold_slot_q[kind_q[offer_pick[1:0]]] <= 2'(offer_pick);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       offer_rr_q <= 0;
        else if(offer_go) offer_rr_q <= 2'(offer_pick + 1);
    end

    // bad score -> slow down
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) cooldown_q <= 0;
        else begin
            if(cooldown_q != 0) cooldown_q <= cooldown_q - 1'b1;
            if(offer_go)        cooldown_q <= (score_q[slot_t[offer_pick[1:0]]] == 0)? 4'd15 : 4'd3;
            for (int c = 0; c < 2; c++)
                if(send_go[c])  cooldown_q <= (score_q[slot_t[hold_slot_q[c]]] == 0)? 4'd15 : 4'd3;
        end
    end

    assign rsp_go   = lower_response_valid_i[6];
    assign rsp_slot = lower_response_i[6].tag[1:0];
    assign rsp_bad  = rsp_go && lower_response_i[6].status != NEO_STATUS_OK;

    // ========== Slot Registers ==========
    // later one wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 4; s++) state_q[s] <= FREE;
        else begin
            for (int d = 0; d < 2; d++) if(new_v[d]) state_q[new_slot[d]] <= CHECK;
            if(check_go)   state_q[check_pick[1:0]] <= PMP_OFFER;
            if(guard_take) state_q[guard_slot_q]    <= PMP_WAIT;
            if(gdv[0])     state_q[pmp_slot]        <= (pmp_ok)? READY : FREE;
            if(offer_go)   state_q[offer_pick[1:0]] <= OFFER;
            for (int c = 0; c < 2; c++) begin
                if(send_go[c])                          state_q[hold_slot_q[c]] <= WAITING;
                if(rsp_go && kind_q[rsp_slot] == 1'(c)) state_q[rsp_slot]       <= FREE;
            end
            for (int s = 0; s < 4; s++) if(slot_cancel[s] && (state_q[s] inside {CHECK, READY})) state_q[s] <= FREE;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 4; s++) dead_q[s] <= 0;
        else begin
            for (int d = 0; d < 2; d++) if(new_v[d]) dead_q[new_slot[d]] <= 0;
            for (int s = 0; s < 4; s++) if(slot_cancel[s]) dead_q[s] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 4; s++) begin
                line_q[s]    <= 0;
                hart_q[s]    <= 0;
                kind_q[s]    <= 0;
                version_q[s] <= 0;
            end
        else
            for (int d = 0; d < 2; d++)
                if(new_v[d]) begin
                    line_q[new_slot[d]]    <= new_line[d];
                    hart_q[new_slot[d]]    <= train_hart_q;
                    kind_q[new_slot[d]]    <= train_kind_q;
                    version_q[new_slot[d]] <= train_version_q;
                end
    end

    // ========== Score / Backoff ==========
    // useful +1, too old without any use -1
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < 8; t++) score_q[t] <= 2;
        else begin
            for (int e = 0; e < 32; e++)
                if(history_old[e] && !history_denied_q[e] && score_q[history_owner_q[e]] != 0)
                    score_q[history_owner_q[e]] <= score_q[history_owner_q[e]] - 1'b1;
            if(useful && score_q[tt] != 3) score_q[tt] <= score_q[tt] + 1'b1;
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < 2; k++) if(kill[h] || pause_i) score_q[h*2+k] <= 2;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < 8; t++) backoff_q[t] <= 0;
        else begin
            for (int t = 0; t < 8; t++) if(backoff_q[t] != 0) backoff_q[t] <= backoff_q[t] - 1'b1;
            if(pmp_deny) backoff_q[slot_t[pmp_slot]] <= 32;
            if(rsp_bad)  backoff_q[slot_t[rsp_slot]] <= 63;
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < 2; k++) if(kill[h] || pause_i) backoff_q[h*2+k] <= 0;
        end
    end

    // ========== History ==========
    always_comb begin
        useful = 0;
        for (int e = 0; e < 32; e++) begin
            history_old[e]    = history_valid_q[e] && age_q[e] == 255;
            history_kill[e]   = history_valid_q[e] && (kill[history_owner_q[e][2:1]] ||
                invalidated(history_line_q[e], invalidate_valid_i, invalidate_pa_i));
            history_useful[e] = train_go && history_valid_q[e] && history_owner_q[e] == tt &&
                history_line_q[e] == train_line_q && !history_denied_q[e];
            if(history_useful[e]) useful = 1;
        end
    end

    // one write port : issued first, denied only when nothing is sent
    always_comb begin
        hist_wr     = pmp_deny && !(any_hold && lower_ready_i[6]);
        hist_denied = 1;
        hist_slot   = pmp_slot;
        for (int c = 0; c < 2; c++)
            if(send_ok[c]) begin
                hist_wr     = 1;
                hist_denied = 0;
                hist_slot   = hold_slot_q[c];
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < 32; e++) history_valid_q[e] <= 0;
        else begin
            for (int e = 0; e < 32; e++)
                if(history_old[e] || history_kill[e] || history_useful[e]) history_valid_q[e] <= 0;
            if(hist_wr) history_valid_q[history_next_q] <= 1;
            for (int h = 0; h < NEO_HARTS; h++)
                for (int e = 0; e < 32; e++)
                    if((kill[h] || pause_i) && history_owner_q[e][2:1] == 2'(h)) history_valid_q[e] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < 32; e++) age_q[e] <= 0;
        else begin
            for (int e = 0; e < 32; e++) if(history_valid_q[e]) age_q[e] <= age_q[e] + 1'b1;
            if(hist_wr) age_q[history_next_q] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < 32; e++) begin
                history_denied_q[e] <= 0;
                history_line_q[e]   <= 0;
                history_owner_q[e]  <= 0;
            end
        else if(hist_wr) begin
            history_denied_q[history_next_q] <= hist_denied;
            history_line_q[history_next_q]   <= line_q[hist_slot];
            history_owner_q[history_next_q]  <= slot_t[hist_slot];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      history_next_q <= 0;
        else if(hist_wr) history_next_q <= history_next_q + 1'b1;
    end

    // ========== Counters / Busy ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            issued_o   <= 0;
            useful_o   <= 0;
            denied_o   <= 0;
            rejected_o <= 0;
        end
        else begin
            if(send_go[0] || send_go[1]) issued_o   <= issued_o + 1'b1;
            if(useful)                   useful_o   <= useful_o + 1'b1;
            if(pmp_deny)                 denied_o   <= denied_o + 1'b1;
            if(rsp_bad)                  rejected_o <= rejected_o + 1'b1;
        end
    end

    always_comb begin
        busy_o = guard_v_q;
        for (int s = 0; s < 4; s++) if(state_q[s] != FREE) busy_o = 1;
    end
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    for (genvar c = 0; c < 7; c++) begin : g_rv
        neo_rv_channel_checker #(
            .WIDTH ($bits(neo_line_req_t))
        ) u_req (
            .clk_i,
            .rst_ni,
            .valid_i (lower_valid_o[c]),
            .ready_i (lower_ready_i[c]),
            .bits_i  (lower_o[c])
        );
        if(c < 6)
            neo_rv_channel_checker #(
                .WIDTH ($bits(neo_line_rsp_t))
            ) u_rsp (
                .clk_i,
                .rst_ni,
                .valid_i (response_valid_o[c]),
                .ready_i (response_ready_i[c]),
                .bits_i  (response_o[c])
            );
    end

    always @(posedge clk_i)
        if(rst_ni && lower_response_valid_i[6]) begin
            int s;
            s = int'(lower_response_i[6].tag[1:0]);
            assert (lower_response_i[6].client == 15 && lower_response_i[6].tag == 16'hf000 + 16'(s) &&
                    state_q[s] == WAITING)
            else $fatal(1, "prefetch response ownership");
        end
`endif
`endif

endmodule
