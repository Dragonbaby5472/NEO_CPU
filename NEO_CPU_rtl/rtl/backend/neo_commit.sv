// =====================================================================
// File        : neo_commit.sv
// Author      : Neo Tsai
// Description : Commit stage for 2 harts. Retires up to 8 instructions
//               per cycle from the ROB head windows, shared by at most
//               2 harts (round robin). Also runs head service, traps
//               (faults and interrupts) and the redirect after them.
// Interface   : retire count of both harts adds up to <= 8 per cycle.
//               hold_i is registered: nothing it kills may retire, trap
//               or take head service.
// =====================================================================
module neo_commit (
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== From ROB ==========
    input  neo_contract_types_pkg::neo_head_window_t     heads_i[0:neo_contract_types_pkg::NEO_HARTS-1],              // head window per hart, up to 8 entries
    output logic                                         retire_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_retire_t          retire_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Head Service ==========
    output logic                                         head_service_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_req_t        head_service_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         head_service_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         head_done_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_rsp_t        head_done_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_done_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],    // = init_done_o

    // ========== Interrupt ==========
    input  logic                                         interrupt_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_interrupt_t       interrupt_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         interrupt_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],    // only in NORMAL and no flush

    // ========== Trap / Redirect ==========
    output logic                                         trap_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_trap_t            trap_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         trap_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         redirect_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_redirect_t        redirect_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         redirect_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         trap_done_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_rsp_t        trap_done_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         trap_done_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],    // = init_done_o

    // ========== Misc ==========
    input  neo_contract_types_pkg::neo_control_t         configuration_i,                                             // boot_pc
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] wfi_retire_o,
    input  logic [63:0]                                  interrupt_pending_i[0:neo_contract_types_pkg::NEO_HARTS-1],  // indexed by cause[5:0]
    // the oldest redirect recovery holds but has not started (registered): nothing it kills may retire, trap or take
    // head service, or the flush would later cut retired instructions
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] hold_valid_i,
    input  neo_contract_types_pkg::neo_redirect_t        hold_i[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    typedef enum logic [2:0] {
        NORMAL,       // retire window / take trap or irq
        HEAD_REQUEST, // send head service
        HEAD_WAIT,    // wait head_done
        HEAD_FINISH,  // retire the head or trap
        TRAP_REQUEST,
        TRAP_WAIT, // wait trap_done
        REDIRECT,
        FLUSH_WAIT // wait our flush come back
    } state_t;

    // ========== State ==========
    state_t               state_q[0:NEO_HARTS-1];
    state_t               state_d[0:NEO_HARTS-1];
    neo_head_entry_t      anchor_q[0:NEO_HARTS-1];      // the head entry we are working on
    neo_head_entry_t      anchor_d[0:NEO_HARTS-1];
    neo_trap_t            trap_q[0:NEO_HARTS-1];
    neo_trap_t            trap_d[0:NEO_HARTS-1];
    neo_redirect_t        redirect_q[0:NEO_HARTS-1];
    neo_redirect_t        redirect_d[0:NEO_HARTS-1];
    neo_head_rsp_t        service_q[0:NEO_HARTS-1];     // head_done response
    neo_interrupt_t       irq_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] irq_pending_q;
    logic [NEO_HARTS-1:0] seen_q;                       // our flush already seen in FLUSH_WAIT
    neo_arch_id_t         boundary_id_q[0:NEO_HARTS-1]; // last retired id
    neo_arch_id_t         boundary_id_d[0:NEO_HARTS-1];
    logic [63:0]          boundary_pc_q[0:NEO_HARTS-1]; // pc after last retired
    logic [63:0]          boundary_pc_d[0:NEO_HARTS-1];
    logic [1:0]           rr_q;                         // rr start hart
    logic [NEO_HARTS-1:0] blocked;                      // to flush_ack, hold the ack

    // ========== Head Check ==========
    neo_head_entry_t      head[0:NEO_HARTS-1];          // oldest entry
    logic                 has_head[0:NEO_HARTS-1];
    logic                 is_anchor[0:NEO_HARTS-1];     // head is the one we are working on
    logic                 head_fault[0:NEO_HARTS-1];
    logic                 head_partial[0:NEO_HARTS-1];  // vector fault, but keep the done part
    logic                 head_service[0:NEO_HARTS-1];  // head needs service
    logic                 service_bad[0:NEO_HARTS-1];
    logic                 alone[0:NEO_HARTS-1];         // must retire alone, then redirect
    logic                 irq_in[0:NEO_HARTS-1];
    neo_interrupt_t       irq_now[0:NEO_HARTS-1];
    logic                 irq_live[0:NEO_HARTS-1];      // irq still pending

    // ========== Events ==========
    logic                 can_take[0:NEO_HARTS-1];      // NORMAL and nothing blocks the head
    logic                 take_fault[0:NEO_HARTS-1];
    logic                 take_irq[0:NEO_HARTS-1];
    logic                 take_service[0:NEO_HARTS-1];
    logic                 take_retire[0:NEO_HARTS-1];
    // A faulting vector instruction that keeps its completed prefix (vstart != 0) retires and the trap restarts it. It
    // retires in the cycle the trap is taken, from the head window the ROB shows: the ROB accepts a retirement exactly
    // while it shows its heads (no flush, no sweep), and NORMAL never holds a flush acknowledge, so the handoff can
    // neither be lost to a younger flush nor wait for one. The retirement uses one slot of the shared retire arbiter.
    logic [NEO_HARTS-1:0] partial_want;
    logic                 finish_fault[0:NEO_HARTS-1];  // HEAD_FINISH: entry has fault
    logic                 finish_bad[0:NEO_HARTS-1];    // HEAD_FINISH: service has fault
    logic                 finish_retire[0:NEO_HARTS-1];
    logic                 head_done_ok[0:NEO_HARTS-1];
    logic                 trap_done_ok[0:NEO_HARTS-1];
    logic                 service_sent[0:NEO_HARTS-1];
    logic                 trap_sent[0:NEO_HARTS-1];
    logic                 redirect_sent[0:NEO_HARTS-1];
    logic                 flush_ours[0:NEO_HARTS-1];    // this flush is from our redirect
    logic                 flush_end[0:NEO_HARTS-1];     // our flush is done
    logic                 partial_fire[0:NEO_HARTS-1];  // retire granted
    logic                 retire_fire[0:NEO_HARTS-1];
    logic                 finish_fire[0:NEO_HARTS-1];
    logic                 go_trap[0:NEO_HARTS-1];       // any reason to trap

    // ========== Retire ==========
    logic [3:0]           prefix[0:NEO_HARTS-1];        // how many can retire, 0~8
    logic [1:0]           selected[0:1];                // harts that retire this cycle
    logic [1:0]           selected_valid;
    logic [3:0]           limit[0:1];
    logic [3:0]           budget[0:1];
    logic [3:0]           count[0:NEO_HARTS-1];
    neo_head_entry_t      last[0:NEO_HARTS-1];          // last one retired
    logic [7:0][4:0]      flags[0:NEO_HARTS-1];

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );

    // ========== Functions ==========
    function automatic neo_trap_t fault_trap(input neo_head_entry_t e);
        neo_trap_t t;
        t                        = '0;
        t.id                     = e.id;
        t.pc                     = e.pc;
        t.fault                  = e.fault;
        t.vector_state.valid     = e.vector_state_valid;
        t.vector_state.vstart    = e.vstart;
        t.vector_state.update_vl = e.update_vl;
        t.vector_state.new_vl    = e.new_vl;
        return t;
    endfunction

    function automatic neo_predictor_event_t predictor_event(input neo_head_entry_t e);
        neo_predictor_event_t p;
        p               = '0;
        p.pc            = e.pc;
        p.history_token = e.predictor.history_token;
        p.branch        = e.predictor.branch;
        p.taken         = e.predictor.taken;
        p.kind          = e.predictor.kind;
        return p;
    endfunction

    // id is cut by the held redirect
    function automatic logic held(input int h, input neo_arch_id_t id);
        return hold_valid_i[h] && (seq_younger(id.seq, hold_i[h].id.seq) ||
                                   (hold_i[h].kill_equal && id.seq == hold_i[h].id.seq));
    endfunction

    // Three levels of prefix AND, followed by thermometer-to-binary encoding.
    // Avoid an eight-entry chain of integer increments and equality tests.
    function automatic logic [3:0] ready_prefix(input neo_head_window_t window,
                                                input logic finish_head, input int h);
        logic [7:0] eligible;
        logic [7:0] p1;
        logic [7:0] p2;
        logic [7:0] p4;
        for (int n = 0; n < 8; n++)
            eligible[n] = 4'(n) < window.count && window.entry[n].done && !window.entry[n].fault.valid &&
                          (!window.entry[n].needs_head || (finish_head && n == 0)) && !held(h, window.entry[n].id);
        p1              = eligible & {eligible[6:0], 1'b1};
        p2              = p1 & {p1[5:0], 2'b11};
        p4              = p2 & {p2[3:0], 4'b1111};
        ready_prefix[3] = p4[7];
        ready_prefix[2] = p4[3] && !p4[7];
        ready_prefix[1] = (p4[1] && !p4[3]) || (p4[5] && !p4[7]);
        ready_prefix[0] = (p4[0] && !p4[1]) || (p4[2] && !p4[3]) || (p4[4] && !p4[5]) ||
                          (p4[6] && !p4[7]);
    endfunction

    // ========== Head Check ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            head[h]         = heads_i[h].entry[0];
            has_head[h]     = heads_i[h].count != 0;
            is_anchor[h]    = has_head[h] && head[h].id == anchor_q[h].id;
            head_fault[h]   = has_head[h] && head[h].fault.valid;
            head_partial[h] = head[h].vector_state_valid && head[h].vstart != 0 && head[h].fault.cause != 64'd2;
            head_service[h] = has_head[h] && head[h].needs_head && head[h].head_ready;
        end
    end

    // Control-changing services and WFI retire alone before the
    // precise recovery cut; no younger instruction may retire.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            service_bad[h] = service_q[h].fault.valid || service_q[h].status == NEO_STATUS_FAULT;
            alone[h]       = anchor_q[h].head_op inside {NEO_HEAD_OP_XRET, NEO_HEAD_OP_FENCE_I, NEO_HEAD_OP_SFENCE,
                                                         NEO_HEAD_OP_HFENCE, NEO_HEAD_OP_WFI};
        end
    end

    // ========== Interrupt In ==========
    //still pending?
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            irq_in[h]   = interrupt_valid_i[h] && interrupt_ready_o[h];
            irq_now[h]  = (irq_in[h])? interrupt_bits_i[h] : irq_q[h];
            irq_live[h] = (irq_in[h])? interrupt_pending_i[h][interrupt_bits_i[h].cause[5:0]] : irq_pending_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) irq_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) irq_q[h] <= irq_now[h];
    end

    //used or killed by a trap
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) irq_pending_q <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                irq_pending_q[h] <= irq_live[h] && !take_fault[h] && !take_irq[h] && !partial_fire[h];
    end

    // ========== Events In NORMAL ==========
    //order: fault -> irq -> service -> retire
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            can_take[h]     = init_done_o && state_q[h] == NORMAL && !ctrl_flush_valid_i[h] &&
                              !(has_head[h] && held(h, head[h].id));
            partial_want[h] = can_take[h] && head_fault[h] && head_partial[h];
            take_fault[h]   = can_take[h] && head_fault[h] && !head_partial[h];
            take_irq[h]     = can_take[h] && !head_fault[h] && irq_live[h];
            take_service[h] = can_take[h] && !head_fault[h] && !irq_live[h] && head_service[h];
            take_retire[h]  = can_take[h] && !head_fault[h] && !irq_live[h] && !head_service[h];
        end
    end

    // ========== Events In HEAD_FINISH ==========
    // TERMINAL carries precise vector restart/flags even when the
    // head-service error response arrives first. Wait for both paths.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            finish_fault[h]  = init_done_o && state_q[h] == HEAD_FINISH && is_anchor[h] && head[h].fault.valid;
            finish_bad[h]    = init_done_o && state_q[h] == HEAD_FINISH && is_anchor[h] && !head[h].fault.valid &&
                               service_bad[h] && head[h].done;
            finish_retire[h] = init_done_o && state_q[h] == HEAD_FINISH && is_anchor[h] && !head[h].fault.valid &&
                               !service_bad[h] && !ctrl_flush_valid_i[h];
        end
    end

    // ========== Other Events ==========
    // head_done can come in HEAD_REQUEST (same cycle as ready) or HEAD_WAIT
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            head_done_ok[h] = (state_q[h] == HEAD_WAIT || (state_q[h] == HEAD_REQUEST && head_service_ready_i[h])) &&
                head_done_valid_i[h] && head_done_bits_i[h].id == anchor_q[h].id;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            service_sent[h]  = init_done_o && state_q[h] == HEAD_REQUEST && head_service_ready_i[h];
            trap_sent[h]     = init_done_o && state_q[h] == TRAP_REQUEST && trap_ready_i[h];
            redirect_sent[h] = init_done_o && state_q[h] == REDIRECT && redirect_ready_i[h];
            flush_end[h]     = init_done_o && state_q[h] == FLUSH_WAIT && seen_q[h] && !ctrl_flush_valid_i[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            trap_done_ok[h]  = init_done_o && state_q[h] == TRAP_WAIT && trap_done_valid_i[h] &&
                trap_done_bits_i[h].id == anchor_q[h].id && trap_done_bits_i[h].status == NEO_STATUS_OK;
            flush_ours[h]    = init_done_o && state_q[h] == FLUSH_WAIT && ctrl_flush_valid_i[h] &&
                (killed(anchor_q[h].id, ctrl_flush_i[h], 1'(1)) ||
                 (ctrl_flush_i[h].cut_seq == anchor_q[h].id.seq && ctrl_flush_i[h].new_pc == redirect_q[h].target));
        end
    end

    //retire granted by the arbiter
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            partial_fire[h] = count[h] != 0 && partial_want[h];
            retire_fire[h]  = count[h] != 0 && !partial_want[h];
            finish_fire[h]  = retire_fire[h] && state_q[h] == HEAD_FINISH;
            go_trap[h]      = take_fault[h] || take_irq[h] || partial_fire[h] || finish_fault[h] || finish_bad[h];
        end
    end

    // ========== State ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(go_trap[h])                      state_d[h] = TRAP_REQUEST;
            else if(take_service[h])            state_d[h] = HEAD_REQUEST;
            else if(head_done_ok[h])            state_d[h] = HEAD_FINISH; // done can come same cycle as sent
            else if(service_sent[h])            state_d[h] = HEAD_WAIT;
            else if(finish_fire[h] && alone[h]) state_d[h] = REDIRECT;
            else if(finish_fire[h])             state_d[h] = NORMAL;
            else if(trap_sent[h])               state_d[h] = TRAP_WAIT;
            else if(trap_done_ok[h])            state_d[h] = REDIRECT;
            else if(redirect_sent[h])           state_d[h] = FLUSH_WAIT;
            else if(flush_end[h])               state_d[h] = NORMAL;
            else                                state_d[h] = state_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) state_q[h] <= NORMAL;
        else        for (int h = 0; h < NEO_HARTS; h++) state_q[h] <= state_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) seen_q <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(redirect_sent[h])   seen_q[h] <= 0;
                else if(flush_ours[h]) seen_q[h] <= 1;
            end
    end

    // ========== Anchor ==========
    // irq with empty rob -> use last boundary
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            anchor_d[h] = anchor_q[h];
            if(take_fault[h] || take_irq[h] || take_service[h] || partial_fire[h]) anchor_d[h] = head[h];
            if(take_irq[h] && !has_head[h]) begin
                anchor_d[h]    = '0;
                anchor_d[h].id = boundary_id_q[h];
                anchor_d[h].pc = boundary_pc_q[h];
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) anchor_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) anchor_q[h] <= anchor_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) service_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(take_service[h])      service_q[h] <= '0;
                else if(head_done_ok[h]) service_q[h] <= head_done_bits_i[h];
            end
    end

    // ========== Trap ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            trap_d[h] = trap_q[h];
            if(take_fault[h] || partial_fire[h] || finish_fault[h] || finish_bad[h]) trap_d[h] = fault_trap(head[h]);
            if(finish_bad[h]) trap_d[h].fault = service_q[h].fault; // use service fault
            if(take_irq[h]) begin
                trap_d[h]              = '0;
                trap_d[h].id           = anchor_d[h].id;
                trap_d[h].pc           = anchor_d[h].pc;
                trap_d[h].is_interrupt = 1;
                trap_d[h].fault.valid  = 1;
                trap_d[h].fault.cause  = irq_now[h].cause;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) trap_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) trap_q[h] <= trap_d[h];
    end

    // ========== Redirect ==========
    //trap: first only kill_equal, the target comes with trap_done
    //partial keeps the head, irq kills it only when it exists
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            redirect_d[h] = redirect_q[h];
            if(go_trap[h]) begin
                redirect_d[h]            = '0;
                redirect_d[h].kill_equal = !partial_fire[h] && has_head[h];
            end
            if(trap_done_ok[h]) begin
                redirect_d[h].id        = anchor_q[h].id;
                redirect_d[h].predictor = predictor_event(anchor_q[h]);
                redirect_d[h].target    = trap_done_bits_i[h].target_pc; // trap vector
                redirect_d[h].reason    = (trap_q[h].is_interrupt)? NEO_FLUSH_REASON_INTERRUPT : NEO_FLUSH_REASON_TRAP;
            end
            // WFI has completed its privilege check. Cut younger work and
            // restart at its architectural successor when the hart wakes.
            if(finish_fire[h] && alone[h]) begin
                redirect_d[h]           = '0;
                redirect_d[h].id        = anchor_q[h].id;
                redirect_d[h].predictor = predictor_event(anchor_q[h]);
                redirect_d[h].target    = (anchor_q[h].head_op == NEO_HEAD_OP_WFI)? anchor_q[h].next_pc : service_q[h].target_pc;
                redirect_d[h].reason    = NEO_FLUSH_REASON_BRANCH;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) redirect_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) redirect_q[h] <= redirect_d[h];
    end

    // ========== Retire Count ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            prefix[h] = 0;
            if(partial_want[h])  prefix[h] = 1;
            if(take_retire[h])   prefix[h] = ready_prefix(heads_i[h], 1'b0, h);
            if(finish_retire[h]) prefix[h] = ready_prefix(heads_i[h], 1'b1, h);
            if(finish_retire[h] && alone[h] && prefix[h] > 1) prefix[h] = 1;
        end
    end

    // ========== Retire Arbiter ==========
    // pick 2 harts max, rr order
    always_comb begin
        logic [1:0] h;
        selected[0]    = 0;
        selected[1]    = 0;
        selected_valid = 0;
        for (int off = 0; off < NEO_HARTS; off++) begin
            h = 2'((int'(rr_q) + off) % NEO_HARTS);
            if(prefix[h] > 0 && !selected_valid[0]) begin
                selected[0]       = h;
                selected_valid[0] = 1;
            end
            else if(prefix[h] > 0 && !selected_valid[1]) begin
                selected[1]       = h;
                selected_valid[1] = 1;
            end
        end
    end

    // A hart gets four slots, plus its peer's unused share. Compute both
    // limits independently instead of cascading three budget decisions.
    always_comb begin
        limit[0] = (prefix[selected[1]] < 4'd4)? 4'd8 - prefix[selected[1]] : 4'd4;
        limit[1] = (prefix[selected[0]] < 4'd4)? 4'd8 - prefix[selected[0]] : 4'd4;
    end

    // only one hart, take all
    always_comb begin
        budget[0] = 0;
        budget[1] = 0;
        if(selected_valid == 2'b01) budget[0] = prefix[selected[0]];
        if(selected_valid == 2'b11) begin
            budget[0] = (prefix[selected[0]] < limit[0])? prefix[selected[0]] : limit[0];
            budget[1] = (prefix[selected[1]] < limit[1])? prefix[selected[1]] : limit[1];
        end
    end

    //next time start after the winner
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                rr_q <= 0;
        else if(selected_valid[0]) rr_q <= neo_hart_next(selected[0]);
    end

    // Keep each hart's wide payload local; only counts cross the arbiter.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            count[h] = 0;
            for (int p = 0; p < 2; p++) if(selected_valid[p] && selected[p] == 2'(h)) count[h] = budget[p];
        end
    end

    // ========== Retire Out ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int n = 0; n < 8; n++) flags[h][n] = (4'(n) < count[h])? heads_i[h].entry[n].fflags : '0;
    end

    // partial: the trap carries its vector state and flags, only id and predictor here
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            retire_valid_o[h]      = count[h] != 0;
            retire_bits_o[h]       = '0;
            retire_bits_o[h].hart  = 2'(h);
            retire_bits_o[h].count = (partial_fire[h])? 4'd1 : count[h];
            for (int n = 0; n < 8; n++)
                if((partial_fire[h] && n == 0) || (retire_fire[h] && 4'(n) < count[h])) begin
                    retire_bits_o[h].id[n]        = heads_i[h].entry[n].id;
                    retire_bits_o[h].predictor[n] = predictor_event(heads_i[h].entry[n]);
                end
            for (int n = 0; n < 8; n++)
                if(retire_fire[h] && 4'(n) < count[h]) begin
                    retire_bits_o[h].vector_state[n].valid     = heads_i[h].entry[n].vector_state_valid;
                    retire_bits_o[h].vector_state[n].vstart    = heads_i[h].entry[n].vstart;
                    retire_bits_o[h].vector_state[n].update_vl = heads_i[h].entry[n].update_vl;
                    retire_bits_o[h].vector_state[n].new_vl    = heads_i[h].entry[n].new_vl;
                    retire_bits_o[h].vxsat                     |= heads_i[h].entry[n].vxsat;
                end
            // or all fflags
            if(retire_fire[h])
                retire_bits_o[h].fflags = ((flags[h][0] | flags[h][1]) | (flags[h][2] | flags[h][3])) |
                                          ((flags[h][4] | flags[h][5]) | (flags[h][6] | flags[h][7]));
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            wfi_retire_o[h] = finish_fire[h] && anchor_q[h].head_op == NEO_HEAD_OP_WFI;
    end

    // ========== Boundary ==========
    //retire moves it, flush sets it, boot starts it
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) last[h] = heads_i[h].entry[3'(count[h] - 4'd1)];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            boundary_id_d[h] = boundary_id_q[h];
            if(!init_done_o) begin
                boundary_id_d[h]      = '0;
                boundary_id_d[h].hart = 2'(h);
            end
            if(ctrl_flush_valid_i[h]) begin
                boundary_id_d[h]      = '0;
                boundary_id_d[h].hart = 2'(h);
                boundary_id_d[h].seq  = ctrl_flush_i[h].cut_seq;
            end
            if(partial_fire[h]) boundary_id_d[h] = head[h].id;
            if(retire_fire[h])  boundary_id_d[h] = last[h].id;
        end
    end

    //partial restarts itself, so pc not next_pc
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(partial_fire[h])            boundary_pc_d[h] = head[h].pc;
            else if(retire_fire[h])        boundary_pc_d[h] = last[h].next_pc;
            else if(ctrl_flush_valid_i[h]) boundary_pc_d[h] = ctrl_flush_i[h].new_pc;
            else if(!init_done_o)          boundary_pc_d[h] = configuration_i.boot_pc[h];
            else                           boundary_pc_d[h] = boundary_pc_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) boundary_id_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) boundary_id_q[h] <= boundary_id_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) boundary_pc_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) boundary_pc_q[h] <= boundary_pc_d[h];
    end

    // ========== Outputs ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            head_service_valid_o[h] = state_q[h] == HEAD_REQUEST;
            head_service_bits_o[h]  = '0;
            if(head_service_valid_o[h]) begin
                head_service_bits_o[h].id        = anchor_q[h].id;
                head_service_bits_o[h].pc        = anchor_q[h].pc;
                head_service_bits_o[h].operation = anchor_q[h].head_op;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            trap_valid_o[h]     = state_q[h] == TRAP_REQUEST;
            trap_bits_o[h]      = (trap_valid_o[h])? trap_q[h] : '0;
            redirect_valid_o[h] = state_q[h] == REDIRECT;
            redirect_bits_o[h]  = (redirect_valid_o[h])? redirect_q[h] : '0;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            head_done_ready_o[h] = init_done_o;
            trap_done_ready_o[h] = init_done_o;
            interrupt_ready_o[h] = init_done_o && state_q[h] == NORMAL && !ctrl_flush_valid_i[h];
        end
    end

    // ========== Quiesce / Flush Ack ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && state_q[h] == NORMAL && !irq_pending_q[h] && !has_head[h] &&
                                  !interrupt_valid_i[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            blocked[h] = (state_q[h] inside {TRAP_REQUEST, TRAP_WAIT, REDIRECT}) ||
                (state_q[h] inside {HEAD_REQUEST, HEAD_WAIT, HEAD_FINISH} &&
                 killed(anchor_q[h].id, ctrl_flush_i[h], ctrl_flush_valid_i[h]));
    end
`ifndef SYNTHESIS
    // max 8 retire per cycle total
    int retire_total;
    always_comb begin
        retire_total = 0;
        for (int h = 0; h < NEO_HARTS; h++) retire_total += int'(retire_bits_o[h].count);
    end
    assert property(@(posedge clk_i) disable iff(!rst_ni) retire_total <= 8);
    for (genvar h = 0; h < NEO_HARTS; h++) begin
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            interrupt_valid_i[h] |-> interrupt_bits_i[h].hart == 2'(h));
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            !(state_q[h] inside {HEAD_REQUEST, HEAD_WAIT, HEAD_FINISH} &&
              killed(anchor_q[h].id, ctrl_flush_i[h], ctrl_flush_valid_i[h])));
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            state_q[h] == TRAP_WAIT && trap_done_valid_i[h] &&
            trap_done_bits_i[h].id == anchor_q[h].id |-> trap_done_bits_i[h].status == NEO_STATUS_OK);
    end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_commit_checks.svh"
`endif
`endif

endmodule
