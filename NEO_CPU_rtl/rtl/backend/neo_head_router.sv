// =====================================================================
// File        : neo_head_router.sv
// Author      : Neo Tsai
// Description : Routes the oldest-instruction service request of each hart: CSR,
//               SFENCE, HFENCE, WFI and XRET go to the system unit; FENCE.I first goes
//               to the execute side (older stores must reach the cache) and then, once
//               that phase has answered OK, to the single frontend maintenance
//               channel; everything else goes to the execute side. Each hart has one
//               transaction in flight; the intermediate FENCE.I answer is never
//               forwarded as the final response.
// Interface   : request/response from commit (per hart), execute side (LSU / ordering
//               unit), system unit, single frontend maintenance channel (FENCE.I).
// =====================================================================
module neo_head_router (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Head Request From Commit ==========
    input  logic                                         request_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_req_t        request_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         request_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         response_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t        response_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         response_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== To Execute Side ==========
    output logic                                         execute_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_req_t        execute_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         execute_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         executed_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_rsp_t        executed_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         executed_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== To System Unit ==========
    output logic                                         system_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_req_t        system_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         system_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         system_done_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_rsp_t        system_done_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         system_done_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== To Frontend (FENCE.I) ==========
    output logic                                         frontend_valid_o,
    output neo_contract_types_pkg::neo_head_req_t        frontend_bits_o,
    input  logic                                         frontend_ready_i,
    input  logic                                         frontend_done_valid_i,
    input  neo_contract_types_pkg::neo_head_rsp_t        frontend_done_bits_i,
    output logic                                         frontend_done_ready_o
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    typedef enum logic [2:0] {
        S_IDLE, // wait request
        S_ISSUE, // offer to exec or system
        S_WAIT, // wait done
        S_FE_ISSUE, // fence.i second part, to frontend
        S_FE_WAIT, // wait frontend done
        S_RESP // hold response
    } state_t;
    state_t        state_q[0:NEO_HARTS-1];
    state_t        state_d[0:NEO_HARTS-1];
    neo_head_req_t req_q[0:NEO_HARTS-1];
    neo_head_rsp_t rsp_q[0:NEO_HARTS-1];
    logic          fe_lock_q;                      //lock hart till frontend takes it
    logic [1:0]    fe_sel_q;
    logic [1:0]    fe_rr_q;
    int            fe_pick;                        //hart going to frontend, -1 = none
    logic          fe_fire;
    logic          is_sys[0:NEO_HARTS-1];          //goes to system unit
    logic          request_fire[0:NEO_HARTS-1];
    logic          issue_fire[0:NEO_HARTS-1];      //exec or system took it
    logic          executed_fire[0:NEO_HARTS-1];
    logic          system_done_fire[0:NEO_HARTS-1];
    logic          need_fe[0:NEO_HARTS-1];         //fence.i exec side ok -> frontend
    logic          fe_done[0:NEO_HARTS-1];
    logic          response_fire[0:NEO_HARTS-1];

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    // ========== System Ops ==========
    function automatic logic to_system(input neo_head_op_t op);
        return op inside {NEO_HEAD_OP_CSR, NEO_HEAD_OP_SFENCE, NEO_HEAD_OP_HFENCE, NEO_HEAD_OP_WFI,
                          NEO_HEAD_OP_XRET};
    endfunction

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) is_sys[h] = to_system(req_q[h].operation);
    end

    // ========== Frontend Pick ==========
    // single frontend channel: choose a hart and keep it until accepted
    always_comb begin
        fe_pick = -1;
        for (int o = NEO_HARTS-1; o >= 0; o--)
            if(state_q[(int'(fe_rr_q) + o) % NEO_HARTS] == S_FE_ISSUE) fe_pick = (int'(fe_rr_q) + o) % NEO_HARTS;
        if(fe_lock_q) fe_pick = int'(fe_sel_q);
    end

    assign fe_fire          = fe_pick >= 0 && frontend_ready_i;
    assign frontend_valid_o = fe_pick >= 0;
    assign frontend_bits_o  = (fe_pick >= 0)? req_q[fe_pick[1:0]] : '0;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) fe_lock_q <= 0;
        else        fe_lock_q <= fe_pick >= 0 && !frontend_ready_i; //not taken, keep it
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                         fe_sel_q <= 0;
        else if(fe_pick >= 0 && !fe_lock_q) fe_sel_q <= 2'(fe_pick);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      fe_rr_q <= 0;
        else if(fe_fire) fe_rr_q <= neo_hart_next(2'(fe_pick));
    end

    // ========== Handshakes ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            request_fire[h]     = request_valid_i[h] && request_ready_o[h];
            issue_fire[h]       = (execute_valid_o[h] && execute_ready_i[h]) || (system_valid_o[h] && system_ready_i[h]);
            executed_fire[h]    = executed_valid_i[h] && executed_ready_o[h];
            system_done_fire[h] = system_done_valid_i[h] && system_done_ready_o[h];
            fe_done[h]          = frontend_done_valid_i && frontend_done_bits_i.id.hart == 2'(h) && state_q[h] == S_FE_WAIT;
            response_fire[h]    = response_valid_o[h] && response_ready_i[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            need_fe[h] = req_q[h].operation == NEO_HEAD_OP_FENCE_I && executed_bits_i[h].status == NEO_STATUS_OK;
    end

    // ========== State ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(request_fire[h])                      state_d[h] = S_ISSUE;
            else if(issue_fire[h])                   state_d[h] = S_WAIT;
            else if(executed_fire[h] && need_fe[h])  state_d[h] = S_FE_ISSUE;
            else if(executed_fire[h])                state_d[h] = S_RESP;
            else if(system_done_fire[h])             state_d[h] = S_RESP;
            else if(fe_done[h])                      state_d[h] = S_RESP;
            else if(response_fire[h])                state_d[h] = S_IDLE;
            else if(fe_fire && fe_pick == h)         state_d[h] = S_FE_WAIT;
            else                                     state_d[h] = state_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) state_q[h] <= S_IDLE;
        else        for (int h = 0; h < NEO_HARTS; h++) state_q[h] <= state_d[h];
    end

    // ========== Request / Response ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) req_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) if(request_fire[h]) req_q[h] <= request_bits_i[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) rsp_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(fe_done[h])                            rsp_q[h] <= frontend_done_bits_i;
                else if(system_done_fire[h])              rsp_q[h] <= system_done_bits_i[h];
                else if(executed_fire[h] && !need_fe[h])  rsp_q[h] <= executed_bits_i[h];
            end
    end

    // ========== Outputs ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            request_ready_o[h]  = init_done_o && state_q[h] == S_IDLE;
            response_valid_o[h] = state_q[h] == S_RESP;
            response_bits_o[h]  = (response_valid_o[h])? rsp_q[h] : '0;
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && state_q[h] == S_IDLE && !request_valid_i[h];
        end
    end

    //exec side
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            execute_valid_o[h]  = state_q[h] == S_ISSUE && !is_sys[h];
            execute_bits_o[h]   = (execute_valid_o[h])? req_q[h] : '0;
            executed_ready_o[h] = state_q[h] == S_WAIT && !is_sys[h];
        end
    end

    //system side
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            system_valid_o[h]      = state_q[h] == S_ISSUE && is_sys[h];
            system_bits_o[h]       = (system_valid_o[h])? req_q[h] : '0;
            system_done_ready_o[h] = state_q[h] == S_WAIT && is_sys[h];
        end
    end

    always_comb begin
        frontend_done_ready_o = 0;
        for (int h = 0; h < NEO_HARTS; h++) if(fe_done[h]) frontend_done_ready_o = 1;
    end
`ifndef SYNTHESIS
    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_id
        always @(posedge clk_i)
            if(rst_ni) begin
                if(executed_valid_i[h] && executed_ready_o[h])
                    assert (executed_bits_i[h].id == req_q[h].id)
                    else $fatal(1, "head_router: executed response id mismatch hart %0d", h);
                if(system_done_valid_i[h] && system_done_ready_o[h])
                    assert (system_done_bits_i[h].id == req_q[h].id)
                    else $fatal(1, "head_router: system response id mismatch hart %0d", h);
            end
    end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_head_router_checks.svh"
`endif
`endif

endmodule
