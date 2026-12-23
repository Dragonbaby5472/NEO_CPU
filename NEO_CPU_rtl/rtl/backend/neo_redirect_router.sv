// =====================================================================
// File        : neo_redirect_router.sv
// Author      : Neo Tsai
// Description : 2H+1 redirect sources (H execute, H retire, 1 system) into 2H
//               recovery lanes, two per hart (h and h+H). Per hart the oldest pending candidate is
//               registered into the first free of its two output slots; a candidate
//               that is not older than a redirect already held for that hart is
//               accepted and dropped (the held recovery kills its instruction anyway).
//               A stalled output is never rewritten; an older redirect arriving later
//               takes the second slot. Equal sequence: the inclusive cut (kill_equal)
//               is the stronger one.
// Interface   : redirect requests x5 (exec 0~1, retire 2~3, system 4), recovery lanes
//               x4 (lane h / h+2 for hart h).
// =====================================================================
module neo_redirect_router (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Request / Response ==========
    input  logic                                         request_valid_i[0:2*neo_contract_types_pkg::NEO_HARTS],
    input  neo_contract_types_pkg::neo_redirect_t        request_bits_i[0:2*neo_contract_types_pkg::NEO_HARTS],
    output logic                                         request_ready_o[0:2*neo_contract_types_pkg::NEO_HARTS],
    output logic                                         response_valid_o[0:2*neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_redirect_t        response_bits_o[0:2*neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         response_ready_i[0:2*neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int NREQ = 2 * NEO_HARTS + 1; //exec, retire, system

    logic            v_q[0:2*NEO_HARTS-1]; //0~1 slot a, 2~3 slot b
    logic            v_d[0:2*NEO_HARTS-1];
    neo_redirect_t   b_q[0:2*NEO_HARTS-1];
    neo_redirect_t   b_d[0:2*NEO_HARTS-1];
    logic [NREQ-1:0] mine[0:NEO_HARTS-1];    //request belongs to hart h
    logic [NREQ-1:0] covered[0:NEO_HARTS-1]; //slot already has a stronger one, drop it
    logic            free_a[0:NEO_HARTS-1];
    logic            free_b[0:NEO_HARTS-1];
    int              chosen[0:NEO_HARTS-1];  //strongest one, -1 = none
    int              slot[0:NEO_HARTS-1];    //where to put, -1 = full

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    // 1 when a is at least as strong a recovery as b (older, or the same instruction with an inclusive cut)
    function automatic logic covers(input neo_redirect_t a, input neo_redirect_t b);
        if(a.id.seq == b.id.seq) return a.kill_equal || !b.kill_equal;
        return seq_younger(b.id.seq, a.id.seq);
    endfunction

    // ========== Request Check ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < NREQ; i++)
                mine[h][i] = request_valid_i[i] && int'(request_bits_i[i].id.hart) == h;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < NREQ; i++)
                covered[h][i] = mine[h][i] && ((v_q[h] && covers(b_q[h], request_bits_i[i])) ||
                                               (v_q[h+NEO_HARTS] && covers(b_q[h+NEO_HARTS], request_bits_i[i])));
    end

    // ========== Pick ==========
    //find strongest from the rest
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            chosen[h] = -1;
            for (int i = 0; i < NREQ; i++)
                if(mine[h][i] && !covered[h][i] &&
                   (chosen[h] < 0 || covers(request_bits_i[i], request_bits_i[chosen[h][2:0]]))) chosen[h] = i;
        end
    end

    // ========== Slot ==========
    //leaving this cycle is also free
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            free_a[h] = !v_q[h] || response_ready_i[h];
            free_b[h] = !v_q[h+NEO_HARTS] || response_ready_i[h+NEO_HARTS];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(chosen[h] >= 0 && free_a[h])      slot[h] = h; //a先
            else if(chosen[h] >= 0 && free_b[h]) slot[h] = h + NEO_HARTS;
            else                                 slot[h] = -1;
        end
    end

    // ========== Request Ready ==========
    //covered: always take. If one goes to slot, take it and all it covers
    always_comb begin
        for (int i = 0; i < NREQ; i++) begin
            request_ready_o[i] = 0;
            for (int h = 0; h < NEO_HARTS; h++)
                if(covered[h][i] || (mine[h][i] && slot[h] >= 0 &&
                   (i == chosen[h] || covers(request_bits_i[chosen[h][2:0]], request_bits_i[i])))) request_ready_o[i] = 1;
        end
    end

    // ========== Next Slot ==========
    always_comb begin
        for (int l = 0; l < 2*NEO_HARTS; l++) begin
            if(slot[l%NEO_HARTS] == l)             v_d[l] = 1;
            else if(v_q[l] && response_ready_i[l]) v_d[l] = 0; //sent, no new one
            else                                   v_d[l] = v_q[l];
        end
    end

    always_comb begin
        for (int l = 0; l < 2*NEO_HARTS; l++)
            b_d[l] = (slot[l%NEO_HARTS] == l)? request_bits_i[chosen[l%NEO_HARTS][2:0]] : b_q[l];
    end

    // ========== Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int l = 0; l < 2*NEO_HARTS; l++) v_q[l] <= 0;
        else        for (int l = 0; l < 2*NEO_HARTS; l++) v_q[l] <= v_d[l];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int l = 0; l < 2*NEO_HARTS; l++) b_q[l] <= '0;
        else        for (int l = 0; l < 2*NEO_HARTS; l++) if(v_d[l]) b_q[l] <= b_d[l]; //hold if empty
    end

    // ========== Outputs ==========
    always_comb begin
        for (int l = 0; l < 2*NEO_HARTS; l++) begin
            response_valid_o[l] = v_q[l];
            response_bits_o[l]  = (v_q[l])? b_q[l] : '0;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && !v_q[h] && !v_q[h+NEO_HARTS] && mine[h] == 0;
    end
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_redirect_router_checks.svh"
`endif
`endif

endmodule
