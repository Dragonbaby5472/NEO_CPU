// =====================================================================
// File        : neo_vec_compute.sv
// Author      : Neo Tsai
// Description : Owner-local compute composition: two SIMD FMA pipes, one public
//               phase/mask/ reduction endpoint, and one banked divsqrt. Result lanes
//               retain exact uop IDs.
// Interface   : execute x2 in (from sequencer), result x4 out: 0,1 FMA, 2 permute, 3
//               divsqrt.
// Note        : route 0 = FMA(直接對到同號pipe), 1 = permute, 2 = divsqrt
// =====================================================================
module neo_vec_compute (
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

    // ========== Execute In / Result Out ==========
    input  logic                                     execute_valid_i[0:1],
    input  neo_contract_types_pkg::neo_vector_exec_t execute_bits_i[0:1],
    output logic                                     execute_ready_o[0:1],
    output logic                                     result_valid_o[0:3],
    output neo_contract_types_pkg::neo_result_t      result_bits_o[0:3],
    input  logic                                     result_ready_i[0:3]
);
    import neo_contract_types_pkg::*;
    import neo_vector_plan_pkg::*;

    // ========== Units ==========
    // 0,1 FMA (port 0,1), 2 permute, 3 div
    logic             iv[0:3];
    logic             ir[0:3];
    neo_vector_exec_t ib[0:3];
    logic             done[0:3];
    logic [3:0]       quiet[0:3];
    logic [3:0]       ack[0:3];
    logic [3:0]       own_ack;
    // ========== Route ==========
    int               route[0:1];       // 0 FMA, 1 permute, 2 div
    int               chosen[0:1];
    logic             pref_q[0:1];
    logic             locked_q[0:1];    //not ready就鎖住
    logic             lock_port_q[0:1];
    // ========== Live ==========
    logic [6:0]       live_q[0:3];      //per hart inflight
    logic [3:0]       blocked;
    // ========== Div Control ==========
    // div is shared with the FP cluster : NEO_HARTS slots only, here 4. Unused slots are always quiet
    neo_flush_t           div_flush[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] div_quiet;
    logic [NEO_HARTS-1:0] div_ack;

    // ========== Route ==========
    always_comb begin
        for (int p = 0; p < 2; p++) route[p] = execution_route(execute_bits_i[p]);
    end

    //permute / div 兩個人搶,rr
    always_comb begin
        int p;
        p = 0;
        for (int r = 0; r < 2; r++) begin
            chosen[r] = -1;
            for (int off = 1; off >= 0; off--) begin
                p = (int'(pref_q[r]) + off) & 1;
                if(execute_valid_i[p[0:0]] && route[p[0:0]] == r + 1) chosen[r] = p;
            end
            if(locked_q[r]) chosen[r] = int'(lock_port_q[r]);
        end
    end

    always_comb begin
        for (int u = 0; u < 4; u++) begin
            iv[u] = 0;
            ib[u] = '0;
        end
        for (int p = 0; p < 2; p++)
            if(route[p] == 0) begin
                iv[p] = execute_valid_i[p];
                ib[p] = execute_bits_i[p];
            end
        for (int r = 0; r < 2; r++)
            if(chosen[r] >= 0) begin
                iv[r+2] = execute_valid_i[chosen[r][0:0]];
                ib[r+2] = execute_bits_i[chosen[r][0:0]];
            end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) execute_ready_o[p] = route[p] == 0 && ir[p];
        for (int r = 0; r < 2; r++) if(chosen[r] >= 0) execute_ready_o[chosen[r][0:0]] = ir[r+2];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 2; r++) pref_q[r] <= 0;
        else
            for (int r = 0; r < 2; r++) if(chosen[r] >= 0 && iv[r+2] && ir[r+2]) pref_q[r] <= !1'(chosen[r]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 2; r++) locked_q[r] <= 0;
        else
            for (int r = 0; r < 2; r++) if(chosen[r] >= 0 && iv[r+2]) locked_q[r] <= !ir[r+2];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 2; r++) lock_port_q[r] <= 0;
        else
            for (int r = 0; r < 2; r++) if(chosen[r] >= 0 && iv[r+2] && !ir[r+2]) lock_port_q[r] <= 1'(chosen[r]);
    end

    // ========== Live Count ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < 4; h++) live_q[h] <= 0;
        else
            for (int h = 0; h < 4; h++) begin
                int change;
                change = 0;
                for (int p = 0; p < 2; p++)
                    if(execute_valid_i[p] && execute_ready_o[p] && execute_bits_i[p].op.id.arch.hart == 2'(h)) change++;
                for (int r = 0; r < 4; r++)
                    if(result_valid_o[r] && result_ready_i[r] && result_bits_o[r].id.arch.hart == 2'(h)) change--;
                live_q[h] <= 7'(int'(live_q[h]) + change);
            end
    end

    // ========== Init / Quiesce / Flush ==========
    always_comb begin
        for (int h = 0; h < 4; h++) blocked[h] = live_q[h] != 0;
        for (int p = 0; p < 2; p++) if(execute_valid_i[p]) blocked[execute_bits_i[p].op.id.arch.hart] = 1;
    end

    assign init_done_o      = done[0] && done[1] && done[2] && done[3];
    assign ctrl_quiescent_o = quiet[0] & quiet[1] & quiet[2] & quiet[3] & ~blocked;
    assign ctrl_flush_ack_o = own_ack & ack[0] & ack[1] & ack[2] & ack[3];

    neo_flush_ack #(.N(4)) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (own_ack)
    );

    // ========== FMA x2 ==========
    for (genvar p = 0; p < 2; p++) begin : g_fma
        neo_fp_vec_fma u (
            .clk_i,
            .rst_ni,
            .init_done_o      (done[p]),
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o (quiet[p]),
            .ctrl_flush_i,
            .ctrl_flush_valid_i,
            .ctrl_flush_ack_o (ack[p]),
            .execute_valid_i  (iv[p]),
            .execute_ready_o  (ir[p]),
            .execute_bits_i   (ib[p]),
            .result_valid_o   (result_valid_o[p]),
            .result_ready_i   (result_ready_i[p]),
            .result_bits_o    (result_bits_o[p])
        );
    end

    // ========== Permute / Mask / Reduce ==========
    neo_vec_permute u_permute (
        .clk_i,
        .rst_ni,
        .init_done_o      (done[2]),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o (quiet[2]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o (ack[2]),
        .execute_valid_i  (iv[2]),
        .execute_ready_o  (ir[2]),
        .execute_bits_i   (ib[2]),
        .result_valid_o   (result_valid_o[2]),
        .result_ready_i   (result_ready_i[2]),
        .result_bits_o    (result_bits_o[2])
    );

    // ========== Div / Sqrt ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) div_flush[h] = ctrl_flush_i[h];
    end

    always_comb begin
        quiet[3]                = ctrl_quiesce_req_i;
        quiet[3][NEO_HARTS-1:0] = div_quiet;
    end

    always_comb begin
        ack[3]                = '1;
        ack[3][NEO_HARTS-1:0] = div_ack;
    end

    neo_fp_divsqrt u_div (
        .clk_i,
        .rst_ni,
        .init_done_o        (done[3]),
        .ctrl_quiesce_req_i (ctrl_quiesce_req_i[NEO_HARTS-1:0]),
        .ctrl_quiescent_o   (div_quiet),
        .ctrl_flush_i       (div_flush),
        .ctrl_flush_valid_i (ctrl_flush_valid_i[NEO_HARTS-1:0]),
        .ctrl_flush_ack_o   (div_ack),
        .execute_valid_i    (iv[3]),
        .execute_ready_o    (ir[3]),
        .execute_bits_i     (ib[3]),
        .result_valid_o     (result_valid_o[3]),
        .result_ready_i     (result_ready_i[3]),
        .result_bits_o      (result_bits_o[3])
    );

endmodule
