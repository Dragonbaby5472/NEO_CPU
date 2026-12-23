// =====================================================================
// File        : neo_vec_permute.sv
// Author      : Neo Tsai
// Description : Public vector rearrangement/mask/reduction endpoint. Each phase
//               consumes one source chunk and the preceding private partial result.
//               All subpipes are tagged and independently backpressured; a credited
//               output queue holds immutable offers.
// Interface   : execute in, result out (through a 2-deep output FIFO).
// Note        : route 0 group permute, 1 mask, 2 int reduce, 3 fp reduce, 4
//               scalar move
//               u_output count_o(count)沒在用
// =====================================================================
module neo_vec_permute (
    // ========== Clock / Reset ==========
    input  logic                                     clk_i,
    input  logic                                     rst_ni,

    // ========== Control / Init ==========
    input  logic [3:0]                               ctrl_quiesce_req_i,
    output logic [3:0]                               ctrl_quiescent_o,
    output logic                                     init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t       ctrl_flush_i[0:3],
    input  logic [3:0]                               ctrl_flush_valid_i,
    output logic [3:0]                               ctrl_flush_ack_o,

    // ========== Execute / Result ==========
    input  logic                                     execute_valid_i,
    input  neo_contract_types_pkg::neo_vector_exec_t execute_bits_i,
    output logic                                     execute_ready_o,
    output logic                                     result_valid_o,
    output neo_contract_types_pkg::neo_result_t      result_bits_o,
    input  logic                                     result_ready_i
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_vector_math_pkg::*;

    localparam int N = 5; //0 group 1 mask 2 ired 3 fred 4 scalar

    // ========== Sub Pipes ==========
    logic                           iv[0:N-1];
    logic                           ir[0:N-1];
    logic                           ov[0:N-1];
    logic                           orr[0:N-1];
    logic                           done[0:N-1];
    neo_result_t                    ob[0:N-1];
    logic [3:0]                     quiet[0:N-1];
    logic [3:0]                     ack[0:N-1];
    // ========== Route ==========
    int                             fc;
    int                             f3;
    int                             sel;
    int                             route;
    neo_vector_exec_t               mask_req;
    logic [255:0]                   mask_active;
    // ========== Output ==========
    logic [2:0]                     rr_q;
    int                             selected;
    logic [2:0]                     pick;
    logic                           out_space;
    logic                           push;
    logic [$bits(neo_result_t)-1:0] out_bits;
    // ========== Live ==========
    logic [6:0]                     live_q[0:3];
    logic [3:0]                     live_add;
    logic [3:0]                     live_sub;
    logic [3:0]                     blocked;
    logic                           own_init;

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o (own_init)
    );

    neo_flush_ack #(.N(4)) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );

    assign init_done_o = own_init && done[0] && done[1] && done[2] && done[3] && done[4];

    // ========== Route ==========
    assign fc  = int'(execute_bits_i.op.insn[31:26]);
    assign f3  = int'(execute_bits_i.op.insn[14:12]);
    assign sel = int'(execute_bits_i.op.insn[19:15]);

    always_comb begin
        if(f3 == 2 && fc >= 24 && fc <= 31)                             route = 1; // vmand ...
        else if(f3 == 2 && fc == 20 && (sel inside {1, 2, 3, 16, 17})) route = 1; // vmsbf, viota ...
        else if(f3 == 2 && fc == 16 && (sel inside {16, 17}))          route = 1; // vcpop, vfirst
        else if(f3 == 2 && fc <= 7)                                     route = 2;
        else if(f3 == 0 && (fc inside {48, 49}))                        route = 2;
        else if(f3 == 1 && (fc inside {1, 3, 5, 7, 49, 51}))            route = 3;
        else if((f3 inside {1, 2}) && fc == 16 && sel == 0)             route = 4;
        else                                                            route = 0;
    end

    always_comb begin
        for (int p = 0; p < N; p++) iv[p] = execute_valid_i && route == p;
    end

    assign execute_ready_o = init_done_o && ir[route[2:0]];

    // iota needs the whole mask, elements of other chunks too
    assign mask_req = execute_bits_i;

    always_comb begin
        mask_active = execute_bits_i.active_elements;
        if(fc == 20 && (sel inside {16, 17})) begin
            for (int i = 0; i < 256; i++)
                mask_active[i] = i < int'(execute_bits_i.vl) && i >= int'(execute_bits_i.vstart) &&
                    (execute_bits_i.op.insn[25] || execute_bits_i.operand[3][i]);
            for (int i = 0; i < 32; i++)
                if(int'(execute_bits_i.element_base) + i < 256)
                    mask_active[$unsigned(8'(int'(execute_bits_i.element_base)+i))] = execute_bits_i.active_elements[i];
        end
    end

    // ========== Output Pick ==========
    // rr, small i wins
    always_comb begin
        int p;
        p        = 0;
        selected = -1;
        for (int i = N - 1; i >= 0; i--) begin
            p = int'(rr_q) + i;
            if(p >= N) p -= N;
            if(ov[p[2:0]]) selected = p;
        end
    end

    assign pick = (selected < 0)? 3'd0 : selected[2:0];
    assign push = selected >= 0 && out_space;

    always_comb begin
        for (int p = 0; p < N; p++) orr[p] = push && selected == p;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   rr_q <= 0;
        else if(push) rr_q <= 3'(selected == N - 1 ? 0 : selected + 1);
    end

    // ========== Output FIFO ==========
    neo_rv_fifo #(
        .WIDTH ($bits(neo_result_t)),
        .DEPTH (2)
    ) u_output (
        .clk_i,
        .rst_ni,
        .push_valid_i (push),
        .push_ready_o (out_space),
        .push_bits_i  (ob[pick]),
        .pop_valid_o  (result_valid_o),
        .pop_ready_i  (result_ready_i),
        .pop_bits_o   (out_bits),
        .count_o      ()
    );
    assign result_bits_o = neo_result_t'(out_bits);

    // ========== Live Count ==========
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            live_add[h] = execute_valid_i && execute_ready_o && execute_bits_i.op.id.arch.hart == 2'(h);
            live_sub[h] = result_valid_o && result_ready_i && result_bits_o.id.arch.hart == 2'(h);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < 4; h++) live_q[h] <= 0;
        else
            for (int h = 0; h < 4; h++) begin
                if(live_add[h] && !live_sub[h])      live_q[h] <= live_q[h] + 1'b1;
                else if(!live_add[h] && live_sub[h]) live_q[h] <= live_q[h] - 1'b1;
            end
    end

    always_comb begin
        for (int h = 0; h < 4; h++) blocked[h] = live_q[h] != 0;
        if(execute_valid_i) blocked[execute_bits_i.op.id.arch.hart] = 1;
    end

    always_comb begin
        for (int h = 0; h < 4; h++) ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && live_q[h] == 0;
    end

    // ========== Sub Pipes ==========
    neo_vec_group_permute u_group (
        .clk_i,
        .rst_ni,
        .init_done_o      (done[0]),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o (quiet[0]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o (ack[0]),
        .execute_valid_i  (iv[0]),
        .execute_ready_o  (ir[0]),
        .execute_bits_i,
        .vstart_i         (execute_bits_i.vstart),
        .result_valid_o   (ov[0]),
        .result_ready_i   (orr[0]),
        .result_bits_o    (ob[0])
    );

    neo_vec_mask u_mask (
        .clk_i,
        .rst_ni,
        .init_done_o       (done[1]),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o  (quiet[1]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o  (ack[1]),
        .execute_valid_i   (iv[1]),
        .execute_ready_o   (ir[1]),
        .execute_bits_i    (mask_req),
        .active_elements_i (mask_active),
        .vstart_i          (execute_bits_i.vstart),
        .result_valid_o    (ov[1]),
        .result_ready_i    (orr[1]),
        .result_bits_o     (ob[1])
    );

    neo_vec_phase_reduce #(
        .FP (0)
    ) u_ired (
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
        .execute_bits_i,
        .result_valid_o   (ov[2]),
        .result_ready_i   (orr[2]),
        .result_bits_o    (ob[2])
    );

    neo_vec_phase_reduce #(
        .FP (1)
    ) u_fred (
        .clk_i,
        .rst_ni,
        .init_done_o      (done[3]),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o (quiet[3]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o (ack[3]),
        .execute_valid_i  (iv[3]),
        .execute_ready_o  (ir[3]),
        .execute_bits_i,
        .result_valid_o   (ov[3]),
        .result_ready_i   (orr[3]),
        .result_bits_o    (ob[3])
    );

    neo_vec_scalar_move u_scalar (
        .clk_i,
        .rst_ni,
        .init_done_o      (done[4]),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o (quiet[4]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o (ack[4]),
        .execute_valid_i  (iv[4]),
        .execute_ready_o  (ir[4]),
        .execute_bits_i,
        .result_valid_o   (ov[4]),
        .result_ready_i   (orr[4]),
        .result_bits_o    (ob[4])
    );
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_vec_permute_checks.svh"
`endif
`endif

endmodule
