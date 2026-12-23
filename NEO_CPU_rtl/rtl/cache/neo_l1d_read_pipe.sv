// =====================================================================
// File        : neo_l1d_read_pipe.sv
// Author      : Neo Tsai
// Description : Five-entry per-lane ingress. Input credit depends only on registered
//               count; no SRAM/bank/consumer READY path reaches the external request
//               READY. Lookahead has no architectural effect: the L1D rechecks
//               tags/MSHRs when popping the head. An empty queue falls through: the
//               arriving request is the head in the same cycle and is stored only if
//               the L1D does not take it (the request READY still depends only on the
//               registered count).
// Interface   : one read request lane in, head + 3 lookahead entries out, busy harts.
// =====================================================================
module neo_l1d_read_pipe (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Request / Head / Lookahead ==========
    input  logic                                         enable_i,
    input  logic                                         request_valid_i,
    input  neo_contract_types_pkg::neo_data_read_req_t   request_i,
    output logic                                         request_ready_o,
    output logic                                         head_valid_o,
    output neo_contract_types_pkg::neo_data_read_req_t   head_o,
    input  logic                                         head_ready_i,
    output logic                                         ahead_valid_o[0:2],
    output neo_contract_types_pkg::neo_data_read_req_t   ahead_o[0:2],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] busy_harts_o
);
    import neo_contract_types_pkg::*;

    neo_data_read_req_t q[0:4]; //5 entries
    logic [2:0]         head_q;
    logic [2:0]         tail_q;
    logic [2:0]         count_q;
    logic               empty;
    logic               push;
    logic               pop;

    function automatic logic [2:0] step(input logic [2:0] index_, input int amount_); //mod 5
        int value_;
        value_ = int'(index_) + amount_;
        if(value_ >= 5) value_ -= 5;
        return 3'(value_);
    endfunction

    // ========== Outputs ==========
    assign empty           = count_q == 0;
    assign request_ready_o = enable_i && count_q < 5;
    assign head_valid_o    = enable_i && (!empty || request_valid_i);
    assign head_o          = (!head_valid_o)? '0 : (!empty)? q[head_q] : request_i;

    always_comb begin
        for (int a = 0; a < 3; a++) begin
            ahead_valid_o[a] = enable_i && count_q > 3'(a + 1);
            ahead_o[a]       = (ahead_valid_o[a])? q[step(head_q, a+1)] : '0;
        end
    end

    always_comb begin
        busy_harts_o = 0;
        for (int a = 0; a < 5; a++)
            if(a < int'(count_q)) busy_harts_o[q[step(head_q, a)].id.arch.hart] = 1;
        if(enable_i && empty && request_valid_i) busy_harts_o[request_i.id.arch.hart] = 1;
    end

    // ========== Queue ==========
    // empty and taken in the same cycle : no need to save
    assign push = request_valid_i && request_ready_o && !(empty && head_ready_i);
    assign pop  = head_valid_o && head_ready_i && !empty;

    always_ff @(posedge clk_i) begin
        if(rst_ni && push) q[tail_q] <= request_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   tail_q <= 0;
        else if(push) tail_q <= step(tail_q, 1);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)  head_q <= 0;
        else if(pop) head_q <= step(head_q, 1);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)           count_q <= 0;
        else if(push && !pop) count_q <= count_q + 3'd1;
        else if(!push && pop) count_q <= count_q - 3'd1;
    end

endmodule
