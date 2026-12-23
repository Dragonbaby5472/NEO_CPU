// =====================================================================
// File        : neo_nc_atomic.sv
// Author      : Neo Tsai
// Description : Uncached atomics/CMO transport. Four owned entries, never canceled
//               after acceptance. Atomicity and coherence are performed by the L2
//               transient owner. This local LR identity gate makes cached/NC LR/SC
//               share one architectural reservation per hart; the L2 and ACE monitors
//               check local/global interference.
// Interface   : one atomic request / response channel, reservation boundary / clear
//               per hart, one line channel.
// Note        : op 2 = LR, op 3 = SC; an SC without a matching reservation
//               answers 1 (fail) without a line request.
// =====================================================================
module neo_nc_atomic (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Request / Response ==========
    input  logic                                         request_valid_i,
    output logic                                         request_ready_o,
    input  neo_contract_types_pkg::neo_atomic_req_t      request_bits_i,
    output logic                                         response_valid_o,
    input  logic                                         response_ready_i,
    output neo_contract_types_pkg::neo_data_rsp_t        response_bits_o,

    // ========== Reservation ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] boundary_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] reservation_clear_o,

    // ========== Line Port ==========
    output logic                                         line_valid_o,
    input  logic                                         line_ready_i,
    output neo_contract_types_pkg::neo_line_req_t        line_bits_o,
    input  logic                                         line_response_valid_i,
    output logic                                         line_response_ready_o,
    input  neo_contract_types_pkg::neo_line_rsp_t        line_response_bits_i,

    // ========== Busy ==========
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] busy_o
);

    import neo_contract_types_pkg::*;

    localparam logic [4:0] OP_LR = 5'd2, OP_SC = 5'd3;

    typedef enum logic [1:0] {
        IDLE,
        QUEUED,
        SENT,
        REPLY
    } state_t;

    // ========== Per Hart ==========
    state_t               state_q[0:NEO_HARTS-1];
    neo_atomic_req_t      req_q[0:NEO_HARTS-1];
    neo_data_rsp_t        rsp_q[0:NEO_HARTS-1];
    logic [11:0]          generation_q[0:NEO_HARTS-1];   //new tag every send

    // ========== Reservation ==========
    logic                 valid_q[0:NEO_HARTS-1];
    logic                 dead_q[0:NEO_HARTS-1];         //boundary came, this LR can not reserve
    logic [55:0]          address_q[0:NEO_HARTS-1];
    logic [1:0]           size_q[0:NEO_HARTS-1];

    // ========== Request ==========
    logic [1:0]           req_h;
    logic [NEO_HARTS-1:0] take;
    logic                 lr_sc;
    logic                 sc_fail;
    neo_data_rsp_t        fail_rsp;

    // ========== Line Request ==========
    logic [1:0]           rr_q;
    logic                 lv_q;
    neo_line_req_t        lq_q;
    logic                 found;
    logic                 send;
    logic [1:0]           send_h;
    logic [11:0]          send_gen;
    neo_atomic_req_t      send_req;
    neo_line_req_t        send_line;

    // ========== Line Response ==========
    logic [1:0]           back_h;
    logic                 back;
    neo_atomic_req_t      back_req;
    neo_data_rsp_t        back_rsp;
    logic                 lr_ok;

    // ========== Output ==========
    logic [1:0]           out_rr_q;
    logic                 ov_q;
    neo_data_rsp_t        oq_q;
    logic                 reply_v;
    logic                 out_load;
    logic [1:0]           out_h;

    // ========== Request ==========
    assign req_h           = request_bits_i.id.arch.hart;
    assign request_ready_o = state_q[req_h] == IDLE;
    assign lr_sc           = request_bits_i.op inside {OP_LR, OP_SC};

    //SC 沒reservation直接fail
    assign sc_fail = request_bits_i.op == OP_SC &&
        !(valid_q[req_h] && address_q[req_h] == request_bits_i.pa && size_q[req_h] == request_bits_i.size);

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) take[h] = request_valid_i && request_ready_o && req_h == 2'(h);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) req_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(take[h]) req_q[h] <= request_bits_i;
    end

    // ========== State ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) state_q[h] <= IDLE;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                case (state_q[h])
                    IDLE:   if(take[h]) state_q[h] <= (sc_fail)? REPLY : QUEUED;
                    QUEUED: if(send && send_h == 2'(h)) state_q[h] <= SENT;
                    SENT:   if(back && back_h == 2'(h)) state_q[h] <= REPLY;
                    REPLY:  if(out_load && out_h == 2'(h)) state_q[h] <= IDLE;
                endcase
    end

    // ========== Reservation ==========
    //tell L1D to drop its own one
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) reservation_clear_o[h] = take[h] && lr_sc;
    end

    assign lr_ok = back && back_req.op == OP_LR && back_rsp.status == NEO_STATUS_OK && !dead_q[back_h];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) valid_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(boundary_i[h])                    valid_q[h] <= 0;
                else if(lr_ok && back_h == 2'(h))    valid_q[h] <= 1;
                else if(take[h] && lr_sc)            valid_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) dead_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(boundary_i[h] && (state_q[h] != IDLE || take[h])) dead_q[h] <= 1;
                else if(take[h])                                     dead_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                address_q[h] <= 0;
                size_q[h]    <= 0;
            end
        else if(lr_ok) begin
            address_q[back_h] <= back_req.pa;
            size_q[back_h]    <= back_req.size;
        end
    end

    // ========== Line Request ==========
    //round robin, small offset wins
    always_comb begin
        logic [1:0] h;
        found  = 0;
        send_h = 0;
        for (int off = NEO_HARTS - 1; off >= 0; off--) begin
            h = 2'((int'(rr_q) + off) % NEO_HARTS);
            if(state_q[h] == QUEUED) begin
                found  = 1;
                send_h = h;
            end
        end
    end

    assign send     = found && (!lv_q || line_ready_i);
    assign send_req = req_q[send_h];
    assign send_gen = generation_q[send_h] + 12'd1;

    always_comb begin
        send_line                 = '0;
        send_line.tag             = {2'b01, send_gen, send_h};
        send_line.client          = 15;
        send_line.op              = NEO_LINE_OP_ATOMIC_NC;
        send_line.attributes      = send_req.attributes;
        send_line.pa              = {send_req.pa[55:6], 6'b0};
        send_line.data[63:0]      = send_req.data;
        send_line.atomic_op       = send_req.op;
        send_line.atomic_size     = send_req.size;
        send_line.atomic_offset   = send_req.pa[5:0];
        send_line.atomic_hart     = send_h;
        send_line.atomic_expected = send_req.expected;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) lv_q <= 0;
        else if(send) lv_q <= 1;
        else if(line_ready_i) lv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) lq_q <= '0;
        else if(send) lq_q <= send_line;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rr_q <= 0;
        else if(send) rr_q <= neo_rtl_pkg::neo_hart_next(send_h);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) generation_q[h] <= 0;
        else if(send) generation_q[send_h] <= send_gen;
    end

    assign line_valid_o = lv_q;
    assign line_bits_o  = (lv_q)? lq_q : '0;

    // ========== Line Response ==========
    assign line_response_ready_o = 1;
    assign back_h   = line_response_bits_i.tag[1:0];
    assign back     = line_response_valid_i && state_q[back_h] == SENT &&
        line_response_bits_i.tag == {2'b01, generation_q[back_h], back_h};
    assign back_req = req_q[back_h];

    // CAS RETRY means compare fail, not send again (the PTW reads again by itself)
    always_comb begin
        back_rsp            = '0;
        back_rsp.id         = back_req.id;
        back_rsp.tag        = back_req.tag;
        back_rsp.data[63:0] = line_response_bits_i.data[63:0];
        back_rsp.status     = line_response_bits_i.status;
    end

    always_comb begin
        fail_rsp        = '0;
        fail_rsp.id     = request_bits_i.id;
        fail_rsp.tag    = request_bits_i.tag;
        fail_rsp.data   = 1;
        fail_rsp.status = NEO_STATUS_OK;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rsp_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(back && back_h == 2'(h))  rsp_q[h] <= back_rsp;
                else if(take[h] && sc_fail)  rsp_q[h] <= fail_rsp;
            end
    end

    // ========== Output ==========
    always_comb begin
        logic [1:0] h;
        reply_v = 0;
        out_h   = 0;
        for (int off = NEO_HARTS - 1; off >= 0; off--) begin
            h = 2'((int'(out_rr_q) + off) % NEO_HARTS);
            if(state_q[h] == REPLY) begin
                reply_v = 1;
                out_h   = h;
            end
        end
    end

    assign out_load = reply_v && (!ov_q || response_ready_i);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ov_q <= 0;
        else if(out_load) ov_q <= 1;
        else if(response_ready_i) ov_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) oq_q <= '0;
        else if(out_load) oq_q <= rsp_q[out_h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) out_rr_q <= 0;
        else if(out_load) out_rr_q <= neo_rtl_pkg::neo_hart_next(out_h);
    end

    assign response_valid_o = ov_q;
    assign response_bits_o  = (ov_q)? oq_q : '0;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            busy_o[h] = state_q[h] != IDLE || (ov_q && oq_q.id.arch.hart == 2'(h));
    end

endmodule
