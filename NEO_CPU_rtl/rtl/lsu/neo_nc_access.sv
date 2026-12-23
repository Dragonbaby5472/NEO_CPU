// =====================================================================
// File        : neo_nc_access.sv
// Author      : Neo Tsai
// Description : Coherent Normal non-cacheable scalar transport. Requests have already
//               been authorized at the ROB head by neo_device_unit; accepted
//               obligations survive speculative flushes. One owned transaction per
//               hart, round-robin line issue. Data/BE on the input are low-justified
//               (the same convention as the IO master). NC tags use bit 15 = 0; L1D
//               writebacks sharing this port use bit 15 = 1.
// Interface   : NC requests / responses per hart, one line request / response channel.
// Note        : Tag = {2'b00, generation, hart}; bit 15 = 0 tells NC from
//               L1D writebacks.
// =====================================================================
module neo_nc_access (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Request / Response ==========
    input  logic                                         request_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         request_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_device_req_t      request_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         response_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         response_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_data_rsp_t        response_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],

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

    typedef enum logic [1:0] {
        IDLE,
        QUEUED,
        SENT,
        REPLY
    } state_t;

    // ========== Per Hart ==========
    state_t          state_q[0:NEO_HARTS-1];
    neo_device_req_t req_q[0:NEO_HARTS-1];
    neo_data_rsp_t   rsp_q[0:NEO_HARTS-1];
    logic [11:0]     generation_q[0:NEO_HARTS-1];    //new tag every send

    // ========== Line Request ==========
    logic [1:0]      rr_q;
    logic            lv_q;
    neo_line_req_t   lq_q;
    logic            line_free;
    logic            found;
    logic            send;
    logic [1:0]      send_h;
    logic [11:0]     send_gen;
    neo_device_req_t send_req;
    logic [55:0]     send_pa;
    neo_line_req_t   send_line;

    // ========== Line Response ==========
    logic [1:0]      back_h;
    logic            back;
    logic            back_retry;
    neo_device_req_t back_req;
    logic [55:0]     back_pa;
    neo_data_rsp_t   back_rsp;

    function automatic logic [55:0] address(input neo_device_req_t q);
        return (q.is_write)? q.write.pa : q.read.pa;
    endfunction

    // ========== Request ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            request_ready_o[h] = state_q[h] == IDLE;
            busy_o[h]          = state_q[h] != IDLE;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) req_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(request_valid_i[h] && request_ready_o[h]) req_q[h] <= request_bits_i[h];
    end

    // ========== State ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) state_q[h] <= IDLE;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                case (state_q[h])
                    IDLE:   if(request_valid_i[h]) state_q[h] <= QUEUED;
                    QUEUED: if(send && send_h == 2'(h)) state_q[h] <= SENT;
                    SENT:   if(back && back_h == 2'(h)) state_q[h] <= (back_retry)? QUEUED : REPLY;
                    REPLY:  if(response_ready_i[h]) state_q[h] <= IDLE;
                endcase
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

    assign line_free = !lv_q || line_ready_i;
    assign send      = line_free && found;
    assign send_req  = req_q[send_h];
    assign send_pa   = address(send_req);
    assign send_gen  = generation_q[send_h] + 12'd1;

    always_comb begin
        send_line            = '0;
        send_line.tag        = {2'b00, send_gen, send_h};
        send_line.client     = 15;
        send_line.op         = (send_req.is_write)? NEO_LINE_OP_WRITE_NC : NEO_LINE_OP_READ_NC;
        send_line.pa         = {send_pa[55:6], 6'b0};
        send_line.attributes = 2;
        if(send_req.is_write) begin
            send_line.data        = 512'(send_req.write.data) << (8 * send_pa[5:0]);
            send_line.byte_enable = 64'(send_req.write.byte_enable) << send_pa[5:0];
        end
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
    assign back_h     = line_response_bits_i.tag[1:0];
    assign back       = line_response_valid_i && state_q[back_h] == SENT &&
        line_response_bits_i.tag == {2'b00, generation_q[back_h], back_h};
    assign back_retry = line_response_bits_i.status inside {NEO_STATUS_RETRY, NEO_STATUS_STALE};
    assign back_req   = req_q[back_h];
    assign back_pa    = address(back_req);

    // Device unit adds VA and fault cause. A failed store is reported there as machine error.
    always_comb begin
        back_rsp        = '0;
        back_rsp.tag    = (back_req.is_write)? back_req.write.tag : back_req.read.tag;
        back_rsp.id     = (back_req.is_write)? back_req.write.id : back_req.read.id;
        back_rsp.status = line_response_bits_i.status;
        if(!back_req.is_write) back_rsp.data = 128'(line_response_bits_i.data >> (8 * back_pa[5:0]));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rsp_q[h] <= '0;
        else if(back && !back_retry) rsp_q[back_h] <= back_rsp;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            response_valid_o[h] = state_q[h] == REPLY;
            response_bits_o[h]  = (response_valid_o[h])? rsp_q[h] : '0;
        end
    end

endmodule
