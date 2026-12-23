// =====================================================================
// File        : neo_axi_io_master.sv
// Author      : Neo Tsai
// Description : Four owned transactions, one per hart. AW and W advance independently;
//               W transaction order follows AW issue order. Responses are
//               ID-demultiplexed.
// Interface   : device requests / responses per hart, one AXI4 port (AW / W / B / AR /
//               R).
// Note        : One outstanding transaction per hart; AXI ID = hart.
//               A malformed or unauthorized request is answered with an
//               access fault and never issued.
// =====================================================================
module neo_axi_io_master (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Device Request / Response ==========
    input  logic                                         request_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_device_req_t      request_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         request_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         response_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_data_rsp_t        response_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         response_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== AXI Write (AW / W / B) ==========
    output logic                                         aw_valid_o,
    output neo_contract_types_pkg::neo_axi_io_aw_t       aw_bits_o,
    input  logic                                         aw_ready_i,
    output logic                                         w_valid_o,
    output neo_contract_types_pkg::neo_axi_io_w_t        w_bits_o,
    input  logic                                         w_ready_i,
    input  logic                                         b_valid_i,
    input  neo_contract_types_pkg::neo_axi_io_b_t        b_bits_i,
    output logic                                         b_ready_o,

    // ========== AXI Read (AR / R) ==========
    output logic                                         ar_valid_o,
    output neo_contract_types_pkg::neo_axi_io_ar_t       ar_bits_o,
    input  logic                                         ar_ready_i,
    input  logic                                         r_valid_i,
    input  neo_contract_types_pkg::neo_axi_io_r_t        r_bits_i,
    output logic                                         r_ready_o
);

    import neo_contract_types_pkg::*;

    typedef enum logic [2:0] {
        FREE,
        QUEUED,
        ISSUING,
        WAIT_RESPONSE,
        RESPOND
    } state_t;

    // ========== Per Hart ==========
    state_t                           state_q[0:NEO_HARTS-1];
    neo_device_req_t                  req_q[0:NEO_HARTS-1];
    neo_data_rsp_t                    rsp_q[0:NEO_HARTS-1];
    logic [2:0]                       size_q[0:NEO_HARTS-1];
    logic                             take[0:NEO_HARTS-1];
    logic [55:0]                      req_pa[0:NEO_HARTS-1];
    logic [1:0]                       req_hart[0:NEO_HARTS-1];
    logic                             req_allow[0:NEO_HARTS-1];   //external effect is permitted
    logic [2:0]                       req_size[0:NEO_HARTS-1];    //log2 byte
    logic                             bad_size[0:NEO_HARTS-1];
    logic                             misalign[0:NEO_HARTS-1];
    logic                             refuse[0:NEO_HARTS-1];      //answer a fault, never issue

    // ========== Write (AW / W) ==========
    logic                             aw_q;
    logic                             w_q;
    neo_axi_io_aw_t                   aw_bits_q;
    neo_axi_io_w_t                    w_bits_q;
    logic [1:0]                       write_owner_q;
    logic [1:0]                       write_rr_q;
    logic                             write_found;
    logic                             write_go;
    logic [1:0]                       write_h;
    neo_data_write_req_t              write_req;
    neo_axi_io_aw_t                   aw_new;
    neo_axi_io_w_t                    w_new;
    logic                             write_sent;                 //AW and W are both gone

    // ========== Read (AR) ==========
    logic                             ar_q;
    neo_axi_io_ar_t                   ar_bits_q;
    logic [1:0]                       read_owner_q;
    logic [1:0]                       read_rr_q;
    logic                             read_found;
    logic                             read_go;
    logic [1:0]                       read_h;
    neo_axi_io_ar_t                   ar_new;

    // ========== Response (B / R) ==========
    logic                             b_space;
    logic                             r_space;
    logic                             b_buffer_valid;
    logic                             r_buffer_valid;
    logic                             b_consume;
    logic                             r_consume;
    logic [$bits(neo_axi_io_b_t)-1:0] b_buffer_data;
    logic [$bits(neo_axi_io_r_t)-1:0] r_buffer_data;
    neo_axi_io_b_t                    buffered_b;
    neo_axi_io_r_t                    buffered_r;
    logic [1:0]                       b_h;
    logic [1:0]                       r_h;

    function automatic neo_data_rsp_t response(input neo_device_req_t req, input logic error,
                                               input logic [63:0] data);
        neo_data_rsp_t r;
        logic [55:0]   pa;
        r            = '0;
        r.tag        = (req.is_write)? req.write.tag : req.read.tag;
        r.id         = (req.is_write)? req.write.id : req.read.id;
        pa           = (req.is_write)? req.write.pa : req.read.pa;
        r.status     = (error)? NEO_STATUS_FAULT : NEO_STATUS_OK;
        r.data[63:0] = data >> (8 * int'(pa[2:0]));
        if(error) begin
            r.fault.valid = 1;
            r.fault.cause = (req.is_write)? 7 : 5; //7 store 5 load
            r.fault.tval  = {8'b0, pa};
        end
        return r;
    endfunction

    // ========== Request ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            request_ready_o[h] = init_done_o && state_q[h] == FREE;
            take[h]            = request_valid_i[h] && request_ready_o[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(request_bits_i[h].is_write) begin
                req_pa[h]    = request_bits_i[h].write.pa;
                req_hart[h]  = request_bits_i[h].write.id.arch.hart;
                req_allow[h] = request_bits_i[h].write.committed;
            end
            else begin
                req_pa[h]    = request_bits_i[h].read.pa;
                req_hart[h]  = request_bits_i[h].read.id.arch.hart;
                req_allow[h] = !request_bits_i[h].read.speculative;
            end
        end
    end

    //1 2 4 8 byte only, a write must start from byte 0 of its data
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            req_size[h] = 0;
            bad_size[h] = 0;
            if(!request_bits_i[h].is_write) begin
                bad_size[h] = request_bits_i[h].read.size > 3; //最多8 byte
                req_size[h] = (bad_size[h])? 3'd0 : request_bits_i[h].read.size;
            end
            else
                case (request_bits_i[h].write.byte_enable)
                    16'h1:   req_size[h] = 0;
                    16'h3:   req_size[h] = 1;
                    16'hf:   req_size[h] = 2;
                    16'hff:  req_size[h] = 3;
                    default: bad_size[h] = 1;
                endcase
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            case (req_size[h])
                3'd0:    misalign[h] = 0;
                3'd1:    misalign[h] = req_pa[h][0] != 0;
                3'd2:    misalign[h] = req_pa[h][1:0] != 0;
                default: misalign[h] = req_pa[h][2:0] != 0;
            endcase
            refuse[h] = bad_size[h] || misalign[h] || req_hart[h] != 2'(h) || !req_allow[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                req_q[h]  <= '0;
                size_q[h] <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(take[h]) begin
                    req_q[h]  <= request_bits_i[h];
                    size_q[h] <= req_size[h];
                end
    end

    // ========== State ==========
    //order of the ifs matters, later one wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) state_q[h] <= FREE;
        else begin
            if(ar_q && ar_ready_i) state_q[read_owner_q] <= WAIT_RESPONSE;
            if(write_sent) state_q[write_owner_q] <= WAIT_RESPONSE;
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(take[h])                                          state_q[h] <= (refuse[h])? RESPOND : QUEUED;
                else if(response_valid_o[h] && response_ready_i[h])  state_q[h] <= FREE;
            end
            if(write_go) state_q[write_h] <= ISSUING;
            if(read_go) state_q[read_h] <= ISSUING;
            if(b_consume) state_q[b_h] <= RESPOND;
            if(r_consume) state_q[r_h] <= RESPOND;
        end
    end

    // ========== Write (AW / W) ==========
    //round robin, small offset wins
    always_comb begin
        logic [1:0] h;
        write_found = 0;
        write_h     = 0;
        for (int off = NEO_HARTS - 1; off >= 0; off--) begin
            h = 2'((int'(write_rr_q) + off) % NEO_HARTS);
            if(state_q[h] == QUEUED && req_q[h].is_write) begin
                write_found = 1;
                write_h     = h;
            end
        end
    end

    // AW and W leave independently, the next write starts after both are gone
    assign write_go   = write_found && !aw_q && !w_q && init_done_o;
    assign write_sent = (aw_q || w_q) && (!aw_q || aw_ready_i) && (!w_q || w_ready_i);
    assign write_req  = req_q[write_h].write;

    //id = hart
    always_comb begin
        aw_new       = '0;
        aw_new.id    = {2'b0, write_h};
        aw_new.addr  = {8'b0, write_req.pa};
        aw_new.size  = size_q[write_h];
        aw_new.burst = 1;
    end

    always_comb begin
        w_new      = '0;
        w_new.data = write_req.data[63:0] << (8 * int'(write_req.pa[2:0]));
        w_new.strb = write_req.byte_enable[7:0] << write_req.pa[2:0];
        w_new.last = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) aw_q <= 0;
        else if(write_go) aw_q <= 1;
        else if(aw_ready_i) aw_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) w_q <= 0;
        else if(write_go) w_q <= 1;
        else if(w_ready_i) w_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            aw_bits_q     <= '0;
            w_bits_q      <= '0;
            write_owner_q <= 0;
            write_rr_q    <= 0;
        end
        else if(write_go) begin
            aw_bits_q     <= aw_new;
            w_bits_q      <= w_new;
            write_owner_q <= write_h;
            write_rr_q    <= neo_rtl_pkg::neo_hart_next(write_h);
        end
    end

    assign aw_valid_o = aw_q;
    assign aw_bits_o  = aw_bits_q;
    assign w_valid_o  = w_q;
    assign w_bits_o   = w_bits_q;

    // ========== Read (AR) ==========
    always_comb begin
        logic [1:0] h;
        read_found = 0;
        read_h     = 0;
        for (int off = NEO_HARTS - 1; off >= 0; off--) begin
            h = 2'((int'(read_rr_q) + off) % NEO_HARTS);
            if(state_q[h] == QUEUED && !req_q[h].is_write) begin
                read_found = 1;
                read_h     = h;
            end
        end
    end

    assign read_go = read_found && !ar_q && init_done_o;

    always_comb begin
        ar_new       = '0;
        ar_new.id    = {2'b0, read_h};
        ar_new.addr  = {8'b0, req_q[read_h].read.pa};
        ar_new.size  = size_q[read_h];
        ar_new.burst = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ar_q <= 0;
        else if(read_go) ar_q <= 1;
        else if(ar_ready_i) ar_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            ar_bits_q    <= '0;
            read_owner_q <= 0;
            read_rr_q    <= 0;
        end
        else if(read_go) begin
            ar_bits_q    <= ar_new;
            read_owner_q <= read_h;
            read_rr_q    <= neo_rtl_pkg::neo_hart_next(read_h);
        end
    end

    assign ar_valid_o = ar_q;
    assign ar_bits_o  = ar_bits_q;

    // ========== Response (B / R) ==========
    // No comb path from AXI input to output : BREADY/RREADY only look at the fifo space, never at BID/RID.
    assign buffered_b = neo_axi_io_b_t'(b_buffer_data);
    assign buffered_r = neo_axi_io_r_t'(r_buffer_data);
    assign b_ready_o  = init_done_o && b_space;
    assign r_ready_o  = init_done_o && r_space;
    assign b_h        = buffered_b.id[1:0];
    assign r_h        = buffered_r.id[1:0];
    assign b_consume  = init_done_o && b_buffer_valid && buffered_b.id < 4 && state_q[b_h] == WAIT_RESPONSE &&
        req_q[b_h].is_write;
    assign r_consume  = init_done_o && r_buffer_valid && buffered_r.id < 4 && state_q[r_h] == WAIT_RESPONSE &&
        !req_q[r_h].is_write;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rsp_q[h] <= '0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++)
                if(take[h] && refuse[h]) rsp_q[h] <= response(request_bits_i[h], 1'(1), 64'(0));
            if(b_consume) rsp_q[b_h] <= response(req_q[b_h], buffered_b.resp[1], 64'(0));
            if(r_consume) rsp_q[r_h] <= response(req_q[r_h], buffered_r.resp[1] || !buffered_r.last, buffered_r.data);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            response_valid_o[h] = state_q[h] == RESPOND;
            response_bits_o[h]  = rsp_q[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && state_q[h] == FREE && !request_valid_i[h];
    end

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_rv_fifo #(
        .WIDTH ($bits(neo_axi_io_b_t)),
        .DEPTH (2)
    ) u_b_ingress (
        .clk_i,
        .rst_ni,
        .push_valid_i (b_valid_i && init_done_o),
        .push_ready_o (b_space),
        .push_bits_i  (b_bits_i),
        .pop_valid_o  (b_buffer_valid),
        .pop_ready_i  (b_consume),
        .pop_bits_o   (b_buffer_data),
        .count_o      () //not use
    );

    neo_rv_fifo #(
        .WIDTH ($bits(neo_axi_io_r_t)),
        .DEPTH (2)
    ) u_r_ingress (
        .clk_i,
        .rst_ni,
        .push_valid_i (r_valid_i && init_done_o),
        .push_ready_o (r_space),
        .push_bits_i  (r_bits_i),
        .pop_valid_o  (r_buffer_valid),
        .pop_ready_i  (r_consume),
        .pop_bits_o   (r_buffer_data),
        .count_o      () //not use
    );
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_axi_io_master_checks.svh"
`endif
`endif

endmodule
