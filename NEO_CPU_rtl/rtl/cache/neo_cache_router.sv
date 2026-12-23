// =====================================================================
// File        : neo_cache_router.sv
// Author      : Neo Tsai
// Description : Line-channel router. Admission reserves a full response slot before
//               forwarding. Slots [0, GENERAL) are shared, followed by reserved
//               WB/EVICT slots, then reserved I/PTW READ_SHARED/READ_NC slots. No line
//               transaction is canceled by architectural recovery.
// Interface   : client line requests x6 + prefetch, slice requests / responses x2.
// =====================================================================
module neo_cache_router #(
    parameter int SLOTS_PER_SLICE          = 64,
    parameter int RESERVED_READ_SLOTS      = 16,
    parameter int RESERVED_WB_SLOTS        = (SLOTS_PER_SLICE - RESERVED_READ_SLOTS >= 16 ? 8 : 0),
    parameter logic [5:0] READ_CLIENT_MASK = 6'b110001
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Clients ==========
    input  logic                                         client_request_valid_i[0:5],
    input  neo_contract_types_pkg::neo_line_req_t        client_request_bits_i[0:5],
    output logic                                         client_request_ready_o[0:5],
    output logic                                         client_response_valid_o[0:5],
    output neo_contract_types_pkg::neo_line_rsp_t        client_response_bits_o[0:5],
    input  logic                                         client_response_ready_i[0:5],
    // ========== Slices ==========
    output logic                                         slice_request_valid_o[0:1],
    output neo_contract_types_pkg::neo_line_req_t        slice_request_bits_o[0:1],
    input  logic                                         slice_request_ready_i[0:1],
    input  logic                                         slice_response_valid_i[0:1],
    input  neo_contract_types_pkg::neo_line_rsp_t        slice_response_bits_i[0:1],
    output logic                                         slice_response_ready_o[0:1],
    // ========== Prefetch Client ==========
    input  logic                                         prefetch_request_valid_i,
    input  neo_contract_types_pkg::neo_line_req_t        prefetch_request_bits_i,
    output logic                                         prefetch_request_ready_o,
    output logic                                         prefetch_response_valid_o,
    output neo_contract_types_pkg::neo_line_rsp_t        prefetch_response_bits_o,
    input  logic                                         prefetch_response_ready_i
);
    // RESP_BYPASS: response goes to a free output in its write cycle (RAM write->read bypass), one cycle earlier.

    import neo_contract_types_pkg::*;

    localparam int GENERAL = SLOTS_PER_SLICE - RESERVED_READ_SLOTS - RESERVED_WB_SLOTS; //shared slots
    localparam int TOTAL = 2 * SLOTS_PER_SLICE;
    localparam int SW = $clog2(SLOTS_PER_SLICE);
    localparam int TW = $clog2(TOTAL);
    localparam int CLIENTS = 7; //6 + prefetch

    // ========== Slot State ==========
    logic          live_q[0:1][0:SLOTS_PER_SLICE-1];
    logic          issued_q[0:1][0:SLOTS_PER_SLICE-1];
    logic          returned_q[0:1][0:SLOTS_PER_SLICE-1];
    logic [2:0]    owner_q[0:1][0:SLOTS_PER_SLICE-1];
    logic [3:0]    original_client_q[0:1][0:SLOTS_PER_SLICE-1]; //還原 client 用
    logic [15:0]   original_tag_q[0:1][0:SLOTS_PER_SLICE-1];
    // ========== Clients (6 = prefetch) ==========
    logic          input_valid[0:6];
    logic          input_ready[0:6];
    logic          output_valid[0:6];
    logic          output_ready[0:6];
    neo_line_req_t input_bits[0:6];
    neo_line_rsp_t output_bits[0:6];
    // ========== Admission ==========
    logic          send_valid_q[0:1];
    neo_line_req_t send_q[0:1];
    logic [2:0]    request_rr_q[0:1];
    logic          send_go[0:1];
    logic          duplicate[0:6];
    logic          is_read[0:6];
    logic          is_wb[0:6];
    integer        free_general[0:1];
    integer        client_slot[0:1][0:6]; // -1 = none, same for the ones below
    integer        winner[0:1];
    integer        allocated_slot[0:1];
    logic [SW-1:0] alloc_e[0:1];
    neo_line_req_t alloc_req[0:1];
    // ========== Slice Response ==========
    logic [SW-1:0] rsp_e[0:1];
    logic          rsp_go[0:1];
    // ========== Result RAM ==========
    // One SLOTSx$bits(neo_line_rsp_t) 1R1W RAM per slice (two 64x278 tiles), one read per cycle.
    neo_line_rsp_t result_rdata[0:1];
    logic [SW-1:0] result_raddr[0:1];
    logic          result_re[0:1];
    logic          direct_s[0:1];
    integer        cand_result[0:6];
    logic          cand_ok[0:6];
    integer        read_pick[0:1];
    integer        selected_result[0:6];
    // ========== Outputs ==========
    logic          out_valid_q[0:6];
    logic          out_fresh_q[0:6];
    logic          out_slice_q[0:6];
    neo_line_rsp_t out_hold_q[0:6];
    logic [15:0]   out_tag_q[0:6];
    logic [3:0]    out_client_q[0:6];
    logic [TW-1:0] response_rr_q[0:6];
    logic [2:0]    port_rr_q;
    logic          out_open[0:6];
    logic          out_stall[0:6];
    logic          load[0:6];
    logic          load_s[0:6];
    logic [SW-1:0] load_e[0:6];
    logic          busy;

    // first one from start_, wrap around, -1 = none. Prefix encoder, slot metadata is never rotated.
    function automatic int ring_first(input logic [TOTAL-1:0] candidate_, input int start_);
        logic [TOTAL-1:0] upper_;
        logic [TOTAL-1:0] prefix_;
        logic [TOTAL-1:0] selected_;
        int index_;
        upper_    = candidate_ & ({TOTAL{1'b1}} << start_);
        prefix_   = (|upper_)? upper_ : candidate_;
        selected_ = prefix_;
        for (int level_ = 0; level_ < $clog2(TOTAL); level_++) prefix_ |= prefix_ << (1 << level_);
        selected_ &= ~(prefix_ << 1);
        index_    = 0;
        for (int i = 0; i < TOTAL; i++) index_ |= i & {32{selected_[i]}};
        return (|selected_)? index_ : -1;
    endfunction

    // ========== Client Mux ==========
    always_comb begin
        for (int c = 0; c < 6; c++) begin
            input_valid[c]             = client_request_valid_i[c];
            input_bits[c]              = client_request_bits_i[c];
            client_request_ready_o[c]  = input_ready[c];
            client_response_valid_o[c] = output_valid[c];
            client_response_bits_o[c]  = output_bits[c];
            output_ready[c]            = client_response_ready_i[c];
        end
        input_valid[6]            = prefetch_request_valid_i;
        input_bits[6]             = prefetch_request_bits_i;
        prefetch_request_ready_o  = input_ready[6];
        prefetch_response_valid_o = output_valid[6];
        prefetch_response_bits_o  = output_bits[6];
        output_ready[6]           = prefetch_response_ready_i;
    end

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );
    // only cache state here, so flush does not cancel anything
    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i ('0),
        .ack_o     (ctrl_flush_ack_o)
    );

    // ========== Admission ==========
    //same client + same tag still in the router -> wait
    always_comb begin
        for (int c = 0; c < CLIENTS; c++) begin
            duplicate[c] = out_valid_q[c] && out_tag_q[c] == input_bits[c].tag;
            for (int s = 0; s < 2; s++)
                for (int e = 0; e < SLOTS_PER_SLICE; e++)
                    if(live_q[s][e] && owner_q[s][e] == 3'(c) && original_tag_q[s][e] == input_bits[c].tag)
                        duplicate[c] = 1;
        end
    end

    // who can use the reserved slots
    always_comb begin
        for (int c = 0; c < CLIENTS; c++) begin
            is_read[c] = c < 6 && READ_CLIENT_MASK[c] &&
                ((input_bits[c].op inside {NEO_LINE_OP_READ_SHARED,NEO_LINE_OP_READ_NC}) ||
                 ((c == 4 || c == 5) && input_bits[c].op == NEO_LINE_OP_ATOMIC_NC));
            is_wb[c] = input_bits[c].op inside {NEO_LINE_OP_WRITEBACK,NEO_LINE_OP_EVICT};
        end
    end

    always_comb begin
        for (int s = 0; s < 2; s++) begin
            free_general[s] = 0;
            for (int i = 0; i < GENERAL; i++) if(!live_q[s][i]) free_general[s] = free_general[s] + 1;
        end
    end

    //slot order : general, WB, read
    always_comb begin
        logic [TOTAL-1:0] free_;
        for (int s = 0; s < 2; s++)
            for (int c = 0; c < CLIENTS; c++) begin
                free_ = '0;
                for (int i = 0; i < SLOTS_PER_SLICE; i++)
                    free_[i] = !live_q[s][i] &&
                        (i < GENERAL || (i < GENERAL + RESERVED_WB_SLOTS ? is_wb[c] : is_read[c]));
                client_slot[s][c] = ring_first(free_, 0);
            end
    end

    // demand first, prefetch only when no demand and enough general slots
    always_comb begin
        logic [TOTAL-1:0] eligible_;
        logic [TOTAL-1:0] demand_;
        for (int s = 0; s < 2; s++) begin
            eligible_ = '0;
            demand_   = '0;
            for (int c = 0; c < CLIENTS; c++) begin
                eligible_[c] = init_done_o && (!send_valid_q[s] || slice_request_ready_i[s]) && input_valid[c] &&
                    !duplicate[c] && input_bits[c].pa[6] == 1'(s) && client_slot[s][c] >= 0 &&
                    (input_bits[c].op != NEO_LINE_OP_PREFETCH || free_general[s] > 8);
                demand_[c] = eligible_[c] && input_bits[c].op != NEO_LINE_OP_PREFETCH;
            end
            winner[s] = ring_first((|demand_) ? demand_ : eligible_, int'(request_rr_q[s]));
        end
    end

    always_comb begin
        for (int c = 0; c < CLIENTS; c++) input_ready[c] = winner[0] == c || winner[1] == c;
    end

    //tag換成slot號
    always_comb begin
        for (int s = 0; s < 2; s++) begin
            allocated_slot[s]   = (winner[s] >= 0)? client_slot[s][winner[s][2:0]] : -1;
            alloc_e[s]          = allocated_slot[s][SW-1:0];
            alloc_req[s]        = input_bits[winner[s][2:0]];
            alloc_req[s].client = 4'(winner[s]);
            alloc_req[s].tag    = 16'(allocated_slot[s]);
        end
    end

    // ========== Slice Request ==========
    always_comb begin
        for (int s = 0; s < 2; s++) begin
            slice_request_valid_o[s] = init_done_o && send_valid_q[s];
            slice_request_bits_o[s]  = (send_valid_q[s])? send_q[s] : '0;
            send_go[s]               = send_valid_q[s] && slice_request_ready_i[s];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++) send_valid_q[s] <= 0;
        else
            for (int s = 0; s < 2; s++) begin
                if(winner[s] >= 0)  send_valid_q[s] <= 1;
                else if(send_go[s]) send_valid_q[s] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++) send_q[s] <= '0;
        else
            for (int s = 0; s < 2; s++) if(winner[s] >= 0) send_q[s] <= alloc_req[s];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++) request_rr_q[s] <= 0;
        else
            for (int s = 0; s < 2; s++)
                if(winner[s] >= 0) request_rr_q[s] <= (winner[s] == CLIENTS - 1)? 3'd0 : 3'(winner[s] + 1);
    end

    // ========== Slice Response ==========
    // every request already has its slot, so a blocked client does not block others.
    // response can come in the same cycle the request is taken
    always_comb begin
        for (int s = 0; s < 2; s++) begin
            rsp_e[s]                  = slice_response_bits_i[s].tag[SW-1:0];
            slice_response_ready_o[s] = init_done_o && slice_response_valid_i[s] &&
                int'(slice_response_bits_i[s].tag) < SLOTS_PER_SLICE && live_q[s][rsp_e[s]] && !returned_q[s][rsp_e[s]] &&
                slice_response_bits_i[s].client == {1'b0, owner_q[s][rsp_e[s]]} &&
                (issued_q[s][rsp_e[s]] || (send_go[s] && send_q[s].tag == slice_response_bits_i[s].tag));
            rsp_go[s] = slice_response_valid_i[s] && slice_response_ready_o[s];
        end
    end

    // ========== Result RAM Read ==========
    always_comb begin
        for (int c = 0; c < CLIENTS; c++) out_open[c] = !out_valid_q[c] || output_ready[c];
    end

    // each client : its next returned slot
    always_comb begin
        logic [TOTAL-1:0] returned_;
        for (int c = 0; c < CLIENTS; c++) begin
            for (int s = 0; s < 2; s++)
                for (int e = 0; e < SLOTS_PER_SLICE; e++)
                    returned_[s*SLOTS_PER_SLICE+e] = live_q[s][e] && returned_q[s][e] && owner_q[s][e] == 3'(c);
            cand_result[c] = ring_first(returned_, int'(response_rr_q[c]));
            cand_ok[c]     = cand_result[c] >= 0 && init_done_o && out_open[c];
        end
    end

    // one RAM read per slice, clients rotate
    always_comb begin
        logic [TOTAL-1:0] want_;
        for (int s = 0; s < 2; s++) begin
            want_ = '0;
            for (int c = 0; c < CLIENTS; c++) want_[c] = cand_ok[c] && cand_result[c][SW] == 1'(s);
            read_pick[s] = ring_first(want_, int'(port_rr_q));
        end
    end

    // RAM port free and nothing older for this client : response goes out directly
    always_comb begin
        int c;
        c = 0;
        for (int p = 0; p < CLIENTS; p++)
            selected_result[p] = (read_pick[0] == p || read_pick[1] == p)? cand_result[p] : -1;
        for (int s = 0; s < 2; s++) begin
            c           = int'(slice_response_bits_i[s].client[2:0]);
            direct_s[s] = 0;
            if(read_pick[s] < 0 && rsp_go[s] && c < CLIENTS && cand_result[c] < 0 && selected_result[c] < 0 &&
               out_open[c]) begin
                direct_s[s]        = 1;
                selected_result[c] = s * SLOTS_PER_SLICE + int'(rsp_e[s]);
            end
        end
    end

    always_comb begin
        for (int s = 0; s < 2; s++) begin
            result_re[s]    = read_pick[s] >= 0 || direct_s[s];
            result_raddr[s] = '0;
            if(read_pick[s] >= 0) result_raddr[s] = cand_result[read_pick[s][2:0]][SW-1:0];
            else if(direct_s[s])  result_raddr[s] = rsp_e[s];
        end
    end

    for (genvar s = 0; s < 2; s++) begin : g_result
        // A slot is read only after returned_q is set, the cycle after its write: no same-slot read and write.
        neo_rf_1r1w #(
            .DEPTH  (SLOTS_PER_SLICE),
            .WIDTH  ($bits(neo_line_rsp_t)),
            .TILE_W (278),
            .BYPASS (1'b1)
        ) u_result (
            .clk_i,
            .read_i       (result_re[s]),
            .read_addr_i  (result_raddr[s]),
            .read_data_o  (result_rdata[s]),
            .write_i      (rsp_go[s]),
            .write_addr_i (rsp_e[s]),
            .write_data_i (slice_response_bits_i[s])
        );
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) port_rr_q <= '0;
        else        port_rr_q <= (port_rr_q == 3'(CLIENTS - 1))? '0 : port_rr_q + 3'd1;
    end

    // ========== Client Output ==========
    always_comb begin
        for (int c = 0; c < CLIENTS; c++) begin
            load[c]      = init_done_o && out_open[c] && selected_result[c] >= 0;
            load_s[c]    = selected_result[c][SW];
            load_e[c]    = selected_result[c][SW-1:0];
            out_stall[c] = out_valid_q[c] && out_fresh_q[c] && !output_ready[c];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < CLIENTS; c++) out_valid_q[c] <= 0;
        else
            for (int c = 0; c < CLIENTS; c++) begin
                if(load[c])              out_valid_q[c] <= 1;
                else if(output_ready[c]) out_valid_q[c] <= 0;
            end
    end

    // fresh : data is on the RAM output now. Stall -> save it to hold
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < CLIENTS; c++) out_fresh_q[c] <= 0;
        else
            for (int c = 0; c < CLIENTS; c++) begin
                if(load[c])           out_fresh_q[c] <= 1;
                else if(out_stall[c]) out_fresh_q[c] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < CLIENTS; c++) out_hold_q[c] <= '0;
        else
            for (int c = 0; c < CLIENTS; c++) if(out_stall[c]) out_hold_q[c] <= result_rdata[out_slice_q[c]];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < CLIENTS; c++) begin
                out_slice_q[c]   <= 0;
                out_tag_q[c]     <= '0;
                out_client_q[c]  <= '0;
                response_rr_q[c] <= 0;
            end
        else
            for (int c = 0; c < CLIENTS; c++)
                if(load[c]) begin
                    out_slice_q[c]   <= load_s[c];
                    out_tag_q[c]     <= original_tag_q[load_s[c]][load_e[c]];
                    out_client_q[c]  <= original_client_q[load_s[c]][load_e[c]];
                    response_rr_q[c] <= TW'(selected_result[c] + 1);
                end
    end

    always_comb begin
        for (int c = 0; c < CLIENTS; c++) begin
            output_valid[c] = init_done_o && out_valid_q[c];
            output_bits[c]  = '0;
            if(out_valid_q[c]) begin
                output_bits[c]        = (out_fresh_q[c])? result_rdata[out_slice_q[c]] : out_hold_q[c];
                output_bits[c].tag    = out_tag_q[c];
                output_bits[c].client = out_client_q[c];
            end
        end
    end

    // ========== Slot Registers ==========
    // order : output takes it (free) -> send / return -> new request, later one wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++)
                for (int e = 0; e < SLOTS_PER_SLICE; e++) live_q[s][e] <= 0;
        else begin
            for (int c = 0; c < CLIENTS; c++) if(load[c]) live_q[load_s[c]][load_e[c]] <= 0;
            for (int s = 0; s < 2; s++) if(winner[s] >= 0) live_q[s][alloc_e[s]] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++)
                for (int e = 0; e < SLOTS_PER_SLICE; e++) issued_q[s][e] <= 0;
        else begin
            for (int c = 0; c < CLIENTS; c++) if(load[c]) issued_q[load_s[c]][load_e[c]] <= 0;
            for (int s = 0; s < 2; s++) begin
                if(send_go[s])     issued_q[s][send_q[s].tag[SW-1:0]] <= 1;
                if(winner[s] >= 0) issued_q[s][alloc_e[s]]            <= 0;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++)
                for (int e = 0; e < SLOTS_PER_SLICE; e++) returned_q[s][e] <= 0;
        else begin
            for (int c = 0; c < CLIENTS; c++) if(load[c]) returned_q[load_s[c]][load_e[c]] <= 0;
            for (int s = 0; s < 2; s++) begin
                if(rsp_go[s] && !direct_s[s]) returned_q[s][rsp_e[s]]   <= 1;
                if(winner[s] >= 0)            returned_q[s][alloc_e[s]] <= 0;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++)
                for (int e = 0; e < SLOTS_PER_SLICE; e++) begin
                    owner_q[s][e]           <= 0;
                    original_client_q[s][e] <= 0;
                    original_tag_q[s][e]    <= 0;
                end
        else
            for (int s = 0; s < 2; s++)
                if(winner[s] >= 0) begin
                    owner_q[s][alloc_e[s]]           <= 3'(winner[s]);
                    original_client_q[s][alloc_e[s]] <= input_bits[winner[s][2:0]].client;
                    original_tag_q[s][alloc_e[s]]    <= input_bits[winner[s][2:0]].tag;
                end
    end

    // ========== Quiesce ==========
    always_comb begin
        busy = 0;
        for (int c = 0; c < CLIENTS; c++) if(out_valid_q[c]) busy = 1;
        for (int s = 0; s < 2; s++) begin
            if(send_valid_q[s] || winner[s] >= 0) busy = 1;
            for (int e = 0; e < SLOTS_PER_SLICE; e++) if(live_q[s][e]) busy = 1;
        end
    end

    // request has no hart id, so any hart waits for the whole router
    assign ctrl_quiescent_o = ctrl_quiesce_req_i & {NEO_HARTS{init_done_o && !busy}};
`ifndef SYNTHESIS
    // ========== Checks ==========
    initial begin
        assert (SLOTS_PER_SLICE >= 2 && SLOTS_PER_SLICE <= 65536 && 2 ** SW == SLOTS_PER_SLICE)
        else $fatal(1, "router slots must be a power of two in [2,65536]");
        assert (RESERVED_READ_SLOTS >= 0 && RESERVED_WB_SLOTS >= 0 && GENERAL > 0)
        else $fatal(1, "router reservation must leave general credits");
    end

    always @(posedge clk_i)
        if(rst_ni && init_done_o) begin
            for (int s = 0; s < 2; s++)
                if(slice_response_valid_i[s]) begin
                    assert (slice_response_ready_o[s])
                    else
                        $fatal(
                                1,
                                "unexpected/duplicate/unissued slice response s=%0d tag=%h client=%h",
                                s,
                                slice_response_bits_i[s].tag,
                                slice_response_bits_i[s].client
                            );
                end
        end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_cache_router_checks.svh"
`endif
`endif

endmodule
