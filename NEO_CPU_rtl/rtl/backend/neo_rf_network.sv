// =====================================================================
// File        : neo_rf_network.sv
// Author      : Neo Tsai
// Description : Registered scalar register-read network between the four integer
//               clusters. Client port p of cluster c reaches bank port p of the owning
//               cluster (physical index[8:7]); tags keep all 32 bits and an ordered
//               owner FIFO per bank port routes each answer back to its source. Remote
//               injection and remote receive are each limited to two words per cluster
//               per cycle; reads that stay in their cluster do not count against that
//               budget.
//               Every handshake toward the clients and the register files is
//               registered. A request or answer, once offered, stays stable until
//               taken (RV protocol), so the network decides this cycle and raises
//               ready on the next one: the arbitration reads the offers and registered
//               state only, and no ready signal is a combinational function of an
//               input. The arbitration is parallel: each source keeps its first two
//               remote requests (rotating port priority), each bank port takes one of
//               the four sources (rotating), and each destination keeps its first two
//               remote winners (rotating). Bank ports and client ports have two-entry
//               buffers; the decision counts the entry it may add on the next edge.
// Interface   : client read ports [cluster][0:5] <-> bank ports of the owning cluster
//               [cluster][0:5].
// =====================================================================
module neo_rf_network (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Client Side ==========
    input  logic                                         request_valid_i[0:3][0:5],
    output logic                                         request_ready_o[0:3][0:5],
    input  neo_contract_types_pkg::neo_rf_read_req_t     request_bits_i[0:3][0:5],
    output logic                                         response_valid_o[0:3][0:5],
    input  logic                                         response_ready_i[0:3][0:5],
    output neo_contract_types_pkg::neo_rf_read_rsp_t     response_bits_o[0:3][0:5],
    // ========== Bank Side ==========
    output logic                                         bank_valid_o[0:3][0:5],
    input  logic                                         bank_ready_i[0:3][0:5],
    output neo_contract_types_pkg::neo_rf_read_req_t     bank_bits_o[0:3][0:5],
    input  logic                                         bank_response_valid_i[0:3][0:5],
    output logic                                         bank_response_ready_o[0:3][0:5],
    input  neo_contract_types_pkg::neo_rf_read_rsp_t     bank_response_bits_i[0:3][0:5]
);

    import neo_contract_types_pkg::*;

    localparam int OD = 4;  // outstanding reads per bank port (owner FIFO)

    // s = source cluster, o = owner cluster, p = port
    // decisions taken last cycle (ready now)
    logic                 req_rdy_q[0:3][0:5];
    logic                 rsp_rdy_q[0:3][0:5];
    logic                 req_rdy_d[0:3][0:5];
    logic                 rsp_rdy_d[0:3][0:5];
    // bank-port request buffers [owner][port]
    logic [1:0]           bb_v_q[0:3][0:5];
    logic [1:0]           bb_v_d[0:3][0:5];
    logic                 bb_rd_q[0:3][0:5];
    logic                 bb_wr_q[0:3][0:5];
    neo_rf_read_req_t     bb_q[0:3][0:5][0:1];
    // owner FIFOs [owner][port]: source cluster and hart of each outstanding read, in bank order
    logic [OD-1:0]        of_v_q[0:3][0:5];
    logic [OD-1:0]        of_v_d[0:3][0:5];
    logic [1:0]           of_src_q[0:3][0:5][0:OD-1];
    logic [1:0]           of_hart_q[0:3][0:5][0:OD-1];
    logic [1:0]           of_rd_q[0:3][0:5];
    logic [1:0]           of_wr_q[0:3][0:5];
    // client response buffers [source][port]
    logic [1:0]           cb_v_q[0:3][0:5];
    logic [1:0]           cb_v_d[0:3][0:5];
    logic                 cb_rd_q[0:3][0:5];
    logic                 cb_wr_q[0:3][0:5];
    neo_rf_read_rsp_t     cb_q[0:3][0:5][0:1];
    logic [1:0]           cb_hart_q[0:3][0:5][0:1];
    // rotating priorities
    logic [2:0]           src_rr_q[0:3];
    logic [2:0]           dst_rr_q[0:3];
    logic [1:0]           bank_rr_q[0:3][0:5];
    logic [1:0]           cli_rr_q[0:3][0:5];
    // request side
    int                   own[0:3][0:5];           //who owns this register
    logic                 cand[0:3][0:5];
    logic                 keep_src[0:3][0:5];      //source lets it go
    int                   bank_in[0:3][0:5];       //coming into the bank buffer now
    int                   outstanding[0:3][0:5];
    logic                 bank_room[0:3][0:5];
    int                   bank_src[0:3][0:5];      //source picked by the bank port, -1 = none
    logic                 accept[0:3][0:5][0:3];   //[o][p][s] request really in
    logic                 bank_pop[0:3][0:5];
    // answer side
    logic [1:0]           answer_src[0:3][0:5];    //head of owner fifo
    logic                 answer_new[0:3][0:5];    //answer waits, not taken yet
    int                   client_in[0:3][0:5];
    int                   client_pick[0:3][0:5];   //owner picked by the client, -1 = none
    logic                 answer_fire[0:3][0:5];
    logic                 client_push[0:3][0:5][0:3]; //[s][p][o]
    logic                 client_pop[0:3][0:5];
    logic [NEO_HARTS-1:0] blocked;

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

    function automatic int owner_of(input neo_rf_read_req_t q, input int s); //index[8:7]
        return (q.physical.valid)? int'(q.physical.index[8:7]) : s;
    endfunction

    function automatic int count2(input logic [1:0] v); //0~2
        return int'(v[0]) + int'(v[1]);
    endfunction

    // ========== Outputs (registered state) ==========
    //client side
    always_comb begin
        for (int c = 0; c < 4; c++)
            for (int p = 0; p < 6; p++) begin
                request_ready_o[c][p]  = req_rdy_q[c][p];
                response_valid_o[c][p] = cb_v_q[c][p][cb_rd_q[c][p]];
                response_bits_o[c][p]  = (response_valid_o[c][p])? cb_q[c][p][cb_rd_q[c][p]] : '0;
            end
    end

    //bank side
    always_comb begin
        for (int c = 0; c < 4; c++)
            for (int p = 0; p < 6; p++) begin
                bank_response_ready_o[c][p] = rsp_rdy_q[c][p];
                bank_valid_o[c][p]          = bb_v_q[c][p][bb_rd_q[c][p]];
                bank_bits_o[c][p]           = (bank_valid_o[c][p])? bb_q[c][p][bb_rd_q[c][p]] : '0;
            end
    end

    // ========== Request Arbitration ==========
    always_comb begin
        for (int s = 0; s < 4; s++)
            for (int p = 0; p < 6; p++) begin
                own[s][p]  = owner_of(request_bits_i[s][p], s);
                cand[s][p] = init_done_o && request_valid_i[s][p] && !req_rdy_q[s][p];
            end
    end

    // each source keeps its first two remote requests, local ones always go
    always_comb begin
        int kept, p;
        for (int s = 0; s < 4; s++) begin
            kept = 0;
            for (int i = 0; i < 6; i++) keep_src[s][i] = cand[s][i] && own[s][i] == s;
            for (int off = 0; off < 6; off++) begin
                p = (int'(src_rr_q[s]) + off) % 6;
                if(cand[s][p[2:0]] && own[s][p[2:0]] != s && kept < 2) begin
                    keep_src[s][p[2:0]] = 1;
                    kept++;
                end
            end
        end
    end

    always_comb begin
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++) begin
                bank_in[o][p] = 0;
                for (int s = 0; s < 4; s++) if(req_rdy_q[s][p] && own[s][p] == o) bank_in[o][p]++;
            end
    end

    always_comb begin
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++) begin
                outstanding[o][p] = 0;
                for (int e = 0; e < OD; e++) outstanding[o][p] += int'(of_v_q[o][p][e]);
            end
    end

    // each bank port takes one source, if its buffer and owner FIFO have room after this cycle's acceptance
    always_comb begin
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++)
                bank_room[o][p] = count2(bb_v_q[o][p]) + bank_in[o][p] < 2 && outstanding[o][p] + bank_in[o][p] < OD;
    end

    always_comb begin
        int s;
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++) begin
                bank_src[o][p] = -1;
                for (int off = 0; off < 4; off++) begin
                    s = (int'(bank_rr_q[o][p]) + off) % 4;
                    if(bank_room[o][p] && bank_src[o][p] < 0 && keep_src[s[1:0]][p] && own[s[1:0]][p] == o) bank_src[o][p] = s;
                end
            end
    end

    // each destination keeps its first two remote winners
    always_comb begin
        int kept, p, s;
        for (int i = 0; i < 4; i++) for (int j = 0; j < 6; j++) req_rdy_d[i][j] = 0;
        for (int o = 0; o < 4; o++) begin
            kept = 0;
            for (int off = 0; off < 6; off++) begin
                p = (int'(dst_rr_q[o]) + off) % 6;
                s = bank_src[o][p[2:0]];
                if(s >= 0 && s == o) req_rdy_d[s[1:0]][p[2:0]] = 1; //local
                else if(s >= 0 && kept < 2) begin
                    req_rdy_d[s[1:0]][p[2:0]] = 1;
                    kept++;
                end
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int s = 0; s < 4; s++) for (int p = 0; p < 6; p++) req_rdy_q[s][p] <= 0;
        else        for (int s = 0; s < 4; s++) for (int p = 0; p < 6; p++) req_rdy_q[s][p] <= req_rdy_d[s][p];
    end

    // ========== Answer Routing ==========
    always_comb begin
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++) begin
                answer_src[o][p] = of_src_q[o][p][of_rd_q[o][p]];
                answer_new[o][p] = bank_response_valid_i[o][p] && !rsp_rdy_q[o][p] && of_v_q[o][p][of_rd_q[o][p]];
            end
    end

    always_comb begin
        for (int s = 0; s < 4; s++)
            for (int p = 0; p < 6; p++) begin
                client_in[s][p] = 0;
                for (int o = 0; o < 4; o++) if(rsp_rdy_q[o][p] && answer_src[o][p] == 2'(s)) client_in[s][p]++;
            end
    end

    always_comb begin
        int o;
        for (int s = 0; s < 4; s++)
            for (int p = 0; p < 6; p++) begin
                client_pick[s][p] = -1;
                for (int off = 0; off < 4; off++) begin
                    o = (int'(cli_rr_q[s][p]) + off) % 4;
                    if(count2(cb_v_q[s][p]) + client_in[s][p] < 2 && client_pick[s][p] < 0 &&
                       answer_new[o[1:0]][p] && answer_src[o[1:0]][p] == 2'(s)) client_pick[s][p] = o;
                end
            end
    end

    always_comb begin
        for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) rsp_rdy_d[o][p] = 0;
        for (int s = 0; s < 4; s++)
            for (int p = 0; p < 6; p++) if(client_pick[s][p] >= 0) rsp_rdy_d[client_pick[s][p][1:0]][p] = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) rsp_rdy_q[o][p] <= 0;
        else        for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) rsp_rdy_q[o][p] <= rsp_rdy_d[o][p];
    end

    // ========== Push / Pop ==========
    always_comb begin
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++) begin
                bank_pop[o][p]    = bank_valid_o[o][p] && bank_ready_i[o][p];
                answer_fire[o][p] = rsp_rdy_q[o][p] && bank_response_valid_i[o][p];
                client_pop[o][p]  = response_valid_o[o][p] && response_ready_i[o][p];
                for (int s = 0; s < 4; s++) accept[o][p][s] = req_rdy_q[s][p] && request_valid_i[s][p] && own[s][p] == o;
            end
    end

    always_comb begin
        for (int s = 0; s < 4; s++)
            for (int p = 0; p < 6; p++)
                for (int o = 0; o < 4; o++) client_push[s][p][o] = answer_fire[o][p] && answer_src[o][p] == 2'(s);
    end

    // ========== Bank Buffer ==========
    always_comb begin
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++) begin
                bb_v_d[o][p] = bb_v_q[o][p];
                if(bank_pop[o][p]) bb_v_d[o][p][bb_rd_q[o][p]] = 0;
                for (int s = 0; s < 4; s++) if(accept[o][p][s]) bb_v_d[o][p][bb_wr_q[o][p]] = 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) bb_v_q[o][p] <= '0;
        else        for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) bb_v_q[o][p] <= bb_v_d[o][p];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) bb_rd_q[o][p] <= 0;
        else        for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) if(bank_pop[o][p]) bb_rd_q[o][p] <= !bb_rd_q[o][p];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) bb_wr_q[o][p] <= 0;
        else
            for (int o = 0; o < 4; o++)
                for (int p = 0; p < 6; p++)
                    for (int s = 0; s < 4; s++) if(accept[o][p][s]) bb_wr_q[o][p] <= !bb_wr_q[o][p];
    end

    //data no reset
    always_ff @(posedge clk_i) begin
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++)
                for (int s = 0; s < 4; s++) if(rst_ni && accept[o][p][s]) bb_q[o][p][bb_wr_q[o][p]] <= request_bits_i[s][p];
    end

    // ========== Owner FIFO ==========
    always_comb begin
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++) begin
                of_v_d[o][p] = of_v_q[o][p];
                for (int s = 0; s < 4; s++) if(accept[o][p][s]) of_v_d[o][p][of_wr_q[o][p]] = 1;
                if(answer_fire[o][p]) of_v_d[o][p][of_rd_q[o][p]] = 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) of_v_q[o][p] <= '0;
        else        for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) of_v_q[o][p] <= of_v_d[o][p];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) of_rd_q[o][p] <= 0;
        else        for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) if(answer_fire[o][p]) of_rd_q[o][p] <= of_rd_q[o][p] + 1'b1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) of_wr_q[o][p] <= 0;
        else
            for (int o = 0; o < 4; o++)
                for (int p = 0; p < 6; p++)
                    for (int s = 0; s < 4; s++) if(accept[o][p][s]) of_wr_q[o][p] <= of_wr_q[o][p] + 1'b1;
    end

    //data no reset
    always_ff @(posedge clk_i) begin
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 6; p++)
                for (int s = 0; s < 4; s++)
                    if(rst_ni && accept[o][p][s]) begin
                        of_src_q[o][p][of_wr_q[o][p]]  <= 2'(s);
                        of_hart_q[o][p][of_wr_q[o][p]] <= request_bits_i[s][p].id.arch.hart;
                    end
    end

    // ========== Client Buffer ==========
    always_comb begin
        for (int s = 0; s < 4; s++)
            for (int p = 0; p < 6; p++) begin
                cb_v_d[s][p] = cb_v_q[s][p];
                if(client_pop[s][p]) cb_v_d[s][p][cb_rd_q[s][p]] = 0;
                for (int o = 0; o < 4; o++) if(client_push[s][p][o]) cb_v_d[s][p][cb_wr_q[s][p]] = 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int s = 0; s < 4; s++) for (int p = 0; p < 6; p++) cb_v_q[s][p] <= '0;
        else        for (int s = 0; s < 4; s++) for (int p = 0; p < 6; p++) cb_v_q[s][p] <= cb_v_d[s][p];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int s = 0; s < 4; s++) for (int p = 0; p < 6; p++) cb_rd_q[s][p] <= 0;
        else        for (int s = 0; s < 4; s++) for (int p = 0; p < 6; p++) if(client_pop[s][p]) cb_rd_q[s][p] <= !cb_rd_q[s][p];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int s = 0; s < 4; s++) for (int p = 0; p < 6; p++) cb_wr_q[s][p] <= 0;
        else
            for (int s = 0; s < 4; s++)
                for (int p = 0; p < 6; p++)
                    for (int o = 0; o < 4; o++) if(client_push[s][p][o]) cb_wr_q[s][p] <= !cb_wr_q[s][p];
    end

    //data no reset
    always_ff @(posedge clk_i) begin
        for (int s = 0; s < 4; s++)
            for (int p = 0; p < 6; p++)
                for (int o = 0; o < 4; o++)
                    if(rst_ni && client_push[s][p][o]) begin
                        cb_q[s][p][cb_wr_q[s][p]]      <= bank_response_bits_i[o][p];
                        cb_hart_q[s][p][cb_wr_q[s][p]] <= of_hart_q[o][p][of_rd_q[o][p]];
                    end
    end

    // ========== Rotate ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int c = 0; c < 4; c++) src_rr_q[c] <= 0;
        else        for (int c = 0; c < 4; c++) src_rr_q[c] <= (src_rr_q[c] == 5)? 3'd0 : src_rr_q[c] + 1'b1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int c = 0; c < 4; c++) dst_rr_q[c] <= 0;
        else        for (int c = 0; c < 4; c++) dst_rr_q[c] <= (dst_rr_q[c] == 5)? 3'd0 : dst_rr_q[c] + 1'b1;
    end

    //next time start after the winner
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int o = 0; o < 4; o++) for (int p = 0; p < 6; p++) bank_rr_q[o][p] <= 0;
        else
            for (int o = 0; o < 4; o++)
                for (int p = 0; p < 6; p++)
                    for (int s = 0; s < 4; s++) if(accept[o][p][s]) bank_rr_q[o][p] <= 2'((s + 1) % 4);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int s = 0; s < 4; s++) for (int p = 0; p < 6; p++) cli_rr_q[s][p] <= 0;
        else
            for (int s = 0; s < 4; s++)
                for (int p = 0; p < 6; p++)
                    for (int o = 0; o < 4; o++) if(client_push[s][p][o]) cli_rr_q[s][p] <= 2'((o + 1) % 4);
    end

    // ========== Flush / Quiescence ==========
    always_comb begin
        blocked = '0;
        for (int c = 0; c < 4; c++)
            for (int p = 0; p < 6; p++) begin
                for (int e = 0; e < OD; e++) if(of_v_q[c][p][e]) blocked[of_hart_q[c][p][e]] = 1;
                for (int e = 0; e < 2; e++)  if(cb_v_q[c][p][e]) blocked[cb_hart_q[c][p][e]] = 1;
            end
    end

    always_comb begin
        ctrl_quiescent_o = ctrl_quiesce_req_i & ~blocked;
        for (int c = 0; c < 4; c++)
            for (int p = 0; p < 6; p++) if(request_valid_i[c][p]) ctrl_quiescent_o[request_bits_i[c][p].id.arch.hart] = 0;
    end
`ifndef SYNTHESIS
    // ========== Checks ==========
    for (genvar c = 0; c < 4; c++)
        for (genvar p = 0; p < 6; p++) begin
            neo_rv_channel_checker #(
                .WIDTH ($bits(neo_rf_read_req_t))
            ) u_q (
                .clk_i,
                .rst_ni,
                .valid_i (bank_valid_o[c][p]),
                .ready_i (bank_ready_i[c][p]),
                .bits_i  (bank_bits_o[c][p])
            );
            neo_rv_channel_checker #(
                .WIDTH ($bits(neo_rf_read_rsp_t))
            ) u_s (
                .clk_i,
                .rst_ni,
                .valid_i (response_valid_o[c][p]),
                .ready_i (response_ready_i[c][p]),
                .bits_i  (response_bits_o[c][p])
            );
            // a registered ready is raised only for an offer that is still there
            assert
                property (@(posedge clk_i) disable iff (!rst_ni) req_rdy_q[c][p] |-> request_valid_i[c][p]);
            assert property (@(posedge clk_i) disable iff (!rst_ni)
                rsp_rdy_q[c][p] |-> bank_response_valid_i[c][p]);
        end
`endif

endmodule
