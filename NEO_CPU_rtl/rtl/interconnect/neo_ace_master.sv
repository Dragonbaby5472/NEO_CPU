// =====================================================================
// File        : neo_ace_master.sv
// Author      : Neo Tsai
// Description : One AXI4/full-ACE agent per physical slice. Normal IDs remain owned
//               through the RACK/WACK sampling edge. Four ordering records issue
//               paired System-domain synchronization barriers (IDs 224..227),
//               independently on AR and AW, without W. Eight accepted snoops retain
//               separate payload/CR/CD obligations. Probes and both external response
//               streams retain AC order, including independent stalls.
// Interface   : line requests / responses, probes and probe responses, order requests
//               / answers, ACE AW / W / B / AR / R / AC / CR / CD, RACK / WACK,
//               machine error.
// Note        : IDs: 0..NR-1 normal reads, 0..NW-1 normal writes, 192..195
//               exclusives, 224..227 barriers.
// =====================================================================
module neo_ace_master #(
    parameter int NR = 192,
    parameter int NW = 64
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Line Request / Response ==========
    input  logic                                         request_valid_i,
    input  neo_contract_types_pkg::neo_line_req_t        request_bits_i,
    output logic                                         request_ready_o,
    output logic                                         response_valid_o,
    output neo_contract_types_pkg::neo_line_rsp_t        response_bits_o,
    input  logic                                         response_ready_i,

    // ========== Probe ==========
    output logic                                         probe_valid_o,
    output neo_contract_types_pkg::neo_probe_req_t       probe_bits_o,
    input  logic                                         probe_ready_i,
    input  logic                                         probe_response_valid_i,
    input  neo_contract_types_pkg::neo_probe_rsp_t       probe_response_bits_i,
    output logic                                         probe_response_ready_o,

    // ========== Order ==========
    input  logic                                         order_valid_i,
    input  neo_contract_types_pkg::neo_order_req_t       order_bits_i,
    output logic                                         order_ready_o,
    output logic                                         ordered_valid_o,
    output neo_contract_types_pkg::neo_order_rsp_t       ordered_bits_o,
    input  logic                                         ordered_ready_i,

    // ========== ACE Write (AW / W / B) ==========
    output logic                                         aw_valid_o,
    output neo_contract_types_pkg::neo_ace_aw_t          aw_bits_o,
    input  logic                                         aw_ready_i,
    output logic                                         w_valid_o,
    output neo_contract_types_pkg::neo_ace_w_t           w_bits_o,
    input  logic                                         w_ready_i,
    input  logic                                         b_valid_i,
    input  neo_contract_types_pkg::neo_ace_b_t           b_bits_i,
    output logic                                         b_ready_o,

    // ========== ACE Read (AR / R) ==========
    output logic                                         ar_valid_o,
    output neo_contract_types_pkg::neo_ace_ar_t          ar_bits_o,
    input  logic                                         ar_ready_i,
    input  logic                                         r_valid_i,
    input  neo_contract_types_pkg::neo_ace_r_t           r_bits_i,
    output logic                                         r_ready_o,

    // ========== ACE Snoop (AC / CR / CD) ==========
    input  logic                                         ac_valid_i,
    input  neo_contract_types_pkg::neo_ace_ac_t          ac_bits_i,
    output logic                                         ac_ready_o,
    output logic                                         cr_valid_o,
    output neo_contract_types_pkg::neo_ace_cr_t          cr_bits_o,
    input  logic                                         cr_ready_i,
    output logic                                         cd_valid_o,
    output neo_contract_types_pkg::neo_ace_cd_t          cd_bits_o,
    input  logic                                         cd_ready_i,

    // ========== ACK / Machine Error ==========
    output logic                                         rack_o,
    output logic                                         wack_o,
    output logic                                         machine_error_valid_o,
    output neo_contract_types_pkg::neo_machine_error_t   machine_error_bits_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int READ_IDX_W  = (NR > 1)? $clog2(NR) : 1;
    localparam int WRITE_IDX_W = (NW > 1)? $clog2(NW) : 1;
    localparam int NB = 4;       //barrier ring
    localparam int NS = 8;       //snoop ring
    localparam int EXBASE = 192; //exclusive id 192~195
    localparam int BARBASE = 224; //barrier id 224~227
    localparam logic [1:0] S_FREE = 0, S_PROBE = 1, S_WAIT = 2, S_REPLY = 3;

    typedef struct packed {
        logic [15:0] tag;
        logic [3:0]  client;
        logic [31:0] seq;
    } slot_t;

    // ========== ID Owners ==========
    logic                 rb_q[0:NR-1];         // normal read busy
    slot_t                rs_q[0:NR-1];
    logic                 wb_q[0:NW-1];         // normal write busy
    slot_t                ws_q[0:NW-1];
    logic                 xb_q[0:NEO_HARTS-1];  // exclusive busy
    slot_t                xs_q[0:NEO_HARTS-1];
    logic                 xm_q[0:NEO_HARTS-1];  // monitor : LR line still ours
    logic                 xstore_q[0:NEO_HARTS-1];
    logic [49:0]          xline_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] xforward_q;           // good SC answer not taken by L2 yet
    int                   free_r;
    int                   free_w;
    // ========== Request ==========
    logic                 exclusive_request;
    logic [1:0]           exclusive_hart;
    logic                 is_wr;
    logic                 has_data;
    logic                 ar_open;
    logic                 aw_open;
    logic                 request_go;
    logic                 go_ex;
    logic                 go_wr;
    logic                 go_rd;
    slot_t                new_owner;
    // ========== ACE Offers ==========
    logic                 arv_q;
    logic                 awv_q;
    logic                 wv_q;
    neo_ace_ar_t          arb_q;
    neo_ace_aw_t          awb_q;
    neo_ace_w_t           wbt_q;
    neo_ace_ar_t          ar_next;
    neo_ace_aw_t          aw_next;
    logic                 ar_go;
    logic                 aw_go;
    logic                 lr_go;                // LR address accepted, monitor starts
    // ========== Return FIFOs ==========
    logic                              rspace;
    logic                              rv;
    logic                              rr;
    logic [$bits(neo_ace_r_t)-1:0]     rraw;
    neo_ace_r_t                        rd;
    logic                              bspace;
    logic                              bs_v;
    logic                              bs_r;
    logic [$bits(neo_ace_b_t)-1:0]     braw;
    neo_ace_b_t                        bd;
    logic                              rsp_space;
    logic                              rsp_push;
    logic                              rsp_valid;
    logic [$bits(neo_line_rsp_t)+31:0] rsp_raw;
    neo_line_rsp_t                     rsp;
    logic [31:0]                       rsp_seq;
    logic                              response_go;
    // ========== Return Pick ==========
    logic                 r_go;
    logic                 b_go;
    logic                 rbar;
    logic                 bbar;
    logic                 rbad;
    logic                 bbad;
    logic                 exclusive_return;
    logic                 rnormal;
    logic                 bnormal;
    logic                 rpick;
    logic                 bpick;
    logic                 response_rr_q;
    logic                 exclusive_ok;
    logic                 invalidate_now;
    // ========== RACK / WACK ==========
    logic                 rack_q;
    logic                 wack_q;
    logic [7:0]           rack_id_q;
    logic [7:0]           wack_id_q;
    logic                 rack_ex;
    logic                 rack_rd;
    logic                 rack_bar;
    logic                 wack_wr;
    logic                 wack_bar;
    // ========== Barrier Ring ==========
    // up to 4. Next pair starts only after both addresses of this one are accepted
    logic           ov_q[0:NB-1];
    logic           oissued_q[0:NB-1];
    logic           oar_offer_q[0:NB-1];
    logic           oaw_offer_q[0:NB-1];
    logic           oar_sent_q[0:NB-1];
    logic           oaw_sent_q[0:NB-1];
    logic           or_q[0:NB-1];
    logic           ob_q[0:NB-1];
    logic           ora_q[0:NB-1];
    logic           owa_q[0:NB-1];
    logic           obad_q[0:NB-1];
    neo_order_req_t oq_q[0:NB-1];
    logic [31:0]    normal_cut_q[0:NB-1];
    logic [9:0]     prior_q[0:NB-1];    // older normal requests not answered yet
    logic [31:0]    normal_seq_q;
    logic [9:0]     normal_live_q;
    logic [1:0]     oh_q;
    logic [1:0]     ot_q;
    logic [1:0]     oi_q;
    logic [2:0]     on_q;
    logic           need_ar;
    logic           need_aw;
    logic           bar_ar;
    logic           bar_aw;
    logic           bar_issued;
    logic           order_pop;
    logic           order_push;
    // ========== Snoop Ring ==========
    // free only after both CR and CD (if any)
    logic [1:0]     ss_q[0:NS-1];
    neo_ace_ac_t    sa_q[0:NS-1];
    neo_probe_rsp_t sp_q[0:NS-1];
    logic           scr_q[0:NS-1];      // CR sent
    logic           scd_q[0:NS-1];      // CD sent / not needed
    logic [15:0]    stag_q[0:NS-1];
    logic [15:0]    sn_seq_q;
    logic [2:0]     sh_q;
    logic [2:0]     st_q;
    logic [2:0]     si_q;
    logic [3:0]     sn_q;
    logic           ac_go;
    logic           ac_inv;             // this snoop takes the line away
    logic           probe_go;
    logic [2:0]     pr_s;
    logic           pr_go;
    logic           snoop_pop;
    logic           busy;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    // ========== Return FIFOs ==========
    // external READY looks only at the free space here
    neo_rv_fifo #(
        .WIDTH ($bits(neo_ace_r_t)),
        .DEPTH (4)
    ) u_r (
        .clk_i,
        .rst_ni,
        .push_valid_i (r_valid_i && init_done_o),
        .push_ready_o (rspace),
        .push_bits_i  (r_bits_i),
        .pop_valid_o  (rv),
        .pop_ready_i  (rr),
        .pop_bits_o   (rraw),
        .count_o      ()
    );

    neo_rv_fifo #(
        .WIDTH ($bits(neo_ace_b_t)),
        .DEPTH (4)
    ) u_b (
        .clk_i,
        .rst_ni,
        .push_valid_i (b_valid_i && init_done_o),
        .push_ready_o (bspace),
        .push_bits_i  (b_bits_i),
        .pop_valid_o  (bs_v),
        .pop_ready_i  (bs_r),
        .pop_bits_o   (braw),
        .count_o      ()
    );

    neo_rv_fifo #(
        .WIDTH ($bits(neo_line_rsp_t) + 32),
        .DEPTH (4)
    ) u_response (
        .clk_i,
        .rst_ni,
        .push_valid_i (rsp_push),
        .push_ready_o (rsp_space),
        .push_bits_i  ({rsp_seq, rsp}),
        .pop_valid_o  (rsp_valid),
        .pop_ready_i  (response_ready_i),
        .pop_bits_o   (rsp_raw),
        .count_o      ()
    );

    assign rd               = neo_ace_r_t'(rraw);
    assign bd               = neo_ace_b_t'(braw);
    assign r_ready_o        = init_done_o && rspace;
    assign b_ready_o        = init_done_o && bspace;
    assign response_valid_o = rsp_valid;
    assign response_bits_o  = neo_line_rsp_t'(rsp_raw);
    assign response_go      = response_valid_o && response_ready_i;

    // ========== Request ==========
    always_comb begin
        free_r = -1;
        for (int i = NR - 1; i >= 0; i--) if(!rb_q[i]) free_r = i;
    end

    always_comb begin
        free_w = -1;
        for (int i = NW - 1; i >= 0; i--) if(!wb_q[i]) free_w = i;
    end

    // LR = READ_SHARED + 1, SC = UPGRADE + 2, only for NC memory
    assign exclusive_hart    = request_bits_i.atomic_hart;
    assign exclusive_request = request_bits_i.attributes == 2 &&
        ((request_bits_i.op == NEO_LINE_OP_READ_SHARED && request_bits_i.exclusive == 1) ||
         (request_bits_i.op == NEO_LINE_OP_UPGRADE && request_bits_i.exclusive == 2));
    assign is_wr    = request_bits_i.op inside {NEO_LINE_OP_WRITEBACK, NEO_LINE_OP_EVICT, NEO_LINE_OP_WRITE_NC};
    assign has_data = request_bits_i.op inside {NEO_LINE_OP_WRITEBACK, NEO_LINE_OP_WRITE_NC};

    //barrier先走
    assign ar_open = !arv_q && !need_ar;
    assign aw_open = !awv_q && !wv_q && !need_aw;

    always_comb begin
        request_ready_o = 0;
        if(!init_done_o)           request_ready_o = 0;
        else if(exclusive_request) request_ready_o = !xb_q[exclusive_hart] && !xforward_q[exclusive_hart] && ar_open;
        else if(is_wr)             request_ready_o = free_w >= 0 && aw_open;
        else                       request_ready_o = free_r >= 0 && ar_open;
    end

    assign request_go = request_valid_i && request_ready_o;
    assign go_ex      = request_go && exclusive_request;
    assign go_wr      = request_go && !exclusive_request && is_wr;
    assign go_rd      = request_go && !exclusive_request && !is_wr;
    assign new_owner  = {request_bits_i.tag, request_bits_i.client, normal_seq_q};

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)         normal_seq_q <= 0;
        else if(request_go) normal_seq_q <= normal_seq_q + 32'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                          normal_live_q <= 0;
        else if(request_go && !response_go) normal_live_q <= normal_live_q + 10'd1;
        else if(!request_go && response_go) normal_live_q <= normal_live_q - 10'd1;
    end

    // ========== AR ==========
    assign need_ar = ov_q[oi_q] && !oar_offer_q[oi_q];
    assign bar_ar  = need_ar && !arv_q;
    assign ar_go   = arv_q && ar_ready_i;
    assign lr_go   = ar_go && arb_q.lock && arb_q.snoop == 2;

    always_comb begin
        ar_next        = '0;
        ar_next.size   = 6;
        ar_next.burst  = 1;
        ar_next.cache  = 2;
        ar_next.domain = 1;
        if(bar_ar) begin
            ar_next.id     = 8'(BARBASE) + 8'(oi_q);
            ar_next.domain = 3;
            ar_next.bar    = 3; //barrier
        end
        else if(exclusive_request) begin
            ar_next.id    = 8'(EXBASE) + 8'(exclusive_hart);
            ar_next.addr  = 64'(request_bits_i.pa);
            ar_next.lock  = 1;
            ar_next.snoop = (request_bits_i.exclusive == 1)? 4'd2 : 4'd11;
        end
        else begin
            ar_next.id   = 8'(free_r);
            ar_next.addr = 64'(request_bits_i.pa);
            if(request_bits_i.attributes != 2 && request_bits_i.op != NEO_LINE_OP_READ_NC) ar_next.cache = 4'd15;
            case (request_bits_i.op)
                NEO_LINE_OP_READ_UNIQUE: ar_next.snoop = 4'b0111;
                NEO_LINE_OP_UPGRADE:     ar_next.snoop = 4'b1011;
                NEO_LINE_OP_READ_ONCE:   ar_next.snoop = 0;
                NEO_LINE_OP_READ_NC:     ar_next.snoop = 0;
                NEO_LINE_OP_CLEAN:       ar_next.snoop = 4'b1000;
                NEO_LINE_OP_INVALIDATE:  ar_next.snoop = 4'b1001;
                default:                 ar_next.snoop = 1;
            endcase
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                       arv_q <= 0;
        else if(bar_ar || go_ex || go_rd) arv_q <= 1;
        else if(ar_ready_i)               arv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                       arb_q <= '0;
        else if(bar_ar || go_ex || go_rd) arb_q <= ar_next;
    end

    assign ar_valid_o = arv_q;
    assign ar_bits_o  = (arv_q)? arb_q : '0;

    // ========== AW / W ==========
    // AR and AW of a barrier do not wait for each other
    assign need_aw = ov_q[oi_q] && !oaw_offer_q[oi_q];
    assign bar_aw  = need_aw && !awv_q && !wv_q;
    assign aw_go   = awv_q && aw_ready_i;

    always_comb begin
        aw_next       = '0;
        aw_next.size  = 6;
        aw_next.burst = 1;
        aw_next.cache = 2;
        if(bar_aw) begin
            aw_next.id     = 8'(BARBASE) + 8'(oi_q);
            aw_next.domain = 3;
            aw_next.bar    = 3;
        end
        else begin
            aw_next.id   = 8'(free_w);
            aw_next.addr = 64'(request_bits_i.pa);
            if(request_bits_i.attributes != 2 && request_bits_i.op != NEO_LINE_OP_WRITE_NC) aw_next.cache = 4'd15;
            case (request_bits_i.op)
                NEO_LINE_OP_WRITE_NC: begin
                    aw_next.snoop  = 0;
                    aw_next.domain = 1;
                end
                NEO_LINE_OP_WRITEBACK: begin
                    aw_next.snoop  = 3'b011;
                    aw_next.domain = 0;
                end
                default: begin //evict
                    aw_next.snoop  = 3'b100;
                    aw_next.domain = 1;
                end
            endcase
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)              awv_q <= 0;
        else if(bar_aw || go_wr) awv_q <= 1;
        else if(aw_ready_i)      awv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)              awb_q <= '0;
        else if(bar_aw || go_wr) awb_q <= aw_next;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                 wv_q <= 0;
        else if(go_wr && has_data) wv_q <= 1;
        else if(w_ready_i)          wv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) wbt_q <= '0;
        else if(go_wr && has_data) begin
            wbt_q      <= '0;
            wbt_q.data <= request_bits_i.data;
            wbt_q.strb <= request_bits_i.byte_enable;
            wbt_q.last <= 1;
        end
    end

    assign aw_valid_o = awv_q;
    assign aw_bits_o  = (awv_q)? awb_q : '0;
    assign w_valid_o  = wv_q;
    assign w_bits_o   = (wv_q)? wbt_q : '0;

    // ========== Return Pick ==========
    // barrier does not use the response queue. Normal R / B take turns
    assign rbar = rv && rd.id >= BARBASE && rd.id < BARBASE + 4 && ov_q[rd.id[1:0]] && !or_q[rd.id[1:0]];
    assign bbar = bs_v && bd.id >= BARBASE && bd.id < BARBASE + 4 && ov_q[bd.id[1:0]] && !ob_q[bd.id[1:0]];

    assign exclusive_return = rv && rd.id >= EXBASE && rd.id < EXBASE + 4;

    always_comb begin
        rnormal = 0;
        bnormal = 0;
        if(exclusive_return)               rnormal = xb_q[rd.id[1:0]] && rsp_space;
        else if(rv && int'(rd.id) < NR)    rnormal = rb_q[rd.id] && rsp_space;
        if(bs_v && int'(bd.id) < NW)       bnormal = wb_q[bd.id[WRITE_IDX_W-1:0]] && rsp_space;
    end

    assign rpick = rnormal && (!bnormal || !response_rr_q);
    assign bpick = bnormal && (!rnormal || response_rr_q);
    assign rr    = init_done_o && (rbar || rpick);
    assign bs_r  = init_done_o && (bbar || bpick);
    assign r_go  = rv && rr;
    assign b_go  = bs_v && bs_r;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)             response_rr_q <= 0;
        else if(b_go && !bbar) response_rr_q <= 0;
        else if(r_go && !rbar) response_rr_q <= 1;
    end

    // ========== Response ==========
    // SC is ok only when the monitor is alive, also check the snoop in this cycle
    assign invalidate_now = ac_go && ac_inv && ac_bits_i.addr[55:6] == xline_q[rd.id[1:0]];
    assign exclusive_ok   = rd.resp[0] && xm_q[rd.id[1:0]] && !invalidate_now;
    assign rsp_push       = rpick || bpick;

    always_comb begin
        rsp     = '0;
        rsp_seq = 0;
        if(rpick) begin
            rsp.data   = rd.data;
            rsp.status = (rd.resp[1] || !rd.last)? NEO_STATUS_FAULT : NEO_STATUS_OK;
            case ({rd.resp[3], rd.resp[2]})
                2'b00: rsp.state = 3'd2; //{IS,PD} -> state
                2'b10: rsp.state = 3'd1;
                2'b01: rsp.state = 3'd4;
                default: rsp.state = 3'd3;
            endcase
        end
        else if(bpick) rsp.status = (bd.resp[1])? NEO_STATUS_FAULT : NEO_STATUS_OK;
        //還原 tag / client
        if(rpick && exclusive_return) begin
            {rsp.tag, rsp.client, rsp_seq} = xs_q[rd.id[1:0]];
            rsp.exclusive_ok               = exclusive_ok;
        end
        else if(rpick) {rsp.tag, rsp.client, rsp_seq} = rs_q[rd.id];
        else if(bpick) {rsp.tag, rsp.client, rsp_seq} = ws_q[bd.id[WRITE_IDX_W-1:0]];
    end

    assign rbad = rd.resp != 0 || !rd.last;
    assign bbad = bd.resp != 0;

    assign machine_error_valid_o = (r_go && rbar && rbad) || (b_go && bbar && bbad);

    always_comb begin
        machine_error_bits_o = '0;
        if(machine_error_valid_o) begin
            machine_error_bits_o.valid  = 1;
            machine_error_bits_o.source = 4;
            machine_error_bits_o.status = NEO_STATUS_FAULT;
        end
    end

    // ========== RACK / WACK ==========
    // the ID is free only after the ACK cycle
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            rack_q <= 0;
            wack_q <= 0;
        end
        else begin
            rack_q <= r_go;
            wack_q <= b_go;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   rack_id_q <= 0;
        else if(r_go) rack_id_q <= rd.id;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   wack_id_q <= 0;
        else if(b_go) wack_id_q <= bd.id;
    end

    assign rack_o = rack_q;
    assign wack_o = wack_q;

    assign rack_ex  = rack_q && rack_id_q >= EXBASE && rack_id_q < EXBASE + 4;
    assign rack_rd  = rack_q && !rack_ex && int'(rack_id_q) < NR;
    assign rack_bar = rack_q && !rack_ex && !rack_rd && rack_id_q >= BARBASE && rack_id_q < BARBASE + 4;
    assign wack_wr  = wack_q && int'(wack_id_q) < NW;
    assign wack_bar = wack_q && !wack_wr && wack_id_q >= BARBASE && wack_id_q < BARBASE + 4;

    // ========== ID Owner Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NR; i++) rb_q[i] <= 0;
        else begin
            if(rack_rd) rb_q[rack_id_q]              <= 0;
            if(go_rd)   rb_q[free_r[READ_IDX_W-1:0]] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NW; i++) wb_q[i] <= 0;
        else begin
            if(wack_wr) wb_q[wack_id_q[WRITE_IDX_W-1:0]] <= 0;
            if(go_wr)   wb_q[free_w[WRITE_IDX_W-1:0]]    <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) xb_q[h] <= 0;
        else begin
            if(rack_ex) xb_q[rack_id_q[1:0]] <= 0;
            if(go_ex)   xb_q[exclusive_hart] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NR; i++) rs_q[i] <= '0;
        else if(go_rd) rs_q[free_r[READ_IDX_W-1:0]] <= new_owner;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NW; i++) ws_q[i] <= '0;
        else if(go_wr) ws_q[free_w[WRITE_IDX_W-1:0]] <= new_owner;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                xs_q[h]     <= '0;
                xstore_q[h] <= 0;
            end
        else if(go_ex) begin
            xs_q[exclusive_hart]     <= new_owner;
            xstore_q[exclusive_hart] <= request_bits_i.exclusive == 2;
        end
    end

    // ========== Exclusive Monitor ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) xline_q[h] <= 0;
        else if(lr_go) xline_q[arb_q.id[1:0]] <= arb_q.addr[55:6];
    end

    // LR sets it. Own evict, SC answer and snoop clear it (later one wins)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) xm_q[h] <= 0;
        else begin
            if(lr_go) xm_q[arb_q.id[1:0]] <= 1;
            for (int h = 0; h < NEO_HARTS; h++)
                if(request_go && request_bits_i.op == NEO_LINE_OP_EVICT && xline_q[h] == request_bits_i.pa[55:6])
                    xm_q[h] <= 0;
            if(r_go && !rbar && exclusive_return && xstore_q[rd.id[1:0]]) xm_q[rd.id[1:0]] <= 0;
            for (int h = 0; h < NEO_HARTS; h++)
                if(ac_go && ac_inv && (ac_bits_i.addr[55:6] == xline_q[h] ||
                   (lr_go && arb_q.id[1:0] == 2'(h) && ac_bits_i.addr[55:6] == arb_q.addr[55:6])))
                    xm_q[h] <= 0;
        end
    end

    // Good SC : no new snoop until L2 gets the answer, then L2 protects the line by itself
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) xforward_q <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++)
                if(response_go && xforward_q[h] && response_bits_o.tag == xs_q[h].tag &&
                   response_bits_o.client == xs_q[h].client)
                    xforward_q[h] <= 0;
            if(rpick && exclusive_return && xstore_q[rd.id[1:0]] && rsp.exclusive_ok && rsp.status == NEO_STATUS_OK)
                xforward_q[rd.id[1:0]] <= 1;
        end
    end

    // ========== Order ==========
    assign order_ready_o = init_done_o && on_q < NB;
    assign order_push    = order_valid_i && order_ready_o;
    assign order_pop     = ordered_valid_o && ordered_ready_i;
    assign bar_issued    = ov_q[oi_q] && !oissued_q[oi_q] && oar_sent_q[oi_q] && oaw_sent_q[oi_q];

    // both ACKs done, and all older normal requests answered
    assign ordered_valid_o = ov_q[oh_q] && ora_q[oh_q] && owa_q[oh_q] && prior_q[oh_q] == 0;

    always_comb begin
        ordered_bits_o = '0;
        if(ordered_valid_o) begin
            ordered_bits_o.tag    = oq_q[oh_q].tag;
            ordered_bits_o.status = (obad_q[oh_q])? NEO_STATUS_FAULT : NEO_STATUS_OK;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)         ot_q <= 0;
        else if(order_push) ot_q <= ot_q + 2'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)         oi_q <= 0;
        else if(bar_issued) oi_q <= oi_q + 2'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)        oh_q <= 0;
        else if(order_pop) oh_q <= oh_q + 2'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                       on_q <= 0;
        else if(order_push && !order_pop) on_q <= on_q + 3'd1;
        else if(!order_push && order_pop) on_q <= on_q - 3'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NB; i++) begin
                oq_q[i]         <= '0;
                normal_cut_q[i] <= 0;
            end
        else if(order_push) begin
            oq_q[ot_q]         <= order_bits_i;
            normal_cut_q[ot_q] <= normal_seq_q;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NB; i++) prior_q[i] <= 0;
        else begin
            for (int i = 0; i < NB; i++)
                if(response_go && ov_q[i] && seq_younger(normal_cut_q[i], rsp_raw[$bits(neo_line_rsp_t)+:32]))
                    prior_q[i] <= prior_q[i] - 10'd1;
            if(order_push) prior_q[ot_q] <= normal_live_q - 10'(response_go);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NB; i++) ov_q[i] <= 0;
        else begin
            if(order_push) ov_q[ot_q] <= 1;
            if(order_pop)  ov_q[oh_q] <= 0;
        end
    end

    // address : offer -> sent (both) -> issued
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NB; i++) begin
                oar_offer_q[i] <= 0;
                oaw_offer_q[i] <= 0;
            end
        else begin
            if(bar_ar) oar_offer_q[oi_q] <= 1;
            if(bar_aw) oaw_offer_q[oi_q] <= 1;
            if(order_push) begin
                oar_offer_q[ot_q] <= 0;
                oaw_offer_q[ot_q] <= 0;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NB; i++) begin
                oar_sent_q[i] <= 0;
                oaw_sent_q[i] <= 0;
            end
        else begin
            if(ar_go && arb_q.bar[0]) oar_sent_q[arb_q.id[1:0]] <= 1;
            if(aw_go && awb_q.bar[0]) oaw_sent_q[awb_q.id[1:0]] <= 1;
            if(order_push) begin
                oar_sent_q[ot_q] <= 0;
                oaw_sent_q[ot_q] <= 0;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NB; i++) oissued_q[i] <= 0;
        else begin
            if(bar_issued) oissued_q[oi_q] <= 1;
            if(order_push) oissued_q[ot_q] <= 0;
        end
    end

    // answer : R / B back -> RACK / WACK sent
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NB; i++) begin
                or_q[i]   <= 0;
                ob_q[i]   <= 0;
                obad_q[i] <= 0;
            end
        else begin
            if(order_push) begin
                or_q[ot_q]   <= 0;
                ob_q[ot_q]   <= 0;
                obad_q[ot_q] <= 0;
            end
            if(r_go && rbar)         or_q[rd.id[1:0]]   <= 1;
            if(b_go && bbar)         ob_q[bd.id[1:0]]   <= 1;
            if(r_go && rbar && rbad) obad_q[rd.id[1:0]] <= 1;
            if(b_go && bbar && bbad) obad_q[bd.id[1:0]] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NB; i++) begin
                ora_q[i] <= 0;
                owa_q[i] <= 0;
            end
        else begin
            if(rack_bar) ora_q[rack_id_q[1:0]] <= 1;
            if(wack_bar) owa_q[wack_id_q[1:0]] <= 1;
            if(order_push) begin
                ora_q[ot_q] <= 0;
                owa_q[ot_q] <= 0;
            end
        end
    end

    // ========== Snoop In / Probe ==========
    assign ac_ready_o = init_done_o && sn_q < NS && !(|xforward_q);
    assign ac_go      = ac_valid_i && ac_ready_o;
    assign ac_inv     = ac_bits_i.snoop inside {4'd7, 4'd9, 4'd13};

    assign probe_valid_o = ss_q[si_q] == S_PROBE;
    assign probe_go      = probe_valid_o && probe_ready_i;

    always_comb begin
        probe_bits_o = '0;
        if(probe_valid_o) begin
            probe_bits_o.tag   = stag_q[si_q];
            probe_bits_o.pa    = sa_q[si_q].addr[55:0];
            probe_bits_o.snoop = sa_q[si_q].snoop;
        end
    end

    assign probe_response_ready_o = init_done_o;
    assign pr_s  = probe_response_bits_i.tag[2:0];
    assign pr_go = probe_response_valid_i && probe_response_ready_o && ss_q[pr_s] == S_WAIT &&
        stag_q[pr_s] == probe_response_bits_i.tag;

    // ========== Snoop Reply ==========
    assign cr_valid_o = ss_q[sh_q] == S_REPLY && !scr_q[sh_q];
    assign cd_valid_o = ss_q[sh_q] == S_REPLY && !scd_q[sh_q];
    assign snoop_pop  = ss_q[sh_q] == S_REPLY && (scr_q[sh_q] || cr_ready_i) && (scd_q[sh_q] || cd_ready_i);

    // resp[4] WasUnique : not known here, 0 is allowed by ACE
    always_comb begin
        cr_bits_o = '0;
        if(cr_valid_o) begin
            cr_bits_o.resp[0] = sp_q[sh_q].data_valid;
            cr_bits_o.resp[1] = sp_q[sh_q].status != NEO_STATUS_OK;
            cr_bits_o.resp[2] = sp_q[sh_q].dirty && sp_q[sh_q].data_valid;
            cr_bits_o.resp[3] = sp_q[sh_q].shared && sp_q[sh_q].present;
            cr_bits_o.resp[4] = 0;
        end
    end

    always_comb begin
        cd_bits_o = '0;
        if(cd_valid_o) begin
            cd_bits_o.data = sp_q[sh_q].data;
            cd_bits_o.last = 1;
        end
    end

    // ========== Snoop Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            st_q     <= 0;
            sn_seq_q <= 0;
        end
        else if(ac_go) begin
            st_q     <= st_q + 3'd1;
            sn_seq_q <= sn_seq_q + 16'd1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       si_q <= 0;
        else if(probe_go) si_q <= si_q + 3'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)        sh_q <= 0;
        else if(snoop_pop) sh_q <= sh_q + 3'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                  sn_q <= 0;
        else if(ac_go && !snoop_pop) sn_q <= sn_q + 4'd1;
        else if(!ac_go && snoop_pop) sn_q <= sn_q - 4'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NS; i++) ss_q[i] <= S_FREE;
        else begin
            if(ac_go)     ss_q[st_q] <= S_PROBE;
            if(probe_go)  ss_q[si_q] <= S_WAIT;
            if(pr_go)     ss_q[pr_s] <= S_REPLY;
            if(snoop_pop) ss_q[sh_q] <= S_FREE;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NS; i++) begin
                sa_q[i]   <= '0;
                stag_q[i] <= 0;
            end
        else if(ac_go) begin
            sa_q[st_q]   <= ac_bits_i;
            stag_q[st_q] <= sn_seq_q;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NS; i++) sp_q[i] <= '0;
        else if(pr_go) sp_q[pr_s] <= probe_response_bits_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NS; i++) scr_q[i] <= 0;
        else begin
            if(ac_go)                    scr_q[st_q] <= 0;
            if(cr_valid_o && cr_ready_i) scr_q[sh_q] <= 1;
        end
    end

    //沒data就當作CD送過了
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NS; i++) scd_q[i] <= 0;
        else begin
            if(ac_go)                    scd_q[st_q] <= 0;
            if(pr_go)                    scd_q[pr_s] <= !probe_response_bits_i.data_valid;
            if(cd_valid_o && cd_ready_i) scd_q[sh_q] <= 1;
        end
    end

    // ========== Quiesce ==========
    always_comb begin
        busy = arv_q || awv_q || wv_q || rv || bs_v || rsp_valid || rack_q || wack_q || on_q != 0 || sn_q != 0;
        for (int h = 0; h < NEO_HARTS; h++) busy |= xb_q[h];
        for (int i = 0; i < NR; i++) busy |= rb_q[i];
        for (int i = 0; i < NW; i++) busy |= wb_q[i];
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & {NEO_HARTS{!busy}};
`ifndef SYNTHESIS
    initial
        assert (NR > 0 && NR <= 192 && NW > 0 && NW <= 224)
        else $fatal(1, "ACE ID geometry overlaps barrier IDs");
`ifdef NEO_RTL_ASSERTIONS
    assert property (@(posedge clk_i) disable iff (!rst_ni) sn_q <= NS && on_q <= NB);
    assert property (@(posedge clk_i) disable iff (!rst_ni) !(rpick && rbar) && !(bpick && bbar));
    `include "neo_ace_master_checks.svh"
`endif
`endif

endmodule
