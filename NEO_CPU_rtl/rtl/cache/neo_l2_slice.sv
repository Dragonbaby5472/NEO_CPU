// =====================================================================
// File        : neo_l2_slice.sv
// Author      : Neo Tsai
// Description : Private L2 slice: 1 MiB, 8-way, 64-byte lines, inclusive of the L1s
//               above it, with a small directory.
//               * Address mapping: the cache router sends PA[6]=slice, so set =
//               PA[17:7] (2048 sets), tag = PA[55:18].
//               * Directory per line: shI / shD (an L1I / L1D may hold a copy), ownD
//               (the L1D may hold it unique or dirty). Requesters are identified by
//               line_req.client: 0 = L1I, 1..3 = L1D, 4.. = non-caching readers
//               (walker).
//               * L2 line state: dirty (differs from memory), uniq (this slice owns
//               the line exclusively w.r.t. memory).
//               * READ_CONTEXTS+2 transaction contexts work on different lines in
//               parallel (context 0 is reserved for external probes, the last one for
//               write-backs and evictions; order has a separate sequence cut). A
//               request waits at the input while another context works on the same
//               line, or is evicting it. A context walks LOOK -> (victim selection /
//               eviction -> fetch) -> HIT -> response.
//               * Upper probes (to the L1s) carry the context number in tag[13:0] and
//               the target mask in tag[15:14] ({L1D, L1I}); the hierarchy fan-out
//               merges the L1 answers into one probe_rsp. Memory-side requests carry
//               the context number in tag[13:0]. Flush never cancels anything here.
//               * Memory side: READ_SHARED / READ_UNIQUE / UPGRADE / WRITEBACK / EVICT
//               with the ACE-agent meaning.
//               * Data are held in 32 SP arrays per slice. One line-array operation
//               per way per cycle; synchronous read stages and arbitration model the
//               physical port conflicts.
// Interface   : line request / response (from router), memory side (ACE agent),
//               external probe, upper probes to L1, order, machine error.
// Note        : context 0 = external probe, 最後一個 = writeback / evict
//               v_q, dirty_q, uniq_q, shi_q, shd_q, own_q, busy_q,
//               prefetched_q, tg_q 只給 TB 看(SYNTHESIS 外)
// =====================================================================
module neo_l2_slice #(
    // LAT_HIT: a LOOK waits LAT_HIT/2 cycles before its metadata read (the pre-SRAM latency model). 2 (2026-12-06, stage
    // D1): the read goes in the first LOOK cycle and the row is used in the next one; 6 added two empty cycles per access
    parameter int LAT_HIT       = 2,
    parameter int WB_KEEP       = 2,
    parameter int SETS          = 2048,
    parameter int READ_CONTEXTS = 16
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

    // ========== From Router ==========
    input  logic                                         request_valid_i,
    input  neo_contract_types_pkg::neo_line_req_t        request_bits_i,
    output logic                                         request_ready_o,
    output logic                                         response_valid_o,
    output neo_contract_types_pkg::neo_line_rsp_t        response_bits_o,
    input  logic                                         response_ready_i,
    // ========== Memory Side (ACE) ==========
    output logic                                         memory_valid_o,
    output neo_contract_types_pkg::neo_line_req_t        memory_bits_o,
    input  logic                                         memory_ready_i,
    input  logic                                         memory_response_valid_i,
    input  neo_contract_types_pkg::neo_line_rsp_t        memory_response_bits_i,
    output logic                                         memory_response_ready_o,
    // ========== External Probe ==========
    input  logic                                         probe_valid_i,
    input  neo_contract_types_pkg::neo_probe_req_t       probe_bits_i,
    output logic                                         probe_ready_o,
    output logic                                         probe_response_valid_o,
    output neo_contract_types_pkg::neo_probe_rsp_t       probe_response_bits_o,
    input  logic                                         probe_response_ready_i,
    // ========== Upper Probe (L1) ==========
    output logic                                         upper_probe_valid_o,
    output neo_contract_types_pkg::neo_probe_req_t       upper_probe_bits_o,
    input  logic                                         upper_probe_ready_i,
    input  logic                                         upper_response_valid_i,
    input  neo_contract_types_pkg::neo_probe_rsp_t       upper_response_bits_i,
    output logic                                         upper_response_ready_o,
    // ========== Order / Error ==========
    input  logic                                         order_valid_i,
    input  neo_contract_types_pkg::neo_order_req_t       order_bits_i,
    output logic                                         order_ready_o,
    output logic                                         ordered_valid_o,
    output neo_contract_types_pkg::neo_order_rsp_t       ordered_bits_o,
    input  logic                                         ordered_ready_i,
    output logic                                         machine_error_valid_o,
    output neo_contract_types_pkg::neo_machine_error_t   machine_error_bits_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_amo_math_pkg::*;

    localparam int WAYS         = 8;
    localparam int NC           = READ_CONTEXTS + 2;            // + probe + writeback
    localparam int SW           = $clog2(SETS);
    localparam int OCW          = $clog2(NC);
    localparam int META_ROWS    = (SETS > 512)? 512 : SETS;     // rows of one metadata RAM bank
    localparam int RQD          = 48;                           // queue depth : normal, service, writeback
    localparam int SQD          = 16;
    localparam int WQD          = 16;
    localparam int RESERVED_CTX = (READ_CONTEXTS >= 4)? 2 : (READ_CONTEXTS >= 2 ? 1 : 0);
    localparam int NORMAL_LAST    = NC - 2 - RESERVED_CTX;
    localparam int NORMAL_RESERVE = (READ_CONTEXTS >= 4)? 2 : 0;

    // context state
    localparam logic [5:0] C_IDLE    = 0;
    localparam logic [5:0] C_LOOK    = 1;       // tag check
    localparam logic [5:0] C_SELV    = 2;       // pick a victim
    localparam logic [5:0] C_VPRB    = 3;       // victim : probe L1, W = wait
    localparam logic [5:0] C_VPRBW   = 4;
    localparam logic [5:0] C_VWB     = 5;       // victim : write back
    localparam logic [5:0] C_VWBW    = 6;
    localparam logic [5:0] C_FET     = 7;       // fetch from memory
    localparam logic [5:0] C_FETW    = 8;
    localparam logic [5:0] C_HIT     = 9;       // directory update
    localparam logic [5:0] C_UPRB    = 10;      // probe L1
    localparam logic [5:0] C_UPRBW   = 11;
    localparam logic [5:0] C_MUP     = 12;      // ask memory for unique
    localparam logic [5:0] C_MUPW    = 13;
    localparam logic [5:0] C_RSP     = 14;
    localparam logic [5:0] C_PRSP    = 15;      // probe answer
    localparam logic [5:0] C_PH1     = 19;      // probe hit
    localparam logic [5:0] C_PH2     = 20;
    localparam logic [5:0] C_DREAD   = 21;      // data read
    localparam logic [5:0] C_DWAIT   = 22;
    localparam logic [5:0] C_VREAD   = 23;      // victim data read
    localparam logic [5:0] C_VWAIT   = 24;
    localparam logic [5:0] C_NCREQ   = 25;      // non-cacheable
    localparam logic [5:0] C_NCWAIT  = 26;
    localparam logic [5:0] C_ATREADW = 27;      // atomic
    localparam logic [5:0] C_ATEXEC  = 28;
    localparam logic [5:0] C_ATWB    = 29;
    localparam logic [5:0] C_ATWBW   = 30;
    localparam logic [5:0] C_POISON  = 31;      // atomic write back failed, only copy stays here

    // request kind
    localparam logic [3:0] K_RS    = 0;         // read shared
    localparam logic [3:0] K_RU    = 1;         // read unique
    localparam logic [3:0] K_UP    = 2;         // upgrade
    localparam logic [3:0] K_WB    = 3;
    localparam logic [3:0] K_EV    = 4;
    localparam logic [3:0] K_OTHER = 5;
    localparam logic [3:0] K_PROBE = 6;
    localparam logic [3:0] K_ONCE  = 8;
    localparam logic [3:0] K_NCR   = 9;
    localparam logic [3:0] K_NCW   = 10;
    localparam logic [3:0] K_AT    = 11;
    localparam logic [3:0] K_PF    = 12;

    // result of a C_LOOK
    localparam logic [3:0] L_NONE   = 0;
    localparam logic [3:0] L_RETRY  = 1;        // prefetch of a NC line
    localparam logic [3:0] L_ERR    = 2;        // line is poisoned
    localparam logic [3:0] L_RSV    = 3;        // probe hits a NC reservation
    localparam logic [3:0] L_PSN    = 4;        // probe takes the poisoned data
    localparam logic [3:0] L_PFHIT  = 5;
    localparam logic [3:0] L_HIT    = 6;
    localparam logic [3:0] L_PRMISS = 7;
    localparam logic [3:0] L_ACK    = 8;        // wb / evict but no line, only answer
    localparam logic [3:0] L_NC     = 9;
    localparam logic [3:0] L_SEL    = 10;

    // queue heads
    localparam int H_R  = 0;
    localparam int H_S  = 1;
    localparam int H_W  = 2;
    localparam int H_PF = 3;

    // directory of one line
    typedef struct packed {
        logic        pf;
        logic        own;
        logic        shd;
        logic        shi;
        logic        uniq;
        logic        dirty;
        logic        v;
        logic [37:0] tg;
    } meta_t; // 45 bits

    // ========== Request Queues ==========
    // normal payload is in a RAM, only its pa stays in flops
    logic                 enq_pf;
    logic                 enq_w;
    logic                 enq_s;
    logic                 enq_r;
    neo_line_req_t        rq_head;
    logic [55:0]          rqpa_q[0:RQD-1];
    neo_line_req_t        sqq_q[0:SQD-1];
    neo_line_req_t        wqq_q[0:WQD-1];
    neo_line_req_t        pfqq_q[0:1];
    logic [31:0]          rseq_q[0:RQD-1];      // age
    logic [31:0]          sseq_q[0:SQD-1];
    logic [31:0]          wseq_q[0:WQD-1];
    logic [31:0]          pfseq_q[0:1];
    logic [5:0]           rqh_d;
    logic [5:0]           rqh_q;
    logic [5:0]           rqt_q;
    logic [5:0]           rqn_q;
    logic [3:0]           sqh_q;
    logic [3:0]           sqt_q;
    logic [4:0]           sqn_q;
    logic [3:0]           wqh_q;
    logic [3:0]           wqt_q;
    logic [4:0]           wqn_q;
    logic                 pfh_q;
    logic                 pft_q;
    logic [1:0]           pfn_q;
    logic [31:0]          ingress_seq_q;
    // ========== Start ==========
    neo_line_req_t        normal_head;
    neo_line_req_t        service_head;
    neo_line_req_t        hw;                   // writeback head
    neo_line_req_t        pfhead;
    logic [55:0]          head_pa[0:3];
    logic [31:0]          head_seq[0:3];
    logic                 conflict[0:3];
    int                   normal_ctx;
    int                   service_ctx;
    int                   wb_borrow;
    int                   rctx;
    int                   wctx;
    int                   pfctx;
    logic                 pf_active;
    logic                 normal_ok;
    logic                 service_ok;
    logic                 start_service;
    logic                 start_r;
    logic                 start_w;
    logic                 start_pf;
    neo_line_req_t        hr;                   // normal or service head
    logic [31:0]          start_seq;
    logic                 class_rr_q;
    logic                 fresh[0:NC-1];        // context starts now
    logic                 probe_go;
    logic                 probe_inval;
    logic                 probe_line_busy;
    logic                 conflict_p;
    // ========== Contexts ==========
    logic [5:0]           cs_q[0:NC-1];         //context state
    logic [3:0]           ck_q[0:NC-1];         //K_xx kind
    neo_line_req_t        cr_q[0:NC-1];
    neo_probe_req_t       cp_q[0:NC-1];
    logic [55:0]          kpa[0:NC-1];          // pa of this context
    logic [31:0]          cseq_q[0:NC-1];
    logic [SW-1:0]        cset_q[0:NC-1];
    logic [2:0]           cway_q[0:NC-1];
    logic                 chit_q[0:NC-1];
    logic [5:0]           ccnt_q[0:NC-1];       //latency count
    logic [511:0]         cdata_q[0:NC-1];
    logic [2:0]           cstate_q[0:NC-1];     // state for the L1
    neo_status_t          cstatus_q[0:NC-1];
    logic                 cerr_q[0:NC-1];
    logic [1:0]           cmask_q[0:NC-1];      // L1 to probe {L1D, L1I}
    logic [3:0]           csnoop_q[0:NC-1];
    logic [5:0]           cret_q[0:NC-1];       // state after the probe
    logic                 cvv_q[0:NC-1];        // victim line
    logic [55:0]          cvpa_q[0:NC-1];
    logic [511:0]         cvdata_q[0:NC-1];
    logic                 cvdirty_q[0:NC-1];
    logic                 cpres_q[0:NC-1];      // probe answer
    logic                 cpdirty_q[0:NC-1];
    logic                 cpshared_q[0:NC-1];
    logic                 cpdv_q[0:NC-1];
    logic                 cat_poison_q[0:NC-1];
    int                   poison_source_q[0:NC-1];
    logic                 snoop_inval[0:NC-1];
    // ========== Context Events ==========
    logic                 look_hit[0:NC-1];
    int                   look_way[0:NC-1];
    logic                 look_poison[0:NC-1];
    logic [3:0]           look_act[0:NC-1];
    int                   sel_way[0:NC-1];
    meta_t                sel_line[0:NC-1];
    logic                 sel_ok[0:NC-1];
    logic                 sel_retry[0:NC-1];
    logic                 sel_evict[0:NC-1];
    logic                 rd_start[0:NC-1];     // data array port
    logic                 wr_start[0:NC-1];
    logic                 rd_done[0:NC-1];
    logic                 at_hit[0:NC-1];
    logic                 grant_uc[0:NC-1];     // L1D can take it unique
    logic                 serve_rd[0:NC-1];
    logic                 serve_un[0:NC-1];
    logic [2:0]           serve_state[0:NC-1];
    logic                 need_down[0:NC-1];    // L1D owns it, probe first
    logic                 need_kill[0:NC-1];    // L1I has a copy, probe first
    logic                 nc_evict[0:NC-1];     // NC request hits a cached line
    logic                 wb_done[0:NC-1];
    logic                 ph_kill[0:NC-1];
    logic                 ph_share[0:NC-1];
    logic                 vic_drop[0:NC-1];
    logic                 up_rsp[0:NC-1];
    logic                 mem_rsp[0:NC-1];
    logic                 mem_ok;
    logic                 mem_retry;
    logic                 mem_fail;
    logic                 nc_turn[0:NC-1];
    logic                 sc_fail[0:NC-1];
    logic                 mem_go[0:NC-1];
    logic                 uprobe_go[0:NC-1];
    logic                 rsp_go[0:NC-1];
    logic                 prsp_go[0:NC-1];
    logic                 at_mismatch[0:NC-1];
    logic [63:0]          at_old[0:NC-1];
    logic [511:0]         at_value[0:NC-1];
    int                   dresp_pick;           // data goes out without C_RSP
    // ========== Metadata ==========
    logic                 guard_done;
    logic [SW:0]          sweep_q;              // clear the RAM after reset
    meta_t                cm_q[0:NC-1];         // the held way of each context
    logic                 chold_q[0:NC-1];
    logic                 crel_q[0:NC-1];
    logic                 pend_q[0:NC-1];       // released, not in the RAM yet
    logic [SW-1:0]        pend_set_q[0:NC-1];
    logic [2:0]           pend_way_q[0:NC-1];
    meta_t                pend_meta_q[0:NC-1];
    logic                 acq_v_q;              // way taken last cycle
    logic [SW-1:0]        acq_set_q;
    logic [2:0]           acq_way_q;
    logic [OCW-1:0]       meta_rr_q;
    int                   meta_pick;
    int                   drain_pick;
    logic                 meta_start;
    logic                 mgo_q[0:NC-1];        // row is here for this context
    int                   mctx;
    logic                 meta_re;
    logic [SW-1:0]        meta_raddr;
    logic                 meta_we;
    logic [SW-1:0]        meta_waddr;
    logic [WAYS-1:0]      meta_wmask;
    meta_t [WAYS-1:0]     meta_wdata;
    meta_t [WAYS-1:0]     meta_rdata;
    meta_t [WAYS-1:0]     mrow;                 // row + held + pending ways
    logic [2:0]           rr_q[0:SETS-1];
    logic [2:0]           mrr;
    // ========== Data Ways ==========
    // 8 ways, 4 arrays each
    logic                 mem_array;
    logic                 upper_array;
    logic                 mem_grant;
    logic                 upper_grant;
    logic                 context_array[0:NC-1];
    logic                 context_write[0:NC-1];
    logic [10:0]          context_row[0:NC-1];
    logic [511:0]         context_data[0:NC-1];
    logic                 response_array[0:1];
    logic                 response_grant[0:1];
    int                   response_context[0:1];
    logic [511:0]         response_data[0:1];
    logic                 array_enable[0:7];
    logic                 array_write[0:7];
    logic [10:0]          array_row[0:7];
    logic [511:0]         array_wdata[0:7];
    logic [511:0]         array_rdata[0:7];
    int                   array_context[0:7];
    logic                 array_pending_q[0:7];
    int                   array_owner_q[0:7];
    // ========== NC Reservation (LR) ==========
    logic                 nr_valid_q[0:NEO_HARTS-1];
    logic [55:0]          nr_pa_q[0:NEO_HARTS-1];
    logic [1:0]           nr_size_q[0:NEO_HARTS-1];
    logic [511:0]         nr_data_q[0:NEO_HARTS-1];
    // ========== Outputs ==========
    // 0 response, 1 memory, 2 upper probe, 3 probe answer
    logic [OCW-1:0]       output_rr_q[0:3];
    logic [NC-1:0]        output_want[0:3];
    logic [NC-1:0]        output_grant[0:3];
    int                   output_pick[0:3];
    logic                 rv_q;
    neo_line_rsp_t        rq_q;
    logic [31:0]          response_seq_q;
    logic                 mv_q;
    neo_line_req_t        mq_q;
    neo_line_req_t        mem_req[0:NC-1];
    logic                 uv_q;
    neo_probe_req_t       uq_q;
    logic                 pv_q;
    neo_probe_rsp_t       pq_q;
    // ========== Order ==========
    logic                 order_pending_q;
    logic [31:0]          order_cut_q;
    neo_order_req_t       order_q;
    logic                 order_busy;
    logic                 order_done;
    logic                 ov_q;
    neo_order_rsp_t       oq_q;
    logic                 busy;

    // ========== Helpers ==========
    function automatic logic is_d(input logic [3:0] client); // L1D
        return client >= 4'd1 && client <= 4'd3;
    endfunction

    function automatic logic [49:0] lof(input logic [55:0] pa);
        return pa[55:6];
    endfunction

    function automatic logic [55:0] ctx_pa(input logic [3:0] k, input neo_line_req_t r, input neo_probe_req_t p);
        return (k == K_PROBE)? p.pa : r.pa;
    endfunction

    function automatic logic is_nc(input logic [3:0] k);
        return k inside {K_NCR, K_NCW, K_AT};
    endfunction

    function automatic logic is_inval(input logic [3:0] snoop);
        return snoop inside {4'd7, 4'd9, 4'd13};
    endfunction

    function automatic logic service_req(input neo_line_req_t q); // L1I and walker reads
        return ((q.client inside {4'd0, 4'd4, 4'd5}) && (q.op inside {NEO_LINE_OP_READ_SHARED, NEO_LINE_OP_READ_NC})) ||
            ((q.client inside {4'd4, 4'd5}) && q.op == NEO_LINE_OP_ATOMIC_NC);
    endfunction

    function automatic logic [OCW-1:0] after(input int c); // next rr place
        return (c == NC - 1)? '0 : OCW'(c + 1);
    endfunction

    function automatic logic reservation_line(input logic [55:0] pa);
        for (int h = 0; h < NEO_HARTS; h++) if(nr_valid_q[h] && nr_pa_q[h][55:6] == pa[55:6]) return 1;
        return 0;
    endfunction

    // context c works on this line, or evicts it
    function automatic logic ctx_line(input logic [55:0] pa, input int c);
        return lof(pa) == lof(kpa[c]) || (cvv_q[c] && lof(pa) == lof(cvpa_q[c]));
    endfunction

    // context c is picking a victim in this set
    function automatic logic ctx_set(input logic [55:0] pa, input int c);
        return cs_q[c] == C_SELV && pa[6+SW:7] == cset_q[c];
    endfunction

    function automatic logic [WAYS-1:0] held_ways(input logic [SW-1:0] set);
        held_ways = '0;
        for (int k = 0; k < NC; k++) if(chold_q[k] && cset_q[k] == set) held_ways[cway_q[k]] = 1'b1;
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o (guard_done)
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i ('0),
        .ack_o     (ctrl_flush_ack_o)
    );

    // metadata RAM has no reset, clear every row first
    assign init_done_o = guard_done && sweep_q[SW];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) sweep_q <= '0;
        else if(guard_done && !sweep_q[SW])
            sweep_q <= (sweep_q[SW-1:0] == SW'(META_ROWS - 1))? {1'b1, SW'(0)} : sweep_q + 1'b1;
    end

    // ========== Enqueue ==========
    always_comb begin
        if(request_bits_i.op == NEO_LINE_OP_PREFETCH)
            request_ready_o = init_done_o && pfn_q < 2;
        else if(request_bits_i.op inside {NEO_LINE_OP_WRITEBACK, NEO_LINE_OP_EVICT})
            request_ready_o = init_done_o && wqn_q < WQD;
        else if(service_req(request_bits_i))
            request_ready_o = init_done_o && sqn_q < SQD;
        else
            request_ready_o = init_done_o && rqn_q < RQD;
    end

    always_comb begin
        enq_pf = 0;
        enq_w  = 0;
        enq_s  = 0;
        enq_r  = 0;
        if(request_valid_i && request_ready_o) begin
            if(request_bits_i.op == NEO_LINE_OP_PREFETCH)                                enq_pf = 1;
            else if(request_bits_i.op inside {NEO_LINE_OP_WRITEBACK, NEO_LINE_OP_EVICT}) enq_w  = 1;
            else if(service_req(request_bits_i))                                         enq_s  = 1;
            else                                                                         enq_r  = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                 ingress_seq_q <= 0;
        else if(request_valid_i && request_ready_o) ingress_seq_q <= ingress_seq_q + 32'd1;
    end

    // ----- normal -----
    // read the next head one cycle before
    always_comb begin
        rqh_d = rqh_q;
        if(!rst_ni)                        rqh_d = '0;
        else if(start_r && !start_service) rqh_d = (rqh_q == 6'(RQD - 1))? 6'd0 : rqh_q + 6'd1;
    end

    neo_rf_1r1w #(
        .DEPTH  (RQD),
        .WIDTH  ($bits(neo_line_req_t)),
        .TILE_W (256),
        .BYPASS (1)
    ) u_rqq (
        .clk_i,
        .read_i       (1'b1),
        .read_addr_i  (rqh_d),
        .read_data_o  (rq_head),
        .write_i      (enq_r),
        .write_addr_i (rqt_q),
        .write_data_i (request_bits_i)
    );

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            rqh_q <= 0;
            rqn_q <= 0;
        end
        else begin
            rqh_q <= rqh_d;
            rqn_q <= rqn_q + 6'(enq_r) - 6'(start_r && !start_service);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            rqt_q <= 0;
            for (int i = 0; i < RQD; i++) rqpa_q[i] <= '0;
        end
        else if(enq_r) begin
            rqt_q         <= (rqt_q == 6'(RQD - 1))? 6'd0 : rqt_q + 6'd1;
            rqpa_q[rqt_q] <= request_bits_i.pa;
        end
    end

    // ----- service -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            sqh_q <= 0;
            sqn_q <= 0;
        end
        else begin
            sqh_q <= sqh_q + 4'(start_r && start_service);
            sqn_q <= sqn_q + 5'(enq_s) - 5'(start_r && start_service);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            sqt_q <= 0;
            for (int i = 0; i < SQD; i++) sqq_q[i] <= '0;
        end
        else if(enq_s) begin
            sqt_q        <= sqt_q + 4'd1;
            sqq_q[sqt_q] <= request_bits_i;
        end
    end

    // ----- writeback -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            wqh_q <= 0;
            wqn_q <= 0;
        end
        else begin
            wqh_q <= wqh_q + 4'(start_w);
            wqn_q <= wqn_q + 5'(enq_w) - 5'(start_w);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            wqt_q <= 0;
            for (int i = 0; i < WQD; i++) wqq_q[i] <= '0;
        end
        else if(enq_w) begin
            wqt_q        <= wqt_q + 4'd1;
            wqq_q[wqt_q] <= request_bits_i;
        end
    end

    // ----- prefetch -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            pfh_q <= 0;
            pfn_q <= 0;
        end
        else begin
            pfh_q <= pfh_q ^ start_pf;
            pfn_q <= pfn_q + 2'(enq_pf) - 2'(start_pf);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            pft_q <= 0;
            for (int n = 0; n < 2; n++) begin
                pfqq_q[n]  <= '0;
                pfseq_q[n] <= 0;
            end
        end
        else if(enq_pf) begin
            pft_q          <= !pft_q;
            pfqq_q[pft_q]  <= request_bits_i;
            pfseq_q[pft_q] <= ingress_seq_q;
        end
    end

    // 沒有reset
    always_ff @(posedge clk_i) begin
        if(rst_ni && enq_r) rseq_q[rqt_q] <= ingress_seq_q;
        if(rst_ni && enq_s) sseq_q[sqt_q] <= ingress_seq_q;
        if(rst_ni && enq_w) wseq_q[wqt_q] <= ingress_seq_q;
    end

    // ========== Pick a Context ==========
    // low ones for normal, high ones for service, the middle is shared
    always_comb begin
        normal_ctx  = -1;
        service_ctx = -1;
        pfctx       = -1;
        for (int c = NORMAL_RESERVE + 1; c <= NORMAL_LAST; c++) if(pfctx < 0 && cs_q[c] == C_IDLE) pfctx = c;
        for (int c = NC - 2; c >= 1; c--)
            if(cs_q[c] == C_IDLE) begin
                if(c > NORMAL_RESERVE) service_ctx = c;
                if(c <= NORMAL_LAST)   normal_ctx  = c;
            end
        for (int c = NC - 2; c > NORMAL_LAST; c--) if(cs_q[c] == C_IDLE) service_ctx = c;
    end

    // writeback context is busy -> borrow a read one, but keep WB_KEEP idle
    always_comb begin
        int nidle;
        nidle     = 0;
        wb_borrow = -1;
        for (int c = NORMAL_RESERVE + 1; c <= NORMAL_LAST; c++)
            if(cs_q[c] == C_IDLE) begin
                nidle++;
                wb_borrow = c;
            end
        if(nidle <= WB_KEEP) wb_borrow = -1;
    end

    always_comb begin
        pf_active = 0;
        for (int c = 0; c < NC; c++) if(cs_q[c] != C_IDLE && ck_q[c] == K_PF) pf_active = 1;
    end

    // ========== Head Conflict ==========
    always_comb begin
        normal_head    = rq_head;
        service_head   = sqq_q[sqh_q];
        hw             = wqq_q[wqh_q];
        pfhead         = pfqq_q[pfh_q];
        head_pa[H_R]   = normal_head.pa;
        head_pa[H_S]   = service_head.pa;
        head_pa[H_W]   = hw.pa;
        head_pa[H_PF]  = pfhead.pa;
        head_seq[H_R]  = rseq_q[rqh_q];
        head_seq[H_S]  = sseq_q[sqh_q];
        head_seq[H_W]  = wseq_q[wqh_q];
        head_seq[H_PF] = pfseq_q[pfh_q];
    end

    // wait if a context has this line, or an older request of this line is in another queue
    always_comb begin
        int e;
        e = 0;
        for (int h = 0; h < 4; h++) begin
            conflict[h] = 0;
            for (int c = 0; c < NC; c++)
                if(cs_q[c] != C_IDLE &&
                   ((ctx_line(head_pa[h], c) && (cs_q[c] != C_POISON || h == H_PF)) || ctx_set(head_pa[h], c)))
                    conflict[h] = 1;
            for (int n = 0; n < RQD; n++) begin
                e = rqh_q + n;
                if(e >= RQD) e -= RQD;
                if(h != H_R && n < rqn_q && lof(head_pa[h]) == lof(rqpa_q[e[5:0]]) && seq_younger(head_seq[h], rseq_q[e[5:0]]))
                    conflict[h] = 1;
            end
            for (int n = 0; n < SQD; n++) begin
                e = (sqh_q + n) % SQD;
                if(h != H_S && n < sqn_q && lof(head_pa[h]) == lof(sqq_q[e[3:0]].pa) && seq_younger(head_seq[h], sseq_q[e[3:0]]))
                    conflict[h] = 1;
            end
            for (int n = 0; n < WQD; n++) begin
                e = (wqh_q + n) % WQD;
                if(h != H_W && n < wqn_q && lof(head_pa[h]) == lof(wqq_q[e[3:0]].pa) && seq_younger(head_seq[h], wseq_q[e[3:0]]))
                    conflict[h] = 1;
            end
            for (int n = 0; n < 2; n++) begin
                e = (int'(pfh_q) + n) % 2;
                if(h != H_PF && n < pfn_q && lof(head_pa[h]) == lof(pfqq_q[e[0:0]].pa) && seq_younger(head_seq[h], pfseq_q[e[0:0]]))
                    conflict[h] = 1;
            end
        end
    end

    // ========== Start ==========
    // a probe of the same line goes first
    always_comb begin
        logic pr_new;
        pr_new        = probe_valid_i && cs_q[0] == C_IDLE;
        normal_ok     = rqn_q > 0 && normal_ctx >= 0 && !conflict[H_R] && !(pr_new && lof(normal_head.pa) == lof(probe_bits_i.pa));
        service_ok    = sqn_q > 0 && service_ctx >= 0 && !conflict[H_S] && !(pr_new && lof(service_head.pa) == lof(probe_bits_i.pa));
        start_service = service_ok && (!normal_ok || class_rr_q);
        rctx          = (start_service)? service_ctx : normal_ctx;
        hr            = (start_service)? service_head : normal_head;
        start_seq     = (start_service)? head_seq[H_S] : head_seq[H_R];
        start_r       = init_done_o && (start_service || normal_ok);
        wctx          = (cs_q[NC-1] == C_IDLE)? NC - 1 : wb_borrow;
        start_w       = init_done_o && wqn_q > 0 && wctx >= 0 && !conflict[H_W] && !(start_r && wctx == rctx) &&
            !(start_r && lof(hr.pa) == lof(hw.pa)) && !(pr_new && lof(hw.pa) == lof(probe_bits_i.pa));
        start_pf      = init_done_o && pfn_q != 0 && pfctx >= 0 && !conflict[H_PF] && !pf_active && !start_r && !start_w &&
            !(pr_new && lof(pfhead.pa) == lof(probe_bits_i.pa));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      class_rr_q <= 0;
        else if(start_r) class_rr_q <= !start_service;
    end

    always_comb begin
        for (int c = 0; c < NC; c++)
            fresh[c] = (start_r && rctx[4:0] == 5'(c)) || (start_w && wctx[4:0] == 5'(c)) || (start_pf && pfctx[4:0] == 5'(c));
    end

    // ----- probe -----
    // poison and a waiting SC do not block a probe
    always_comb begin
        logic pass;
        pass            = 0;
        probe_line_busy = 0;
        for (int c = 0; c < NC; c++) begin
            pass = cs_q[c] == C_POISON || (ck_q[c] == K_AT && cr_q[c].atomic_op == 3 && cs_q[c] == C_ATREADW);
            if(cs_q[c] != C_IDLE && ((!pass && ctx_line(probe_bits_i.pa, c)) || ctx_set(probe_bits_i.pa, c))) probe_line_busy = 1;
        end
    end

    assign conflict_p = probe_line_busy || (start_r && lof(probe_bits_i.pa) == lof(hr.pa)) ||
        (start_w && lof(probe_bits_i.pa) == lof(hw.pa)) || (start_pf && lof(probe_bits_i.pa) == lof(pfhead.pa));
    assign probe_ready_o = init_done_o && cs_q[0] == C_IDLE && !conflict_p;
    assign probe_go      = probe_valid_i && probe_ready_o;
    assign probe_inval   = probe_go && is_inval(probe_bits_i.snoop);

    // ========== Metadata RAM Port ==========
    // LOOK and SELV read a full set, one context each cycle. A new request can read at its start
    always_comb begin
        int c;
        c         = 0;
        meta_pick = -1;
        for (int k = 0; k < NC; k++) begin
            c = (int'(meta_rr_q) + k) % NC;
            if(meta_pick < 0 && init_done_o && !mgo_q[c] && !pend_q[c] && !crel_q[c] &&
               ((cs_q[c] == C_LOOK && ccnt_q[c] <= 6'd1) || cs_q[c] == C_SELV))
                meta_pick = c;
        end
    end

    assign meta_start = meta_pick < 0 && start_r && !pend_q[rctx[4:0]] && !crel_q[rctx[4:0]];

    always_comb begin
        meta_re    = meta_pick >= 0 || meta_start;
        meta_raddr = '0;
        if(meta_start)          meta_raddr = hr.pa[6+SW:7];
        else if(meta_pick >= 0) meta_raddr = cset_q[meta_pick[4:0]];
    end

    // write back one released way. Not the set we read now
    always_comb begin
        drain_pick = -1;
        for (int c = 0; c < NC; c++)
            if(drain_pick < 0 && pend_q[c] && !(meta_re && pend_set_q[c] == meta_raddr)) drain_pick = c;
    end

    always_comb begin
        meta_we    = 0;
        meta_waddr = '0;
        meta_wmask = '0;
        meta_wdata = '0;
        if(sweep_q[SW] && drain_pick >= 0) begin
            meta_we                                 = 1;
            meta_waddr                              = pend_set_q[drain_pick[4:0]];
            meta_wmask[pend_way_q[drain_pick[4:0]]] = 1'b1;
            meta_wdata[pend_way_q[drain_pick[4:0]]] = pend_meta_q[drain_pick[4:0]];
        end
    end

    neo_l2_meta_ram #(
        .SETS   (SETS),
        .WAYS   (WAYS),
        .META_W ($bits(meta_t))
    ) u_meta (
        .clk_i,
        .clear_i      (guard_done && !sweep_q[SW]),
        .clear_row_i  (sweep_q[$clog2(META_ROWS)-1:0]),
        .read_i       (meta_re),
        .read_set_i   (meta_raddr),
        .read_data_o  (meta_rdata),
        .write_i      (meta_we),
        .write_set_i  (meta_waddr),
        .write_ways_i (meta_wmask),
        .write_data_i (meta_wdata)
    );

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)              meta_rr_q <= '0;
        else if(meta_pick >= 0) meta_rr_q <= after(meta_pick);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) mgo_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) mgo_q[c] <= c == meta_pick || (meta_start && c == rctx);
    end

    // ========== Released Ways ==========
    // way taken again : the old copy is no use
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) pend_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(crel_q[c])                                                                          pend_q[c] <= 1;
                else if(sweep_q[SW] && drain_pick >= 0 && drain_pick[4:0] == 5'(c))                    pend_q[c] <= 0;
                else if(acq_v_q && pend_q[c] && pend_set_q[c] == acq_set_q && pend_way_q[c] == acq_way_q) pend_q[c] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) begin
                pend_set_q[c]  <= '0;
                pend_way_q[c]  <= '0;
                pend_meta_q[c] <= '0;
            end
        else
            for (int c = 0; c < NC; c++)
                if(crel_q[c]) begin
                    pend_set_q[c]  <= cset_q[c];
                    pend_way_q[c]  <= cway_q[c];
                    pend_meta_q[c] <= cm_q[c];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            acq_v_q   <= 0;
            acq_set_q <= '0;
            acq_way_q <= '0;
        end
        else begin
            acq_v_q <= 0;
            for (int c = 0; c < NC; c++)
                if(look_act[c] == L_HIT || sel_ok[c]) begin
                    acq_v_q   <= 1;
                    acq_set_q <= cset_q[c];
                    acq_way_q <= (sel_ok[c])? 3'(sel_way[c]) : 3'(look_way[c]);
                end
        end
    end

    // ========== Row Merge ==========
    // RAM row + released ways + held ways, held wins
    always_comb begin
        logic [NC-1:0] context_prefix;
        logic [NC-1:0] context_winner;
        logic [NC-1:0] pending_hit;
        logic [NC-1:0] held_hit;
        logic [NC-1:0] pending_prefix;
        logic [NC-1:0] held_prefix;
        logic [NC-1:0] pending_winner;
        logic [NC-1:0] held_winner;
        meta_t         overlay;
        mctx = 0;
        for (int c = 0; c < NC; c++) context_prefix[c] = mgo_q[c];
        for (int s = 0; s < $clog2(NC); s++) context_prefix |= context_prefix >> (1 << s);
        for (int c = 0; c < NC; c++) begin
            context_winner[c] = mgo_q[c] && !(|(context_prefix >> (c+1)));
            mctx |= c & {32{context_winner[c]}};
        end
        // RAM data only goes in the last mux
        for (int w = 0; w < WAYS; w++) begin
            for (int c = 0; c < NC; c++) begin
                pending_hit[c] = pend_q[c] && pend_set_q[c] == cset_q[mctx[4:0]] && pend_way_q[c] == 3'(w);
                held_hit[c]    = chold_q[c] && cset_q[c] == cset_q[mctx[4:0]] && cway_q[c] == 3'(w);
            end
            pending_prefix = pending_hit;
            held_prefix    = held_hit;
            for (int s = 0; s < $clog2(NC); s++) begin
                pending_prefix |= pending_prefix >> (1 << s);
                held_prefix    |= held_prefix >> (1 << s);
            end
            pending_winner = pending_hit & ~(pending_prefix >> 1) & {NC{!(|held_hit)}};
            held_winner    = held_hit & ~(held_prefix >> 1);
            overlay        = '0;
            for (int c = 0; c < NC; c++) begin
                overlay |= pend_meta_q[c] & {$bits(meta_t){pending_winner[c]}};
                overlay |= cm_q[c] & {$bits(meta_t){held_winner[c]}};
            end
            mrow[w] = ((|pending_hit) || (|held_hit))? overlay : meta_rdata[w];
        end
        mrr = rr_q[cset_q[mctx[4:0]]];
    end
`ifndef SYNTHESIS
    //TB用,合成不到
    // RAM + released + held, looks like the old flop arrays
    meta_t           shadow_ram[0:SETS-1][0:WAYS-1];
    logic [WAYS-1:0] v_q[0:SETS-1];
    logic [WAYS-1:0] dirty_q[0:SETS-1];
    logic [WAYS-1:0] uniq_q[0:SETS-1];
    logic [WAYS-1:0] shi_q[0:SETS-1];
    logic [WAYS-1:0] shd_q[0:SETS-1];
    logic [WAYS-1:0] own_q[0:SETS-1];
    logic [WAYS-1:0] busy_q[0:SETS-1];
    logic [WAYS-1:0] prefetched_q[0:SETS-1];
    logic [37:0]     tg_q[0:SETS-1][0:WAYS-1];

    always @(posedge clk_i) begin
        if(guard_done && !sweep_q[SW])
            for (int st = 0; st < SETS; st++) if(st % META_ROWS == int'(sweep_q[SW-1:0])) shadow_ram[st] <= '{default: '0};
        if(meta_we) for (int w = 0; w < WAYS; w++) if(meta_wmask[w]) shadow_ram[meta_waddr][w] <= meta_wdata[w];
    end

    always_comb begin
        meta_t view[0:SETS-1][0:WAYS-1];
        logic [WAYS-1:0] held[0:SETS-1];
        for (int st = 0; st < SETS; st++) begin
            held[st] = '0;
            for (int w = 0; w < WAYS; w++) view[st][w] = shadow_ram[st][w];
        end
        for (int c = 0; c < NC; c++) if(pend_q[c]) view[pend_set_q[c]][pend_way_q[c]] = pend_meta_q[c];
        for (int c = 0; c < NC; c++)
            if(chold_q[c]) begin
                view[cset_q[c]][cway_q[c]] = cm_q[c];
                held[cset_q[c]][cway_q[c]] = !crel_q[c];
            end
        for (int st = 0; st < SETS; st++) begin
            busy_q[st] = held[st];
            for (int w = 0; w < WAYS; w++) begin
                v_q[st][w]          = view[st][w].v;
                dirty_q[st][w]      = view[st][w].dirty;
                uniq_q[st][w]       = view[st][w].uniq;
                shi_q[st][w]        = view[st][w].shi;
                shd_q[st][w]        = view[st][w].shd;
                own_q[st][w]        = view[st][w].own;
                prefetched_q[st][w] = view[st][w].pf;
                tg_q[st][w]         = view[st][w].tg;
            end
        end
    end
`endif

    // ========== Data Ways ==========
    always_comb begin
        int mc;
        int uc;
        mc          = int'(memory_response_bits_i.tag[13:0]);
        uc          = int'(upper_response_bits_i.tag[13:0]);
        mem_array   = memory_response_valid_i && mc < NC &&
            ((cs_q[mc[4:0]] == C_FETW && memory_response_bits_i.status == NEO_STATUS_OK) ||
             (cs_q[mc[4:0]] == C_VWBW && !(memory_response_bits_i.status inside {NEO_STATUS_OK, NEO_STATUS_RETRY, NEO_STATUS_STALE})));
        upper_array = upper_response_valid_i && uc < NC && cs_q[uc[4:0]] == C_UPRBW && upper_response_bits_i.data_valid;
        response_array[0]   = mem_array;
        response_context[0] = mc;
        response_data[0]    = (mc < NC && cs_q[mc[4:0]] == C_FETW)? memory_response_bits_i.data : cvdata_q[$unsigned(5'(mc < NC ? mc : 0))];
        response_array[1]   = upper_array;
        response_context[1] = uc;
        response_data[1]    = upper_response_bits_i.data;
    end

    always_comb begin
        for (int c = 0; c < NC; c++) begin
            context_array[c] = (cs_q[c] inside {C_DREAD, C_VREAD}) || (cs_q[c] == C_HIT && ck_q[c] == K_WB && cm_q[c].own);
            context_write[c] = cs_q[c] == C_HIT;
            context_row[c]   = 11'(cset_q[c]);
            context_data[c]  = cr_q[c].data;
        end
    end

    assign mem_grant   = response_grant[0];
    assign upper_grant = response_grant[1];

    neo_l2_bank_sched #(
        .CONTEXTS (NC)
    ) u_banks (
        .clk_i,
        .rst_ni,
        .enable_i           (init_done_o),
        .context_valid_i    (context_array),
        .context_write_i    (context_write),
        .context_way_i      (cway_q),
        .context_row_i      (context_row),
        .context_data_i     (context_data),
        .response_valid_i   (response_array),
        .response_context_i (response_context),
        .response_data_i    (response_data),
        .response_grant_o   (response_grant),
        .bank_enable_o      (array_enable),
        .bank_write_o       (array_write),
        .bank_row_o         (array_row),
        .bank_data_o        (array_wdata),
        .bank_context_o     (array_context),
        .read_pending_o     (array_pending_q),
        .read_owner_o       (array_owner_q)
    );

    for (genvar w = 0; w < 8; w++) begin : g_data_way
        for (genvar b = 0; b < 4; b++) begin : g_data_bank
            neo_sram_sp #(
                .WORDS  (2048),
                .DATA_W (128)
            ) u_array (
                .clk_i,
                .enable_i      (array_enable[w]),
                .write_i       (array_write[w]),
                .addr_i        (array_row[w]),
                .data_i        (array_wdata[w][b*128+:128]),
                .byte_enable_i (16'hffff),
                .data_o        (array_rdata[w][b*128+:128])
            );
        end
    end

    // ========== C_LOOK ==========
    always_comb begin
        for (int c = 0; c < NC; c++) begin
            kpa[c]         = ctx_pa(ck_q[c], cr_q[c], cp_q[c]);
            snoop_inval[c] = is_inval(cp_q[c].snoop);
        end
    end

    always_comb begin
        for (int c = 0; c < NC; c++) begin
            look_hit[c]    = 0;
            look_way[c]    = 0;
            look_poison[c] = 0;
            for (int i = 0; i < WAYS; i++)
                if(!look_hit[c] && mrow[i].v && mrow[i].tg == kpa[c][55:18]) begin
                    look_hit[c] = 1;
                    look_way[c] = i;
                end
            for (int pc = 1; pc < NC; pc++) if(cs_q[pc] == C_POISON && cr_q[pc].pa[55:6] == kpa[c][55:6]) look_poison[c] = 1;
        end
    end

    always_comb begin
        for (int c = 0; c < NC; c++) begin
            if(cs_q[c] != C_LOOK || ccnt_q[c] != 0 || !mgo_q[c])                          look_act[c] = L_NONE;
            else if(ck_q[c] == K_PF && cr_q[c].attributes != 0)                           look_act[c] = L_RETRY;
            else if(ck_q[c] != K_PROBE && look_poison[c])                                 look_act[c] = L_ERR;
            else if(ck_q[c] == K_PROBE && !look_hit[c] && reservation_line(kpa[c]))       look_act[c] = L_RSV;
            else if(ck_q[c] == K_PROBE && !look_hit[c] && poison_source_q[c] >= 0)        look_act[c] = L_PSN;
            else if(look_hit[c])                                                          look_act[c] = (ck_q[c] == K_PF)? L_PFHIT : L_HIT;
            else if(ck_q[c] == K_PROBE)                                                   look_act[c] = L_PRMISS;
            else if(ck_q[c] inside {K_EV, K_OTHER, K_WB})                                 look_act[c] = L_ACK;
            else if(is_nc(ck_q[c]))                                                       look_act[c] = L_NC;
            else                                                                          look_act[c] = L_SEL;
        end
    end

    // ========== C_SELV ==========
    // victim : invalid way first, then round robin. Not a way in use. Prefetch only takes an invalid way
    always_comb begin
        logic [WAYS-1:0] lockw;
        logic            has_pf;
        int              vw;
        int              i;
        for (int c = 0; c < NC; c++) begin
            lockw  = held_ways(cset_q[c]);
            has_pf = 0;
            vw     = -1;
            i      = 0;
            for (int w = 0; w < WAYS; w++) begin
                if(mrow[w].pf && mrow[w].v) has_pf = 1;
                for (int k = 0; k < NC; k++)
                    if(k != c && cs_q[k] != C_IDLE && cset_q[k] == cset_q[c] && mrow[w].v && mrow[w].tg == kpa[k][55:18]) lockw[w] = 1;
            end
            for (int w = WAYS - 1; w >= 0; w--) if(!mrow[w].v && !lockw[w]) vw = w;
            if(vw < 0 && ck_q[c] != K_PF)
                for (int k = 0; k < WAYS; k++) begin
                    i = (int'(mrr) + k) % WAYS;
                    if(vw < 0 && !lockw[i[2:0]]) vw = i;
                end
            sel_way[c]   = vw;
            sel_line[c]  = mrow[vw[2:0]];
            sel_retry[c] = cs_q[c] == C_SELV && mgo_q[c] && ck_q[c] == K_PF && (vw < 0 || has_pf);
            sel_ok[c]    = cs_q[c] == C_SELV && mgo_q[c] && !sel_retry[c] && vw >= 0;
            sel_evict[c] = sel_ok[c] && sel_line[c].v;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < SETS; s++) rr_q[s] <= 0;
        else
            for (int c = 0; c < NC; c++) if(sel_ok[c]) rr_q[cset_q[c]] <= 3'(sel_way[c] + 1);
    end

    // ========== C_HIT ==========
    // a simple read hit is done in C_DWAIT already, with the data
    always_comb begin
        for (int c = 0; c < NC; c++) begin
            rd_start[c]    = array_enable[cway_q[c]] && !array_write[cway_q[c]] && array_context[cway_q[c]] == c;
            wr_start[c]    = array_enable[cway_q[c]] && array_write[cway_q[c]] && array_context[cway_q[c]] == c;
            rd_done[c]     = array_pending_q[cway_q[c]] && array_owner_q[cway_q[c]] == c;
            at_hit[c]      = cs_q[c] == C_HIT || (cs_q[c] == C_DWAIT && rd_done[c]);
            serve_rd[c]    = at_hit[c] && (ck_q[c] inside {K_RS, K_ONCE}) && !(cm_q[c].own && !is_d(cr_q[c].client));
            serve_un[c]    = at_hit[c] && (ck_q[c] inside {K_RU, K_UP}) && cm_q[c].uniq && !cm_q[c].shi;
            grant_uc[c]    = ck_q[c] == K_RS && is_d(cr_q[c].client) && cm_q[c].uniq && !cm_q[c].shi && !reservation_line(cr_q[c].pa);
            serve_state[c] = (serve_un[c] || grant_uc[c])? 3'd2 : 3'd1;
            need_down[c]   = cs_q[c] == C_HIT && (ck_q[c] inside {K_RS, K_ONCE}) && cm_q[c].own && !is_d(cr_q[c].client);
            need_kill[c]   = cs_q[c] == C_HIT && (ck_q[c] inside {K_RU, K_UP}) && cm_q[c].uniq && cm_q[c].shi;
            nc_evict[c]    = cs_q[c] == C_HIT && is_nc(ck_q[c]);
            wb_done[c]     = cs_q[c] == C_HIT && ck_q[c] == K_WB && (!cm_q[c].own || wr_start[c]);
        end
    end

    // output is free and nobody waits -> data goes out now
    always_comb begin
        dresp_pick = -1;
        if(init_done_o && (!rv_q || response_ready_i) && output_want[0] == '0)
            for (int c = 0; c < NC; c++)
                if(dresp_pick < 0 && cs_q[c] == C_DWAIT && (serve_rd[c] || serve_un[c])) dresp_pick = c;
    end

    // ========== Probe / Memory Events ==========
    assign mem_ok    = memory_response_bits_i.status == NEO_STATUS_OK;
    assign mem_retry = memory_response_bits_i.status inside {NEO_STATUS_RETRY, NEO_STATUS_STALE};
    assign mem_fail  = !mem_ok && !mem_retry;

    always_comb begin
        for (int c = 0; c < NC; c++) begin
            ph_kill[c]   = cs_q[c] == C_PH1 && snoop_inval[c] && (cm_q[c].shi || cm_q[c].shd);
            ph_share[c]  = cs_q[c] == C_PH1 && !snoop_inval[c] && cm_q[c].own;
            up_rsp[c]    = upper_response_valid_i && upper_response_ready_o && int'(upper_response_bits_i.tag[13:0]) == c;
            mem_rsp[c]   = memory_response_valid_i && memory_response_ready_o && int'(memory_response_bits_i.tag[13:0]) == c;
            rsp_go[c]    = cs_q[c] == C_RSP && output_pick[0] == c;
            uprobe_go[c] = (cs_q[c] inside {C_VPRB, C_UPRB}) && output_pick[2] == c;
            prsp_go[c]   = cs_q[c] == C_PRSP && output_pick[3] == c;
        end
    end

    // clean victim with a LR on it : no evict message, or the snoop will not come to us
    always_comb begin
        logic [1:0] h;
        h = 0;
        for (int c = 0; c < NC; c++) begin
            h           = 2'(cr_q[c].atomic_hart);
            vic_drop[c] = cs_q[c] == C_VWB && !cvdirty_q[c] && reservation_line(cvpa_q[c]);
            nc_turn[c]  = cs_q[c] == C_NCREQ && output_pick[1] == c;
            sc_fail[c]  = nc_turn[c] && ck_q[c] == K_AT && cr_q[c].atomic_op == 3 &&
                !(nr_valid_q[h] && nr_pa_q[h] == {cr_q[c].pa[55:6], cr_q[c].atomic_offset} && nr_size_q[h] == cr_q[c].atomic_size);
            mem_go[c]   = (nc_turn[c] && !sc_fail[c]) || (cs_q[c] == C_VWB && !vic_drop[c] && output_pick[1] == c) ||
                ((cs_q[c] inside {C_ATWB, C_FET, C_MUP}) && output_pick[1] == c);
        end
    end

    // ----- atomic math -----
    always_comb begin
        logic [63:0] new_;
        int          off;
        new_ = 0;
        off  = 0;
        for (int c = 0; c < NC; c++) begin
            off            = int'(cr_q[c].atomic_offset);
            at_old[c]      = amo_old(cdata_q[c], 6'(off), cr_q[c].atomic_size);
            new_           = amo_new(cr_q[c].atomic_op, at_old[c], cr_q[c].data[63:0], cr_q[c].atomic_size == 2);
            at_mismatch[c] = cr_q[c].atomic_op == 31 && (cr_q[c].atomic_size == 2 ?
                at_old[c][31:0] != cr_q[c].atomic_expected[31:0] : at_old[c] != cr_q[c].atomic_expected);
            at_value[c]    = cdata_q[c];
            if(!at_mismatch[c] && cr_q[c].atomic_size == 2) at_value[c][off*8+:32] = new_[31:0];
            else if(!at_mismatch[c])                        at_value[c][off*8+:64] = new_;
        end
    end

    // ========== Context State ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int c = 0; c < NC; c++) cs_q[c] <= C_IDLE;
        end
        else begin
            if(probe_go) cs_q[0]          <= C_LOOK;
            if(start_r)  cs_q[rctx[4:0]]  <= C_LOOK;
            if(start_w)  cs_q[wctx[4:0]]  <= C_LOOK;
            if(start_pf) cs_q[pfctx[4:0]] <= C_LOOK;
            for (int c = 0; c < NC; c++)
                case (cs_q[c])
                    C_LOOK:
                        case (look_act[c])
                            L_RETRY, L_ERR, L_PFHIT, L_ACK: cs_q[c] <= C_RSP;
                            L_RSV, L_PSN, L_PRMISS:         cs_q[c] <= C_PRSP;
                            L_HIT:                          cs_q[c] <= C_DREAD;
                            L_NC:                           cs_q[c] <= C_NCREQ;
                            L_SEL:                          cs_q[c] <= C_SELV;
                            default: ;
                        endcase
                    C_SELV:
                        if(sel_retry[c])      cs_q[c] <= C_RSP;
                        else if(sel_evict[c]) cs_q[c] <= C_VREAD;
                        else if(sel_ok[c])    cs_q[c] <= C_FET;
                    // ----- data read -----
                    C_DREAD: if(rd_start[c]) cs_q[c] <= C_DWAIT;
                    C_DWAIT:
                        if(rd_done[c]) begin
                            if(ck_q[c] == K_PROBE)               cs_q[c] <= C_PH1;
                            else if(dresp_pick == c)             cs_q[c] <= (cat_poison_q[c])? C_POISON : C_IDLE;
                            else if(serve_rd[c] || serve_un[c]) cs_q[c] <= C_RSP;
                            else                                 cs_q[c] <= C_HIT;
                        end
                    // ----- victim -----
                    C_VREAD: if(rd_start[c])  cs_q[c] <= C_VWAIT;
                    C_VWAIT: if(rd_done[c])   cs_q[c] <= (cmask_q[c] != 0)? C_VPRB : C_VWB;
                    C_VPRB:  if(uprobe_go[c]) cs_q[c] <= C_VPRBW;
                    C_VPRBW: if(up_rsp[c])    cs_q[c] <= C_VWB;
                    C_VWB:
                        if(vic_drop[c])    cs_q[c] <= (is_nc(ck_q[c]))? C_NCREQ : C_FET;
                        else if(mem_go[c]) cs_q[c] <= C_VWBW;
                    C_VWBW:
                        if(mem_rsp[c]) begin
                            if(mem_retry)     cs_q[c] <= C_VWB;
                            else if(mem_fail) cs_q[c] <= C_RSP;
                            else              cs_q[c] <= (is_nc(ck_q[c]))? C_NCREQ : C_FET;
                        end
                    // ----- fetch -----
                    C_FET:  if(mem_go[c])  cs_q[c] <= C_FETW;
                    C_FETW: if(mem_rsp[c]) cs_q[c] <= (mem_ok)? C_HIT : C_RSP;
                    // ----- hit -----
                    C_HIT:
                        if(nc_evict[c])                                              cs_q[c] <= C_VREAD;
                        else if(need_down[c] || need_kill[c])                        cs_q[c] <= C_UPRB;
                        else if((ck_q[c] inside {K_RU, K_UP}) && !cm_q[c].uniq)      cs_q[c] <= C_MUP;
                        else if(ck_q[c] != K_WB || wb_done[c])                       cs_q[c] <= C_RSP;
                    C_UPRB:  if(uprobe_go[c]) cs_q[c] <= C_UPRBW;
                    C_UPRBW: if(up_rsp[c])    cs_q[c] <= cret_q[c];
                    C_MUP:   if(mem_go[c])    cs_q[c] <= C_MUPW;
                    C_MUPW:
                        if(mem_rsp[c]) begin
                            if(mem_retry)     cs_q[c] <= C_MUP;
                            else if(mem_fail) cs_q[c] <= C_RSP;
                            else              cs_q[c] <= C_HIT;
                        end
                    // ----- NC / atomic -----
                    C_NCREQ:
                        if(sc_fail[c]) cs_q[c] <= C_RSP;
                        else if(mem_go[c])
                            cs_q[c] <= (ck_q[c] != K_AT || cr_q[c].atomic_op == 29 || cr_q[c].atomic_op == 30)? C_NCWAIT : C_ATREADW;
                    C_NCWAIT: if(mem_rsp[c]) cs_q[c] <= (mem_retry)? C_NCREQ : C_RSP;
                    C_ATREADW:
                        if(mem_rsp[c]) begin
                            if(mem_retry)                                                                cs_q[c] <= C_NCREQ;
                            else if(mem_fail || cr_q[c].atomic_op == 2)                                  cs_q[c] <= C_RSP;
                            else if(cr_q[c].atomic_op == 3 && !memory_response_bits_i.exclusive_ok)      cs_q[c] <= C_RSP;
                            else                                                                         cs_q[c] <= C_ATEXEC;
                        end
                    C_ATEXEC: cs_q[c] <= C_ATWB;
                    C_ATWB:   if(mem_go[c])  cs_q[c] <= C_ATWBW;
                    C_ATWBW:  if(mem_rsp[c]) cs_q[c] <= (mem_retry)? C_ATWB : C_RSP;
                    // ----- probe -----
                    C_PH1: cs_q[c] <= (ph_kill[c] || ph_share[c])? C_UPRB : C_PH2;
                    C_PH2: cs_q[c] <= C_PRSP;
                    // ----- answer -----
                    C_RSP: if(rsp_go[c]) cs_q[c] <= (cat_poison_q[c])? C_POISON : C_IDLE;
                    C_PRSP:
                        if(prsp_go[c]) begin
                            // the probe took the poisoned data
                            if(cpres_q[c] && poison_source_q[c] >= 0 && cp_q[c].snoop != 0) cs_q[poison_source_q[c][4:0]] <= C_IDLE;
                            cs_q[c] <= C_IDLE;
                        end
                    default: ;
                endcase
        end
    end

    // ========== Context Request ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int c = 0; c < NC; c++) ck_q[c] <= 0;
        end
        else begin
            if(probe_go) ck_q[0] <= K_PROBE;
            if(start_r)
                case (hr.op)
                    NEO_LINE_OP_READ_SHARED: ck_q[rctx[4:0]] <= K_RS;
                    NEO_LINE_OP_READ_ONCE:   ck_q[rctx[4:0]] <= K_ONCE;
                    NEO_LINE_OP_READ_NC:     ck_q[rctx[4:0]] <= K_NCR;
                    NEO_LINE_OP_WRITE_NC:    ck_q[rctx[4:0]] <= K_NCW;
                    NEO_LINE_OP_ATOMIC_NC:   ck_q[rctx[4:0]] <= K_AT;
                    NEO_LINE_OP_READ_UNIQUE: ck_q[rctx[4:0]] <= K_RU;
                    NEO_LINE_OP_UPGRADE:     ck_q[rctx[4:0]] <= K_UP;
                    default:                 ck_q[rctx[4:0]] <= K_OTHER;
                endcase
            if(start_w)  ck_q[wctx[4:0]]  <= (hw.op == NEO_LINE_OP_WRITEBACK)? K_WB : K_EV;
            if(start_pf) ck_q[pfctx[4:0]] <= K_PF;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int c = 0; c < NC; c++) begin
                cr_q[c]   <= '0;
                cseq_q[c] <= 0;
            end
        end
        else begin
            if(start_r) begin
                cr_q[rctx[4:0]]   <= hr;
                cseq_q[rctx[4:0]] <= start_seq;
            end
            if(start_w) begin
                cr_q[wctx[4:0]]   <= hw;
                cseq_q[wctx[4:0]] <= head_seq[H_W];
            end
            if(start_pf) begin
                cr_q[pfctx[4:0]]   <= pfhead;
                cseq_q[pfctx[4:0]] <= head_seq[H_PF];
            end
        end
    end

    // only context 0 takes a probe. The others are constant, but still need a clocked write or it becomes latches
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int c = 0; c < NC; c++) cp_q[c] <= '0;
        end
        else begin
            if(probe_go) cp_q[0] <= probe_bits_i;
            for (int c = 1; c < NC; c++) cp_q[c] <= '0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int c = 0; c < NC; c++) poison_source_q[c] <= -1;
        end
        else begin
            if(probe_go) begin
                poison_source_q[0] <= -1;
                for (int pc = 1; pc < NC; pc++)
                    if(cs_q[pc] == C_POISON && cr_q[pc].pa[55:6] == probe_bits_i.pa[55:6]) poison_source_q[0] <= pc;
            end
            for (int c = 1; c < NC; c++) poison_source_q[c] <= -1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int c = 0; c < NC; c++) cset_q[c] <= 0;
        end
        else begin
            if(probe_go) cset_q[0]          <= probe_bits_i.pa[6+SW:7];
            if(start_r)  cset_q[rctx[4:0]]  <= hr.pa[6+SW:7];
            if(start_w)  cset_q[wctx[4:0]]  <= hw.pa[6+SW:7];
            if(start_pf) cset_q[pfctx[4:0]] <= pfhead.pa[6+SW:7];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int c = 0; c < NC; c++) ccnt_q[c] <= 0;
        end
        else begin
            if(probe_go) ccnt_q[0]          <= 6'(LAT_HIT / 2);
            if(start_r)  ccnt_q[rctx[4:0]]  <= (meta_start)? 6'd0 : 6'(LAT_HIT / 2);
            if(start_w)  ccnt_q[wctx[4:0]]  <= 6'(LAT_HIT / 2);
            if(start_pf) ccnt_q[pfctx[4:0]] <= 6'(LAT_HIT / 2);
            for (int c = 0; c < NC; c++) if(cs_q[c] == C_LOOK && ccnt_q[c] != 0) ccnt_q[c] <= ccnt_q[c] - 6'd1;
        end
    end

    // ========== Held Way ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cway_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(look_act[c] == L_HIT) cway_q[c] <= 3'(look_way[c]);
                else if(sel_ok[c])       cway_q[c] <= 3'(sel_way[c]);
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) chold_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(look_act[c] == L_HIT || sel_ok[c]) chold_q[c] <= 1;
                else if(crel_q[c])                    chold_q[c] <= 0;
            end
    end

    // give the way back : answer sent, or the memory failed
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) crel_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(dresp_pick == c || (rsp_go[c] && chit_q[c]))                                   crel_q[c] <= 1;
                else if(cs_q[c] == C_VWBW && mem_rsp[c] && mem_fail)                              crel_q[c] <= 1;
                else if(cs_q[c] == C_FETW && mem_rsp[c] && !mem_ok)                               crel_q[c] <= 1;
                else if(prsp_go[c] && cpres_q[c] && poison_source_q[c] < 0 && chit_q[c])          crel_q[c] <= 1;
                else if(crel_q[c])                                                                crel_q[c] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) chit_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(look_act[c] != L_NONE)                 chit_q[c] <= look_act[c] == L_HIT;
                else if(cs_q[c] == C_FETW && mem_rsp[c]) chit_q[c] <= mem_ok;
                else if(fresh[c])                         chit_q[c] <= 0;
            end
    end

    // ========== Line State ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cm_q[c] <= '0;
        else
            for (int c = 0; c < NC; c++) begin
                // ----- take a way -----
                if(look_act[c] == L_HIT) begin
                    cm_q[c] <= mrow[look_way[c][2:0]];
                    if(ck_q[c] != K_PROBE) cm_q[c].pf <= 0;
                end
                else if(sel_ok[c]) cm_q[c] <= sel_line[c];
                // ----- give to the L1 -----
                else if(serve_rd[c] && ck_q[c] == K_RS && cr_q[c].client == 4'd0) cm_q[c].shi <= 1;
                else if(serve_rd[c] && ck_q[c] == K_RS && is_d(cr_q[c].client)) begin
                    cm_q[c].shd <= 1;
                    cm_q[c].own <= grant_uc[c];
                end
                else if(serve_un[c]) begin
                    cm_q[c].shd <= 1;
                    cm_q[c].own <= 1;
                end
                // ----- L1 gives it back -----
                else if(wb_done[c]) begin
                    if(cm_q[c].own) cm_q[c].dirty <= 1;
                    cm_q[c].shd <= 0;
                    cm_q[c].own <= 0;
                end
                else if(cs_q[c] == C_HIT && ck_q[c] == K_EV && cr_q[c].client == 4'd0) cm_q[c].shi <= 0;
                else if(cs_q[c] == C_HIT && ck_q[c] == K_EV) begin
                    cm_q[c].shd <= 0;
                    cm_q[c].own <= 0;
                end
                else if(cs_q[c] == C_VPRBW && up_rsp[c]) begin
                    if(cmask_q[c][0]) cm_q[c].shi <= 0;
                    if(cmask_q[c][1]) cm_q[c].shd <= 0;
                    if(cmask_q[c][1]) cm_q[c].own <= 0;
                end
                else if(cs_q[c] == C_UPRBW && up_rsp[c]) begin
                    if(upper_response_bits_i.dirty) cm_q[c].dirty <= 1;
                    // 0 / 1 : L1D is shared or empty now. 8 (CleanShared) : a clean unique copy can stay
                    if(csnoop_q[c] == 4'd0 || csnoop_q[c] == 4'd1) cm_q[c].own <= 0;
                    else if(csnoop_q[c] == 4'd8) begin
                        if(upper_response_bits_i.shared || upper_response_bits_i.dirty) cm_q[c].own <= 0;
                    end
                    else begin
                        if(cmask_q[c][0]) cm_q[c].shi <= 0;
                        if(cmask_q[c][1]) cm_q[c].shd <= 0;
                        if(cmask_q[c][1]) cm_q[c].own <= 0;
                    end
                end
                // ----- memory -----
                else if(vic_drop[c])                                 cm_q[c].v     <= 0;
                else if(cs_q[c] == C_VWBW && mem_rsp[c] && mem_ok)   cm_q[c].v     <= 0;
                else if(cs_q[c] == C_VWBW && mem_rsp[c] && mem_fail) cm_q[c].dirty <= cvdirty_q[c];
                else if(cs_q[c] == C_MUPW && mem_rsp[c] && mem_ok)   cm_q[c].uniq  <= 1;
                else if(cs_q[c] == C_FETW && mem_rsp[c] && mem_ok) begin
                    cm_q[c].pf    <= ck_q[c] == K_PF;
                    cm_q[c].v     <= 1;
                    cm_q[c].tg    <= cr_q[c].pa[55:18];
                    cm_q[c].dirty <= memory_response_bits_i.state == 3'd3 || memory_response_bits_i.state == 3'd4;
                    cm_q[c].uniq  <= memory_response_bits_i.state == 3'd2 || memory_response_bits_i.state == 3'd4;
                    cm_q[c].shi   <= 0;
                    cm_q[c].shd   <= 0;
                    cm_q[c].own   <= 0;
                end
                // ----- external probe -----
                else if(prsp_go[c] && cpres_q[c] && poison_source_q[c] < 0 && chit_q[c]) begin
                    if(snoop_inval[c]) cm_q[c].v <= 0;
                    else if(cp_q[c].snoop != 4'd0) begin
                        cm_q[c].uniq <= 0;
                        if(cpdirty_q[c]) cm_q[c].dirty <= 0;
                    end
                end
            end
    end

    // ========== Context Data ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        logic [1:0] h;
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cdata_q[c] <= '0;
        else
            for (int c = 0; c < NC; c++) begin
                h = 2'(cr_q[c].atomic_hart);
                case (cs_q[c])
                    C_LOOK:
                        if(look_act[c] == L_PSN)                                        cdata_q[c] <= cvdata_q[poison_source_q[c][4:0]];
                        else if(look_act[c] inside {L_RETRY, L_ERR, L_RSV, L_PFHIT})    cdata_q[c] <= '0;
                    C_SELV:  if(sel_retry[c])                                           cdata_q[c] <= '0;
                    C_DWAIT: if(rd_done[c])                                             cdata_q[c] <= array_rdata[cway_q[c]];
                    C_UPRBW: if(up_rsp[c] && upper_response_bits_i.data_valid)          cdata_q[c] <= upper_response_bits_i.data;
                    C_VWBW:  if(mem_rsp[c] && mem_fail)                                 cdata_q[c] <= '0;
                    C_FETW:  if(mem_rsp[c])                                             cdata_q[c] <= (mem_ok)? memory_response_bits_i.data : '0;
                    C_HIT:   if(ck_q[c] == K_PF)                                        cdata_q[c] <= '0;
                    C_NCREQ:
                        if(sc_fail[c])                                                  cdata_q[c] <= 512'd1;
                        else if(nc_turn[c] && ck_q[c] == K_AT && cr_q[c].atomic_op == 3) cdata_q[c] <= nr_data_q[h];
                    C_NCWAIT: if(mem_rsp[c] && !mem_retry) cdata_q[c] <= (ck_q[c] == K_NCR)? memory_response_bits_i.data : 512'b0;
                    C_ATREADW:
                        if(mem_rsp[c] && !mem_retry) begin
                            if(mem_fail)                      cdata_q[c] <= '0;
                            else if(cr_q[c].atomic_op == 2)
                                cdata_q[c] <= 512'(amo_old(memory_response_bits_i.data, cr_q[c].atomic_offset, cr_q[c].atomic_size));
                            else if(cr_q[c].atomic_op != 3)                    cdata_q[c] <= memory_response_bits_i.data;
                            else if(!memory_response_bits_i.exclusive_ok)     cdata_q[c] <= 512'd1;
                        end
                    C_ATEXEC: cdata_q[c] <= (cr_q[c].atomic_op == 3)? 512'd0 : 512'(at_old[c]);
                    default: ;
                endcase
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cstate_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(serve_rd[c] || serve_un[c])                                              cstate_q[c] <= serve_state[c];
                else if(look_act[c] inside {L_RETRY, L_ERR, L_PFHIT, L_ACK})                cstate_q[c] <= 0;
                else if(sel_retry[c] || sc_fail[c] || wb_done[c])                           cstate_q[c] <= 0;
                else if(cs_q[c] == C_HIT && !is_nc(ck_q[c]) && !(ck_q[c] inside {K_RS, K_ONCE, K_RU, K_UP, K_WB}))
                    cstate_q[c] <= 0;
                else if((cs_q[c] inside {C_VWBW, C_MUPW}) && mem_rsp[c] && mem_fail)        cstate_q[c] <= 0;
                else if(cs_q[c] == C_FETW && mem_rsp[c] && !mem_ok)                         cstate_q[c] <= 0;
                else if(cs_q[c] == C_NCWAIT && mem_rsp[c] && !mem_retry)                    cstate_q[c] <= 0;
                else if(cs_q[c] == C_ATREADW && mem_rsp[c])                                 cstate_q[c] <= 0;
            end
    end

    // ----- status / error -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cstatus_q[c] <= NEO_STATUS_OK;
        else
            for (int c = 0; c < NC; c++) begin
                if(look_act[c] == L_RETRY || sel_retry[c]) cstatus_q[c] <= NEO_STATUS_RETRY;
                else if(cs_q[c] == C_ATEXEC)               cstatus_q[c] <= (at_mismatch[c])? NEO_STATUS_RETRY : NEO_STATUS_OK;
                else if(fresh[c])                          cstatus_q[c] <= NEO_STATUS_OK;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cerr_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(dresp_pick == c || rsp_go[c])                                                        cerr_q[c] <= 0;
                else if(look_act[c] == L_ERR)                                                           cerr_q[c] <= 1;
                else if((cs_q[c] inside {C_NCWAIT, C_ATWBW}) && mem_rsp[c] && !mem_retry)               cerr_q[c] <= mem_fail;
                else if((cs_q[c] inside {C_VWBW, C_MUPW, C_ATREADW}) && mem_rsp[c] && mem_fail)         cerr_q[c] <= 1;
                else if(cs_q[c] == C_FETW && mem_rsp[c] && !mem_ok)                                     cerr_q[c] <= 1;
                else if(fresh[c])                                                                       cerr_q[c] <= 0;
            end
    end

    // atomic write back failed, this context keeps the data until a probe takes it
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int c = 0; c < NC; c++) cat_poison_q[c] <= 0;
        end
        else begin
            if(start_r)                    cat_poison_q[rctx[4:0]]  <= 0;
            if(start_w && wctx != NC - 1) cat_poison_q[wctx[4:0]]  <= 0;
            if(start_pf)                   cat_poison_q[pfctx[4:0]] <= 0;
            for (int c = 0; c < NC; c++) begin
                if(cs_q[c] == C_ATWBW && mem_rsp[c] && !mem_retry) cat_poison_q[c] <= mem_fail;
                if(prsp_go[c] && cpres_q[c] && poison_source_q[c] >= 0 && cp_q[c].snoop != 0)
                    cat_poison_q[poison_source_q[c][4:0]] <= 0;
            end
        end
    end

    // ========== Victim ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cvv_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(sel_evict[c] || nc_evict[c])                    cvv_q[c] <= 1;
                else if(dresp_pick == c || rsp_go[c])              cvv_q[c] <= 0;
                else if(vic_drop[c])                               cvv_q[c] <= 0;
                else if(cs_q[c] == C_VWBW && mem_rsp[c] && mem_ok) cvv_q[c] <= 0;
                else if(fresh[c] || (probe_go && c == 0))          cvv_q[c] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cvpa_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(sel_evict[c])     cvpa_q[c] <= {sel_line[c].tg, cset_q[c], cr_q[c].pa[6], 6'b0};
                else if(nc_evict[c]) cvpa_q[c] <= {cr_q[c].pa[55:6], 6'b0};
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cvdirty_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(sel_evict[c])                                                              cvdirty_q[c] <= sel_line[c].dirty;
                else if(nc_evict[c])                                                          cvdirty_q[c] <= cm_q[c].dirty;
                else if(cs_q[c] == C_VPRBW && up_rsp[c] && upper_response_bits_i.dirty)       cvdirty_q[c] <= 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cvdata_q[c] <= '0;
        else
            for (int c = 0; c < NC; c++) begin
                if(cs_q[c] == C_VWAIT && rd_done[c])                                         cvdata_q[c] <= array_rdata[cway_q[c]];
                else if(cs_q[c] == C_VPRBW && up_rsp[c] && upper_response_bits_i.data_valid) cvdata_q[c] <= upper_response_bits_i.data;
                else if(cs_q[c] == C_ATEXEC)                                                 cvdata_q[c] <= at_value[c];
            end
    end

    // ========== Upper Probe Plan ==========
    // snoop : 9 = need the data, 13 = only kill, 1 = make it shared, 8 = clean
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cmask_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(sel_evict[c])                      cmask_q[c] <= {sel_line[c].shd, sel_line[c].shi};
                else if(nc_evict[c] || ph_kill[c])    cmask_q[c] <= {cm_q[c].shd, cm_q[c].shi};
                else if(need_down[c] || ph_share[c]) cmask_q[c] <= 2'b10;
                else if(need_kill[c])                 cmask_q[c] <= 2'b01;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) csnoop_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(sel_evict[c] && (sel_line[c].shi || sel_line[c].shd)) csnoop_q[c] <= (sel_line[c].own)? 4'd9 : 4'd13;
                else if(nc_evict[c] || ph_kill[c])                       csnoop_q[c] <= (cm_q[c].own)? 4'd9 : 4'd13;
                else if(need_down[c])                                    csnoop_q[c] <= 4'd1;
                else if(need_kill[c])                                    csnoop_q[c] <= 4'd13;
                else if(ph_share[c])                                     csnoop_q[c] <= (cp_q[c].snoop == 4'd8)? 4'd8 : 4'd1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cret_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(sel_evict[c] && (sel_line[c].shi || sel_line[c].shd)) cret_q[c] <= C_VWB;
                else if(need_down[c] || need_kill[c])                    cret_q[c] <= C_HIT;
                else if(ph_kill[c] || ph_share[c])                       cret_q[c] <= C_PH2;
            end
    end

    // ========== External Probe Result ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) cpres_q[c] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if((look_act[c] inside {L_RSV, L_PSN}) || cs_q[c] == C_PH2) cpres_q[c] <= 1;
                else if(look_act[c] == L_PRMISS || prsp_go[c])              cpres_q[c] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < NC; c++) begin
                cpdirty_q[c]  <= 0;
                cpshared_q[c] <= 0;
                cpdv_q[c]     <= 0;
            end
        else
            for (int c = 0; c < NC; c++) begin
                if(cs_q[c] == C_PH2) begin
                    cpdirty_q[c]  <= cm_q[c].dirty;
                    cpshared_q[c] <= !snoop_inval[c];
                    cpdv_q[c]     <= cp_q[c].snoop != 4'd13 && (cm_q[c].dirty || cp_q[c].snoop <= 4'd3 || cp_q[c].snoop == 4'd7);
                end
                else if(look_act[c] inside {L_RSV, L_PSN, L_PRMISS}) begin
                    cpdirty_q[c]  <= look_act[c] == L_PSN;
                    cpshared_q[c] <= look_act[c] != L_PRMISS && !snoop_inval[c];
                    cpdv_q[c]     <= look_act[c] == L_PSN && cp_q[c].snoop != 13;
                end
            end
    end

    // ========== NC Reservation ==========
    // LR keeps a copy of the line, SC works on it. Any write or invalidating probe clears it
    always_ff @(posedge clk_i or negedge rst_ni) begin
        logic [1:0] h;
        logic       lr_sc;
        logic       kill;
        if(!rst_ni) begin
            for (int n = 0; n < NEO_HARTS; n++) nr_valid_q[n] <= 0;
        end
        else begin
            for (int n = 0; n < NEO_HARTS; n++)
                if(probe_inval && nr_pa_q[n][55:6] == probe_bits_i.pa[55:6]) nr_valid_q[n] <= 0;
            for (int c = 0; c < NC; c++) begin
                h     = 2'(cr_q[c].atomic_hart);
                lr_sc = ck_q[c] == K_AT && (cr_q[c].atomic_op == 2 || cr_q[c].atomic_op == 3);
                kill  = serve_un[c] || cs_q[c] == C_ATEXEC || (nc_turn[c] && (ck_q[c] inside {K_NCW, K_AT}) && !lr_sc);
                for (int n = 0; n < NEO_HARTS; n++) if(kill && nr_pa_q[n][55:6] == cr_q[c].pa[55:6]) nr_valid_q[n] <= 0;
                if(nc_turn[c] && lr_sc) nr_valid_q[h] <= 0;
                if(cs_q[c] == C_ATREADW && mem_rsp[c] && mem_ok && cr_q[c].atomic_op == 2)
                    nr_valid_q[h] <= memory_response_bits_i.exclusive_ok &&
                        !(probe_inval && probe_bits_i.pa[55:6] == cr_q[c].pa[55:6]);
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        logic [1:0] h;
        if(!rst_ni)
            for (int n = 0; n < NEO_HARTS; n++) begin
                nr_pa_q[n]   <= 0;
                nr_size_q[n] <= 0;
                nr_data_q[n] <= '0;
            end
        else
            for (int c = 0; c < NC; c++) begin
                h = 2'(cr_q[c].atomic_hart);
                if(cs_q[c] == C_ATREADW && mem_rsp[c] && mem_ok && cr_q[c].atomic_op == 2) begin
                    nr_pa_q[h]   <= {cr_q[c].pa[55:6], cr_q[c].atomic_offset};
                    nr_size_q[h] <= cr_q[c].atomic_size;
                    nr_data_q[h] <= memory_response_bits_i.data;
                end
            end
    end

    // ========== Output Pick ==========
    // prefetch waits when a demand wants the memory
    always_comb begin
        logic demand_memory;
        demand_memory = 0;
        for (int c = 0; c < NC; c++) begin
            output_want[0][c] = init_done_o && (!rv_q || response_ready_i) && cs_q[c] == C_RSP;
            output_want[1][c] = init_done_o && (!mv_q || memory_ready_i) && (cs_q[c] inside {C_VWB, C_NCREQ, C_ATWB, C_FET, C_MUP});
            output_want[2][c] = init_done_o && (!uv_q || upper_probe_ready_i) && (cs_q[c] inside {C_VPRB, C_UPRB});
            output_want[3][c] = init_done_o && (!pv_q || probe_response_ready_i) && cs_q[c] == C_PRSP;
            if(output_want[1][c] && ck_q[c] != K_PF) demand_memory = 1;
        end
        for (int c = 0; c < NC; c++) if(demand_memory && ck_q[c] == K_PF) output_want[1][c] = 0;
    end

    for (genvar k = 0; k < 4; k++) begin : g_output_pick
        neo_cache_rr_select #(
            .N (NC)
        ) u_select (
            .request_i (output_want[k]),
            .cursor_i  (output_rr_q[k]),
            .grant_o   (output_grant[k]),
            .index_o   (output_pick[k])
        );
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 4; k++) output_rr_q[k] <= 0;
        else
            for (int c = 0; c < NC; c++) begin
                if(rsp_go[c])    output_rr_q[0] <= after(c);
                if(mem_go[c])    output_rr_q[1] <= after(c);
                if(uprobe_go[c]) output_rr_q[2] <= after(c);
                if(prsp_go[c])   output_rr_q[3] <= after(c);
            end
    end

    // ========== Response Output ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rv_q <= 0;
        else begin
            if(response_ready_i) rv_q <= 0;
            for (int c = 0; c < NC; c++) if(rsp_go[c] || dresp_pick == c) rv_q <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            rq_q           <= '0;
            response_seq_q <= 0;
        end
        else
            for (int c = 0; c < NC; c++)
                if(rsp_go[c] || dresp_pick == c) begin
                    rq_q           <= '0;
                    rq_q.tag       <= cr_q[c].tag;
                    rq_q.client    <= cr_q[c].client;
                    rq_q.state     <= (rsp_go[c])? cstate_q[c] : serve_state[c];
                    rq_q.data      <= (rsp_go[c])? cdata_q[c] : array_rdata[cway_q[c]];
                    rq_q.status    <= (cerr_q[c])? NEO_STATUS_FAULT : cstatus_q[c];
                    response_seq_q <= cseq_q[c];
                end
    end

    assign response_valid_o = rv_q;
    assign response_bits_o  = (rv_q)? rq_q : '0;

    // ========== Memory Output ==========
    // tag = context number
    always_comb begin
        for (int c = 0; c < NC; c++) begin
            mem_req[c]     = '0;
            mem_req[c].pa  = {cr_q[c].pa[55:6], 6'b0};
            case (cs_q[c])
                C_VWB: begin
                    mem_req[c].pa = cvpa_q[c];
                    mem_req[c].op = (cvdirty_q[c])? NEO_LINE_OP_WRITEBACK : NEO_LINE_OP_EVICT;
                    if(cvdirty_q[c]) mem_req[c].data        = cvdata_q[c];
                    if(cvdirty_q[c]) mem_req[c].byte_enable = '1;
                end
                C_ATWB: begin
                    mem_req[c].pa          = cr_q[c].pa;
                    mem_req[c].attributes  = 2;
                    mem_req[c].op          = NEO_LINE_OP_WRITEBACK;
                    mem_req[c].data        = cvdata_q[c];
                    mem_req[c].byte_enable = '1;
                end
                C_FET: begin
                    if(ck_q[c] inside {K_RU, K_UP}) mem_req[c].op = NEO_LINE_OP_READ_UNIQUE;
                    else if(ck_q[c] == K_ONCE)      mem_req[c].op = NEO_LINE_OP_READ_ONCE;
                    else                            mem_req[c].op = NEO_LINE_OP_READ_SHARED;
                end
                C_MUP: mem_req[c].op = NEO_LINE_OP_UPGRADE;
                default: begin // C_NCREQ
                    mem_req[c]            = cr_q[c];
                    mem_req[c].client     = 0;
                    mem_req[c].pa         = {cr_q[c].pa[55:6], 6'b0};
                    mem_req[c].attributes = 2;
                    if(ck_q[c] == K_NCW)      mem_req[c].op = NEO_LINE_OP_WRITE_NC;
                    else if(ck_q[c] != K_AT) mem_req[c].op = NEO_LINE_OP_READ_NC;
                    else
                        case (cr_q[c].atomic_op)
                            2: begin // LR
                                mem_req[c].op        = NEO_LINE_OP_READ_SHARED;
                                mem_req[c].exclusive = 1;
                            end
                            3: begin // SC
                                mem_req[c].op        = NEO_LINE_OP_UPGRADE;
                                mem_req[c].exclusive = 2;
                            end
                            29: mem_req[c].op = NEO_LINE_OP_INVALIDATE;
                            30: begin // zero the line
                                mem_req[c].op          = NEO_LINE_OP_WRITE_NC;
                                mem_req[c].data        = '0;
                                mem_req[c].byte_enable = '1;
                            end
                            default: mem_req[c].op = NEO_LINE_OP_READ_UNIQUE;
                        endcase
                end
            endcase
            mem_req[c].tag = 16'(c);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) mv_q <= 0;
        else begin
            if(memory_ready_i) mv_q <= 0;
            for (int c = 0; c < NC; c++) if(mem_go[c]) mv_q <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) mq_q <= '0;
        else
            for (int c = 0; c < NC; c++) if(mem_go[c]) mq_q <= mem_req[c];
    end

    assign memory_valid_o          = mv_q;
    assign memory_bits_o           = (mv_q)? mq_q : '0;
    assign memory_response_ready_o = init_done_o && (!mem_array || mem_grant);

    // ========== Upper Probe Output ==========
    // tag = {target L1, context number}
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) uv_q <= 0;
        else begin
            if(upper_probe_ready_i) uv_q <= 0;
            for (int c = 0; c < NC; c++) if(uprobe_go[c]) uv_q <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) uq_q <= '0;
        else
            for (int c = 0; c < NC; c++)
                if(uprobe_go[c]) begin
                    uq_q           <= '0;
                    uq_q.tag       <= {cmask_q[c][1], cmask_q[c][0], 14'(c)};
                    uq_q.pa        <= (cs_q[c] == C_VPRB)? cvpa_q[c] : {kpa[c][55:6], 6'b0};
                    uq_q.snoop     <= csnoop_q[c];
                    uq_q.l1d_owned <= cm_q[c].own;
                end
    end

    assign upper_probe_valid_o    = uv_q;
    assign upper_probe_bits_o     = (uv_q)? uq_q : '0;
    assign upper_response_ready_o = init_done_o && (!upper_array || upper_grant);

    // ========== Probe Answer ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) pv_q <= 0;
        else begin
            if(probe_response_ready_i) pv_q <= 0;
            for (int c = 0; c < NC; c++) if(prsp_go[c]) pv_q <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) pq_q <= '0;
        else
            for (int c = 0; c < NC; c++)
                if(prsp_go[c]) begin
                    pq_q            <= '0;
                    pq_q.tag        <= cp_q[c].tag;
                    pq_q.present    <= cpres_q[c];
                    pq_q.dirty      <= cpdirty_q[c] && cp_q[c].snoop != 4'd0 && cp_q[c].snoop != 4'd13;
                    pq_q.shared     <= cpshared_q[c];
                    pq_q.data_valid <= cpdv_q[c];
                    pq_q.data       <= cdata_q[c];
                    pq_q.status     <= NEO_STATUS_OK;
                end
    end

    assign probe_response_valid_o = pv_q;
    assign probe_response_bits_o  = (pv_q)? pq_q : '0;

    // ========== Order ==========
    // done when every older request is finished
    always_comb begin
        order_busy = 0;
        if(rqn_q != 0 && seq_younger(order_cut_q, head_seq[H_R]))   order_busy = 1;
        if(sqn_q != 0 && seq_younger(order_cut_q, head_seq[H_S]))   order_busy = 1;
        if(wqn_q != 0 && seq_younger(order_cut_q, head_seq[H_W]))   order_busy = 1;
        if(pfn_q != 0 && seq_younger(order_cut_q, head_seq[H_PF])) order_busy = 1;
        if(rv_q && seq_younger(order_cut_q, response_seq_q))        order_busy = 1;
        for (int c = 1; c < NC; c++)
            if(!(cs_q[c] inside {C_IDLE, C_POISON}) && seq_younger(order_cut_q, cseq_q[c])) order_busy = 1;
    end

    assign order_ready_o = init_done_o && !order_pending_q && !ov_q;
    assign order_done    = order_pending_q && !order_busy && !ov_q;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                             order_pending_q <= 0;
        else if(order_done)                     order_pending_q <= 0;
        else if(order_valid_i && order_ready_o) order_pending_q <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            order_cut_q <= 0;
            order_q     <= '0;
        end
        else if(order_valid_i && order_ready_o) begin
            order_cut_q <= ingress_seq_q;
            order_q     <= order_bits_i;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)              ov_q <= 0;
        else if(order_done)      ov_q <= 1;
        else if(ordered_ready_i) ov_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) oq_q <= '0;
        else if(order_done) begin
            oq_q        <= '0;
            oq_q.tag    <= order_q.tag;
            oq_q.status <= NEO_STATUS_OK;
        end
    end

    assign ordered_valid_o = ov_q;
    assign ordered_bits_o  = (ov_q)? oq_q : '0;

    // ========== Machine Error ==========
    // write back failed
    always_comb begin
        machine_error_valid_o = 0;
        machine_error_bits_o  = '0;
        for (int c = 0; c < NC; c++)
            if((cs_q[c] inside {C_VWBW, C_ATWBW}) && mem_rsp[c] && mem_fail) begin
                machine_error_valid_o       = 1;
                machine_error_bits_o.valid  = 1;
                machine_error_bits_o.source = 3;
                machine_error_bits_o.pa     = (cs_q[c] == C_ATWBW)? cr_q[c].pa : cvpa_q[c];
                machine_error_bits_o.status = memory_response_bits_i.status;
            end
    end

    // ========== Quiesce ==========
    always_comb begin
        busy = rv_q || mv_q || uv_q || pv_q || ov_q || order_pending_q || rqn_q != 0 || sqn_q != 0 || wqn_q != 0 || pfn_q != 0;
        for (int c = 0; c < NC; c++) if(!(cs_q[c] inside {C_IDLE, C_POISON})) busy = 1;
    end

    assign ctrl_quiescent_o = (busy)? '0 : ctrl_quiesce_req_i;

`ifndef SYNTHESIS
    function automatic logic [511:0] peek_line(input int set_, way_);
        logic [511:0] value_;
        value_ = 'x;
        case (way_)
            0:
            value_ = {
                g_data_way[0].g_data_bank[3].u_array.memory[set_],
                g_data_way[0].g_data_bank[2].u_array.memory[set_],
                g_data_way[0].g_data_bank[1].u_array.memory[set_],
                g_data_way[0].g_data_bank[0].u_array.memory[set_]
            };
            1:
            value_ = {
                g_data_way[1].g_data_bank[3].u_array.memory[set_],
                g_data_way[1].g_data_bank[2].u_array.memory[set_],
                g_data_way[1].g_data_bank[1].u_array.memory[set_],
                g_data_way[1].g_data_bank[0].u_array.memory[set_]
            };
            2:
            value_ = {
                g_data_way[2].g_data_bank[3].u_array.memory[set_],
                g_data_way[2].g_data_bank[2].u_array.memory[set_],
                g_data_way[2].g_data_bank[1].u_array.memory[set_],
                g_data_way[2].g_data_bank[0].u_array.memory[set_]
            };
            3:
            value_ = {
                g_data_way[3].g_data_bank[3].u_array.memory[set_],
                g_data_way[3].g_data_bank[2].u_array.memory[set_],
                g_data_way[3].g_data_bank[1].u_array.memory[set_],
                g_data_way[3].g_data_bank[0].u_array.memory[set_]
            };
            4:
            value_ = {
                g_data_way[4].g_data_bank[3].u_array.memory[set_],
                g_data_way[4].g_data_bank[2].u_array.memory[set_],
                g_data_way[4].g_data_bank[1].u_array.memory[set_],
                g_data_way[4].g_data_bank[0].u_array.memory[set_]
            };
            5:
            value_ = {
                g_data_way[5].g_data_bank[3].u_array.memory[set_],
                g_data_way[5].g_data_bank[2].u_array.memory[set_],
                g_data_way[5].g_data_bank[1].u_array.memory[set_],
                g_data_way[5].g_data_bank[0].u_array.memory[set_]
            };
            6:
            value_ = {
                g_data_way[6].g_data_bank[3].u_array.memory[set_],
                g_data_way[6].g_data_bank[2].u_array.memory[set_],
                g_data_way[6].g_data_bank[1].u_array.memory[set_],
                g_data_way[6].g_data_bank[0].u_array.memory[set_]
            };
            7:
            value_ = {
                g_data_way[7].g_data_bank[3].u_array.memory[set_],
                g_data_way[7].g_data_bank[2].u_array.memory[set_],
                g_data_way[7].g_data_bank[1].u_array.memory[set_],
                g_data_way[7].g_data_bank[0].u_array.memory[set_]
            };
        endcase
        return value_;
    endfunction
`endif
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_l2_slice_checks.svh"
`endif
`endif

endmodule
