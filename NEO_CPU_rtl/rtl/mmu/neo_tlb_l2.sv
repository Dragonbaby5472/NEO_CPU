// =====================================================================
// File        : neo_tlb_l2.sv
// Author      : Neo Tsai
// Description : Shared second-level TLB: 4 banks x 64 sets x 4 ways of 4 KB
//               translations (bank = VPN[1:0]) plus a 32-entry fully associative array
//               for larger pages (superpages, 64 KB NAPOT), and a miss-merging front
//               for the page-table walker.
//               * Lookup: a request lane is served in the cycle it is accepted; each
//               bank serves one lane per cycle (rotating priority). A hit fills that
//               lane's response register. A lookup that does not pass (miss or
//               permission) becomes a waiter; at most one waiter is allocated per
//               cycle.
//               * Miss merging: waiters share one walk when {hart, VA page, access,
//               ctx_version} match and the walk has not answered yet. The walk answer
//               is turned into one response per waiter (own tag, own page offset). If
//               the answer is only valid for the exact access that was walked
//               (pmp_page_uniform = 0, or an access fault), the other waiters get
//               RETRY and walk again.
//               * Install: only clean uniform answers whose context is still current
//               and that no SFENCE overtook.
//               * Invalidate: drops matching entries of the hart and marks its running
//               walks stale (waiters then get STALE).
//               * Flush is ignored: every accepted request is answered (the L1 TLB
//               discards answers it no longer wants).
//               * PF: L1D prefetch lookups (pf_*), no walk, lowest priority. A 2-entry
//               queue (pf_ready_o is registered: room for one more after this cycle)
//               feeds lane PF_LANE's lookup in a cycle that lane has no request and no
//               valid lane wants the request's bank (so a demand lookup, its bank, its
//               payload RAM read and its response timing never change). The query is a
//               plain read of the hart's live context (privilege, MPRV, SUM/MXR, ASID,
//               ctx_version). A hit on a page whose PMA class is 0 (plain cacheable)
//               answers two cycles later on pf_rsp_* (the 4 KiB payload is read from
//               the bank RAM the lookup borrowed); a miss, a permission failure or any
//               other PMA class is dropped: no waiter, no walk, no fault. A flush or
//               an invalidation of the hart drops its queued lookups and answers in
//               flight.
// Interface   : 6 request / response lanes from the L1 TLBs, 4 walk lanes to the PTW,
//               invalidate port, L1D prefetch lookup.
// Note        : Flush is ignored; the L1 TLB discards answers it no longer
//               wants.
//               a4_q keeps ppn / pma at 0; they live in the a4 payload RAM
//               (g_a4_pay).
// =====================================================================
module neo_tlb_l2 #(
    parameter int NWT     = 32,
    parameter int NWE     = 8,
    parameter int NSP     = 32,
    parameter int PF_LANE = 1
) (
    // ========== Clock / Reset ==========
    input  logic                                                clk_i,
    input  logic                                                rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_quiescent_o,
    output logic                                                init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t                  ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_flush_ack_o,

    // ========== Request / Response ==========
    input  logic                                                request_valid_i[0:5],
    input  neo_contract_types_pkg::neo_tlb_req_t                request_bits_i[0:5],
    output logic                                                request_ready_o[0:5],
    output logic                                                response_valid_o[0:5],
    output neo_contract_types_pkg::neo_tlb_rsp_t                response_bits_o[0:5],
    input  logic                                                response_ready_i[0:5],

    // ========== Walk (PTW) ==========
    output logic                                                walk_valid_o[0:3],
    output neo_contract_types_pkg::neo_tlb_req_t                walk_bits_o[0:3],
    input  logic                                                walk_ready_i[0:3],
    input  logic                                                walked_valid_i[0:3],
    input  neo_contract_types_pkg::neo_tlb_rsp_t                walked_bits_i[0:3],
    output logic                                                walked_ready_o[0:3],

    // ========== Invalidate ==========
    input  logic                                                invalidate_valid_i,
    input  neo_contract_types_pkg::neo_translation_invalidate_t invalidate_bits_i,
    output logic                                                invalidate_ready_o,
    output logic                                                invalidated_valid_o,
    output neo_contract_types_pkg::neo_order_rsp_t              invalidated_bits_o,
    input  logic                                                invalidated_ready_i,

    // ========== Context ==========
    input  neo_contract_types_pkg::neo_context_t                context_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== L1D Prefetch ==========
    input  logic                                                pf_valid_i,
    input  logic [1:0]                                          pf_hart_i,
    input  logic [63:0]                                         pf_va_i,
    input  logic [15:0]                                         pf_tag_i,
    output logic                                                pf_ready_o,
    output logic                                                pf_rsp_valid_o,
    output logic [1:0]                                          pf_rsp_hart_o,
    output logic [15:0]                                         pf_rsp_tag_o,
    output logic [63:0]                                         pf_rsp_va_o,
    output neo_contract_types_pkg::neo_tlb_rsp_t                pf_rsp_bits_o
);
    localparam int WAITER_IDX_W = (NWT > 1)? $clog2(NWT) : 1;
    localparam int WALK_IDX_W   = (NWE > 1)? $clog2(NWE) : 1;

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_mmu_pkg::*;

    localparam logic [1:0] T_FREE = 0, T_WAIT = 1, T_DONE = 2;

    typedef struct packed {
        logic        v;
        logic        bare;
        logic        m;
        logic        zero_ok;
        logic [1:0]  hart;
        logic [15:0] asid;
        logic [43:0] vpn;
        logic [43:0] ppn;
        logic [5:0]  shift;
        logic [7:0]  perm;
        logic [7:0]  pma;
        logic [3:0]  pperm;
        logic        virt;      // H extension : V=1 entry
        logic        s1b;       // VS-stage Bare
        logic        gb;        // G-stage Bare
        logic [13:0] vmid;
        logic [7:0]  perm2;     // G-stage permission
    } ent_t;

    typedef struct packed {
        logic [43:0] ppn;
        logic [7:0]  pma;
    } a4_pay_t;

    // ========== Entries ==========
    // a4 = 4K pages, bank / set / way. ppn / pma are in a RAM (one bank 256 x 52), here they stay 0
    ent_t               a4_q[0:3][0:63][0:3];
    ent_t               sp_q[0:NSP-1];              // big pages
    int                 rr4_q;                      // replace pointer
    int                 rrs_q;
    logic               a4_re[0:3];
    logic [7:0]         a4_raddr[0:3];              // set, way
    a4_pay_t            a4_rdata[0:3];
    logic               tw_v_q[0:3];                // RAM write, one cycle after the key
    logic [7:0]         tw_addr_q[0:3];
    a4_pay_t            tw_data_q[0:3];
    // ========== Waiters ==========
    logic [1:0]         ts_q[0:NWT-1];              // T_FREE / WAIT / DONE
    logic [2:0]         tl_q[0:NWT-1];              // lane
    neo_tlb_req_t       tr_q[0:NWT-1];
    logic [$clog2(NWE)-1:0] te_q[0:NWT-1];          //等哪個walk
    neo_tlb_rsp_t       tp_q[0:NWT-1];
    int                 free_t;
    logic               wload[0:5];                 // waiter answer -> lane register
    int                 wload_i[0:5];
    neo_tlb_rsp_t       wload_rsp[0:5];
    // ========== Walk Entries ==========
    logic               ev_q[0:NWE-1];              // valid
    logic               es_q[0:NWE-1];              // sent
    logic               ed_q[0:NWE-1];              // done
    logic               ex_q[0:NWE-1];              // stale
    neo_tlb_req_t       er_q[0:NWE-1];
    int                 free_e;
    int                 ans_e;                      // entry answered now, can not merge
    logic               entry_end[0:NWE-1];         // done and nobody waits
    int                 walk_pick[0:3];
    logic               wv_q[0:3];
    neo_tlb_req_t       wb_q[0:3];
    // ========== Lookup (rotated, 0 = first priority) ==========
    int                 rr_q;
    logic [2:0]         look_lane[0:5];
    neo_tlb_req_t       look_q[0:5];
    neo_context_t       look_cx[0:5];
    logic               look_pf[0:5];               // prefetch uses this lane
    logic [1:0]         look_bk[0:5];
    logic               look_hit[0:5];
    logic               look_a4[0:5];               // hit in a 4K way
    logic [1:0]         look_way[0:5];
    neo_tlb_rsp_t       look_rsp[0:5];
    int                 look_merge[0:5];            // walk entry of the same page, -1 = none
    // ========== Request Lanes ==========
    logic               lane_acc[0:5];
    logic               lane_hit[0:5];
    logic               lane_stale[0:5];
    logic               lane_miss[0:5];
    neo_tlb_rsp_t       lane_rsp[0:5];
    int                 lane_merge[0:5];
    logic               lane_a4[0:5];
    logic [1:0]         lane_bk[0:5];
    logic               take_stale[0:5];
    logic               take_hit[0:5];
    logic               take_miss[0:5];
    // ========== Response Registers ==========
    logic               rv_q[0:5];
    neo_tlb_rsp_t       rq_q[0:5];
    logic               rq_fix_q[0:5];              // ppn / pma still come from the RAM
    logic [1:0]         rq_bk_q[0:5];
    logic [43:0]        rq_m_q[0:5];
    // ========== Walk Answer ==========
    // one lane per cycle, plan of every lane
    logic               wk_take[0:3];
    logic [WALK_IDX_W-1:0] wk_e[0:3];
    neo_tlb_req_t       wk_req[0:3];
    neo_context_t       wk_ctx[0:3];
    logic               wk_stale[0:3];
    ent_t               ins_ent[0:3];
    logic               ins_4k[0:3];
    logic               ins_sp[0:3];
    int                 way_4k[0:3];                // -1 = no match and no free way
    int                 way_sp[0:3];
    // ========== Invalidate ==========
    logic               inv_go;
    logic               iv_q;
    neo_order_rsp_t     iq_q;
    logic               busy;
    // ========== Prefetch ==========
    // queue (2) -> pf1 lookup result, RAM read -> pf2 answer
    logic               pfq_v_q[0:1];
    logic [1:0]         pfq_h_q[0:1];
    logic [63:0]        pfq_va_q[0:1];
    logic [15:0]        pfq_t_q[0:1];
    logic               pfq_v_d[0:2];
    logic [1:0]         pfq_h_d[0:2];
    logic [63:0]        pfq_va_d[0:2];
    logic [15:0]        pfq_t_d[0:2];
    int                 pfq_n;
    logic               pf_ready_q;
    neo_tlb_req_t       pf_req;
    logic               pf_go;
    logic               pf_hit;
    logic               pf_a4;
    logic [1:0]         pf_bk;
    neo_tlb_rsp_t       pf_r;
    logic               pf1_v_q;
    logic               pf1_fix_q;
    logic [1:0]         pf1_bk_q;
    logic [43:0]        pf1_m_q;
    neo_tlb_rsp_t       pf1_r_q;
    logic [1:0]         pf1_h_q;
    logic [15:0]        pf1_t_q;
    logic [63:0]        pf1_va_q;
    logic               pf2_v_q;
    neo_tlb_rsp_t       pf2_r_q;
    logic [1:0]         pf2_h_q;
    logic [15:0]        pf2_t_q;
    logic [63:0]        pf2_va_q;

    // ========== Helpers ==========
    // page offset bits above 4K
    function automatic logic [43:0] mask_of(input logic [5:0] sh);
        return (44'd1 << (sh - 6'd12)) - 44'd1;
    endfunction

    // key + permission check of one entry against a request
    function automatic logic ent_hit(input ent_t e, input neo_tlb_req_t q, input neo_context_t cx,
                                     input logic [1:0] ep, input logic bare, input logic evq);
        logic [43:0] m;
        logic [43:0] vpn;
        logic        asid_ok;
        logic        kmatch;
        logic        vaok;
        logic        pok;
        m   = mask_of(e.shift);
        vpn = q.va[55:12];
        if(!e.v || e.hart != q.hart || e.bare != bare || e.m != (ep == 2'd3) || e.virt != evq ||
           e.s1b != (evq && s1_bare(cx, 1'b1, ep)) || e.gb != (evq && g_bare(cx)))
            return 0;
        asid_ok = bare || (evq ? (e.s1b || e.perm[4] || e.asid == s1_asid(cx, 1'b1)) :
            (e.perm[4] || e.asid == s1_asid(cx, 1'b0)));
        kmatch  = ((vpn & ~m) == (e.vpn & ~m)) && asid_ok && (!evq || e.vmid == g_vmid(cx));
        vaok    = (bare)? (q.va[63:56] == 8'b0) : va_ok(cx, evq, ep, q.va);
        pok     = (bare)? 1'b1 : tlb_perm_ok(cx, evq, ep, q.hx, q.access, e.s1b, e.gb, e.perm, e.perm2, q.cbo);
        return kmatch && vaok && pok && pmp_class_ok(e.pperm, q.access, q.cbo) && (!q.cbo_zero || e.zero_ok);
    endfunction

    function automatic neo_tlb_rsp_t hit_rsp(input ent_t e, input neo_tlb_req_t q, input neo_context_t cx);
        neo_tlb_rsp_t r;
        logic [43:0]  m;
        m                  = mask_of(e.shift);
        r                  = '0;
        r.tag              = q.tag;
        r.pa               = {(e.ppn & ~m) | (q.va[55:12] & m), q.va[11:0]};
        r.pma              = e.pma;
        r.zero_ok          = e.zero_ok;
        r.status           = NEO_STATUS_OK;
        r.ctx_version      = cx.ctx_version;
        r.page_shift       = e.shift;
        r.perm             = e.perm;
        r.s2_perm          = e.perm2;
        r.virt             = e.virt;
        r.vmid             = e.vmid;
        r.pmp_page_uniform = 1;
        r.pmp_perm         = e.pperm;
        r.asid             = e.asid;
        return r;
    endfunction

    // same page of the same address space (no asid check for global)
    function automatic logic same_key(input ent_t a, input ent_t b);
        return a.v && a.hart == b.hart && a.bare == b.bare && a.m == b.m && a.shift == b.shift && a.vpn == b.vpn &&
            a.asid == b.asid && a.virt == b.virt && a.vmid == b.vmid && a.s1b == b.s1b;
    endfunction

    function automatic logic same_key_4k(input ent_t a, input ent_t b);
        return a.v && a.hart == b.hart && a.bare == b.bare && a.m == b.m && a.vpn == b.vpn &&
            a.asid == b.asid && a.virt == b.virt && a.vmid == b.vmid && a.s1b == b.s1b;
    endfunction

    // kind 0 SFENCE.VMA     : V=0 entries
    // kind 1 HFENCE.VVMA    : VS-stage entries of the vmid (also SFENCE.VMA with V=1)
    // kind 2 HFENCE.GVMA    : all entries of the vmid, any address
    function automatic logic inval_hit(input ent_t e, input neo_translation_invalidate_t v);
        logic [43:0] m;
        logic        vm;
        logic        am;
        m  = mask_of(e.shift);
        vm = v.all_va || ((v.va[55:12] & ~m) == (e.vpn & ~m));
        am = v.all_asid || (!e.perm[4] && e.asid == v.asid);
        if(!e.v || e.hart != v.hart) return 1'b0;
        if(!e.virt)                  return v.kind == 2'd0 && (e.bare || (vm && am));
        if(v.kind == 2'd0)           return 1'b0;
        return (v.all_vmid || e.vmid == v.vmid) && (v.kind == 2'd2 || e.bare || e.s1b || (vm && am));
    endfunction

    // walk answer -> new entry
    function automatic ent_t new_entry(input neo_tlb_req_t er, input neo_tlb_rsp_t r, input neo_context_t c);
        ent_t        n;
        logic [1:0]  ep;
        logic        ev;
        logic [43:0] m;
        ep        = eff_priv_h(c, er.access, er.hv);
        ev        = eff_virt(c, er.access, er.hv);
        m         = mask_of(r.page_shift);
        n         = '0;
        n.v       = 1;
        n.bare    = is_bare_h(c, er.access, er.hv);
        n.m       = ep == 2'd3;
        n.hart    = er.hart;
        n.virt    = ev;
        n.s1b     = ev && s1_bare(c, 1'b1, ep);
        n.gb      = ev && g_bare(c);
        n.vmid    = (ev)? g_vmid(c) : 14'b0;
        n.asid    = (n.bare || n.s1b)? 16'b0 : s1_asid(c, ev);
        n.vpn     = er.va[55:12] & ~m;
        n.ppn     = r.pa[55:12] & ~m;
        n.shift   = r.page_shift;
        n.perm    = r.perm;
        n.perm2   = r.s2_perm;
        n.pma     = r.pma;
        n.zero_ok = r.zero_ok;
        n.pperm   = r.pmp_perm;
        return n;
    endfunction

    // walk answer -> answer of one waiter. If the answer is only for the exact access, others RETRY
    function automatic neo_tlb_rsp_t waiter_rsp(input neo_tlb_req_t w, input neo_tlb_req_t er, input neo_tlb_rsp_t r,
                                                input neo_context_t c, input logic stale);
        neo_tlb_rsp_t x;
        logic         same;
        logic         page_fault;
        logic [63:0]  msk;
        same          = w.va == er.va && w.size == er.size;
        page_fault    = r.fault.cause == 64'd12 || r.fault.cause == 64'd13 || r.fault.cause == 64'd15;
        msk           = (64'd1 << r.page_shift) - 64'd1;
        x             = '0;
        x.tag         = w.tag;
        x.ctx_version = c.ctx_version;
        if(stale) x.status = NEO_STATUS_STALE;
        else if(r.status == NEO_STATUS_OK && (r.pmp_page_uniform || same)) begin
            x             = r;
            x.tag         = w.tag;
            x.ctx_version = c.ctx_version;
            x.pa          = (same)? r.pa : ((r.pa & ~msk[55:0]) | (w.va[55:0] & msk[55:0]));
        end
        else if(r.status == NEO_STATUS_FAULT && (page_fault || same)) begin
            x.status     = NEO_STATUS_FAULT;
            x.fault      = r.fault;
            x.fault.tval = w.va;
        end
        else x.status = NEO_STATUS_RETRY;
        return x;
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i ('0),
        .ack_o     (ctrl_flush_ack_o)
    );

    // ========== Free / Waiter Answer Pick ==========
    always_comb begin
        free_t = -1;
        for (int t = NWT - 1; t >= 0; t--) if(ts_q[t] == T_FREE) free_t = t;
    end

    always_comb begin
        free_e = -1;
        for (int e = NWE - 1; e >= 0; e--) if(!ev_q[e]) free_e = e;
    end

    always_comb begin
        ans_e = -1;
        for (int l = 3; l >= 0; l--)
            if(init_done_o && walked_valid_i[l]) ans_e = int'(walked_bits_i[l].tag[$clog2(NWE)-1:0]);
    end

    always_comb begin
        for (int l = 0; l < 6; l++) begin
            wload[l]   = 0;
            wload_i[l] = 0;
            for (int t = NWT - 1; t >= 0; t--)
                if((!rv_q[l] || response_ready_i[l]) && ts_q[t] == T_DONE && int'(tl_q[t]) == l) begin
                    wload[l]   = 1;
                    wload_i[l] = t;
                end
        end
    end

    // context changed or invalidated while waiting -> STALE
    always_comb begin
        logic [WAITER_IDX_W-1:0] t;
        for (int l = 0; l < 6; l++) begin
            t            = wload_i[l][WAITER_IDX_W-1:0];
            wload_rsp[l] = tp_q[t];
            if(ex_q[te_q[t]] || tr_q[t].ctx_version != context_i[tr_q[t].hart].ctx_version ||
               (inv_go && tr_q[t].hart == invalidate_bits_i.hart)) begin
                wload_rsp[l].status           = NEO_STATUS_STALE;
                wload_rsp[l].pmp_page_uniform = 0;
            end
        end
    end

    // ========== Prefetch Request ==========
    // goes when lane PF_LANE is idle and no lane wants the same bank
    always_comb begin
        logic [3:0] want;
        want = '0;
        for (int l = 0; l < 6; l++) if(request_valid_i[l]) want[request_bits_i[l].va[13:12]] = 1;
        pf_go = pfq_v_q[0] && init_done_o && !iv_q && !invalidate_valid_i && !request_valid_i[PF_LANE] &&
            !want[pfq_va_q[0][13:12]] && !ctrl_flush_valid_i[pfq_h_q[0]];
    end

    always_comb begin
        pf_req             = '0;
        pf_req.hart        = pfq_h_q[0];
        pf_req.va          = pfq_va_q[0];
        pf_req.access      = 2'd1;
        pf_req.size        = 3'd3;
        pf_req.ctx_version = context_i[pfq_h_q[0]].ctx_version;
    end

    // ========== Lookup ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rr_q <= 0;
        else        rr_q <= (rr_q + 1) % 6;
    end

    always_comb begin
        int l;
        l = 0;
        for (int i = 0; i < 6; i++) begin
            l            = (rr_q + i) % 6;
            look_lane[i] = l[2:0];
            look_pf[i]   = l == PF_LANE && pf_go;
            look_q[i]    = (look_pf[i])? pf_req : request_bits_i[l[2:0]];
            look_cx[i]   = context_i[look_q[i].hart];
            look_bk[i]   = look_q[i].va[13:12];
        end
    end

    // 4 ways + all big pages, lowest match wins
    always_comb begin
        logic [1:0]       ep;
        logic             bare;
        logic             evq;
        logic [5:0]       st;
        logic [NSP+3:0]   match_;
        logic [NSP+3:0]   prefix_;
        logic [NSP+3:0]   selected_;
        neo_tlb_rsp_t     candidate_[0:NSP+3];
        for (int i = 0; i < 6; i++) begin
            ep   = eff_priv_h(look_cx[i], look_q[i].access, look_q[i].hv);
            bare = is_bare_h(look_cx[i], look_q[i].access, look_q[i].hv);
            evq  = eff_virt(look_cx[i], look_q[i].access, look_q[i].hv);
            st   = look_q[i].va[19:14];
            for (int w = 0; w < 4; w++) begin
                match_[w]     = ent_hit(a4_q[look_bk[i]][st][w], look_q[i], look_cx[i], ep, bare, evq);
                candidate_[w] = hit_rsp(a4_q[look_bk[i]][st][w], look_q[i], look_cx[i]);
            end
            for (int s = 0; s < NSP; s++) begin
                match_[4+s]     = ent_hit(sp_q[s], look_q[i], look_cx[i], ep, bare, evq);
                candidate_[4+s] = hit_rsp(sp_q[s], look_q[i], look_cx[i]);
            end
            prefix_ = match_;
            for (int level_ = 0; level_ < $clog2(NSP+4); level_++) prefix_ |= prefix_ << (1 << level_);
            selected_   = match_ & ~(prefix_ << 1);
            look_hit[i] = |match_;
            look_a4[i]  = |selected_[3:0];
            look_way[i] = '0;
            look_rsp[i] = '0;
            for (int w = 0; w < 4; w++)       look_way[i] |= 2'(w) & {2{selected_[w]}};
            for (int e = 0; e < NSP + 4; e++) look_rsp[i] |= candidate_[e] & {$bits(neo_tlb_rsp_t){selected_[e]}};
        end
    end

    // same page is walking already -> share it
    always_comb begin
        for (int i = 0; i < 6; i++) begin
            look_merge[i] = -1;
            for (int e = 0; e < NWE; e++)
                if(look_merge[i] < 0 && e != ans_e && ev_q[e] && !ed_q[e] && !ex_q[e] &&
                   er_q[e].hart == look_q[i].hart && er_q[e].va[63:12] == look_q[i].va[63:12] &&
                   er_q[e].access == look_q[i].access && er_q[e].hv == look_q[i].hv && er_q[e].hx == look_q[i].hx &&
                   er_q[e].cbo == look_q[i].cbo && er_q[e].cbo_zero == look_q[i].cbo_zero &&
                   er_q[e].nonspeculative == look_q[i].nonspeculative && er_q[e].ctx_version == look_q[i].ctx_version)
                    look_merge[i] = e;
        end
    end

    // ========== Lane Arbitration ==========
    // one bank serves one lane, one new waiter per cycle
    always_comb begin
        logic [3:0] bank_used;
        logic       alloc_used;
        logic [2:0] l;
        logic [1:0] bk;
        logic       free;       // lane register can take an answer
        logic       open;
        l          = 0;
        bk         = 0;
        free       = 0;
        open       = 0;
        bank_used  = '0;
        alloc_used = 0;
        pf_hit     = 0;
        pf_a4      = 0;
        pf_bk      = '0;
        pf_r       = '0;
        for (int b = 0; b < 4; b++) begin
            a4_re[b]    = 0;
            a4_raddr[b] = '0;
        end
        for (int k = 0; k < 6; k++) begin
            request_ready_o[k] = 0;
            lane_acc[k]        = 0;
            lane_hit[k]        = 0;
            lane_stale[k]      = 0;
            lane_miss[k]       = 0;
            lane_rsp[k]        = '0;
            lane_merge[k]      = -1;
            lane_a4[k]         = 0;
            lane_bk[k]         = '0;
        end
        for (int i = 0; i < 6; i++) begin
            l    = look_lane[i];
            bk   = look_bk[i];
            free = !wload[l] && (!rv_q[l] || response_ready_i[l]);
            open = init_done_o && !iv_q && !invalidate_valid_i && (free || look_pf[i]);
            if(open && !request_valid_i[l] && !look_pf[i]) request_ready_o[l] = 1; // nothing to serve
            else if(open && look_q[i].ctx_version != look_cx[i].ctx_version) begin
                request_ready_o[l] = 1;
                lane_acc[l]        = 1;
                lane_stale[l]      = 1;
            end
            else if(open && !bank_used[bk]) begin
                if(look_a4[i]) begin
                    a4_re[bk]    = 1;
                    a4_raddr[bk] = {look_q[i].va[19:14], look_way[i]};
                    lane_a4[l]   = 1;
                    lane_bk[l]   = bk;
                end
                if(look_pf[i]) begin
                    // lane is idle here, so it stays ready
                    request_ready_o[l] = free;
                    pf_hit             = look_hit[i];
                    pf_a4              = look_a4[i];
                    pf_bk              = bk;
                    pf_r               = look_rsp[i];
                    bank_used[bk]      = 1;
                end
                else if(look_hit[i]) begin
                    request_ready_o[l] = 1;
                    lane_acc[l]        = 1;
                    lane_hit[l]        = 1;
                    lane_rsp[l]        = look_rsp[i];
                    bank_used[bk]      = 1;
                end
                else if(!alloc_used && free_t >= 0 && (look_merge[i] >= 0 || free_e >= 0)) begin
                    request_ready_o[l] = 1;
                    lane_acc[l]        = 1;
                    lane_miss[l]       = 1;
                    lane_merge[l]      = look_merge[i];
                    bank_used[bk]      = 1;
                    alloc_used         = 1;
                end
            end
        end
    end

    always_comb begin
        logic go;
        for (int l = 0; l < 6; l++) begin
            go            = request_valid_i[l] && request_ready_o[l] && lane_acc[l];
            take_stale[l] = go && lane_stale[l];
            take_hit[l]   = go && !lane_stale[l] && lane_hit[l];
            take_miss[l]  = go && !lane_stale[l] && !lane_hit[l] && lane_miss[l];
        end
    end

    // ========== Response Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 6; l++) rv_q[l] <= 0;
        else
            for (int l = 0; l < 6; l++) begin
                if(wload[l] || take_stale[l] || take_hit[l]) rv_q[l] <= 1;
                else if(response_ready_i[l])                 rv_q[l] <= 0;
            end
    end

    // a stalled 4K hit keeps the RAM data of its first cycle
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 6; l++) begin
                rq_q[l]     <= '0;
                rq_fix_q[l] <= 0;
            end
        else
            for (int l = 0; l < 6; l++) begin
                if(take_hit[l]) begin
                    rq_q[l]     <= lane_rsp[l];
                    rq_fix_q[l] <= lane_a4[l];
                end
                else if(take_stale[l]) begin
                    rq_q[l]             <= '0;
                    rq_q[l].tag         <= request_bits_i[l].tag;
                    rq_q[l].status      <= NEO_STATUS_STALE;
                    rq_q[l].ctx_version <= context_i[request_bits_i[l].hart].ctx_version;
                    rq_fix_q[l]         <= 0;
                end
                else if(wload[l]) begin
                    rq_q[l]     <= wload_rsp[l];
                    rq_fix_q[l] <= 0;
                end
                else if(rv_q[l] && rq_fix_q[l] && !response_ready_i[l]) begin
                    rq_q[l].pa[55:12] <= rq_q[l].pa[55:12] | (a4_rdata[rq_bk_q[l]].ppn & ~rq_m_q[l]);
                    rq_q[l].pma       <= a4_rdata[rq_bk_q[l]].pma;
                    rq_fix_q[l]       <= 0;
                end
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 6; l++) begin
                rq_bk_q[l] <= '0;
                rq_m_q[l]  <= '0;
            end
        else
            for (int l = 0; l < 6; l++)
                if(take_hit[l]) begin
                    rq_bk_q[l] <= lane_bk[l];
                    rq_m_q[l]  <= mask_of(lane_rsp[l].page_shift);
                end
    end

    always_comb begin
        for (int l = 0; l < 6; l++) begin
            response_valid_o[l] = rv_q[l];
            response_bits_o[l]  = (rv_q[l])? rq_q[l] : '0;
            if(rv_q[l] && rq_fix_q[l]) begin
                response_bits_o[l].pa[55:12] = rq_q[l].pa[55:12] | (a4_rdata[rq_bk_q[l]].ppn & ~rq_m_q[l]);
                response_bits_o[l].pma       = a4_rdata[rq_bk_q[l]].pma;
            end
        end
    end

    // ========== Walk Answer ==========
    always_comb begin
        logic got;
        got = 0;
        for (int l = 0; l < 4; l++) begin
            walked_ready_o[l] = init_done_o && walked_valid_i[l] && !got;
            if(walked_ready_o[l]) got = 1;
        end
    end

    always_comb begin
        for (int l = 0; l < 4; l++) begin
            wk_e[l]     = walked_bits_i[l].tag[$clog2(NWE)-1:0];
            wk_req[l]   = er_q[wk_e[l]];
            wk_ctx[l]   = context_i[wk_req[l].hart];
            wk_take[l]  = walked_valid_i[l] && walked_ready_o[l] && ev_q[wk_e[l]] && es_q[wk_e[l]] && !ed_q[wk_e[l]];
            wk_stale[l] = ex_q[wk_e[l]] || (inv_go && wk_req[l].hart == invalidate_bits_i.hart) ||
                walked_bits_i[l].status == NEO_STATUS_STALE || wk_req[l].ctx_version != wk_ctx[l].ctx_version ||
                (walked_bits_i[l].status == NEO_STATUS_OK && walked_bits_i[l].ctx_version != wk_ctx[l].ctx_version);
        end
    end

    // ========== Install ==========
    // only a clean uniform answer. Same key first, then a free way, then round robin
    always_comb begin
        logic good;
        for (int l = 0; l < 4; l++) begin
            good = wk_take[l] && !wk_stale[l] && walked_bits_i[l].status == NEO_STATUS_OK &&
                !walked_bits_i[l].dirty_deferred && walked_bits_i[l].pmp_page_uniform && walked_bits_i[l].page_shift != 0;
            ins_4k[l]  = good && walked_bits_i[l].page_shift == 6'd12;
            ins_sp[l]  = good && walked_bits_i[l].page_shift != 6'd12;
            ins_ent[l] = new_entry(wk_req[l], walked_bits_i[l], wk_ctx[l]);
        end
    end

    always_comb begin
        logic [1:0] bk;
        logic [5:0] st;
        for (int l = 0; l < 4; l++) begin
            bk        = wk_req[l].va[13:12];
            st        = wk_req[l].va[19:14];
            way_4k[l] = -1;
            for (int i = 0; i < 4; i++)
                if(way_4k[l] < 0 && same_key_4k(a4_q[bk][st][i], ins_ent[l])) way_4k[l] = i;
            if(way_4k[l] < 0)
                for (int i = 3; i >= 0; i--) if(!a4_q[bk][st][i].v) way_4k[l] = i;
        end
    end

    always_comb begin
        for (int l = 0; l < 4; l++) begin
            way_sp[l] = -1;
            for (int i = 0; i < NSP; i++)
                if(way_sp[l] < 0 && same_key(sp_q[i], ins_ent[l])) way_sp[l] = i;
            if(way_sp[l] < 0)
                for (int i = NSP - 1; i >= 0; i--) if(!sp_q[i].v) way_sp[l] = i;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rr4_q <= 0;
        else
            for (int l = 0; l < 4; l++) if(ins_4k[l] && way_4k[l] < 0) rr4_q <= rr4_q + 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rrs_q <= 0;
        else
            for (int l = 0; l < 4; l++) if(ins_sp[l] && way_sp[l] < 0) rrs_q <= rrs_q + 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int b = 0; b < 4; b++)
                for (int s = 0; s < 64; s++)
                    for (int w = 0; w < 4; w++) a4_q[b][s][w] <= '0;
        end
        else begin
            for (int b = 0; b < 4; b++)
                for (int s = 0; s < 64; s++)
                    for (int w = 0; w < 4; w++)
                        if(inv_go && inval_hit(a4_q[b][s][w], invalidate_bits_i)) a4_q[b][s][w].v <= 0;
            for (int l = 0; l < 4; l++)
                if(ins_4k[l]) begin
                    ent_t k;
                    int   w;
                    k     = ins_ent[l];
                    k.ppn = '0;
                    k.pma = '0;
                    w     = (way_4k[l] < 0)? rr4_q % 4 : way_4k[l];
                    a4_q[wk_req[l].va[13:12]][wk_req[l].va[19:14]][w[1:0]] <= k;
                end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < NSP; s++) sp_q[s] <= '0;
        end
        else begin
            for (int s = 0; s < NSP; s++) if(inv_go && inval_hit(sp_q[s], invalidate_bits_i)) sp_q[s].v <= 0;
            for (int l = 0; l < 4; l++)
                if(ins_sp[l]) begin
                    int w;
                    w = (way_sp[l] < 0)? rrs_q % NSP : way_sp[l];
                    sp_q[w[WAITER_IDX_W-1:0]] <= ins_ent[l];
                end
        end
    end

    // ----- payload RAM -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int b = 0; b < 4; b++) tw_v_q[b] <= 0;
        else begin
            for (int b = 0; b < 4; b++) tw_v_q[b] <= 0;
            for (int l = 0; l < 4; l++) if(ins_4k[l]) tw_v_q[wk_req[l].va[13:12]] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int b = 0; b < 4; b++) begin
                tw_addr_q[b] <= '0;
                tw_data_q[b] <= '0;
            end
        else
            for (int l = 0; l < 4; l++)
                if(ins_4k[l]) begin
                    int w;
                    w = (way_4k[l] < 0)? rr4_q % 4 : way_4k[l];
                    tw_addr_q[wk_req[l].va[13:12]] <= {wk_req[l].va[19:14], 2'(w)};
                    tw_data_q[wk_req[l].va[13:12]] <= '{ppn: ins_ent[l].ppn, pma: ins_ent[l].pma};
                end
    end

    for (genvar b = 0; b < 4; b++) begin : g_a4_pay
        // lookup can read the entry that is written now, so BYPASS
        neo_rf_1r1w #(
            .DEPTH  (256),
            .WIDTH  ($bits(a4_pay_t)),
            .BYPASS (1)
        ) u_pay (
            .clk_i,
            .read_i       (a4_re[b]),
            .read_addr_i  (a4_raddr[b]),
            .read_data_o  (a4_rdata[b]),
            .write_i      (tw_v_q[b]),
            .write_addr_i (tw_addr_q[b]),
            .write_data_i (tw_data_q[b])
        );
    end

    // ========== Waiters ==========
    // FREE -> WAIT (miss) -> DONE (walk answer) -> FREE (goes to the lane register)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < NWT; t++) ts_q[t] <= T_FREE;
        else begin
            for (int l = 0; l < 4; l++)
                for (int t = 0; t < NWT; t++)
                    if(wk_take[l] && ts_q[t] == T_WAIT && te_q[t] == wk_e[l]) ts_q[t] <= T_DONE;
            for (int l = 0; l < 6; l++) if(wload[l])     ts_q[wload_i[l][WAITER_IDX_W-1:0]] <= T_FREE;
            for (int l = 0; l < 6; l++) if(take_miss[l]) ts_q[free_t[WAITER_IDX_W-1:0]]     <= T_WAIT;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < NWT; t++) begin
                tl_q[t] <= 0;
                tr_q[t] <= '0;
                te_q[t] <= 0;
            end
        else
            for (int l = 0; l < 6; l++)
                if(take_miss[l]) begin
                    tl_q[free_t[WAITER_IDX_W-1:0]] <= 3'(l);
                    tr_q[free_t[WAITER_IDX_W-1:0]] <= request_bits_i[l];
                    te_q[free_t[WAITER_IDX_W-1:0]] <= ($clog2(NWE))'(lane_merge[l] < 0 ? free_e : lane_merge[l]);
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < NWT; t++) tp_q[t] <= '0;
        else
            for (int l = 0; l < 4; l++)
                for (int t = 0; t < NWT; t++)
                    if(wk_take[l] && ts_q[t] == T_WAIT && te_q[t] == wk_e[l])
                        tp_q[t] <= waiter_rsp(tr_q[t], wk_req[l], walked_bits_i[l], wk_ctx[l], wk_stale[l]);
    end

    // ========== Walk Entries ==========
    always_comb begin
        for (int e = 0; e < NWE; e++) begin
            entry_end[e] = ev_q[e] && ed_q[e];
            for (int t = 0; t < NWT; t++) if(ts_q[t] != T_FREE && int'(te_q[t]) == e) entry_end[e] = 0;
        end
    end

    always_comb begin
        logic [NWE-1:0] picked;
        picked = '0;
        for (int l = 0; l < 4; l++) begin
            walk_pick[l] = -1;
            for (int e = 0; e < NWE; e++)
                if((!wv_q[l] || walk_ready_i[l]) && walk_pick[l] < 0 && !picked[e] && ev_q[e] && !es_q[e] && !ed_q[e])
                    walk_pick[l] = e;
            if(walk_pick[l] >= 0) picked[walk_pick[l][WALK_IDX_W-1:0]] = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < NWE; e++) ev_q[e] <= 0;
        else begin
            for (int e = 0; e < NWE; e++) if(entry_end[e]) ev_q[e] <= 0;
            for (int l = 0; l < 6; l++) if(take_miss[l] && lane_merge[l] < 0) ev_q[free_e[WALK_IDX_W-1:0]] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < NWE; e++) es_q[e] <= 0;
        else begin
            for (int e = 0; e < NWE; e++) if(entry_end[e]) es_q[e] <= 0;
            for (int l = 0; l < 6; l++) if(take_miss[l] && lane_merge[l] < 0) es_q[free_e[WALK_IDX_W-1:0]] <= 0;
            for (int l = 0; l < 4; l++) if(walk_pick[l] >= 0) es_q[walk_pick[l][WALK_IDX_W-1:0]] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < NWE; e++) ed_q[e] <= 0;
        else begin
            for (int l = 0; l < 4; l++) if(wk_take[l]) ed_q[wk_e[l]] <= 1;
            for (int e = 0; e < NWE; e++) if(entry_end[e]) ed_q[e] <= 0;
            for (int l = 0; l < 6; l++) if(take_miss[l] && lane_merge[l] < 0) ed_q[free_e[WALK_IDX_W-1:0]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < NWE; e++) ex_q[e] <= 0;
        else begin
            for (int e = 0; e < NWE; e++) begin
                if(entry_end[e])                                                      ex_q[e] <= 0;
                else if(inv_go && ev_q[e] && er_q[e].hart == invalidate_bits_i.hart) ex_q[e] <= 1;
            end
            for (int l = 0; l < 6; l++) if(take_miss[l] && lane_merge[l] < 0) ex_q[free_e[WALK_IDX_W-1:0]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < NWE; e++) er_q[e] <= '0;
        else
            for (int l = 0; l < 6; l++)
                if(take_miss[l] && lane_merge[l] < 0) er_q[free_e[WALK_IDX_W-1:0]] <= request_bits_i[l];
    end

    // ----- walk request -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 4; l++) wv_q[l] <= 0;
        else
            for (int l = 0; l < 4; l++) if(!wv_q[l] || walk_ready_i[l]) wv_q[l] <= walk_pick[l] >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 4; l++) wb_q[l] <= '0;
        else
            for (int l = 0; l < 4; l++)
                if(walk_pick[l] >= 0) begin
                    wb_q[l]     <= er_q[walk_pick[l][WALK_IDX_W-1:0]];
                    wb_q[l].tag <= 32'(walk_pick[l]);
                end
    end

    always_comb begin
        for (int l = 0; l < 4; l++) begin
            walk_valid_o[l] = wv_q[l];
            walk_bits_o[l]  = (wv_q[l])? wb_q[l] : '0;
        end
    end

    // ========== Invalidate ==========
    assign invalidate_ready_o  = init_done_o && !iv_q;
    assign inv_go              = invalidate_valid_i && invalidate_ready_o;
    assign invalidated_valid_o = iv_q;
    assign invalidated_bits_o  = (iv_q)? iq_q : '0;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                  iv_q <= 0;
        else if(inv_go)              iv_q <= 1;
        else if(invalidated_ready_i) iv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) iq_q <= '0;
        else if(inv_go) begin
            iq_q        <= '0;
            iq_q.tag    <= invalidate_bits_i.transaction;
            iq_q.status <= NEO_STATUS_OK;
        end
    end

    // ========== Prefetch Queue ==========
    // drop the flushed / invalidated hart, then push the new one
    always_comb begin
        for (int i = 0; i < 3; i++) begin
            pfq_v_d[i]  = 0;
            pfq_h_d[i]  = pfq_h_q[0];
            pfq_va_d[i] = pfq_va_q[0];
            pfq_t_d[i]  = pfq_t_q[0];
        end
        pfq_n = 0;
        for (int i = 0; i < 2; i++)
            if(pfq_v_q[i] && !(i == 0 && pf_go) && !ctrl_flush_valid_i[pfq_h_q[i]] &&
               !(inv_go && invalidate_bits_i.hart == pfq_h_q[i])) begin
                pfq_v_d[pfq_n]  = 1;
                pfq_h_d[pfq_n]  = pfq_h_q[i];
                pfq_va_d[pfq_n] = pfq_va_q[i];
                pfq_t_d[pfq_n]  = pfq_t_q[i];
                pfq_n++;
            end
        if(pf_valid_i && pf_ready_q && !ctrl_flush_valid_i[pf_hart_i] &&
           !(inv_go && invalidate_bits_i.hart == pf_hart_i)) begin
            pfq_v_d[pfq_n]  = 1;
            pfq_h_d[pfq_n]  = pf_hart_i;
            pfq_va_d[pfq_n] = pf_va_i;
            pfq_t_d[pfq_n]  = pf_tag_i;
            pfq_n++;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            pf_ready_q <= 0;
            for (int i = 0; i < 2; i++) pfq_v_q[i] <= 0;
        end
        else begin
            pf_ready_q <= pfq_n <= 1; //queue剩1格以上才ready
            for (int i = 0; i < 2; i++) pfq_v_q[i] <= pfq_v_d[i];
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni)
            for (int i = 0; i < 2; i++) begin
                pfq_h_q[i]  <= pfq_h_d[i];
                pfq_va_q[i] <= pfq_va_d[i];
                pfq_t_q[i]  <= pfq_t_d[i];
            end
    end

    // ========== Prefetch Answer ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            pf1_v_q <= 0;
            pf2_v_q <= 0;
        end
        else begin
            pf1_v_q <= pf_go && pf_hit;
            pf2_v_q <= pf1_v_q && !ctrl_flush_valid_i[pf1_h_q] && !(inv_go && invalidate_bits_i.hart == pf1_h_q);
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            pf1_fix_q <= pf_a4;
            pf1_bk_q  <= pf_bk;
            pf1_m_q   <= mask_of(pf_r.page_shift);
            pf1_r_q   <= pf_r;
            pf1_h_q   <= pfq_h_q[0];
            pf1_t_q   <= pfq_t_q[0];
            pf1_va_q  <= pfq_va_q[0];
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            pf2_h_q  <= pf1_h_q;
            pf2_t_q  <= pf1_t_q;
            pf2_va_q <= pf1_va_q;
            pf2_r_q  <= pf1_r_q;
            if(pf1_fix_q) begin
                pf2_r_q.pa[55:12] <= pf1_r_q.pa[55:12] | (a4_rdata[pf1_bk_q].ppn & ~pf1_m_q);
                pf2_r_q.pma       <= a4_rdata[pf1_bk_q].pma;
            end
        end
    end

    // only a normal cacheable page
    assign pf_ready_o     = pf_ready_q;
    assign pf_rsp_valid_o = pf2_v_q && pf2_r_q.pma == 8'd0 && !ctrl_flush_valid_i[pf2_h_q] &&
        !(inv_go && invalidate_bits_i.hart == pf2_h_q);
    assign pf_rsp_hart_o  = pf2_h_q;
    assign pf_rsp_tag_o   = pf2_t_q;
    assign pf_rsp_va_o    = pf2_va_q;
    assign pf_rsp_bits_o  = pf2_r_q;

    // ========== Quiesce ==========
    always_comb begin
        busy = iv_q;
        for (int t = 0; t < NWT; t++) if(ts_q[t] != T_FREE) busy = 1;
        for (int e = 0; e < NWE; e++) if(ev_q[e])           busy = 1;
        for (int l = 0; l < 6; l++)   if(rv_q[l])           busy = 1;
        for (int l = 0; l < 4; l++)   if(wv_q[l])           busy = 1;
    end

    assign ctrl_quiescent_o = (busy)? '0 : ctrl_quiesce_req_i;
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_tlb_l2_checks.svh"
`endif
`endif

endmodule
