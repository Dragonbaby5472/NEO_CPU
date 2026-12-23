// =====================================================================
// File        : neo_tlb_l1.sv
// Author      : Neo Tsai
// Description : Per-port micro-TLB: 32 fully associative entries, 1-cycle hit (the
//               response register is loaded the cycle the request is accepted), up to
//               NMISS outstanding misses forwarded to the L2 TLB.
//               * Entries cache a page-granular translation (page_shift, PTE
//               permission bits, PMA, PMP permissions). Entries are keyed {hart, virt,
//               bare, asid, vmid, vpn, shift}; global pages match any ASID, bare (no
//               translation) entries match whenever the access is untranslated (and,
//               for those, only for the same M / non-M class, because the PMP result
//               differs). H extension: a virt entry belongs to a V=1 translation
//               (VS-stage plus G-stage); it also matches the current VMID (hgatp) and,
//               unless the VS-stage was Bare, the VS-stage ASID (vsatp), and carries
//               the G-stage permission bits (perm2) next to the VS-stage ones.
//               ctx_version is NOT part of the key: privilege, SUM, MXR, MPRV and the
//               ASID are taken from the live context on every lookup. A request
//               carrying an old ctx_version gets STALE (the core re-sends it).
//               * A lookup that does not pass (miss or permission failure) is
//               forwarded unchanged to the L2 TLB, which produces the fault; the L1
//               never builds a fault.
//               * Refill: the response of the L2 TLB is returned to the original
//               client (tag restored) and, if it is a clean uniform translation and
//               the context is still current, installed.
//               * Invalidate (SFENCE.VMA): drops the matching entries of the hart and
//               marks every outstanding miss of that hart stale (the refill is
//               returned as STALE and never installed). Acknowledged next cycle.
//               * Fetch fast_lookup has its own fixed one-cycle result, independent of
//               the held general response. It reads the CAM without allocating misses.
//               Refill/invalidate/ctx/range conflicts return fast_hit=0 for slow-path
//               fallback.
//               * IS_FETCH: instruction port; uop ids are zero there, so flush
//               cancellation is disabled.
// Interface   : request / response, miss / refill to the L2 TLB, invalidate, load
//               probe, PF_FILL install, fetch fast lookup.
// Note        : probe_pma_o shows entry 0 PMA when there is no hit;
//               probe_hit_o qualifies it.
// =====================================================================
module neo_tlb_l1 #(
    parameter bit IS_FETCH = 0,
    parameter int NENT     = 32,
    parameter int NMISS    = 4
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
    input  logic                                                request_valid_i,
    input  neo_contract_types_pkg::neo_tlb_req_t                request_bits_i,
    output logic                                                request_ready_o,
    output logic                                                response_valid_o,
    output neo_contract_types_pkg::neo_tlb_rsp_t                response_bits_o,
    input  logic                                                response_ready_i,

    // ========== Miss / Refill (L2 TLB) ==========
    output logic                                                miss_valid_o,
    output neo_contract_types_pkg::neo_tlb_req_t                miss_bits_o,
    input  logic                                                miss_ready_i,
    input  logic                                                refill_valid_i,
    input  neo_contract_types_pkg::neo_tlb_rsp_t                refill_bits_i,
    output logic                                                refill_ready_o,

    // ========== Invalidate ==========
    input  logic                                                invalidate_valid_i,
    input  neo_contract_types_pkg::neo_translation_invalidate_t invalidate_bits_i,
    output logic                                                invalidate_ready_o,
    output logic                                                invalidated_valid_o,
    output neo_contract_types_pkg::neo_order_rsp_t              invalidated_bits_o,
    input  logic                                                invalidated_ready_i,

    // ========== Context ==========
    input  neo_contract_types_pkg::neo_context_t                context_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Load Probe / Prefetch Install ==========
    // Side-effect-free lookup for a load pipeline (combinational, same rules as a request hit): a hit gives the
    // physical address and attributes of a plain data read of probe_va_i by probe_hart_i under the live context.
    input  logic                                                probe_valid_i,
    input  logic [1:0]                                          probe_hart_i,
    input  logic [63:0]                                         probe_va_i,
    input  logic [2:0]                                          probe_size_i,
    // PF_FILL: an L2 TLB prefetch answer (a plain read of pfi_va_i by pfi_hart_i) installed like a refill when no refill
    // or invalidation uses this cycle (dropped otherwise, and when its context is no longer current)
    input  logic                                                pfi_valid_i,
    input  logic [1:0]                                          pfi_hart_i,
    input  logic [63:0]                                         pfi_va_i,
    input  neo_contract_types_pkg::neo_tlb_rsp_t                pfi_bits_i,
    output logic                                                probe_hit_o,
    output logic [55:0]                                         probe_pa_o,
    output logic [7:0]                                          probe_pma_o,

    // ========== Fetch Fast Lookup ==========
    input  logic                                                fast_lookup_valid_i,
    input  neo_contract_types_pkg::neo_tlb_req_t                fast_lookup_bits_i,
    input  logic                                                fast_block_i,
    output neo_contract_types_pkg::neo_tlb_fast_t               fast_result_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_mmu_pkg::*;

    localparam int TLB_IDX_W = (NENT > 1)? $clog2(NENT) : 1;
    localparam int MISS_IDX_W = (NMISS > 1)? $clog2(NMISS) : 1;
    localparam logic [1:0] M_FREE = 0, M_NEW = 1, M_SENT = 2;

    typedef struct packed {
        logic                    hit;
        logic [$clog2(NENT)-1:0] idx;
        logic [55:0]             pa;
        logic [7:0]              pma;
    } look_t;
    typedef struct packed {
        logic        hit;
        logic [55:0] pa;
        logic [7:0]  attributes;
    } fast_look_t;

    // ========== Entries ==========
    logic        ev_q[0:NENT-1];    // valid
    logic        eb_q[0:NENT-1];    // bare
    logic        em_q[0:NENT-1];    // M mode
    logic        evt_q[0:NENT-1];   // V=1
    logic        es1b_q[0:NENT-1];  // VS-stage bare
    logic        egb_q[0:NENT-1];   // G-stage bare
    logic [1:0]  eh_q[0:NENT-1];    // hart
    logic [13:0] evm_q[0:NENT-1];   // vmid
    logic [15:0] ea_q[0:NENT-1];    // asid
    logic [43:0] evpn_q[0:NENT-1];  //vpn & ~mask
    logic [43:0] eppn_q[0:NENT-1];
    logic [43:0] emask_q[0:NENT-1];
    logic [5:0]  es_q[0:NENT-1];    // page shift
    logic [7:0]  ep_q[0:NENT-1];    // PTE perm, [4] = global
    logic [7:0]  ep2_q[0:NENT-1];   // G-stage perm
    logic [7:0]  epma_q[0:NENT-1];
    logic [3:0]  epp_q[0:NENT-1];   // PMP perm
    logic        ezero_q[0:NENT-1];
    int          rr_q;
    // ========== Miss Slots ==========
    logic [1:0]               ms_q[0:NMISS-1];
    logic                     md_q[0:NMISS-1];  // dead (flush)
    logic                     mt_q[0:NMISS-1];  // stale (invalidate)
    neo_tlb_req_t             mr_q[0:NMISS-1];
    logic                     mo_v_q;
    logic [$clog2(NMISS)-1:0] mo_i_q;
    logic                     miss_open;
    int                       miss_pick;        // -1 = none
    int                       free_pick;
    logic [MISS_IDX_W-1:0]    free_i;
    logic                     miss_busy;
    // ========== Request / Response ==========
    neo_tlb_req_t             q;
    neo_context_t             cx;
    look_t                    look;
    logic                     stale_req;
    logic                     request_go;
    logic                     miss_go;
    logic                     resp_free;
    logic                     rv_q;
    neo_tlb_rsp_t             rq_q;
    neo_tlb_rsp_t             look_rsp;
    neo_tlb_req_t             probe_req;
    look_t                    probe_look;
    neo_tlb_fast_t            fast_q;
    // ========== Refill / Install ==========
    logic                     refill_hit;
    logic [MISS_IDX_W-1:0]    refill_i;
    neo_tlb_req_t             refill_req;
    neo_context_t             refill_cx;
    logic                     refill_ok;        // still correct
    logic                     refill_ret;
    neo_tlb_rsp_t             refill_rsp;
    logic                     refill_ins;
    logic                     pfi_ins;
    logic                     ins_v;
    neo_tlb_req_t             ins_req;
    neo_tlb_rsp_t             ins_rsp;
    neo_context_t             ins_cx;
    logic [1:0]               ins_priv;
    logic                     ins_virt;
    logic                     ins_bare;
    logic                     ins_s1b;
    logic [43:0]              ins_mask;
    logic [43:0]              ins_vpn;
    logic [NENT-1:0]          ins_same;
    logic                     ins_full;         // no same entry, no free entry
    int                       ins_pick;
    logic [TLB_IDX_W-1:0]     ins_i;
    // ========== Invalidate ==========
    logic                     inv_go;
    logic                     inv_drop[0:NENT-1];
    logic                     iv_q;
    neo_order_rsp_t           iq_q;

    // low bits of the 44-bit page number that are page offset
    function automatic logic [43:0] mask_of(input logic [5:0] sh);
        return (44'd1 << (sh - 6'd12)) - 44'd1;
    endfunction

    // lowest one, one hot
    function automatic logic [NENT-1:0] first_one(input logic [NENT-1:0] value);
        logic [NENT-1:0] prefix_;
        prefix_ = value;
        for (int s = 0; s < $clog2(NENT); s++) prefix_ |= prefix_ << (1 << s);
        return value & ~(prefix_ << 1);
    endfunction

    // entry i can serve this request. Everything except the page number
    function automatic logic entry_ok(input int i, input neo_tlb_req_t r, input neo_context_t c, input logic [1:0] priv,
                                      input logic virt, input logic bare, input logic vaok);
        logic mode;
        logic asid;
        logic vmid;
        logic perm;
        mode = eh_q[i] == r.hart && eb_q[i] == bare && em_q[i] == (priv == 2'd3) && evt_q[i] == virt &&
            es1b_q[i] == (virt && s1_bare(c, 1'b1, priv)) && egb_q[i] == (virt && g_bare(c));
        if(virt) asid = es1b_q[i] || ep_q[i][4] || ea_q[i] == s1_asid(c, 1'b1);
        else     asid = ep_q[i][4] || ea_q[i] == s1_asid(c, 1'b0);
        vmid = !virt || evm_q[i] == g_vmid(c);
        perm = bare || tlb_perm_ok(c, virt, priv, r.hx, r.access, es1b_q[i], egb_q[i], ep_q[i], ep2_q[i], r.cbo);
        return ev_q[i] && mode && (bare || asid) && vmid && vaok && perm &&
            pmp_class_ok(epp_q[i], r.access, r.cbo) && (!r.cbo_zero || ezero_q[i]);
    endfunction

    function automatic look_t lookup(input neo_tlb_req_t r);
        look_t           o;
        neo_context_t    c;
        logic [1:0]      priv;
        logic            bare;
        logic            virt;
        logic            vaok;
        logic [43:0]     vpn;
        logic [43:0]     m;
        logic [NENT-1:0] match_;
        logic [NENT-1:0] winner_;
        logic [55:0]     pa_[0:NENT-1];
        c    = context_i[r.hart];
        priv = eff_priv_h(c, r.access, r.hv);
        virt = eff_virt(c, r.access, r.hv);
        bare = is_bare_h(c, r.access, r.hv);
        vaok = (bare)? (r.va[63:56] == 8'b0) : va_ok(c, virt, priv, r.va);
        vpn  = r.va[55:12];
        for (int i = 0; i < NENT; i++) begin
            m         = mask_of(es_q[i]);
            match_[i] = (vpn & ~m) == (evpn_q[i] & ~m) && entry_ok(i, r, c, priv, virt, bare, vaok);
            pa_[i]    = {(eppn_q[i] & ~m) | (vpn & m), r.va[11:0]};
        end
        winner_ = first_one(match_);
        o       = '0;
        o.hit   = |match_;
        // no hit : pma shows entry 0, probe_hit_o tells if it is real
        o.pma   = epma_q[0] & {8{!o.hit}};
        for (int i = 0; i < NENT; i++) begin
            o.idx |= $clog2(NENT)'(i) & {$clog2(NENT){winner_[i]}};
            o.pa  |= pa_[i] & {56{winner_[i]}};
            o.pma |= epma_q[i] & {8{winner_[i]}};
        end
        return o;
    endfunction

    // same check, but uses the saved mask (shorter path)
    function automatic fast_look_t fast_lookup(input neo_tlb_req_t r);
        fast_look_t      o;
        neo_context_t    c;
        logic [1:0]      priv;
        logic            bare;
        logic            virt;
        logic            vaok;
        logic [43:0]     vpn;
        logic [NENT-1:0] match_;
        logic [NENT-1:0] winner_;
        c    = context_i[r.hart];
        priv = eff_priv_h(c, r.access, r.hv);
        virt = eff_virt(c, r.access, r.hv);
        bare = is_bare_h(c, r.access, r.hv);
        vaok = (bare)? (r.va[63:56] == 8'b0) : va_ok(c, virt, priv, r.va);
        vpn  = r.va[55:12];
        for (int i = 0; i < NENT; i++)
            match_[i] = (vpn & ~emask_q[i]) == evpn_q[i] && entry_ok(i, r, c, priv, virt, bare, vaok);
        winner_ = first_one(match_);
        o       = '0;
        o.hit   = |match_;
        for (int i = 0; i < NENT; i++) begin
            o.pa         |= {eppn_q[i] | (vpn & emask_q[i]), r.va[11:0]} & {56{winner_[i]}};
            o.attributes |= epma_q[i] & {8{winner_[i]}};
        end
        return o;
    endfunction

    // ========== Fetch Fast Lookup ==========
    // always one cycle, no miss. Any conflict in this cycle -> fast_hit = 0, fetch uses the slow path
    assign fast_result_o = fast_q;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) fast_q <= '0;
        else begin
            fast_q <= '0;
            if(IS_FETCH && init_done_o && fast_lookup_valid_i) begin //only fetch port
                fast_look_t   f;
                neo_tlb_req_t r;
                logic         clean;
                r     = fast_lookup_bits_i;
                f     = fast_lookup(r);
                clean = f.hit && r.access == 0 && r.ctx_version == context_i[r.hart].ctx_version &&
                    ({1'b0,r.va[11:0]} + (13'd1 << r.size) <= 13'd4096) &&
                    !fast_block_i && !refill_valid_i && !invalidate_valid_i && !iv_q &&
                    (f.attributes inside {8'd0,8'd2});
                fast_q.valid       <= 1;
                fast_q.fast_hit    <= clean;
                fast_q.id          <= r.tag;
                fast_q.hart        <= r.hart;
                fast_q.ctx_version <= r.ctx_version;
                fast_q.pa          <= (clean)? f.pa : '0;
                fast_q.attributes  <= (clean)? f.attributes : '0;
            end
        end
    end

    // ========== Load Probe ==========
    always_comb begin
        probe_req             = '0;
        probe_req.hart        = probe_hart_i;
        probe_req.va          = probe_va_i;
        probe_req.access      = 2'd1;
        probe_req.size        = probe_size_i;
        probe_req.ctx_version = context_i[probe_hart_i].ctx_version;
        probe_look            = lookup(probe_req);
    end

    assign probe_hit_o = !IS_FETCH && probe_valid_i && probe_look.hit;
    assign probe_pa_o  = probe_look.pa;
    assign probe_pma_o = probe_look.pma;

    // ========== Request ==========
    always_comb begin
        q         = request_bits_i;
        cx        = context_i[q.hart];
        stale_req = request_valid_i && (q.ctx_version != cx.ctx_version);
        look      = lookup(q);
    end

    // refill / invalidate first
    assign resp_free       = !rv_q || response_ready_i;
    assign request_ready_o = init_done_o && resp_free && !refill_valid_i && !iv_q && !invalidate_valid_i &&
        (free_pick >= 0 || (request_valid_i && (stale_req || look.hit)));
    assign request_go = request_valid_i && request_ready_o;
    assign miss_go    = request_go && !stale_req && !look.hit;

    always_comb begin
        look_rsp             = '0;
        look_rsp.tag         = q.tag;
        look_rsp.ctx_version = cx.ctx_version;
        look_rsp.status      = NEO_STATUS_STALE;
        if(!stale_req) begin
            look_rsp.status           = NEO_STATUS_OK;
            look_rsp.pa               = look.pa;
            look_rsp.pma              = epma_q[look.idx];
            look_rsp.zero_ok          = ezero_q[look.idx];
            look_rsp.page_shift       = es_q[look.idx];
            look_rsp.perm             = ep_q[look.idx];
            look_rsp.s2_perm          = ep2_q[look.idx];
            look_rsp.virt             = evt_q[look.idx];
            look_rsp.vmid             = evm_q[look.idx];
            look_rsp.asid             = ea_q[look.idx];
            look_rsp.pmp_page_uniform = 1;
            look_rsp.pmp_perm         = epp_q[look.idx];
        end
    end

    // ========== Response ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                     rv_q <= 0;
        else if(refill_ret || (request_go && !miss_go)) rv_q <= 1;
        else if(response_ready_i)                       rv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                     rq_q <= '0;
        else if(request_go && !miss_go) rq_q <= look_rsp;
        else if(refill_ret)             rq_q <= refill_rsp;
    end

    assign response_valid_o = rv_q;
    assign response_bits_o  = (rv_q)? rq_q : '0;

    // ========== Miss Out ==========
    always_comb begin
        free_pick = -1;
        for (int s = NMISS - 1; s >= 0; s--) if(ms_q[s] == M_FREE) free_pick = s;
    end

    assign free_i    = (free_pick >= 0)? free_pick[MISS_IDX_W-1:0] : '0;
    assign miss_open = !mo_v_q || miss_ready_i;

    always_comb begin
        miss_pick = -1;
        for (int s = NMISS - 1; s >= 0; s--)
            if(ms_q[s] == M_NEW && !(mo_v_q && int'(mo_i_q) == s)) miss_pick = s;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)        mo_v_q <= 0;
        else if(miss_open) mo_v_q <= miss_pick >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                          mo_i_q <= 0;
        else if(miss_open && miss_pick >= 0) mo_i_q <= ($clog2(NMISS))'(miss_pick);
    end

    //tag換成slot號
    always_comb begin
        miss_valid_o = mo_v_q;
        miss_bits_o  = (mo_v_q)? mr_q[mo_i_q] : '0;
        if(mo_v_q) miss_bits_o.tag = 32'(mo_i_q);
    end

    // ========== Refill ==========
    assign refill_ready_o = init_done_o && resp_free && !iv_q;
    assign refill_i       = refill_bits_i.tag[MISS_IDX_W-1:0];
    assign refill_hit     = refill_valid_i && refill_ready_o && int'(refill_bits_i.tag[7:0]) < NMISS &&
        ms_q[refill_i] == M_SENT;
    assign refill_req = mr_q[refill_i];
    assign refill_cx  = context_i[refill_req.hart];

    // invalidated or context changed -> answer STALE, core sends it again
    assign refill_ok = !mt_q[refill_i] && !(inv_go && refill_req.hart == invalidate_bits_i.hart) &&
        refill_bits_i.ctx_version == refill_cx.ctx_version && refill_req.ctx_version == refill_cx.ctx_version;
    assign refill_ret = refill_hit && !md_q[refill_i];

    always_comb begin
        refill_rsp             = refill_bits_i;
        refill_rsp.tag         = refill_req.tag;
        refill_rsp.ctx_version = refill_cx.ctx_version;
        if(!refill_ok) begin
            refill_rsp.status           = NEO_STATUS_STALE;
            refill_rsp.pmp_page_uniform = 0;
        end
    end

    // ========== Install ==========
    assign refill_ins = refill_ret && refill_ok && refill_bits_i.status == NEO_STATUS_OK &&
        !refill_bits_i.dirty_deferred && refill_bits_i.page_shift != 0 && refill_bits_i.pmp_page_uniform;
    // PF_FILL : only when no refill / invalidate in this cycle
    assign pfi_ins = pfi_valid_i && !IS_FETCH && !(refill_valid_i && refill_ready_o) && !iv_q && !invalidate_valid_i &&
        !ctrl_flush_valid_i[pfi_hart_i] && pfi_bits_i.status == NEO_STATUS_OK && pfi_bits_i.pmp_page_uniform &&
        pfi_bits_i.page_shift != 0 && !pfi_bits_i.dirty_deferred &&
        pfi_bits_i.ctx_version == context_i[pfi_hart_i].ctx_version;
    assign ins_v = refill_ins || pfi_ins;

    always_comb begin
        ins_req = refill_req;
        ins_rsp = refill_bits_i;
        if(pfi_ins) begin
            ins_req        = '0;
            ins_req.hart   = pfi_hart_i;
            ins_req.va     = pfi_va_i;
            ins_req.access = 2'd1;
            ins_req.size   = 3'd3;
            ins_rsp        = pfi_bits_i;
        end
    end

    always_comb begin
        ins_cx   = context_i[ins_req.hart];
        ins_priv = eff_priv_h(ins_cx, ins_req.access, ins_req.hv);
        ins_virt = eff_virt(ins_cx, ins_req.access, ins_req.hv);
        ins_bare = is_bare_h(ins_cx, ins_req.access, ins_req.hv);
        ins_s1b  = ins_virt && s1_bare(ins_cx, 1'b1, ins_priv);
        ins_mask = mask_of(ins_rsp.page_shift);
        ins_vpn  = ins_req.va[55:12] & ~ins_mask;
    end

    // same key already there -> write the same entry
    always_comb begin
        logic asid;
        asid     = 0;
        ins_same = '0;
        for (int i = 0; i < NENT; i++) begin
            if(ins_virt) asid = es1b_q[i] == ins_s1b && (ins_s1b || ea_q[i] == s1_asid(ins_cx, 1'b1));
            else         asid = ea_q[i] == s1_asid(ins_cx, 1'b0);
            ins_same[i] = ins_v && ev_q[i] && eh_q[i] == ins_req.hart && eb_q[i] == ins_bare && evt_q[i] == ins_virt &&
                em_q[i] == (ins_priv == 2'd3) && es_q[i] == ins_rsp.page_shift && evpn_q[i] == ins_vpn &&
                (ins_bare || asid) && (!ins_virt || evm_q[i] == g_vmid(ins_cx));
        end
    end

    // same > free > rr
    always_comb begin
        ins_full = 1;
        ins_pick = rr_q;
        for (int i = NENT - 1; i >= 0; i--)
            if(!ev_q[i]) begin
                ins_full = 0;
                ins_pick = i;
            end
        for (int i = NENT - 1; i >= 0; i--)
            if(ins_same[i]) begin
                ins_full = 0;
                ins_pick = i;
            end
    end

    assign ins_i = ins_pick[TLB_IDX_W-1:0];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                rr_q <= 0;
        else if(ins_v && ins_full) rr_q <= (rr_q + 1) % NENT;
    end

    // install after drop, it wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NENT; i++) ev_q[i] <= 0;
        else begin
            for (int i = 0; i < NENT; i++) if(inv_drop[i]) ev_q[i] <= 0;
            if(ins_v) ev_q[ins_i] <= 1;
        end
    end

    // key
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NENT; i++) begin
                eh_q[i]    <= 0;
                eb_q[i]    <= 0;
                em_q[i]    <= 0;
                evt_q[i]   <= 0;
                es1b_q[i]  <= 0;
                egb_q[i]   <= 0;
                evm_q[i]   <= 0;
                ea_q[i]    <= 0;
                es_q[i]    <= 0;
                emask_q[i] <= 0;
                evpn_q[i]  <= 0;
            end
        else if(ins_v) begin
            eh_q[ins_i]    <= ins_req.hart;
            eb_q[ins_i]    <= ins_bare;
            em_q[ins_i]    <= (ins_priv == 2'd3);
            evt_q[ins_i]   <= ins_virt;
            es1b_q[ins_i]  <= ins_s1b;
            egb_q[ins_i]   <= ins_virt && g_bare(ins_cx);
            evm_q[ins_i]   <= (ins_virt)? g_vmid(ins_cx) : 14'b0;
            ea_q[ins_i]    <= (ins_bare || ins_s1b)? 16'b0 : s1_asid(ins_cx, ins_virt);
            es_q[ins_i]    <= ins_rsp.page_shift;
            emask_q[ins_i] <= ins_mask;
            evpn_q[ins_i]  <= ins_vpn;
        end
    end

    // data
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < NENT; i++) begin
                eppn_q[i]  <= 0;
                ep_q[i]    <= 0;
                ep2_q[i]   <= 0;
                epma_q[i]  <= 0;
                ezero_q[i] <= 0;
                epp_q[i]   <= 0;
            end
        else if(ins_v) begin
            eppn_q[ins_i]  <= ins_rsp.pa[55:12] & ~ins_mask;
            ep_q[ins_i]    <= ins_rsp.perm;
            ep2_q[ins_i]   <= ins_rsp.s2_perm;
            epma_q[ins_i]  <= ins_rsp.pma;
            ezero_q[ins_i] <= ins_rsp.zero_ok;
            epp_q[ins_i]   <= ins_rsp.pmp_perm;
        end
    end

    // ========== Miss Slot Registers ==========
    // later one wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < NMISS; s++) ms_q[s] <= M_FREE;
        else begin
            if(mo_v_q && miss_ready_i)      ms_q[mo_i_q]                    <= M_SENT;
            if(miss_open && miss_pick >= 0) ms_q[miss_pick[MISS_IDX_W-1:0]] <= M_SENT;
            if(refill_hit)                  ms_q[refill_i]                  <= M_FREE;
            if(miss_go)                     ms_q[free_i]                    <= M_NEW;
        end
    end

    // fetch has no real uop id, so flush does not kill it
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < NMISS; s++) md_q[s] <= 0;
        else begin
            for (int s = 0; s < NMISS; s++)
                if(!IS_FETCH && ms_q[s] != M_FREE && !mr_q[s].nonspeculative && !mr_q[s].drain_on_flush &&
                   killed(mr_q[s].id.arch, ctrl_flush_i[mr_q[s].hart], ctrl_flush_valid_i[mr_q[s].hart]))
                    md_q[s] <= 1;
            if(refill_hit) md_q[refill_i] <= 0;
            if(miss_go)    md_q[free_i]   <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < NMISS; s++) mt_q[s] <= 0;
        else begin
            for (int s = 0; s < NMISS; s++)
                if(inv_go && ms_q[s] != M_FREE && mr_q[s].hart == invalidate_bits_i.hart) mt_q[s] <= 1;
            if(refill_hit) mt_q[refill_i] <= 0;
            if(miss_go)    mt_q[free_i]   <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < NMISS; s++) mr_q[s] <= '0;
        else if(miss_go) mr_q[free_i] <= q;
    end

    // ========== Invalidate ==========
    // kind 0 SFENCE.VMA (V=0) : V=0 entries
    // kind 1 HFENCE.VVMA / SFENCE.VMA (V=1) : VS-stage entries of this VMID
    // kind 2 HFENCE.GVMA : all entries of this VMID
    assign inv_go = invalidate_valid_i && invalidate_ready_o;

    always_comb begin
        neo_translation_invalidate_t v;
        logic [43:0] m;
        logic        same_va;
        logic        same_asid;
        logic        same_vmid;
        logic        drop;
        v = invalidate_bits_i;
        for (int i = 0; i < NENT; i++) begin
            m         = mask_of(es_q[i]);
            same_va   = v.all_va || (v.va[55:12] & ~m) == (evpn_q[i] & ~m);
            same_asid = v.all_asid || (!ep_q[i][4] && ea_q[i] == v.asid); //global不看asid
            same_vmid = v.all_vmid || evm_q[i] == v.vmid;
            if(!evt_q[i]) drop = v.kind == 2'd0 && (eb_q[i] || (same_va && same_asid));
            else          drop = v.kind != 2'd0 && same_vmid &&
                    (v.kind == 2'd2 || eb_q[i] || es1b_q[i] || (same_va && same_asid));
            inv_drop[i] = inv_go && ev_q[i] && eh_q[i] == v.hart && drop;
        end
    end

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

    assign invalidate_ready_o  = init_done_o && !iv_q;
    assign invalidated_valid_o = iv_q;
    assign invalidated_bits_o  = (iv_q)? iq_q : '0;

    // ========== Init / Quiesce / Flush ==========
    always_comb begin
        miss_busy = 0;
        for (int s = 0; s < NMISS; s++) if(ms_q[s] != M_FREE) miss_busy = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & {NEO_HARTS{!miss_busy && !rv_q && !iv_q && !mo_v_q}};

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
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_tlb_l1_checks.svh"
`endif
`endif

endmodule
