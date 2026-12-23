// =====================================================================
// File        : neo_ptw.sv
// Author      : Neo Tsai
// Description : Hardware page-table walker: Sv39 / Sv48 (plus Bare), Svnapot, Svpbmt,
//               Svade / Svadu (menvcfg.ADUE=0: A=0 or a write with D=0 gives a page
//               fault; ADUE=1: the walker sets A (and D for a write) with a
//               compare-and-set on the `atomic` port and re-evaluates the updated PTE,
//               a RETRY answer re-reads it). H extension: a request translated with
//               V=1 (the hart's own V, mstatus.MPRV with MPV, or an HLV / HSV request)
//               walks the VS-stage tables (vsatp, Sv39 / Sv48 / Bare) and the G-stage
//               tables (hgatp, Sv39x4 / Sv48x4 / Bare). Every VS-stage PTE address is
//               a guest-physical address that is first translated by a G-stage walk
//               (W_GSTART ... W_GDONE, purpose 0), and so is the final guest-physical
//               address (purpose 1). The G-stage walk reuses the PMP / line / evaluate
//               states with wgs_q = 1. G-stage failures raise guest page faults (20 /
//               21 / 23, htval = guest-physical address >> 2); VS-stage failures raise
//               ordinary page faults. The combined page size is the smaller of the two
//               stage sizes. A VS-stage A/D update needs a writable, dirty G-stage
//               mapping of the PTE page.
//               * walk     : 4 lanes, up to NW=8 walks in flight. A walk starts from
//               the live context[hart].
//               * pmp_*    : every PTE address is checked (8 bytes, read, must be
//               normal RAM) before it is read; the leaf is checked once more for the
//               original access with page_shift/pbmt (the response carries pma,
//               pmp_page_uniform and pmp_perm for the TLBs).
//               * line     : one READ_SHARED of the 64-byte line holding the PTE
//               (client 5, tag = walker index).
//               * walked   : tlb_rsp with page_shift, PTE permission bits, asid, pbmt.
//               Faults carry the cause and the virtual address as tval. STALE if the
//               context changed during the walk or an SFENCE of the hart was accepted
//               meanwhile (the TLBs then do not install the result).
//               * Private per-hart non-leaf/G-stage caches use registered queries and
//               fence generations.
//               * Started external operations always drain; stale walks return STALE
//               without new memory operations.
// Interface   : 4 walk lanes from the L2 TLB, 2 PMP lanes, 2 line lanes, 1 Svadu
//               atomic port, invalidate port.
// Note        : Two-stage walk: wl1_q keeps the VS-stage level while the
//               G-stage walk reuses wl_q.
// =====================================================================
module neo_ptw #(
    parameter int NW                = 8,
    parameter int CACHE_ENTRIES     = 16,
    // BARE_SHIFT (2026-12-12): an untranslated (Bare / M-mode) access is answered as one aligned 2^BARE_SHIFT page
    // (identity map) when PMP and PMA are uniform over it; otherwise the walker re-checks at 2 MiB and then 4 KiB. One TLB
    // entry then covers the whole Bare address space instead of one per 4 KiB page (XiangShan does not translate in Bare
    // at all; NEO keeps the cached PMP/PMA result). 12: the old 4 KiB Bare entries.
    parameter int BARE_SHIFT        = 30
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

    // ========== Walk Request / Answer ==========
    input  logic                                                walk_valid_i[0:3],
    input  neo_contract_types_pkg::neo_tlb_req_t                walk_bits_i[0:3],
    output logic                                                walk_ready_o[0:3],
    output logic                                                walked_valid_o[0:3],
    output neo_contract_types_pkg::neo_tlb_rsp_t                walked_bits_o[0:3],
    input  logic                                                walked_ready_i[0:3],

    // ========== Line Port ==========
    output logic                                                line_valid_o[0:1],
    output neo_contract_types_pkg::neo_line_req_t               line_bits_o[0:1],
    input  logic                                                line_ready_i[0:1],
    input  logic                                                line_response_valid_i[0:1],
    input  neo_contract_types_pkg::neo_line_rsp_t               line_response_bits_i[0:1],
    output logic                                                line_response_ready_o[0:1],

    // ========== Svadu Atomic ==========
    output logic                                                atomic_valid_o,
    output neo_contract_types_pkg::neo_mem_op_t                 atomic_bits_o,
    input  logic                                                atomic_ready_i,
    input  logic                                                atomic_result_valid_i,
    input  neo_contract_types_pkg::neo_result_t                 atomic_result_bits_i,
    output logic                                                atomic_result_ready_o,

    // ========== Invalidate ==========
    input  logic                                                invalidate_valid_i,
    input  neo_contract_types_pkg::neo_translation_invalidate_t invalidate_bits_i,
    output logic                                                invalidate_ready_o,
    output logic                                                invalidated_valid_o,
    output neo_contract_types_pkg::neo_order_rsp_t              invalidated_bits_o,
    input  logic                                                invalidated_ready_i,

    // ========== Context ==========
    input  neo_contract_types_pkg::neo_context_t                context_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== PMP ==========
    output logic                                                pmp_request_valid_o[0:1],
    output neo_contract_types_pkg::neo_pmp_req_t                pmp_request_bits_o[0:1],
    input  logic                                                pmp_request_ready_i[0:1],
    input  logic                                                pmp_response_valid_i[0:1],
    input  neo_contract_types_pkg::neo_tlb_rsp_t                pmp_response_bits_i[0:1],
    output logic                                                pmp_response_ready_o[0:1]
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_mmu_pkg::*;
    import neo_walk_cache_pkg::*;

    localparam int WI = $clog2(NW);

    // walker state
    localparam logic [4:0] W_IDLE       = 0;
    localparam logic [4:0] W_PMP        = 1;    // check the PTE address
    localparam logic [4:0] W_PMPW       = 2;
    localparam logic [4:0] W_LINE       = 3;    // read the PTE
    localparam logic [4:0] W_LINEW      = 4;
    localparam logic [4:0] W_EVAL       = 5;
    localparam logic [4:0] W_LPMP       = 6;    // check the final address
    localparam logic [4:0] W_LPMPW      = 7;
    localparam logic [4:0] W_DONE       = 8;
    localparam logic [4:0] W_CAS        = 10;   // write A / D
    localparam logic [4:0] W_CASW       = 11;
    localparam logic [4:0] W_GSTART     = 12;   // G-stage translate wgpa_q
    localparam logic [4:0] W_GDONE      = 13;
    localparam logic [4:0] W_APMP       = 14;   // check write before the CAS
    localparam logic [4:0] W_APMPW      = 15;
    localparam logic [4:0] W_PC         = 16;   // pointer PTE cache
    localparam logic [4:0] W_PCWAIT     = 17;
    localparam logic [4:0] W_GCACHE     = 18;   // G leaf cache
    localparam logic [4:0] W_GCACHEWAIT = 19;

    typedef enum logic [2:0] {
        B_STALE,
        B_ACCESS,       // Bare, address too big
        B_BARE,
        B_GFAULT,       // V=1 Bare, guest address too big
        B_GBARE,        // V=1 Bare, va = guest physical address
        B_PAGE,         // not canonical
        B_S1,
        B_VS
    } begin_t;

    // ========== Walkers ==========
    logic [4:0]      ws_q[0:NW-1];
    neo_tlb_req_t    wr_q[0:NW-1];
    neo_context_t    wc_q[0:NW-1];
    logic [15:0]     wepoch_q[0:NW-1];
    logic            wst_q[0:NW-1];         // stale
    neo_tlb_rsp_t    wrsp_q[0:NW-1];
    logic [2:0]      wl_q[0:NW-1];          // level
    logic [55:0]     wpe_q[0:NW-1];         // PTE address
    logic [63:0]     wpte_q[0:NW-1];
    logic [7:0]      wpte_attr_q[0:NW-1];
    logic [1:0]      wpte_pbmt_q[0:NW-1];
    logic [63:0]     wnew_q[0:NW-1];        // PTE with new A / D
    logic            wglobal_q[0:NW-1];
    logic            wcache_hit_q[0:NW-1];
    logic            wdirty_q[0:NW-1];      // D is not set yet
    // final address
    logic [55:0]     wpa_q[0:NW-1];
    logic [5:0]      wsh_q[0:NW-1];
    logic            wbig_q[0:NW-1];        // Bare page > 4K, can get smaller
    logic [7:0]      wperm_q[0:NW-1];
    logic [1:0]      wpbmt_q[0:NW-1];
    // two stage
    logic            wev_q[0:NW-1];         // V=1
    logic            wgs_q[0:NW-1];         // in the G-stage walk now
    logic            wgp_q[0:NW-1];         // G-stage for 0 : PTE address, 1 : final address
    logic            wgwrite_q[0:NW-1];     // G-stage for a PTE write
    logic [2:0]      wl1_q[0:NW-1];         //VS level備份
    logic [55:0]     wgpa_q[0:NW-1];        // guest physical address
    logic [55:0]     wgh_q[0:NW-1];         // G-stage answer : address, shift, perm, pbmt
    logic [5:0]      wgsh_q[0:NW-1];
    logic [7:0]      wgpm_q[0:NW-1];
    logic [1:0]      wgpbmt_q[0:NW-1];
    logic [7:0]      wgpmpte_q[0:NW-1];     // G-stage perm of the PTE page
    logic [7:0]      wgperm_q[0:NW-1];      // G-stage perm of the final page
    // ========== Fence ==========
    logic            fence_fire;
    logic [15:0]     epoch_q[0:NEO_HARTS-1];
    logic [NW-1:0]   stale;
    logic            iv_q;
    neo_order_rsp_t  iq_q;
    logic            busy;
    // ========== Start (per lane) ==========
    logic            begin_go[0:3];
    logic [WI-1:0]   begin_w[0:3];
    begin_t          begin_kind[0:3];
    neo_context_t    begin_c[0:3];
    logic            begin_ev[0:3];
    int              begin_levels[0:3];
    neo_tlb_rsp_t    begin_rsp[0:3];
    logic            begin_done[0:3];       // answer known already
    // ========== Pick ==========
    logic [WI-1:0]   query_rr_q;
    logic [WI-1:0]   fill_rr_q;
    logic [WI-1:0]   pmp_rr_q;
    logic [WI-1:0]   line_rr_q;
    logic [WI-1:0]   cas_rr_q;
    logic [WI-1:0]   out_rr_q;
    int              query_pick[0:1];
    int              fill_pick[0:1];
    int              pmp_pick[0:1];
    int              line_pick[0:1];
    int              cas_pick;
    int              out_pick[0:3];
    // ========== Walk Cache ==========
    logic            cache_qv[0:1];
    logic            cache_qr[0:1];
    walk_query_t     cache_q[0:1];
    logic            cache_av[0:1];
    logic            cache_ar[0:1];
    walk_answer_t    cache_a[0:1];
    logic            cache_fv[0:1];
    walk_fill_t      cache_f[0:1];
    logic [WI-1:0]   ca_w[0:1];
    logic            ca_pc_hit[0:1];
    logic            ca_pc_miss[0:1];
    logic            ca_g_hit[0:1];
    logic            ca_g_miss[0:1];
    logic            ca_g_clean[0:1];       // page not dirty yet, a store waits for it
    // ========== PMP / Line / CAS ==========
    logic            pv_q[0:1];
    neo_pmp_req_t    pb_q[0:1];
    neo_pmp_req_t    pmp_req[0:1];
    logic [WI-1:0]   pr_w[0:1];
    logic            pr_fault[0:1];
    logic            pr_pte_ok[0:1];
    logic            pr_write_ok[0:1];
    logic            pr_shrink[0:1];
    logic            pr_final[0:1];
    neo_tlb_rsp_t    pr_rsp[0:1];
    logic            lv_q[0:1];
    neo_line_req_t   lb_q[0:1];
    neo_line_req_t   line_req[0:1];
    logic [WI-1:0]   lr_w[0:1];
    logic            lr_retry[0:1];
    logic            lr_fault[0:1];
    logic            lr_ok[0:1];
    logic            cav_q;
    neo_mem_op_t     cab_q;
    neo_mem_op_t     cas_op;
    logic [NEO_HARTS-1:0] casy_q;           // hart has a CAS in flight
    logic [WI-1:0]   cas_w;
    logic            cas_ok;
    logic            cas_retry;
    logic            cas_fault;
    // ========== PTE Evaluate (per walker) ==========
    int              g_top[0:NW-1];         // first level of the G-stage walk
    logic [1:0]      g_acc[0:NW-1];         // access seen by the G-stage
    logic            g_set_d[0:NW-1];
    logic [7:0]      ev_perm[0:NW-1];
    int              ev_shift[0:NW-1];
    logic [55:0]     ev_pa[0:NW-1];
    logic [55:0]     ev_table[0:NW-1];
    logic [63:0]     ev_new[0:NW-1];
    neo_tlb_rsp_t    ev_rsp[0:NW-1];
    logic            ev_fault[0:NW-1];
    logic            ev_gwrite[0:NW-1];     // PTE write needs a G-stage write check first
    logic            ev_write[0:NW-1];
    logic            ev_leaf[0:NW-1];
    logic            ev_next[0:NW-1];
    logic            ev_clean[0:NW-1];
    // ========== Output ==========
    logic            ov_q[0:3];
    neo_tlb_rsp_t    ob_q[0:3];
    neo_tlb_rsp_t    out_rsp[0:3];

    // ========== Helpers ==========
    // first one from start, -1 = none
    function automatic int pick_rr(input logic [NW-1:0] want, input logic [WI-1:0] start);
        int pick;
        int w;
        pick = -1;
        for (int off = 0; off < NW; off++) begin
            w = (int'(start) + off) % NW;
            if(pick < 0 && want[w[WI-1:0]]) pick = w;
        end
        return pick;
    endfunction

    function automatic logic [55:0] pte_addr(input logic [55:0] a, input logic [63:0] va, input int lvl);
        return a + 56'(((va >> (12 + 9 * lvl)) & 64'h1ff) * 8);
    endfunction

    //G root index 11 bit
    function automatic logic [55:0] pte_addr_g(input logic [55:0] a, input logic [55:0] gpa, input int lvl, input int top);
        logic [10:0] idx;
        idx = 11'((gpa >> (12 + 9 * lvl)) & ((lvl == top)? 56'h7ff : 56'h1ff));
        return a + 56'(idx) * 56'd8;
    endfunction

    function automatic neo_tlb_rsp_t fault_rsp(input neo_tlb_req_t r, input logic [15:0] cv,
                                               input logic [63:0] cause, input logic ev = 0);
        neo_tlb_rsp_t x;
        x             = '0;
        x.tag         = r.tag;
        x.status      = NEO_STATUS_FAULT;
        x.ctx_version = cv;
        x.fault.valid = 1;
        x.fault.cause = cause;
        x.fault.tval  = r.va;
        x.fault.gva   = r.hv || ev;
        return x;
    endfunction

    // guest page fault : tval = guest va, htval = guest pa >> 2
    function automatic neo_tlb_rsp_t gfault_rsp(input neo_tlb_req_t r, input logic [15:0] cv, input logic [55:0] gpa);
        neo_tlb_rsp_t x;
        x             = fault_rsp(r, cv, guest_fault_cause(r.access));
        x.fault.htval = {10'b0, gpa[55:2]};
        x.fault.gva   = 1;
        return x;
    endfunction

    function automatic neo_tlb_rsp_t stale_rsp(input neo_tlb_req_t r, input logic [15:0] cv);
        neo_tlb_rsp_t x;
        x             = '0;
        x.tag         = r.tag;
        x.status      = NEO_STATUS_STALE;
        x.ctx_version = cv;
        return x;
    endfunction

    // access fault of walker w
    function automatic neo_tlb_rsp_t walker_fault(input logic [WI-1:0] w);
        return fault_rsp(wr_q[w], wc_q[w].ctx_version, access_fault_cause(wr_q[w].access), wev_q[w]);
    endfunction

    function automatic walk_query_t cache_query(input logic [WI-1:0] w, input logic guest_);
        walk_query_t  q;
        neo_context_t c;
        c                = wc_q[w];
        q                = '0;
        q.tag            = 8'(w);
        q.generation     = wepoch_q[w];
        q.key.hart       = wr_q[w].hart;
        q.key.guest      = guest_;
        q.key.stage      = (guest_ || wgs_q[w])? 2'd2 : (wev_q[w] ? 2'd1 : 2'd0);
        q.key.level      = (guest_)? 3'd0 : wl_q[w];
        q.key.address    = (guest_)? wgpa_q[w] : wpe_q[w];
        q.key.root       = (guest_ || wgs_q[w])? c.hgatp : (wev_q[w] ? c.vsatp : c.satp);
        q.key.root2      = (!guest_ && !wgs_q[w] && wev_q[w])? c.hgatp : 64'b0;
        q.key.policy     = {c.menvcfg[62:61], c.henvcfg[62:61]};
        return q;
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

    // ========== Fence ==========
    assign invalidate_ready_o  = init_done_o && !iv_q;
    assign fence_fire          = invalidate_valid_i && invalidate_ready_o;
    assign invalidated_valid_o = iv_q;
    assign invalidated_bits_o  = (iv_q)? iq_q : '0;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                  iv_q <= 0;
        else if(fence_fire)          iv_q <= 1;
        else if(invalidated_ready_i) iv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) iq_q <= '0;
        else if(fence_fire) begin
            iq_q        <= '0;
            iq_q.tag    <= invalidate_bits_i.transaction;
            iq_q.status <= NEO_STATUS_OK;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++) epoch_q[h] <= 0;
        end
        else if(fence_fire) epoch_q[invalidate_bits_i.hart] <= epoch_q[invalidate_bits_i.hart] + 16'd1;
    end

    //fence or ctx換了
    always_comb begin
        for (int w = 0; w < NW; w++)
            stale[w] = wst_q[w] || wepoch_q[w] != epoch_q[wr_q[w].hart] ||
                wc_q[w].ctx_version != context_i[wr_q[w].hart].ctx_version ||
                (fence_fire && wr_q[w].hart == invalidate_bits_i.hart);
    end

    // ========== Start : lane -> free walker ==========
    always_comb begin
        logic [NW-1:0] taken;
        int            pick;
        taken = '0;
        for (int l = 0; l < 4; l++) begin
            pick = -1;
            for (int w = 0; w < NW; w++) if(pick < 0 && ws_q[w] == W_IDLE && !taken[w]) pick = w;
            walk_ready_o[l] = init_done_o && pick >= 0;
            begin_go[l]     = walk_valid_i[l] && walk_ready_o[l];
            begin_w[l]      = pick[WI-1:0];
            if(begin_go[l]) taken[pick[WI-1:0]] = 1;
        end
    end

    // what kind of walk
    always_comb begin
        neo_tlb_req_t r;
        neo_context_t c;
        logic [1:0]   ep;
        for (int l = 0; l < 4; l++) begin
            r               = walk_bits_i[l];
            c               = context_i[r.hart];
            ep              = eff_priv_h(c, r.access, r.hv);
            begin_c[l]      = c;
            begin_ev[l]     = eff_virt(c, r.access, r.hv);
            begin_levels[l] = s1_levels(c, begin_ev[l]);
            if(r.ctx_version != c.ctx_version)              begin_kind[l] = B_STALE;
            else if(is_bare_h(c, r.access, r.hv))           begin_kind[l] = (r.va[63:56] != 8'b0)? B_ACCESS : B_BARE;
            else if(begin_ev[l] && s1_bare(c, 1'b1, ep)) begin_kind[l] = (gpa_ok(c, r.va))? B_GBARE : B_GFAULT;
            else if(!canonical(r.va, begin_levels[l]))      begin_kind[l] = B_PAGE;
            else                                            begin_kind[l] = (begin_ev[l])? B_VS : B_S1;
        end
    end

    always_comb begin
        neo_tlb_req_t r;
        logic [15:0]  cv;
        for (int l = 0; l < 4; l++) begin
            r             = walk_bits_i[l];
            cv            = begin_c[l].ctx_version;
            begin_done[l] = 1;
            case (begin_kind[l])
                B_STALE:  begin_rsp[l] = stale_rsp(r, cv);
                B_ACCESS: begin_rsp[l] = fault_rsp(r, cv, access_fault_cause(r.access), begin_ev[l]);
                B_GFAULT: begin_rsp[l] = gfault_rsp(r, cv, r.va[55:0]);
                B_PAGE:   begin_rsp[l] = fault_rsp(r, cv, page_fault_cause(r.access), begin_ev[l]);
                default: begin
                    begin_rsp[l]  = '0;
                    begin_done[l] = 0;
                end
            endcase
        end
    end

    // ----- written only at start -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int w = 0; w < NW; w++) begin
                wr_q[w]     <= '0;
                wc_q[w]     <= '0;
                wepoch_q[w] <= 0;
                wev_q[w]    <= 0;
            end
        else
            for (int l = 0; l < 4; l++)
                if(begin_go[l]) begin
                    wr_q[begin_w[l]]     <= walk_bits_i[l];
                    wc_q[begin_w[l]]     <= ptw_snapshot(begin_c[l]);
                    wepoch_q[begin_w[l]] <= epoch_q[walk_bits_i[l].hart];
                    wev_q[begin_w[l]]    <= begin_ev[l];
                end
    end

    // ========== Walk Cache ==========
    neo_walk_cache #(
        .ENTRIES (CACHE_ENTRIES)
    ) u_walk_cache (
        .clk_i,
        .rst_ni,
        .query_valid_i     (cache_qv),
        .query_i           (cache_q),
        .query_ready_o     (cache_qr),
        .answer_valid_o    (cache_av),
        .answer_o          (cache_a),
        .answer_ready_i    (cache_ar),
        .fill_valid_i      (cache_fv),
        .fill_i            (cache_f),
        .invalidate_i      (fence_fire),
        .invalidate_bits_i
    );

    // ----- query -----
    // a query stays until it is taken, also over a fence. The walker waits for the answer
    always_comb begin
        logic [NW-1:0] want;
        for (int w = 0; w < NW; w++) want[w] = !stale[w] && (ws_q[w] inside {W_PC, W_GCACHE});
        for (int p = 0; p < 2; p++) begin
            query_pick[p] = -1;
            if(!cache_qv[p] || cache_qr[p]) query_pick[p] = pick_rr(want, query_rr_q);
            if(query_pick[p] >= 0) want[query_pick[p][WI-1:0]] = 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) query_rr_q <= 0;
        else
            for (int p = 0; p < 2; p++) if(query_pick[p] >= 0) query_rr_q <= WI'((query_pick[p] + 1) % NW);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) cache_qv[p] <= 0;
        else
            for (int p = 0; p < 2; p++) if(!cache_qv[p] || cache_qr[p]) cache_qv[p] <= query_pick[p] >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) cache_q[p] <= '0;
        else
            for (int p = 0; p < 2; p++)
                if(query_pick[p] >= 0)
                    cache_q[p] <= cache_query(query_pick[p][WI-1:0], ws_q[query_pick[p][WI-1:0]] == W_GCACHE);
    end

    // ----- answer -----
    always_comb begin
        logic         usable;
        logic [7:0]   pm;
        neo_context_t c;
        neo_tlb_req_t r;
        for (int p = 0; p < 2; p++) begin
            cache_ar[p]   = 1;
            ca_w[p]       = cache_a[p].tag[WI-1:0];
            c             = wc_q[ca_w[p]];
            r             = wr_q[ca_w[p]];
            pm            = cache_a[p].value.perm;
            usable        = pm[5] && (!g_set_d[ca_w[p]] || pm[6]) &&
                perm_ok((c.menvcfg[61] && !g_set_d[ca_w[p]])? (pm | 8'h40) : pm, g_acc[ca_w[p]], 2'd0, 1'(0), c.status[19]);
            ca_pc_hit[p]  = 0;
            ca_pc_miss[p] = 0;
            ca_g_hit[p]   = 0;
            ca_g_miss[p]  = 0;
            if(cache_av[p] && int'(cache_a[p].tag) < NW) begin
                ca_pc_hit[p]  = ws_q[ca_w[p]] == W_PCWAIT && cache_a[p].hit && !stale[ca_w[p]];
                ca_pc_miss[p] = ws_q[ca_w[p]] == W_PCWAIT && !(cache_a[p].hit && !stale[ca_w[p]]);
                ca_g_hit[p]   = ws_q[ca_w[p]] == W_GCACHEWAIT && cache_a[p].hit && usable && !stale[ca_w[p]];
                ca_g_miss[p]  = ws_q[ca_w[p]] == W_GCACHEWAIT && !(cache_a[p].hit && usable && !stale[ca_w[p]]);
            end
            ca_g_clean[p] = ca_g_hit[p] && c.menvcfg[61] && wgp_q[ca_w[p]] && r.access >= ACC_WRITE && !r.cbo && !pm[6] &&
                !r.nonspeculative;
        end
    end

    // ----- fill -----
    // pointer PTE and G leaf. Only a hint, the walk never waits for it
    always_comb begin
        logic [NW-1:0] want;
        logic          pointer_;
        logic          guest_;
        for (int w = 0; w < NW; w++) begin
            pointer_ = ws_q[w] == W_EVAL && !wcache_hit_q[w] && pointer_pte(wpte_q[w], wl_q[w]);
            guest_   = ws_q[w] == W_GDONE && wgs_q[w] && wgpm_q[w][5] && page_mask(wgsh_q[w]) != 0;
            want[w]  = !stale[w] && wpte_attr_q[w] == 0 && (pointer_ || guest_);
        end
        for (int p = 0; p < 2; p++) begin
            fill_pick[p] = pick_rr(want, fill_rr_q);
            if(fill_pick[p] >= 0) want[fill_pick[p][WI-1:0]] = 0;
        end
    end

    always_comb begin
        logic [WI-1:0] w;
        logic          guest_;
        for (int p = 0; p < 2; p++) begin
            w           = fill_pick[p][WI-1:0];
            guest_      = ws_q[w] == W_GDONE;
            cache_fv[p] = fill_pick[p] >= 0;
            cache_f[p]  = '0;
            if(cache_fv[p]) cache_f[p].query = cache_query(w, guest_);
            if(cache_fv[p] && guest_) begin
                cache_f[p].value.pa    = wgh_q[w];
                cache_f[p].value.shift = wgsh_q[w];
                cache_f[p].value.perm  = wgpm_q[w];
                cache_f[p].value.pbmt  = wgpbmt_q[w];
            end
            else if(cache_fv[p]) cache_f[p].value.pte = wpte_q[w];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) fill_rr_q <= 0;
        else if(cache_fv[0] || cache_fv[1])
            fill_rr_q <= WI'((int'(cache_f[$unsigned(1'(cache_fv[1] ? 1 : 0))].query.tag) + 1) % NW);
    end

    // ========== PMP ==========
    // PTE address (read), PTE address (write A/D), final address
    always_comb begin
        logic [NW-1:0] want;
        for (int w = 0; w < NW; w++) want[w] = !stale[w] && (ws_q[w] inside {W_PMP, W_LPMP, W_APMP});
        for (int l = 0; l < 2; l++) begin
            pmp_pick[l] = -1;
            if(!pv_q[l] || pmp_request_ready_i[l]) pmp_pick[l] = pick_rr(want, pmp_rr_q);
            if(pmp_pick[l] >= 0) want[pmp_pick[l][WI-1:0]] = 0;
        end
    end

    always_comb begin
        logic [WI-1:0] w;
        for (int l = 0; l < 2; l++) begin
            w                      = pmp_pick[l][WI-1:0];
            pmp_req[l]             = '0;
            pmp_req[l].tag         = 32'(pmp_pick[l]);
            pmp_req[l].hart        = wr_q[w].hart;
            pmp_req[l].ctx_version = wr_q[w].ctx_version;
            pmp_req[l].hv          = wr_q[w].hv;
            if(ws_q[w] == W_LPMP) begin
                pmp_req[l].pa         = wpa_q[w];
                pmp_req[l].size       = wr_q[w].size;
                pmp_req[l].access     = wr_q[w].access;
                pmp_req[l].pbmt       = wpbmt_q[w];
                pmp_req[l].page_shift = wsh_q[w];
                pmp_req[l].cbo        = wr_q[w].cbo;
                pmp_req[l].cbo_zero   = wr_q[w].cbo_zero;
            end
            else begin
                pmp_req[l].pa     = wpe_q[w];
                pmp_req[l].size   = 3'd3;
                pmp_req[l].access = (ws_q[w] == W_APMP)? ACC_WRITE : ACC_READ;
                pmp_req[l].pbmt   = (wgs_q[w])? 2'b0 : wpte_pbmt_q[w];
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) pmp_rr_q <= 0;
        else
            for (int l = 0; l < 2; l++) if(pmp_pick[l] >= 0) pmp_rr_q <= WI'((pmp_pick[l] + 1) % NW);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) pv_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++) if(!pv_q[l] || pmp_request_ready_i[l]) pv_q[l] <= pmp_pick[l] >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) pb_q[l] <= '0;
        else
            for (int l = 0; l < 2; l++) if(pmp_pick[l] >= 0) pb_q[l] <= pmp_req[l];
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            pmp_request_valid_o[l]  = pv_q[l];
            pmp_request_bits_o[l]   = (pv_q[l])? pb_q[l] : '0;
            pmp_response_ready_o[l] = 1;
        end
    end

    // ----- answer -----
    // PTE has to be in normal memory (pma 0 / 2)
    always_comb begin
        logic good;
        logic pte_check;
        logic final_check;
        for (int l = 0; l < 2; l++) begin
            pr_w[l]        = pmp_response_bits_i[l].tag[WI-1:0];
            good           = pmp_response_bits_i[l].status == NEO_STATUS_OK && (pmp_response_bits_i[l].pma inside {8'd0, 8'd2});
            pte_check      = pmp_response_valid_i[l] && (ws_q[pr_w[l]] inside {W_PMPW, W_APMPW});
            final_check    = pmp_response_valid_i[l] && ws_q[pr_w[l]] == W_LPMPW;
            pr_fault[l]    = pte_check && !good;
            pr_pte_ok[l]   = pte_check && good && ws_q[pr_w[l]] == W_PMPW;
            pr_write_ok[l] = pte_check && good && ws_q[pr_w[l]] == W_APMPW;
            // Bare page not uniform, try 2M, then 4K
            pr_shrink[l]   = final_check && wbig_q[pr_w[l]] && pmp_response_bits_i[l].status == NEO_STATUS_OK &&
                !pmp_response_bits_i[l].pmp_page_uniform;
            pr_final[l]    = final_check && !pr_shrink[l];
        end
    end

    always_comb begin
        logic [WI-1:0] w;
        for (int l = 0; l < 2; l++) begin
            w         = pr_w[l];
            pr_rsp[l] = '0;
            if(pmp_response_bits_i[l].status != NEO_STATUS_OK) pr_rsp[l] = walker_fault(w);
            else begin
                pr_rsp[l].tag              = wr_q[w].tag;
                pr_rsp[l].status           = NEO_STATUS_OK;
                pr_rsp[l].pa               = wpa_q[w];
                pr_rsp[l].pma              = pmp_response_bits_i[l].pma;
                pr_rsp[l].zero_ok          = pmp_response_bits_i[l].zero_ok;
                pr_rsp[l].ctx_version      = wc_q[w].ctx_version;
                pr_rsp[l].page_shift       = wsh_q[w];
                pr_rsp[l].perm             = wperm_q[w];
                pr_rsp[l].pbmt             = wpbmt_q[w];
                pr_rsp[l].asid             = s1_asid(wc_q[w], wev_q[w]);
                pr_rsp[l].pmp_page_uniform = pmp_response_bits_i[l].pmp_page_uniform;
                pr_rsp[l].pmp_perm         = pmp_response_bits_i[l].pmp_perm;
                pr_rsp[l].dirty_deferred   = wdirty_q[w];
                if(wev_q[w]) begin
                    pr_rsp[l].virt    = 1;
                    pr_rsp[l].vmid    = g_vmid(wc_q[w]);
                    pr_rsp[l].s2_perm = wgperm_q[w];
                end
            end
        end
    end

    // ========== Line Read ==========
    always_comb begin
        logic [NW-1:0] want;
        for (int w = 0; w < NW; w++) want[w] = !stale[w] && ws_q[w] == W_LINE;
        for (int l = 0; l < 2; l++) begin
            line_pick[l] = -1;
            if(!lv_q[l] || line_ready_i[l]) line_pick[l] = pick_rr(want, line_rr_q);
            if(line_pick[l] >= 0) want[line_pick[l][WI-1:0]] = 0;
        end
    end

    always_comb begin
        logic [WI-1:0] w;
        for (int l = 0; l < 2; l++) begin
            w                      = line_pick[l][WI-1:0];
            line_req[l]            = '0;
            line_req[l].tag        = 16'(line_pick[l]);
            line_req[l].client     = 4'd5;
            line_req[l].op         = (wpte_attr_q[w] == 2)? NEO_LINE_OP_READ_NC : NEO_LINE_OP_READ_SHARED;
            line_req[l].attributes = wpte_attr_q[w];
            line_req[l].pa         = {wpe_q[w][55:6], 6'b0};
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) line_rr_q <= 0;
        else
            for (int l = 0; l < 2; l++) if(line_pick[l] >= 0) line_rr_q <= WI'((line_pick[l] + 1) % NW);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) lv_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++) if(!lv_q[l] || line_ready_i[l]) lv_q[l] <= line_pick[l] >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) lb_q[l] <= '0;
        else
            for (int l = 0; l < 2; l++) if(line_pick[l] >= 0) lb_q[l] <= line_req[l];
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            line_valid_o[l]          = lv_q[l];
            line_bits_o[l]           = (lv_q[l])? lb_q[l] : '0;
            line_response_ready_o[l] = 1;
        end
    end

    always_comb begin
        logic hit;
        logic again;
        for (int l = 0; l < 2; l++) begin
            lr_w[l]     = line_response_bits_i[l].tag[WI-1:0];
            hit         = line_response_valid_i[l] && ws_q[lr_w[l]] == W_LINEW;
            again       = line_response_bits_i[l].status inside {NEO_STATUS_RETRY, NEO_STATUS_STALE};
            lr_retry[l] = hit && again;
            lr_ok[l]    = hit && !again && line_response_bits_i[l].status == NEO_STATUS_OK;
            lr_fault[l] = hit && !again && line_response_bits_i[l].status != NEO_STATUS_OK;
        end
    end

    // ========== PTE A / D Write ==========
    // compare and set, one for each hart
    always_comb begin
        logic [NW-1:0] want;
        for (int w = 0; w < NW; w++) want[w] = !stale[w] && ws_q[w] == W_CAS && !casy_q[wr_q[w].hart];
        cas_pick = -1;
        if(!cav_q || atomic_ready_i) cas_pick = pick_rr(want, cas_rr_q);
    end

    always_comb begin
        logic [WI-1:0] w;
        w                      = cas_pick[WI-1:0];
        cas_op                 = '0;
        cas_op.op.id.arch.hart = wr_q[w].hart;
        cas_op.op.insn         = {5'd31, 27'b0}; //CAS
        cas_op.op.mem_size     = 3'd3;
        cas_op.attributes      = wpte_attr_q[w];
        cas_op.pa              = wpe_q[w];
        cas_op.data            = 128'({64'b0, wpte_q[w], wnew_q[w]});
        cas_op.byte_enable     = 16'h00ff;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                       cav_q <= 0;
        else if(!cav_q || atomic_ready_i) cav_q <= cas_pick >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            cab_q    <= '0;
            cas_rr_q <= 0;
        end
        else if(cas_pick >= 0) begin
            cab_q    <= cas_op;
            cas_rr_q <= WI'((cas_pick + 1) % NW);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) casy_q <= 0;
        else begin
            if(cas_pick >= 0)         casy_q[wr_q[cas_pick[WI-1:0]].hart]         <= 1;
            if(atomic_result_valid_i) casy_q[atomic_result_bits_i.id.arch.hart] <= 0;
        end
    end

    assign atomic_valid_o        = cav_q;
    assign atomic_bits_o         = (cav_q)? cab_q : '0;
    assign atomic_result_ready_o = 1;

    always_comb begin
        int   pw;
        logic again;
        pw = -1;
        for (int w = 0; w < NW; w++)
            if(pw < 0 && ws_q[w] == W_CASW && wr_q[w].hart == atomic_result_bits_i.id.arch.hart) pw = w;
        again     = atomic_result_bits_i.status inside {NEO_STATUS_RETRY, NEO_STATUS_STALE};
        cas_w     = pw[WI-1:0];
        cas_ok    = atomic_result_valid_i && pw >= 0 && atomic_result_bits_i.status == NEO_STATUS_OK;
        cas_retry = atomic_result_valid_i && pw >= 0 && again;
        cas_fault = atomic_result_valid_i && pw >= 0 && atomic_result_bits_i.status != NEO_STATUS_OK && !again;
    end

    // ========== PTE Evaluate ==========
    // access of the G-stage : the final page uses the real access, the PTE page is a read (or write for A/D)
    always_comb begin
        neo_tlb_req_t r;
        for (int w = 0; w < NW; w++) begin
            r        = wr_q[w];
            g_top[w] = g_levels(wc_q[w]) - 1;
            if(wgp_q[w]) g_acc[w] = (r.hx)? ACC_FETCH : (r.cbo ? ACC_READ : r.access); // HLVX needs execute
            else         g_acc[w] = (wgwrite_q[w])? ACC_WRITE : ACC_READ;
            g_set_d[w] = g_acc[w] >= ACC_WRITE && (!r.cbo || !wgp_q[w]) && (wgwrite_q[w] || r.nonspeculative);
        end
    end

    always_comb begin
        neo_tlb_req_t r;
        neo_context_t c;
        logic [63:0]  pte;
        logic [43:0]  ppn;
        logic [1:0]   ep;
        logic [1:0]   facc;
        logic [7:0]   pm;
        logic [55:0]  low;          // offset in the page
        int           lvl;
        logic         ev;
        logic         pbmte;
        logic         adue;
        logic         invalid;
        logic         leaf;
        logic         bad_pointer;
        logic         bad_leaf;
        logic         set_d;
        logic         need_write;
        for (int w = 0; w < NW; w++) begin
            r     = wr_q[w];
            c     = wc_q[w];
            pte   = wpte_q[w];
            ppn   = pte[53:10];
            lvl   = int'(wl_q[w]);
            ev    = wev_q[w];
            ep    = eff_priv_h(c, r.access, r.hv);
            facc  = (r.hx)? ACC_FETCH : (r.cbo ? ACC_READ : r.access);
            pbmte = (ev && !wgs_q[w])? c.henvcfg[62] : c.menvcfg[62];
            adue  = (ev && !wgs_q[w])? c.henvcfg[61] : c.menvcfg[61];
            // ----- type -----
            invalid     = !pte[0] || (!pte[1] && pte[2]) || pte[60:54] != 7'b0;
            leaf        = pte[1] || pte[3];
            bad_pointer = pte[7:6] != 2'b0 || pte[4] || pte[63] || pte[62:61] != 2'b0 || lvl == 0;
            // ----- leaf -----
            pm = {1'b0, pte[7], pte[6], pte[5] | (!wgs_q[w] && wglobal_q[w]), pte[4], pte[3], pte[2], pte[1]};
            bad_leaf = (pte[62:61] != 2'b0 && !pbmte) || pte[62:61] == 2'b11;
            if(pte[63]) begin // Svnapot, only 64K
                if(lvl != 0 || ppn[3:0] != 4'b1000) bad_leaf = 1;
            end
            else if(lvl > 0 && (ppn & ((44'd1 << (9 * lvl)) - 44'd1)) != 44'd0) bad_leaf = 1;
            if(wgs_q[w]) begin
                if(!perm_ok(adue ? (pm | 8'h60) : pm, g_acc[w], 2'd0, 1'b0, c.status[19])) bad_leaf = 1;
            end
            else if(!perm_ok(
                    adue ? (pm | 8'h60) : pm,
                    facc,
                    ep,
                    ev ? c.vsstatus[18] : c.status[18],
                    ev ? (c.vsstatus[19] | c.status[19]) : c.status[19]
                ))
                bad_leaf = 1;
            // ----- A / D -----
            // A can be speculative, D only at the ROB head
            set_d      = (wgs_q[w])? g_set_d[w] : (r.access >= 2'd2 && !r.cbo && r.nonspeculative);
            need_write = adue && (!pm[5] || (set_d && !pm[6]));
            // ----- result -----
            ev_perm[w]   = pm;
            ev_shift[w]  = (pte[63])? 16 : 12 + 9 * lvl;
            low          = (56'd1 << ev_shift[w]) - 56'd1;
            ev_pa[w]     = ({ppn, 12'b0} & ~low) | ((wgs_q[w] ? wgpa_q[w] : r.va[55:0]) & low);
            ev_table[w]  = {ppn, 12'b0};
            ev_new[w]    = pte | 64'h40 | ((set_d)? 64'h80 : 64'h0);
            ev_rsp[w]    = (wgs_q[w])? gfault_rsp(r, c.ctx_version, wgpa_q[w]) :
                fault_rsp(r, c.ctx_version, page_fault_cause(r.access), ev);
            ev_fault[w]  = ws_q[w] == W_EVAL && (invalid || (leaf ? bad_leaf : bad_pointer));
            ev_next[w]   = ws_q[w] == W_EVAL && !invalid && !leaf && !bad_pointer;
            ev_leaf[w]   = ws_q[w] == W_EVAL && !invalid && leaf && !bad_leaf && !need_write;
            ev_gwrite[w] = ws_q[w] == W_EVAL && !invalid && leaf && !bad_leaf && need_write &&
                !wgs_q[w] && ev && !(wgpmpte_q[w][1] && wgpmpte_q[w][6]);
            ev_write[w]  = ws_q[w] == W_EVAL && !invalid && leaf && !bad_leaf && need_write && !ev_gwrite[w];
            ev_clean[w]  = ev_leaf[w] && adue && (!wgs_q[w] || wgp_q[w]) && r.access >= 2'd2 && !r.cbo && !pm[6] &&
                !r.nonspeculative;
        end
    end

    // ========== Walker State ==========
    // order = section order, a stale walker goes to DONE when nothing is in flight
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) ws_q[w] <= W_IDLE;
        end
        else begin
            // ----- walk cache -----
            for (int p = 0; p < 2; p++)
                if(query_pick[p] >= 0)
                    ws_q[query_pick[p][WI-1:0]] <= (ws_q[query_pick[p][WI-1:0]] == W_PC)? W_PCWAIT : W_GCACHEWAIT;
            for (int p = 0; p < 2; p++) begin
                if(ca_pc_hit[p])       ws_q[ca_w[p]] <= W_EVAL;
                else if(ca_pc_miss[p]) ws_q[ca_w[p]] <= W_LINE;
                else if(ca_g_hit[p])   ws_q[ca_w[p]] <= W_GDONE;
                else if(ca_g_miss[p])  ws_q[ca_w[p]] <= W_PMP;
            end
            // ----- start -----
            for (int l = 0; l < 4; l++)
                if(begin_go[l]) begin
                    if(begin_done[l])                                  ws_q[begin_w[l]] <= W_DONE;
                    else if(begin_kind[l] == B_BARE)                   ws_q[begin_w[l]] <= W_LPMP;
                    else if(begin_kind[l] inside {B_GBARE, B_VS}) ws_q[begin_w[l]] <= W_GSTART;
                    else                                               ws_q[begin_w[l]] <= W_PMP;
                end
            // ----- G-stage -----
            for (int w = 0; w < NW; w++) begin
                if(ws_q[w] == W_GSTART && !gpa_ok(wc_q[w], {8'b0, wgpa_q[w]})) ws_q[w] <= W_DONE;
                else if(ws_q[w] == W_GSTART)                                    ws_q[w] <= (g_bare(wc_q[w]))? W_GDONE : W_GCACHE;
                else if(ws_q[w] == W_GDONE)                                     ws_q[w] <= (wgp_q[w])? W_LPMP : W_PMP;
            end
            // ----- request sent -----
            for (int l = 0; l < 2; l++)
                if(pmp_pick[l] >= 0) begin
                    if(ws_q[pmp_pick[l][WI-1:0]] == W_PMP)       ws_q[pmp_pick[l][WI-1:0]] <= W_PMPW;
                    else if(ws_q[pmp_pick[l][WI-1:0]] == W_APMP) ws_q[pmp_pick[l][WI-1:0]] <= W_APMPW;
                    else                                         ws_q[pmp_pick[l][WI-1:0]] <= W_LPMPW;
                end
            for (int l = 0; l < 2; l++) if(line_pick[l] >= 0) ws_q[line_pick[l][WI-1:0]] <= W_LINEW;
            // ----- answer -----
            for (int l = 0; l < 2; l++) begin
                if(pr_fault[l] || pr_final[l]) ws_q[pr_w[l]] <= W_DONE;
                else if(pr_pte_ok[l])
                    ws_q[pr_w[l]] <= (pmp_response_bits_i[l].pma == 0 && wl_q[pr_w[l]] != 0)? W_PC : W_LINE;
                else if(pr_write_ok[l])        ws_q[pr_w[l]] <= W_CAS;
                else if(pr_shrink[l])          ws_q[pr_w[l]] <= W_LPMP;
            end
            if(cas_pick >= 0)  ws_q[cas_pick[WI-1:0]] <= W_CASW;
            if(cas_ok)         ws_q[cas_w] <= W_EVAL;
            else if(cas_retry) ws_q[cas_w] <= W_LINE;
            else if(cas_fault) ws_q[cas_w] <= W_DONE;
            for (int l = 0; l < 2; l++) begin
                if(lr_retry[l])      ws_q[lr_w[l]] <= W_LINE;
                else if(lr_fault[l]) ws_q[lr_w[l]] <= W_DONE;
                else if(lr_ok[l])    ws_q[lr_w[l]] <= W_EVAL;
            end
            // ----- evaluate -----
            for (int w = 0; w < NW; w++) begin
                if(ev_fault[w])       ws_q[w] <= W_DONE;
                else if(ev_gwrite[w]) ws_q[w] <= W_GSTART;
                else if(ev_write[w])  ws_q[w] <= W_APMP;
                else if(ev_leaf[w])   ws_q[w] <= (wgs_q[w])? W_GDONE : (wev_q[w] ? W_GSTART : W_LPMP);
                else if(ev_next[w])   ws_q[w] <= (!wgs_q[w] && wev_q[w])? W_GSTART : W_PMP;
            end
            // ----- stale / output -----
            for (int w = 0; w < NW; w++)
                if(stale[w] && !(ws_q[w] inside {W_IDLE, W_PMPW, W_APMPW, W_LPMPW, W_LINEW, W_CASW, W_PCWAIT, W_GCACHEWAIT}))
                    ws_q[w] <= W_DONE;
            for (int l = 0; l < 4; l++) if(out_pick[l] >= 0) ws_q[out_pick[l][WI-1:0]] <= W_IDLE;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wst_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++)
                if(begin_go[l]) wst_q[begin_w[l]] <= fence_fire && walk_bits_i[l].hart == invalidate_bits_i.hart;
            for (int w = 0; w < NW; w++) if(ws_q[w] != W_IDLE && stale[w]) wst_q[w] <= 1;
        end
    end

    // ----- answer -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wrsp_q[w] <= '0;
        end
        else begin
            for (int l = 0; l < 4; l++) if(begin_go[l] && begin_done[l]) wrsp_q[begin_w[l]] <= begin_rsp[l];
            for (int w = 0; w < NW; w++)
                if(ws_q[w] == W_GSTART && !gpa_ok(wc_q[w], {8'b0, wgpa_q[w]}))
                    wrsp_q[w] <= gfault_rsp(wr_q[w], wc_q[w].ctx_version, wgpa_q[w]);
            for (int l = 0; l < 2; l++) begin
                if(pr_fault[l])      wrsp_q[pr_w[l]] <= walker_fault(pr_w[l]);
                else if(pr_final[l]) wrsp_q[pr_w[l]] <= pr_rsp[l];
            end
            if(cas_fault) wrsp_q[cas_w] <= walker_fault(cas_w);
            for (int l = 0; l < 2; l++) if(lr_fault[l]) wrsp_q[lr_w[l]] <= walker_fault(lr_w[l]);
            for (int w = 0; w < NW; w++) if(ev_fault[w]) wrsp_q[w] <= ev_rsp[w];
            for (int w = 0; w < NW; w++)
                if(stale[w] && !(ws_q[w] inside {W_IDLE, W_PMPW, W_APMPW, W_LPMPW, W_LINEW, W_CASW, W_PCWAIT, W_GCACHEWAIT}))
                    wrsp_q[w] <= stale_rsp(wr_q[w], context_i[wr_q[w].hart].ctx_version);
        end
    end

    // ========== Walk Position ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wl_q[w] <= 0;
        end
        else begin
            for (int p = 0; p < 2; p++) if(ca_g_miss[p]) wl_q[ca_w[p]]    <= 3'(g_top[ca_w[p]]);
            for (int l = 0; l < 4; l++) if(begin_go[l])  wl_q[begin_w[l]] <= 3'(begin_levels[l] - 1);
            for (int w = 0; w < NW; w++) begin
                if(ws_q[w] == W_GDONE && !wgp_q[w]) wl_q[w] <= wl1_q[w];
                if(ev_next[w])                       wl_q[w] <= 3'(int'(wl_q[w]) - 1);
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wl1_q[w] <= 0;
        end
        else begin
            for (int w = 0; w < NW; w++) if(ws_q[w] == W_GSTART && !wgp_q[w]) wl1_q[w] <= wl_q[w];
        end
    end

    // PTE address. V=1 : VS-stage PTE address first goes to wgpa_q
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wpe_q[w] <= 0;
        end
        else begin
            for (int p = 0; p < 2; p++)
                if(ca_g_miss[p])
                    wpe_q[ca_w[p]] <= pte_addr_g({wc_q[ca_w[p]].hgatp[43:0], 12'b0}, wgpa_q[ca_w[p]],
                        g_top[ca_w[p]], g_top[ca_w[p]]);
            for (int l = 0; l < 4; l++)
                if(begin_go[l] && begin_kind[l] == B_S1)
                    wpe_q[begin_w[l]] <= pte_addr({begin_c[l].satp[43:0], 12'b0}, walk_bits_i[l].va, begin_levels[l] - 1);
            for (int w = 0; w < NW; w++) begin
                if(ws_q[w] == W_GDONE && !wgp_q[w]) wpe_q[w] <= wgh_q[w];
                if(ev_next[w] && wgs_q[w])
                    wpe_q[w] <= pte_addr_g(ev_table[w], wgpa_q[w], int'(wl_q[w]) - 1, g_top[w]);
                else if(ev_next[w] && !wev_q[w])
                    wpe_q[w] <= pte_addr(ev_table[w], wr_q[w].va, int'(wl_q[w]) - 1);
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wgpa_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++) begin
                if(begin_go[l] && (begin_kind[l] inside {B_GBARE, B_GFAULT}))
                    wgpa_q[begin_w[l]] <= walk_bits_i[l].va[55:0];
                else if(begin_go[l] && begin_kind[l] == B_VS)
                    wgpa_q[begin_w[l]] <= pte_addr({begin_c[l].vsatp[43:0], 12'b0}, walk_bits_i[l].va, begin_levels[l] - 1);
            end
            for (int w = 0; w < NW; w++) begin
                if(ev_leaf[w] && !wgs_q[w] && wev_q[w]) wgpa_q[w] <= ev_pa[w];
                if(ev_next[w] && !wgs_q[w] && wev_q[w])
                    wgpa_q[w] <= pte_addr(ev_table[w], wr_q[w].va, int'(wl_q[w]) - 1);
            end
        end
    end

    // ========== PTE ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wpte_q[w] <= 0;
        end
        else begin
            for (int p = 0; p < 2; p++) if(ca_pc_hit[p]) wpte_q[ca_w[p]] <= cache_a[p].value.pte;
            if(cas_ok) wpte_q[cas_w] <= wnew_q[cas_w];
            for (int l = 0; l < 2; l++)
                if(lr_ok[l]) wpte_q[lr_w[l]] <= line_response_bits_i[l].data[{wpe_q[lr_w[l]][5:3], 6'b0}+:64];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wnew_q[w] <= 0;
        end
        else begin
            for (int w = 0; w < NW; w++) if(ev_write[w]) wnew_q[w] <= ev_new[w];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wcache_hit_q[w] <= 0;
        end
        else begin
            for (int p = 0; p < 2; p++) if(ca_pc_hit[p]) wcache_hit_q[ca_w[p]]    <= 1;
            for (int l = 0; l < 4; l++) if(begin_go[l])  wcache_hit_q[begin_w[l]] <= 0;
            for (int l = 0; l < 2; l++) if(lr_ok[l])     wcache_hit_q[lr_w[l]]    <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wpte_attr_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++) if(begin_go[l]) wpte_attr_q[begin_w[l]] <= 0;
            for (int l = 0; l < 2; l++)
                if(pr_pte_ok[l] || pr_write_ok[l]) wpte_attr_q[pr_w[l]] <= pmp_response_bits_i[l].pma;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wpte_pbmt_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++) if(begin_go[l]) wpte_pbmt_q[begin_w[l]] <= 0;
            for (int w = 0; w < NW; w++) begin
                if(ws_q[w] == W_GSTART)                   wpte_pbmt_q[w] <= 0;
                else if(ws_q[w] == W_GDONE && !wgp_q[w]) wpte_pbmt_q[w] <= wgpbmt_q[w];
            end
        end
    end

    // pointer with G = whole subtree is global
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wglobal_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++) if(begin_go[l]) wglobal_q[begin_w[l]] <= 0;
            for (int w = 0; w < NW; w++) if(ev_next[w] && !wgs_q[w]) wglobal_q[w] <= wglobal_q[w] | wpte_q[w][5];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wdirty_q[w] <= 0;
        end
        else begin
            for (int p = 0; p < 2; p++) if(ca_g_clean[p]) wdirty_q[ca_w[p]]    <= 1;
            for (int l = 0; l < 4; l++) if(begin_go[l])   wdirty_q[begin_w[l]] <= 0;
            for (int w = 0; w < NW; w++) if(ev_clean[w])  wdirty_q[w]          <= 1;
        end
    end

    // ========== Two Stage Control ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wgs_q[w] <= 0;
        end
        else begin
            for (int p = 0; p < 2; p++)  if(ca_g_miss[p])         wgs_q[ca_w[p]]    <= 1;
            for (int l = 0; l < 4; l++)  if(begin_go[l])          wgs_q[begin_w[l]] <= 0;
            for (int w = 0; w < NW; w++) if(ws_q[w] == W_GDONE) wgs_q[w]          <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wgp_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++) if(begin_go[l]) wgp_q[begin_w[l]] <= begin_kind[l] inside {B_GBARE, B_GFAULT};
            for (int w = 0; w < NW; w++)
                if((ev_leaf[w] || ev_next[w]) && !wgs_q[w] && wev_q[w]) wgp_q[w] <= ev_leaf[w];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wgwrite_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++) if(begin_go[l]) wgwrite_q[begin_w[l]] <= 0;
            for (int w = 0; w < NW; w++) begin
                if(ws_q[w] == W_GDONE && !wgp_q[w]) wgwrite_q[w] <= 0;
                if(ev_gwrite[w])                     wgwrite_q[w] <= 1;
            end
        end
    end

    // ----- G-stage answer -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) begin
                wgh_q[w]    <= 0;
                wgsh_q[w]   <= 0;
                wgpm_q[w]   <= 0;
                wgpbmt_q[w] <= 0;
            end
        end
        else begin
            for (int p = 0; p < 2; p++)
                if(ca_g_hit[p]) begin
                    wgh_q[ca_w[p]]    <= cache_a[p].value.pa;
                    wgsh_q[ca_w[p]]   <= cache_a[p].value.shift;
                    wgpm_q[ca_w[p]]   <= cache_a[p].value.perm;
                    wgpbmt_q[ca_w[p]] <= cache_a[p].value.pbmt;
                end
            for (int w = 0; w < NW; w++) begin
                if(ws_q[w] == W_GSTART && gpa_ok(wc_q[w], {8'b0, wgpa_q[w]}) && g_bare(wc_q[w])) begin
                    wgh_q[w]    <= wgpa_q[w];
                    wgsh_q[w]   <= 6'd63;
                    wgpm_q[w]   <= 8'h6f;
                    wgpbmt_q[w] <= 2'b0;
                end
                if(ev_leaf[w] && wgs_q[w]) begin
                    wgh_q[w]    <= ev_pa[w];
                    wgsh_q[w]   <= 6'(ev_shift[w]);
                    wgpm_q[w]   <= ev_perm[w];
                    wgpbmt_q[w] <= wpte_q[w][62:61];
                end
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) begin
                wgpmpte_q[w] <= 0;
                wgperm_q[w]  <= 0;
            end
        end
        else begin
            for (int l = 0; l < 4; l++)
                if(begin_go[l]) begin
                    wgpmpte_q[begin_w[l]] <= 0;
                    wgperm_q[begin_w[l]]  <= 0;
                end
            for (int w = 0; w < NW; w++) begin
                if(ws_q[w] == W_GDONE && !wgp_q[w]) wgpmpte_q[w] <= wgpm_q[w];
                if(ws_q[w] == W_GDONE && wgp_q[w])  wgperm_q[w]  <= wgpm_q[w];
            end
        end
    end

    // ========== Final Address ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wpa_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++)
                if(begin_go[l] && begin_kind[l] == B_BARE) wpa_q[begin_w[l]] <= walk_bits_i[l].va[55:0];
            for (int w = 0; w < NW; w++) begin
                if(ws_q[w] == W_GDONE && wgp_q[w])       wpa_q[w] <= wgh_q[w];
                if(ev_leaf[w] && !wgs_q[w] && !wev_q[w]) wpa_q[w] <= ev_pa[w];
            end
        end
    end

    // page size = the smaller stage
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wsh_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++) begin
                if(begin_go[l] && begin_kind[l] == B_BARE)                             wsh_q[begin_w[l]] <= 6'(BARE_SHIFT);
                else if(begin_go[l] && (begin_kind[l] inside {B_GBARE, B_GFAULT})) wsh_q[begin_w[l]] <= 6'd63;
            end
            for (int w = 0; w < NW; w++)
                if(ws_q[w] == W_GDONE && wgp_q[w] && !(wsh_q[w] < wgsh_q[w])) wsh_q[w] <= wgsh_q[w];
            for (int l = 0; l < 2; l++) if(pr_shrink[l]) wsh_q[pr_w[l]] <= (wsh_q[pr_w[l]] > 6'd21)? 6'd21 : 6'd12;
            for (int w = 0; w < NW; w++) if(ev_leaf[w] && !wgs_q[w]) wsh_q[w] <= 6'(ev_shift[w]);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wbig_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++) if(begin_go[l]) wbig_q[begin_w[l]] <= begin_kind[l] == B_BARE && BARE_SHIFT > 12;
            for (int l = 0; l < 2; l++) if(pr_shrink[l]) wbig_q[pr_w[l]] <= wsh_q[pr_w[l]] > 6'd21;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wperm_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++)
                if(begin_go[l] && (begin_kind[l] inside {B_BARE, B_GBARE, B_GFAULT})) wperm_q[begin_w[l]] <= 8'h6f;
            for (int w = 0; w < NW; w++) if(ev_leaf[w] && !wgs_q[w]) wperm_q[w] <= ev_perm[w];
        end
    end

    // VS-stage PBMT wins, 0 takes the G-stage one
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int w = 0; w < NW; w++) wpbmt_q[w] <= 0;
        end
        else begin
            for (int l = 0; l < 4; l++)
                if(begin_go[l] && (begin_kind[l] inside {B_BARE, B_GBARE, B_GFAULT})) wpbmt_q[begin_w[l]] <= 2'b0;
            for (int w = 0; w < NW; w++) begin
                if(ws_q[w] == W_GDONE && wgp_q[w] && wpbmt_q[w] == 2'b0) wpbmt_q[w] <= wgpbmt_q[w];
                if(ev_leaf[w] && !wgs_q[w])                                wpbmt_q[w] <= wpte_q[w][62:61];
            end
        end
    end

    // ========== Output ==========
    always_comb begin
        logic [NW-1:0] want;
        for (int w = 0; w < NW; w++) want[w] = ws_q[w] == W_DONE;
        for (int l = 0; l < 4; l++) begin
            out_pick[l] = -1;
            if(!ov_q[l] || walked_ready_i[l]) out_pick[l] = pick_rr(want, out_rr_q);
            if(out_pick[l] >= 0) want[out_pick[l][WI-1:0]] = 0;
        end
    end

    // fence or context change on the way -> STALE
    always_comb begin
        logic [WI-1:0] w;
        logic [15:0]   cv;
        for (int l = 0; l < 4; l++) begin
            w          = out_pick[l][WI-1:0];
            cv         = context_i[wr_q[w].hart].ctx_version;
            out_rsp[l] = (stale[w] || wrsp_q[w].ctx_version != cv)? stale_rsp(wr_q[w], cv) : wrsp_q[w];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) out_rr_q <= 0;
        else
            for (int l = 0; l < 4; l++) if(out_pick[l] >= 0) out_rr_q <= WI'((out_pick[l] + 1) % NW);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 4; l++) ov_q[l] <= 0;
        else
            for (int l = 0; l < 4; l++) if(!ov_q[l] || walked_ready_i[l]) ov_q[l] <= out_pick[l] >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 4; l++) ob_q[l] <= '0;
        else
            for (int l = 0; l < 4; l++) if(out_pick[l] >= 0) ob_q[l] <= out_rsp[l];
    end

    always_comb begin
        for (int l = 0; l < 4; l++) begin
            walked_valid_o[l] = ov_q[l];
            walked_bits_o[l]  = (ov_q[l])? ob_q[l] : '0;
        end
    end

    // ========== Quiesce ==========
    always_comb begin
        busy = iv_q || cav_q;
        for (int w = 0; w < NW; w++) if(ws_q[w] != W_IDLE)  busy = 1;
        for (int l = 0; l < 4; l++)  if(ov_q[l])            busy = 1;
        for (int l = 0; l < 2; l++)  if(pv_q[l] || lv_q[l]) busy = 1;
    end

    assign ctrl_quiescent_o = (busy)? '0 : ctrl_quiesce_req_i;
`ifndef SYNTHESIS
    initial
        assert (NW >= 2 && NW <= 256 && (NW & (NW - 1)) == 0)
        else $fatal(1, "PTW walker count must be a power of two in 2..256");
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_ptw_checks.svh"
`endif
`endif

endmodule
