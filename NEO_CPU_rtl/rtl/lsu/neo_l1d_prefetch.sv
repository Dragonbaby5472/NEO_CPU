// =====================================================================
// File        : neo_l1d_prefetch.sv
// Author      : Neo Tsai
// Description : L1D hardware prefetcher (XiangShan L1 stride + stream style,
//               page-bounded): it trains on the loads the load units see at LS1 and
//               sends line addresses to the L1D, which allocates a waiter-less MSHR
//               for each at low priority (see neo_l1d pf_*). It has no effect on
//               correctness: a request is only a hint the L1D may drop.
//               Training: each load unit reports its first-pass LS1 loads (registered,
//               one per unit per cycle) with the PC hash, the virtual address, the
//               physical page and the micro-tag hash. A load trains when its line was
//               absent (a miss, or a miss in progress) or when it was the first demand
//               hit on a line a prefetch brought in (XS: miss || prefetch hit). One
//               event per cycle is taken from four one-entry holding registers
//               (rotating; a newer event of a unit replaces its held one).
//               T   holding registers -> rotating pick -> s0 register
//               s0  CAM: stride table on {hart, PC hash}; stream table on {hart, VA
//               page} and its two neighbours (page -1/+1)
//               s1  read-modify-write of the hit (or the allocated) entry; decides the
//               prefetch run
//               s2  first target of each run (k * stride); runs enter the descriptor
//               queue
//               G   the queue head issues one line per cycle while the L1D takes it
//               (pf_take_i, from L1D registers only)
//               Stride (SN entries, PLRU): last VA (24 bits), stride (13-bit signed:
//               |stride| in [128, 4095]), 3-bit confidence. A repeated stride with
//               confidence >= 3 prefetches up to SDEPTH strides ahead; the entry
//               remembers how many it already covered (pfd), so the steady state
//               issues one line per event and a stream entering a new page issues a
//               burst of SDEPTH. Stream (RN entries, PLRU, one 4 KiB page each): a
//               64-bit vector of trained lines. The page turns active when four
//               consecutive lines have trained (direction from their order) or when
//               its predecessor (successor for a descending stream) page is active; an
//               active page prefetches up to RDEPTH lines ahead of the trained line,
//               remembering the furthest line issued (fr).
//               Safety: a target in the trigger's 4 KiB page uses the translation the
//               trigger just used (a micro-TLB hit: a uniform, cacheable page the hart
//               may read), so it needs no TLB lookup and never faults. While a hart is
//               flushed, its training events (at every stage) and its queued runs are
//               dropped, not held: nothing trained before a flush issues after it.
//               XPAGE (cross-page, XiangShan-style): strides up to 512 KiB; a stride
//               target outside the trigger's page goes, as a virtual line address, to
//               the cross-page queue (XQN entries, the oldest dropped when full). Its
//               head is offered to the load unit that trained it (xp_*), which takes
//               it only in an LS0 cycle no load wants and looks it up in its micro-TLB
//               probe (side-effect free, under the hart's live context). Only a hit on
//               a plain cacheable page comes back (xr_*, one cycle later); a miss, a
//               fault or any other PMA class is dropped there (no page walk, no
//               exception). The result waits in one register and goes to the L1D
//               before the run queue. A flush (redirect, SFENCE, SATP write) of the
//               hart drops its queued and returning cross-page lines as well. STPF
//               (store prefetch, XS/KMH-style): each plain cacheable committed store
//               entering the committed-store buffer (st_*, a physical line: no
//               translation) is a hint for its line. The buffer drains one write per
//               hart at a time, so a store whose line was evicted after its load costs
//               a full miss in series; the hint lets those misses overlap. Hints pass
//               an 8-entry recent-line filter into a 4-entry queue (a new hint is
//               dropped when it is full) and go to the L1D before cross-page and run
//               lines, without a micro-tag hash (pf_hv_o = 0: the L1D neither trains
//               the micro-tag with it nor marks the line prefetched). Committed stores
//               are never cancelled, so a flush does not drop them.
// Interface   : training events x4 (LS1), prefetch line out to the L1D, cross-page
//               requests (load unit probe or L2 TLB) and their answers, store hints
//               x2.
// Note        : plru_victim16 / plru_touch16 assume 16 entries (SN = RN =
//               16).
//               The NEO_L1PF statistics block is simulation only
//               (+pf_stats).
// =====================================================================
module neo_l1d_prefetch #(
    parameter int SN       = 16,
    parameter int RN       = 16,
    // 1..4 (s2 forms k * stride for k <= 4 without a multiplier)
    parameter int SDEPTH   = 4,
    parameter int RDEPTH   = 16,
    parameter int DQN      = 4,
    parameter int XQN      = 4,
    // XP_SMAX: only strides with |stride| < XP_SMAX bytes send targets across the page (a larger stride's in-page targets
    // still issue). Large strides alias into a few L1D sets (64 sets x 64 B: every 4 KiB maps to the same set), and
    // running their loads ahead pushed out lines whose stores had not drained yet (radix2 FFT columns, stride 2 KiB) while
    // the store buffer drained one store at a time. With the non-blocking drain (neo_store_buffer NOUT=4) that case is
    // gone, so the limit is off by default (radix2 guard on 153,520 -> off 148,832 cycles).
    parameter int XP_SMAX  = 1048576
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Flush ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_i,

    // ========== Training ==========
    input  logic                                         train_valid_i[0:3],
    input  logic                                         train_present_i[0:3],
    input  logic                                         train_pfhit_i[0:3],
    input  logic [1:0]                                   train_hart_i[0:3],
    input  logic [12:0]                                  train_pch_i[0:3],
    input  logic [39:0]                                  train_va_i[0:3],
    input  logic [43:0]                                  train_ppn_i[0:3],
    input  logic [7:0]                                   train_hash_i[0:3],
    // VA bits 47:40 of the trigger (canonical Sv39 / Sv48 addresses extend bit 47 upwards)
    input  logic [7:0]                                   train_vhi_i[0:3],

    // ========== Prefetch Out ==========
    output logic                                         pf_valid_o,
    output logic [49:0]                                  pf_line_o,
    output logic [7:0]                                   pf_hash_o,
    output logic [1:0]                                   pf_hart_o,
    // the line comes with a micro-tag hash (0: a store-prefetch line)
    output logic                                         pf_hv_o,
    input  logic                                         pf_take_i,

    // ========== Cross-page (Load Unit) ==========
    // cross-page request to load unit xp_unit_o (line address in xp_va_o; consumed when that unit takes it)
    output logic                                         xp_valid_o,
    output logic [63:0]                                  xp_va_o,
    output logic [1:0]                                   xp_hart_o,
    output logic [1:0]                                   xp_unit_o,
    input  logic                                         xp_take_i,

    // ========== Cross-page (L2 TLB) ==========
    // cross-page request to the L2 TLB (xl_ready_i is registered there: room for this request) with the
    // tag {unit, micro-tag hash} it returns with the translated line on xr_*
    output logic                                         xl_valid_o,
    output logic [63:0]                                  xl_va_o,
    output logic [1:0]                                   xl_hart_o,
    output logic [15:0]                                  xl_tag_o,
    input  logic                                         xl_ready_i,

    // ========== Cross-page Return ==========
    // its translated line (registered in the load unit or the L2 TLB; at most one per cycle)
    input  logic                                         xr_valid_i,
    input  logic [49:0]                                  xr_line_i,
    input  logic [7:0]                                   xr_hash_i,
    input  logic [1:0]                                   xr_hart_i,

    // ========== Store Prefetch ==========
    // STPF: committed plain cacheable stores entering the committed-store buffer (two lanes)
    input  logic                                         st_valid_i[0:1],
    input  logic [49:0]                                  st_line_i[0:1],
    input  logic [1:0]                                   st_hart_i[0:1]
);
    localparam int SW  = 20;       // stride width, |stride| < 512 KiB
    localparam int CW  = SW + 3;   // offset from the page base, big enough for 4 * stride
    localparam int STQ = 4;        // store prefetch queue
    localparam int STR = 8;        // lines sent before

    typedef struct packed {
        logic [1:0]  hart;
        logic [12:0] pch;
        logic [39:0] va;
        logic [43:0] ppn;
        logic [7:0]  hash;
        logic [7:0]  vhi;
        logic [1:0]  unit;
    } ev_t;

    // a run = cur, cur + step, ... (cnt lines)
    typedef struct packed {
        logic [1:0]    hart;
        logic [1:0]    unit;
        logic [43:0]   ppn;
        logic [7:0]    hash;
        logic [35:0]   vpn;     // VA[47:12] of the first page
        logic [CW-1:0] cur;     // signed offset from this page
        logic [CW-1:0] step;
        logic [4:0]    cnt;
    } run_t;

    // ========== T : Input ==========
    logic          t_ev[0:3];
    logic          hv_q[0:3];
    ev_t           hb_q[0:3];
    logic [1:0]    hrr_q;
    logic          t_v;
    logic [1:0]    t_k;
    // ========== Stride Table ==========
    logic          stv_q[0:SN-1];
    logic [14:0]   sttag_q[0:SN-1];
    logic [23:0]   stlast_q[0:SN-1];       // last address
    logic [SW-1:0] ststr_q[0:SN-1];
    logic [2:0]    stconf_q[0:SN-1];
    logic [2:0]    stpfd_q[0:SN-1];        // how many strides are already sent
    logic [14:0]   stplru_q;
    // ========== Stream Table ==========
    // one entry = one page
    logic          rmv_q[0:RN-1];
    logic [29:0]   rmtag_q[0:RN-1];
    logic [63:0]   rmbv_q[0:RN-1];         // lines we have seen
    logic          rmact_q[0:RN-1];
    logic          rmdec_q[0:RN-1];        // going down
    logic [5:0]    rmfr_q[0:RN-1];         // furthest line sent
    logic [14:0]   rmplru_q;
    // ========== s0 : CAM ==========
    logic          s0v_q;
    ev_t           s0_q;
    logic [SN-1:0] s0_st;
    logic [RN-1:0] s0_rm;
    logic [RN-1:0] s0_rprev;               // page before
    logic [RN-1:0] s0_rnext;               // page after
    logic [27:0]   s0_pm1;
    logic [27:0]   s0_pp1;
    logic          s0_ss;                  // same tag as the event in s1
    logic          s0_rs;
    // ========== s1 : Update ==========
    logic          s1v_q;
    ev_t           s1_q;
    logic [SN-1:0] s1_st_q;
    logic [RN-1:0] s1_rm_q;
    logic [RN-1:0] s1_rprev_q;
    logic [RN-1:0] s1_rnext_q;
    logic          s1_ss_q;
    logic          s1_rs_q;
    logic          sa_q;                   // last event took a new entry, CAM can not see it
    logic          ra_q;
    logic [SN-1:0] saoh_q;
    logic [RN-1:0] raoh_q;
    // ----- stride -----
    logic [SN-1:0] st_oh;
    logic          st_hit;
    logic          st_drop;
    logic [23:0]   e_last;
    logic [SW-1:0] e_str;
    logic [2:0]    e_conf;
    logic [2:0]    e_pfd;
    logic [23:0]   d;
    logic          sv;
    logic          smatch;
    logic          snewpage;
    logic          ssend;
    logic [2:0]    sbase;
    // ----- stream -----
    logic [5:0]    l;
    logic [RN-1:0] rm_oh;
    logic          rm_hit;
    logic          rm_drop;
    logic [63:0]   e_bv;
    logic          e_act;
    logic          e_dec;
    logic [5:0]    e_fr;
    logic          r_prev_act;
    logic          r_next_act;
    logic [63:0]   bvn;
    logic          rup4;
    logic          rdn4;
    logic          ract_n;
    logic          rdec_n;
    logic          rsend;
    logic [6:0]    rfirst;
    logic [6:0]    rlast;
    logic [5:0]    rfr_n;
    logic [4:0]    rcnt;
    // ========== s2 : First Target ==========
    logic          s2s_q;
    logic          s2r_q;
    logic [1:0]    s2_hart_q;
    logic [1:0]    s2_unit_q;
    logic [43:0]   s2_ppn_q;
    logic [35:0]   s2_vpn_q;
    logic [7:0]    s2_hash_q;
    logic [11:0]   s2_off_q;
    logic [SW-1:0] s2_str_q;
    logic [2:0]    s2_k0_q;
    logic [4:0]    s2_scnt_q;
    logic [5:0]    s2_rfirst_q;
    logic          s2_rdec_q;
    logic [4:0]    s2_rcnt_q;
    logic          s2_sok;
    logic          s2_rok;
    run_t          s2_srun;
    run_t          s2_rrun;
    // ========== Run Queue ==========
    // 0 is the head
    logic          qv_q[0:DQN-1];
    run_t          q_q[0:DQN-1];
    logic          qv_d[0:DQN+1];
    run_t          q_d[0:DQN+1];
    logic          head_in;
    logic          head_ok;
    logic          head_x;                 // next line is in another page
    logic          head_adv;
    logic          head_pop;
    logic [41:0]   head_xline;
    // ========== Cross Page ==========
    // needs a translation first
    logic          xqv_q[0:XQN-1];
    logic [1:0]    xqh_q[0:XQN-1];
    logic [1:0]    xqu_q[0:XQN-1];
    logic [41:0]   xql_q[0:XQN-1];         // VA[47:6]
    logic          xqv_d[0:XQN];
    logic [1:0]    xqh_d[0:XQN];
    logic [1:0]    xqu_d[0:XQN];
    logic [41:0]   xql_d[0:XQN];
    logic          xq_full;
    logic          xtake;
    // ----- translated line -----
    logic          xrv_q;
    logic [49:0]   xrl_q;
    logic [7:0]    xrh_q;
    logic [1:0]    xrt_q;
    logic          xr_ok;
    logic          xr_free;
    // ========== Store Prefetch ==========
    logic          sti_v_q[0:1];
    logic [49:0]   sti_l_q[0:1];
    logic [1:0]    sti_h_q[0:1];
    logic          st_new[0:1];
    logic          strv_q[0:STR-1];        // newest first
    logic [49:0]   strl_q[0:STR-1];
    logic          strv_d[0:STR+1];
    logic [49:0]   strl_d[0:STR+1];
    logic          stqv_q[0:STQ-1];
    logic [49:0]   stql_q[0:STQ-1];
    logic [1:0]    stqh_q[0:STQ-1];
    logic          stqv_d[0:STQ+1];
    logic [49:0]   stql_d[0:STQ+1];
    logic [1:0]    stqh_d[0:STQ+1];
    logic          st_ok;

    // ========== Functions ==========
    function automatic logic xp_stride_ok(input logic [CW-1:0] st);
        logic [CW-1:0] mag;
        mag = (st[CW-1])? -st : st;
        return {{(32 - CW){1'b0}}, mag} < 32'(XP_SMAX);
    endfunction

    // 4層tree
    function automatic logic [SN-1:0] plru_victim16(input logic [14:0] t);
        logic [3:0]    node;
        logic [3:0]    w;
        logic [SN-1:0] r;
        node = 1;
        w    = 0;
        for (int i = 3; i >= 0; i--) begin
            w[i] = t[$unsigned(4'(node-1))];
            node = {node[2:0], w[i]};
        end
        r    = '0;
        r[w] = 1;
        return r;
    endfunction

    function automatic logic [14:0] plru_touch16(input logic [14:0] t, input logic [3:0] way);
        logic [14:0] r;
        logic [3:0]  node;
        r    = t;
        node = 1;
        for (int i = 3; i >= 0; i--) begin
            r[$unsigned(4'(node-1))] = ~way[i];
            node                     = {node[2:0], way[i]};
        end
        return r;
    endfunction

    function automatic logic [3:0] enc16(input logic [15:0] oh);
        logic [3:0] r;
        r = '0;
        for (int i = 0; i < 16; i++) if(oh[i]) r |= 4'(i);
        return r;
    endfunction

    // ========== T : Input ==========
    // train on a miss, or the first hit of a prefetched line. Each unit has one holding register
    always_comb begin
        for (int k = 0; k < 4; k++)
            t_ev[k] = train_valid_i[k] && (!train_present_i[k] || train_pfhit_i[k]) && !flush_i[train_hart_i[k]];
    end

    always_comb begin
        logic [1:0] k;
        t_v = 0;
        t_k = 0;
        for (int o = 3; o >= 0; o--) begin
            k = hrr_q + 2'(o);
            if(hv_q[k] && !flush_i[hb_q[k].hart]) begin
                t_v = 1;
                t_k = k;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 4; k++) hv_q[k] <= 0;
        else
            for (int k = 0; k < 4; k++) begin
                if(t_ev[k])                                                    hv_q[k] <= 1;
                else if((t_v && t_k == 2'(k)) || flush_i[hb_q[k].hart]) hv_q[k] <= 0;
            end
    end

    always_ff @(posedge clk_i) begin
        for (int k = 0; k < 4; k++)
            if(t_ev[k]) begin
                hb_q[k].hart <= train_hart_i[k];
                hb_q[k].pch  <= train_pch_i[k];
                hb_q[k].va   <= train_va_i[k];
                hb_q[k].ppn  <= train_ppn_i[k];
                hb_q[k].hash <= train_hash_i[k];
                hb_q[k].vhi  <= train_vhi_i[k];
                hb_q[k].unit <= 2'(k);
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   hrr_q <= 0;
        else if(t_v) hrr_q <= t_k + 2'd1;
    end

    // ========== s0 : CAM ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) s0v_q <= 0;
        else        s0v_q <= t_v;
    end

    always_ff @(posedge clk_i) begin
        if(t_v) s0_q <= hb_q[t_k];
    end

    always_comb begin
        s0_pm1 = s0_q.va[39:12] - 28'd1;
        s0_pp1 = s0_q.va[39:12] + 28'd1;
        s0_ss  = {s0_q.hart, s0_q.pch} == {s1_q.hart, s1_q.pch};
        s0_rs  = {s0_q.hart, s0_q.va[39:12]} == {s1_q.hart, s1_q.va[39:12]};
        for (int i = 0; i < SN; i++) s0_st[i] = stv_q[i] && sttag_q[i] == {s0_q.hart, s0_q.pch};
        for (int i = 0; i < RN; i++) begin
            s0_rm[i]    = rmv_q[i] && rmtag_q[i] == {s0_q.hart, s0_q.va[39:12]};
            s0_rprev[i] = rmv_q[i] && rmtag_q[i] == {s0_q.hart, s0_pm1};
            s0_rnext[i] = rmv_q[i] && rmtag_q[i] == {s0_q.hart, s0_pp1};
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) s1v_q <= 0;
        else        s1v_q <= s0v_q && !flush_i[s0_q.hart];
    end

    always_ff @(posedge clk_i) begin
        if(s0v_q) begin
            s1_q       <= s0_q;
            s1_st_q    <= s0_st;
            s1_rm_q    <= s0_rm;
            s1_rprev_q <= s0_rprev;
            s1_rnext_q <= s0_rnext;
            s1_ss_q    <= s0_ss;
            s1_rs_q    <= s0_rs;
        end
    end

    // ========== s1 : Stride ==========
    // drop : our entry was just replaced by the last event
    always_comb begin
        st_drop = sa_q && (|(s1_st_q & saoh_q)) && !s1_ss_q;
        st_oh   = s1_st_q;
        if(!(|s1_st_q) && sa_q && s1_ss_q) st_oh = saoh_q;
        st_hit  = |st_oh;
        if(!st_hit) st_oh = plru_victim16(stplru_q);
    end

    always_comb begin
        e_last = '0;
        e_str  = '0;
        e_conf = '0;
        e_pfd  = '0;
        for (int i = 0; i < SN; i++)
            if(st_oh[i]) begin
                e_last |= stlast_q[i];
                e_str  |= ststr_q[i];
                e_conf |= stconf_q[i];
                e_pfd  |= stpfd_q[i];
            end
    end

    // |stride| >= 128, small one belongs to the stream
    always_comb begin
        d        = s1_q.va[23:0] - e_last;
        sv       = d[23:SW-1] == {(25-SW){d[SW-1]}} && d[SW-1:7] != {(SW-7){d[SW-1]}};
        smatch   = sv && d[SW-1:0] == e_str;
        snewpage = s1_q.va[23:12] != e_last[23:12];
        ssend    = st_hit && !st_drop && smatch && e_conf >= 3'd3;
        // small stride in a new page : send all of them again, the cross page ones may be lost
        if((snewpage && (e_str[SW-1:12] == {(SW-12){e_str[SW-1]}})) || e_pfd == 0) sbase = 3'd0;
        else                                                                           sbase = e_pfd - 3'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) sa_q <= 0;
        else        sa_q <= s1v_q && !st_hit;
    end

    always_ff @(posedge clk_i) begin
        if(s1v_q) saoh_q <= st_oh;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                  stplru_q <= '0;
        else if(s1v_q && !st_drop) stplru_q <= plru_touch16(stplru_q, enc16(st_oh));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < SN; i++) stv_q[i] <= 0;
        else
            for (int i = 0; i < SN; i++) if(s1v_q && st_oh[i] && !st_drop && !st_hit) stv_q[i] <= 1;
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < SN; i++) begin
            if(s1v_q && st_oh[i] && !st_drop) stlast_q[i] <= s1_q.va[23:0];
            if(s1v_q && st_oh[i] && !st_drop && !st_hit) sttag_q[i] <= {s1_q.hart, s1_q.pch};
        end
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < SN; i++)
            if(s1v_q && st_oh[i] && !st_drop) begin
                if(!st_hit)                                 ststr_q[i] <= '0;
                else if(sv && !smatch && e_conf <= 3'd1) ststr_q[i] <= d[SW-1:0];
            end
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < SN; i++)
            if(s1v_q && st_oh[i] && !st_drop) begin
                if(!st_hit)              stconf_q[i] <= '0;
                else if(sv && smatch) stconf_q[i] <= (e_conf == 3'd7)? e_conf : e_conf + 3'd1;
                else if(sv)              stconf_q[i] <= (e_conf == 3'd0)? e_conf : e_conf - 3'd1;
            end
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < SN; i++)
            if(s1v_q && st_oh[i] && !st_drop) stpfd_q[i] <= (st_hit && ssend)? 3'(SDEPTH) : 3'd0;
    end

    // ========== s1 : Stream ==========
    always_comb begin
        rm_drop = ra_q && (|(s1_rm_q & raoh_q)) && !s1_rs_q;
        rm_oh   = s1_rm_q;
        if(!(|s1_rm_q) && ra_q && s1_rs_q) rm_oh = raoh_q;
        rm_hit  = |rm_oh;
        if(!rm_hit) rm_oh = plru_victim16(rmplru_q);
    end

    // new page : active right now if the stream comes from the page next to it
    always_comb begin
        l          = s1_q.va[11:6];
        e_bv       = '0;
        e_act      = 0;
        e_dec      = 0;
        e_fr       = '0;
        r_prev_act = 0;
        r_next_act = 0;
        for (int i = 0; i < RN; i++) begin
            if(rm_oh[i]) begin
                e_bv  |= rmbv_q[i];
                e_act |= rmact_q[i];
                e_dec |= rmdec_q[i];
                e_fr  |= rmfr_q[i];
            end
            if(s1_rprev_q[i] && rmact_q[i] && !rmdec_q[i]) r_prev_act = 1;
            if(s1_rnext_q[i] && rmact_q[i] && rmdec_q[i])  r_next_act = 1;
        end
        if(!rm_hit) begin
            e_bv  = '0;
            e_act = r_prev_act || r_next_act;
            e_dec = r_next_act && !r_prev_act;
            e_fr  = l;
        end
    end

    // 4 lines in a row -> active
    always_comb begin
        bvn    = e_bv | (64'd1 << l);
        rup4   = l >= 6'd3 && bvn[l-6'd1] && bvn[l-6'd2] && bvn[l-6'd3];
        rdn4   = l <= 6'd60 && bvn[l+6'd1] && bvn[l+6'd2] && bvn[l+6'd3];
        ract_n = e_act || rup4 || rdn4;
        rdec_n = (e_act)? e_dec : (rdn4 && !rup4);
    end

    // from the furthest line sent, to RDEPTH lines ahead, not over the page
    always_comb begin
        logic go;
        go     = ract_n && !rm_drop && (!e_bv[l] || !rm_hit);
        rfirst = '0;
        rlast  = '0;
        rcnt   = '0;
        rsend  = 0;
        rfr_n  = e_fr;
        if(go && !rdec_n) begin
            rfirst = 7'((e_act && e_fr > l)? e_fr : l) + 7'd1;
            rlast  = (7'(l) + 7'(RDEPTH) > 7'd63)? 7'd63 : 7'(l) + 7'(RDEPTH);
            rsend  = rfirst <= rlast;
            if(rsend) rcnt = 5'(rlast - rfirst + 7'd1);
        end
        else if(go) begin
            rfirst = 7'((e_act && e_fr < l)? e_fr : l) - 7'd1; // bit 6 = below line 0
            rlast  = (l < 6'(RDEPTH))? 7'd0 : 7'(l) - 7'(RDEPTH);
            rsend  = !rfirst[6] && rfirst >= rlast;
            if(rsend) rcnt = 5'(rfirst - rlast + 7'd1);
        end
        if(rsend) rfr_n = rlast[5:0];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ra_q <= 0;
        else        ra_q <= s1v_q && !rm_hit;
    end

    always_ff @(posedge clk_i) begin
        if(s1v_q) raoh_q <= rm_oh;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                  rmplru_q <= '0;
        else if(s1v_q && !rm_drop) rmplru_q <= plru_touch16(rmplru_q, enc16(rm_oh));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < RN; i++) rmv_q[i] <= 0;
        else
            for (int i = 0; i < RN; i++) if(s1v_q && rm_oh[i] && !rm_drop && !rm_hit) rmv_q[i] <= 1;
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < RN; i++)
            if(s1v_q && rm_oh[i] && !rm_drop) begin
                rmtag_q[i] <= {s1_q.hart, s1_q.va[39:12]};
                rmbv_q[i]  <= bvn;
                rmact_q[i] <= ract_n;
                rmdec_q[i] <= rdec_n;
                rmfr_q[i]  <= rfr_n;
            end
    end

    // ========== s2 : First Target ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            s2s_q <= 0;
            s2r_q <= 0;
        end
        else begin
            s2s_q <= s1v_q && ssend && !flush_i[s1_q.hart];
            s2r_q <= s1v_q && rsend && !flush_i[s1_q.hart];
        end
    end

    always_ff @(posedge clk_i) begin
        s2_hart_q   <= s1_q.hart;
        s2_unit_q   <= s1_q.unit;
        s2_vpn_q    <= {s1_q.vhi, s1_q.va[39:12]};
        s2_ppn_q    <= s1_q.ppn;
        s2_hash_q   <= s1_q.hash;
        s2_off_q    <= s1_q.va[11:0];
        s2_str_q    <= e_str;
        s2_k0_q     <= sbase + 3'd1;
        s2_scnt_q   <= 5'(3'(SDEPTH) - sbase);
        s2_rfirst_q <= rfirst[5:0];
        s2_rdec_q   <= rdec_n;
        s2_rcnt_q   <= rcnt;
    end

    assign s2_sok = s2s_q && !flush_i[s2_hart_q];
    assign s2_rok = s2r_q && !flush_i[s2_hart_q];

    // stride run starts at va + k0 * stride, k0 = 1..4
    always_comb begin
        logic [CW-1:0] s1x;
        logic [CW-1:0] s2x;
        logic [CW-1:0] s3x;
        logic [CW-1:0] kx;
        s1x = CW'(signed'(s2_str_q));
        s2x = {s1x[CW-2:0], 1'b0};
        s3x = s1x + s2x;
        case (s2_k0_q)
            3'd1:    kx = s1x;
            3'd2:    kx = s2x;
            3'd3:    kx = s3x;
            default: kx = {s1x[CW-3:0], 2'b0};
        endcase
        s2_srun.hart = s2_hart_q;
        s2_srun.unit = s2_unit_q;
        s2_srun.ppn  = s2_ppn_q;
        s2_srun.hash = s2_hash_q;
        s2_srun.vpn  = s2_vpn_q;
        s2_srun.cur  = {{(CW-12){1'b0}}, s2_off_q} + kx;
        s2_srun.step = s1x;
        s2_srun.cnt  = s2_scnt_q;
    end

    always_comb begin
        s2_rrun.hart = s2_hart_q;
        s2_rrun.unit = s2_unit_q;
        s2_rrun.ppn  = s2_ppn_q;
        s2_rrun.hash = s2_hash_q;
        s2_rrun.vpn  = s2_vpn_q;
        s2_rrun.cur  = {{(CW-12){1'b0}}, s2_rfirst_q, 6'b0};
        s2_rrun.step = (s2_rdec_q)? -CW'(64) : CW'(64);
        s2_rrun.cnt  = s2_rcnt_q;
    end

    // ========== Output ==========
    // store prefetch > translated line > run queue
    always_comb begin
        st_ok       = stqv_q[0];
        xr_ok       = xrv_q && !flush_i[xrt_q];
        head_in     = q_q[0].cur[CW-1:12] == '0;
        head_ok     = qv_q[0] && head_in && !flush_i[q_q[0].hart];
        head_x      = qv_q[0] && !head_in && !flush_i[q_q[0].hart] && xp_stride_ok(q_q[0].step);
        pf_valid_o  = st_ok || xr_ok || head_ok;
        pf_hv_o     = !st_ok;
        if(st_ok) begin
            pf_line_o = stql_q[0];
            pf_hash_o = 8'd0;
            pf_hart_o = stqh_q[0];
        end
        else if(xr_ok) begin
            pf_line_o = xrl_q;
            pf_hash_o = xrh_q;
            pf_hart_o = xrt_q;
        end
        else begin
            pf_line_o = {q_q[0].ppn, q_q[0].cur[11:6]};
            pf_hash_o = q_q[0].hash;
            pf_hart_o = q_q[0].hart;
        end
    end

    // ========== Run Queue ==========
    // pop : last line is sent, or the head is dead. Cross page line leaves at once
    assign head_adv = (head_ok && pf_take_i && !xr_ok && !st_ok) || head_x;
    assign head_pop = qv_q[0] && ((!head_ok && !head_x) || (head_adv && q_q[0].cnt <= 5'd1));

    // old ones, then new ones. No room -> just drop
    always_comb begin
        int n;
        for (int i = 0; i < DQN + 2; i++) begin
            qv_d[i] = 0;
            q_d[i]  = q_q[0];
        end
        n = 0;
        for (int i = 0; i < DQN; i++)
            if(qv_q[i] && !(i == 0 && head_pop) && !flush_i[q_q[i].hart]) begin
                qv_d[n] = 1;
                q_d[n]  = q_q[i];
                if(i == 0 && head_adv) begin
                    q_d[n].cur = q_q[0].cur + q_q[0].step;
                    q_d[n].cnt = q_q[0].cnt - 5'd1;
                end
                n++;
            end
        if(s2_sok) begin
            qv_d[n] = 1;
            q_d[n]  = s2_srun;
            n++;
        end
        if(s2_rok) begin
            qv_d[n] = 1;
            q_d[n]  = s2_rrun;
            n++;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < DQN; i++) qv_q[i] <= 0;
        else
            for (int i = 0; i < DQN; i++) qv_q[i] <= qv_d[i];
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < DQN; i++) if(rst_ni) q_q[i] <= q_d[i];
    end

    // ========== Cross Page Queue ==========
    // ask the L2 TLB
    always_comb begin
        xl_valid_o = xqv_q[0] && !flush_i[xqh_q[0]];
        xl_va_o    = {{16{xql_q[0][41]}}, xql_q[0], 6'b0};
        xl_hart_o  = xqh_q[0];
        xl_tag_o   = {6'b0, xqu_q[0], xql_q[0][13:6] ^ xql_q[0][21:14] ^ xql_q[0][29:22] ^ xql_q[0][37:30]}; // unit, page hash
        xtake      = xl_valid_o && xl_ready_i;
        // LS0 probe is not used
        xp_valid_o = 0;
        xp_va_o    = xl_va_o;
        xp_hart_o  = xqh_q[0];
        xp_unit_o  = xqu_q[0];
    end

    assign head_xline = {q_q[0].vpn + 36'(signed'(q_q[0].cur[CW-1:12])), q_q[0].cur[11:6]};

    always_comb begin
        int n;
        for (int i = 0; i <= XQN; i++) begin
            xqv_d[i] = 0;
            xqh_d[i] = xqh_q[0];
            xqu_d[i] = xqu_q[0];
            xql_d[i] = xql_q[0];
        end
        n = 0;
        for (int i = 0; i < XQN; i++)
            if(xqv_q[i] && !(i == 0 && xtake) && !flush_i[xqh_q[i]]) begin
                xqv_d[n] = 1;
                xqh_d[n] = xqh_q[i];
                xqu_d[n] = xqu_q[i];
                xql_d[n] = xql_q[i];
                n++;
            end
        if(head_x) begin
            xqv_d[n] = 1;
            xqh_d[n] = q_q[0].hart;
            xqu_d[n] = q_q[0].unit;
            xql_d[n] = head_xline;
            n++;
        end
        xq_full = n > XQN;
    end

    // full -> drop the oldest
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < XQN; i++) xqv_q[i] <= 0;
        else
            for (int i = 0; i < XQN; i++) xqv_q[i] <= (xq_full)? xqv_d[i+1] : xqv_d[i];
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < XQN; i++)
            if(rst_ni) begin
                xqh_q[i] <= (xq_full)? xqh_d[i+1] : xqh_d[i];
                xqu_q[i] <= (xq_full)? xqu_d[i+1] : xqu_d[i];
                xql_q[i] <= (xq_full)? xql_d[i+1] : xql_d[i];
            end
    end

    // ----- translated line -----
    // if one is still waiting, the new one is dropped
    assign xr_free = !xr_ok || (pf_take_i && !st_ok);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       xrv_q <= 0;
        else if(xr_free) xrv_q <= xr_valid_i && !flush_i[xr_hart_i];
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && xr_free && xr_valid_i && !flush_i[xr_hart_i]) begin
            xrl_q <= xr_line_i;
            xrh_q <= xr_hash_i;
            xrt_q <= xr_hart_i;
        end
    end

    // ========== Store Prefetch ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) sti_v_q[p] <= 0;
        else
            for (int p = 0; p < 2; p++) sti_v_q[p] <= st_valid_i[p];
    end

    always_ff @(posedge clk_i) begin
        for (int p = 0; p < 2; p++)
            if(rst_ni) begin
                sti_l_q[p] <= st_line_i[p];
                sti_h_q[p] <= st_hart_i[p];
            end
    end

    // skip the lines sent before
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            st_new[p] = sti_v_q[p];
            for (int i = 0; i < STR; i++) if(strv_q[i] && strl_q[i] == sti_l_q[p]) st_new[p] = 0;
        end
        if(sti_v_q[0] && sti_l_q[1] == sti_l_q[0]) st_new[1] = 0;
    end

    always_comb begin
        int n;
        for (int i = 0; i < STQ + 2; i++) begin
            stqv_d[i] = 0;
            stql_d[i] = stql_q[0];
            stqh_d[i] = stqh_q[0];
        end
        n = 0;
        for (int i = 0; i < STQ; i++)
            if(stqv_q[i] && !(i == 0 && st_ok && pf_take_i)) begin
                stqv_d[n] = 1;
                stql_d[n] = stql_q[i];
                stqh_d[n] = stqh_q[i];
                n++;
            end
        for (int p = 0; p < 2; p++)
            if(st_new[p] && n < STQ) begin
                stqv_d[n] = 1;
                stql_d[n] = sti_l_q[p];
                stqh_d[n] = sti_h_q[p];
                n++;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < STQ; i++) stqv_q[i] <= 0;
        else
            for (int i = 0; i < STQ; i++) stqv_q[i] <= stqv_d[i];
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < STQ; i++)
            if(rst_ni) begin
                stql_q[i] <= stql_d[i];
                stqh_q[i] <= stqh_d[i];
            end
    end

    // ----- lines sent before -----
    always_comb begin
        int m;
        for (int i = 0; i < STR + 2; i++) begin
            strv_d[i] = 0;
            strl_d[i] = strl_q[0];
        end
        m = 0;
        for (int p = 1; p >= 0; p--)
            if(st_new[p]) begin
                strv_d[m] = 1;
                strl_d[m] = sti_l_q[p];
                m++;
            end
        for (int i = 0; i < STR; i++) begin
            strv_d[m+i] = strv_q[i];
            strl_d[m+i] = strl_q[i];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < STR; i++) strv_q[i] <= 0;
        else
            for (int i = 0; i < STR; i++) strv_q[i] <= strv_d[i];
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < STR; i++) if(rst_ni) strl_q[i] <= strl_d[i];
    end
`ifndef SYNTHESIS
    // statistics (+pf_stats): training events, runs, lines offered and taken
    longint unsigned st_ev, st_shit, st_rhit, st_srun, st_rrun, st_qdrop, st_take, st_off;
    longint unsigned st_xpush, st_xfull, st_xtake, st_xret, st_xrdrop, st_sthint, st_stq, st_stfull, st_sttake;
    always_ff @(posedge clk_i or negedge rst_ni)
        if(!rst_ni) begin
            st_ev     <= 0;
            st_shit   <= 0;
            st_rhit   <= 0;
            st_srun   <= 0;
            st_rrun   <= 0;
            st_qdrop  <= 0;
            st_take   <= 0;
            st_off    <= 0;
            st_xpush  <= 0;
            st_xfull  <= 0;
            st_xtake  <= 0;
            st_xret   <= 0;
            st_xrdrop <= 0;
            st_sthint <= 0;
            st_stq    <= 0;
            st_stfull <= 0;
            st_sttake <= 0;
        end
        else begin
            int occ, xocc;
            xocc = 0;
            for (int i = 0; i < XQN; i++) xocc += int'(xqv_q[i] && !(i == 0 && xtake));
            if(head_x) st_xpush <= st_xpush + 1;
            if(head_x && xocc == XQN) st_xfull <= st_xfull + 1;
            if(xtake) st_xtake <= st_xtake + 1;
            if(xr_valid_i) st_xret <= st_xret + 1;
            if(xr_valid_i && xr_ok && !pf_take_i) st_xrdrop <= st_xrdrop + 1;
            occ = 0;
            for (int i = 0; i < DQN; i++) occ += int'(qv_q[i] && !(i == 0 && head_pop));
            if(s1v_q) st_ev <= st_ev + 1;
            if(s1v_q && st_hit) st_shit <= st_shit + 1;
            if(s1v_q && rm_hit) st_rhit <= st_rhit + 1;
            if(s2_sok) st_srun <= st_srun + 1;
            if(s2_rok) st_rrun <= st_rrun + 1;
            if(occ + int'(s2_sok) + int'(s2_rok) > DQN) st_qdrop <= st_qdrop + 1;
            if(pf_valid_o) st_off <= st_off + 1;
            begin
                int sh, sq, so;
                sh = 0;
                sq = 0;
                so = 0;
                for (int l = 0; l < 2; l++) sh += int'(sti_v_q[l]);
                for (int i = 0; i < STQ; i++) so += int'(stqv_q[i] && !(i == 0 && st_ok && pf_take_i));
                for (int l = 0; l < 2; l++) begin
                    logic f;
                    f = sti_v_q[l];
                    for (int i = 0; i < STR; i++) if(strv_q[i] && strl_q[i] == sti_l_q[l]) f = 0;
                    if(l == 1 && sti_v_q[0] && sti_l_q[1] == sti_l_q[0]) f = 0;
                    if(f) begin
                        if(so < STQ) sq++;
                        so++;
                    end
                end
                st_sthint <= st_sthint + longint'(sh);
                st_stq    <= st_stq + longint'(sq);
                if(so > STQ) st_stfull <= st_stfull + longint'(so - STQ);
                if(st_ok && pf_take_i) st_sttake <= st_sttake + 1;
            end
            if(pf_valid_o && pf_take_i) st_take <= st_take + 1;
        end
    final
        if($test$plusargs("pf_stats"))
            $display("NEO_L1PF %m events=%0d stride_hit=%0d stream_hit=%0d stride_runs=%0d stream_runs=%0d run_drop=%0d offered=%0d taken=%0d xpage_push=%0d xpage_full_drop=%0d xpage_probe=%0d xpage_hit=%0d xpage_ret_drop=%0d st_hint=%0d st_queued=%0d st_full_drop=%0d st_taken=%0d",
                     st_ev, st_shit, st_rhit, st_srun, st_rrun, st_qdrop, st_off, st_take, st_xpush, st_xfull, st_xtake,
                              st_xret, st_xrdrop, st_sthint, st_stq, st_stfull, st_sttake);
`endif

endmodule
