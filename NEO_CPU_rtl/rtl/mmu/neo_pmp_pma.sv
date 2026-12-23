// =====================================================================
// File        : neo_pmp_pma.sv
// Author      : Neo Tsai
// Description : Physical memory protection (PMP) and platform memory attributes (PMA).
//               * request  : {pa, size, access, hart, pbmt, page_shift}. The whole
//               byte range [pa, pa+2^size) is checked. With page_shift != 0 the whole
//               aligned 2^page_shift page containing pa is also evaluated;
//               pmp_page_uniform tells the TLB that every byte of the page gets the
//               same PMP entry and the same PMA region, and pmp_perm carries the
//               resulting R/W/X/AMO permission for the page.
//               * response : status OK with pma (after PBMT merge), or FAULT with an
//               access-fault cause. One registered stage; each lane has its own output
//               register (killable by tag only, so flush is ignored). PMP: 64 entries
//               per hart (pmpaddr in pmp_config[h*80+0..63], pmpcfg words in +64+2k),
//               OFF/TOR/NA4/NAPOT, lowest matching entry wins, partial matches fail,
//               M-mode is only constrained by locked entries and S/U accesses without
//               a matching entry fail. Smepmp: MML changes the meaning of L (M-only
//               rule / shared regions), MMWP makes an M-mode access without a matching
//               entry fail; RLB is handled in the CSR file. PMA: a platform map of up
//               to four regions (parameters); an access must lie entirely in one
//               region. PBMT (NC/IO) overrides the effective memory type of a present
//               region. It never grants physical R/W/X/AMO permission or makes a
//               vacant region present.
// Interface   : 8 request / response lanes, live context and pmp_config per hart.
// Note        : Flush is ignored (answers are matched by tag).
//               cbo.zero to a device region (attr 1) fails.
// =====================================================================
module neo_pmp_pma #(
    parameter logic [55:0] REG_LO[0:3] = '{56'h0000_1000_0000, 56'h0000_8000_0000, 56'h1, 56'h1},
    parameter logic [55:0] REG_HI[0:3] = '{
        56'h0000_1fff_ffff,
        56'h007f_ffff_ffff,
        56'h0,
        56'h0
    },  // inclusive; lo>hi disables
    parameter logic [7:0] REG_ATTR[0:3] = '{8'd1, 8'd0, 8'd0, 8'd0},
    parameter logic [3:0] REG_PERM[0:3] = '{
        4'b0011,
        4'b1111,
        4'b0,
        4'b0
    }  // R,W,X,AMO allowed in the region
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Request / Response ==========
    input  logic                                         request_valid_i[0:7],
    input  neo_contract_types_pkg::neo_pmp_req_t         request_bits_i[0:7],
    output logic                                         request_ready_o[0:7],
    output logic                                         response_valid_o[0:7],
    output neo_contract_types_pkg::neo_tlb_rsp_t         response_bits_o[0:7],
    input  logic                                         response_ready_i[0:7],
    // ========== Context / PMP Config ==========
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [63:0]                                  pmp_config_i[0:neo_contract_types_pkg::NEO_HARTS*80-1]
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_mmu_pkg::*;

    typedef struct packed {
        logic       partial;
        logic [2:0] rwx;
    } pe_t; //pmp result
    typedef struct packed {
        logic       full;
        logic [7:0] attr;
        logic [3:0] perm;
    } re_t; //pma result

    logic         rv_q[0:7];
    neo_tlb_rsp_t rq_q[0:7];
    logic         take[0:7];
    logic         busy;

    // permission of a matched PMP rule. l = lock bit
    function automatic logic [2:0] rule_rwx(input logic [7:0] cfg, input logic privm, input logic mml);
        logic l;
        logic shared;
        l      = cfg[7];
        shared = !cfg[0] && cfg[1]; //W without R
        if(!mml) return (privm && !l)? 3'b111 : cfg[2:0];
        if(!l && shared) return (privm || cfg[2])? 3'b011 : 3'b001;   // shared data
        if(!l) return (privm)? 3'b000 : cfg[2:0];                     // S/U rule
        if(shared) return (privm)? {1'b1, 1'b0, cfg[2]} : 3'b100;     // shared code
        if(cfg[2:0] == 3'b111) return 3'b001;                         // shared read-only
        return (privm)? cfg[2:0] : 3'b000;                            // M-only rule
    endfunction

    // PMP of [lo,hi), the first matched rule decides. Only part of the range matched -> partial
    function automatic pe_t pmp_eval(input logic [63:0] cf[0:79], input logic [56:0] lo,
                                     input logic [56:0] hi, input logic privm, input logic mml,
                                                                      input logic mmwp);
        pe_t r;
        bit found;
        logic [7:0]  cfg;
        logic [53:0] a;
        logic [53:0] pa;
        logic [53:0] m;
        logic [56:0] rlo;
        logic [56:0] rhi;
        r     = '0;
        found = 0;
        for (int i = 0; i < 64; i++) begin
            cfg = cf[64+2*(i/8)][(i%8)*8+:8];
            a   = cf[i][53:0];
            pa  = (i == 0)? 54'b0 : cf[i-1][53:0];
            m   = a ^ (a + 54'd1);
            rlo = 0;
            rhi = 0;
            case (cfg[4:3])
                2'd1: begin //TOR
                    rlo = {pa, 2'b0};
                    rhi = {a, 2'b0};
                end
                2'd2: begin //NA4
                    rlo = {a, 2'b0};
                    rhi = {a, 2'b0} + 57'd4;
                end
                2'd3: begin //NAPOT
                    rlo = {a & ~m, 2'b0};
                    rhi = rlo + ({1'b0, m, 2'b0} + 57'd4);
                end
                default: ;
            endcase
            if(!found && cfg[4:3] != 0 && rlo < rhi && rlo < hi && lo < rhi) begin
                found = 1;
                if(rlo <= lo && hi <= rhi) r.rwx = rule_rwx(cfg, privm, mml);
                else                       r.partial = 1;
            end
        end
        //沒match: M-mode全開(除非MMWP), S/U fail
        if(!found) r.rwx = (privm && !mmwp)? 3'b111 : 3'b000;
        return r;
    endfunction

    // the first region that has the whole range
    function automatic re_t pma_eval(input logic [56:0] lo, input logic [56:0] hi);
        re_t r;
        r = '0;
        for (int k = 0; k < 4; k++)
            if(!r.full && REG_LO[k] <= REG_HI[k] && lo >= 57'(REG_LO[k]) &&
               hi - 57'd1 <= 57'(REG_HI[k])) begin
                r.full = 1;
                r.attr = REG_ATTR[k];
                r.perm = REG_PERM[k];
            end
        return r;
    endfunction

    // {atomic, x, w, r}, atomic needs both r and w
    function automatic logic [3:0] both_perm(input pe_t p, input re_t m);
        return {m.perm[3] && p.rwx[0] && p.rwx[1], p.rwx[2], p.rwx[1], p.rwx[0]} & m.perm;
    endfunction

    // ========== Check One Access ==========
    function automatic neo_tlb_rsp_t check_access(input neo_pmp_req_t q);
        neo_tlb_rsp_t r;
        neo_context_t cx;
        logic [63:0]  cf[0:79];
        logic         privm;
        pe_t          pe;       // this access
        re_t          re;
        pe_t          pg;       // whole page
        re_t          rg;
        logic [56:0]  lo;
        logic [56:0]  hi;
        logic [56:0]  plo;
        logic [56:0]  phi;
        logic         ok;
        cx = context_i[q.hart];
        for (int i = 0; i < 80; i++) cf[i] = pmp_config_i[$unsigned(9'(int'(q.hart)*80+i))];
        privm = (eff_priv(cx, q.access) == 2'd3) && !q.hv; // HLV / HSV is never machine mode
        lo    = {1'b0, q.pa};
        hi    = lo + (57'd1 << q.size);
        pe    = pmp_eval(cf, lo, hi, privm, cx.mseccfg[0], cx.mseccfg[1]);
        re    = pma_eval(lo, hi);
        ok    = !pe.partial && re.full && pmp_class_ok(both_perm(pe, re), q.access, q.cbo) &&
            !(q.cbo_zero && re.attr == 1);
        r             = '0;
        r.tag         = q.tag;
        r.pa          = q.pa;
        r.ctx_version = q.ctx_version;
        if(ok) begin
            r.status  = NEO_STATUS_OK;
            r.zero_ok = re.attr != 1;
            //pbmt NC->2, IO->1
            if(q.pbmt == 2'd1)      r.pma = 8'd2;
            else if(q.pbmt == 2'd2) r.pma = 8'd1;
            else                    r.pma = re.attr;
        end
        else begin
            r.status      = NEO_STATUS_FAULT;
            r.fault.valid = 1;
            r.fault.cause = access_fault_cause(q.access);
            r.fault.tval  = 64'(q.pa);
        end
        //整個page再check一次 for TLB
        plo = lo & ~((57'd1 << q.page_shift) - 57'd1);
        phi = plo + (57'd1 << q.page_shift);
        pg  = pmp_eval(cf, plo, phi, privm, cx.mseccfg[0], cx.mseccfg[1]);
        rg  = pma_eval(plo, phi);
        if(ok && q.page_shift != 0 && !pg.partial && rg.full && rg.attr == re.attr) begin
            r.pmp_page_uniform = 1;
            r.pmp_perm         = both_perm(pg, rg);
        end
        return r;
    endfunction

    // ========== Lanes ==========
    always_comb begin
        for (int l = 0; l < 8; l++) begin
            request_ready_o[l]  = init_done_o && (!rv_q[l] || response_ready_i[l]);
            take[l]             = request_valid_i[l] && request_ready_o[l];
            response_valid_o[l] = rv_q[l];
            response_bits_o[l]  = (rv_q[l])? rq_q[l] : '0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 8; l++) rv_q[l] <= 0;
        else
            for (int l = 0; l < 8; l++) begin
                if(take[l])                  rv_q[l] <= 1;
                else if(response_ready_i[l]) rv_q[l] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 8; l++) rq_q[l] <= '0;
        else
            for (int l = 0; l < 8; l++) if(take[l]) rq_q[l] <= check_access(request_bits_i[l]);
    end

    // ========== Init / Quiesce / Flush ==========
    always_comb begin
        busy = 0;
        for (int l = 0; l < 8; l++) if(rv_q[l]) busy = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & {NEO_HARTS{!busy}};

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
    `include "neo_pmp_pma_checks.svh"
`endif
`endif

endmodule
