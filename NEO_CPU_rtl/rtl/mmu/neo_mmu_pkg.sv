// =====================================================================
// File        : neo_mmu_pkg.sv
// Author      : Neo Tsai
// Description : Shared MMU helpers (translation address math, privilege and permission
//               checks). access: 0 fetch, 1 read, 2 write, 3 atomic. perm bits: 0 R,1
//               W,2 X,3 U,4 G,5 A,6 D. pmp_perm bits: 0 R,1 W,2 X,3 AMO. pma: 0 normal
//               RAM, 1 device/IO, 2 non-cacheable memory.
// Interface   : package only (functions and default PMA map).
// Note        : Default PMA: region 0 is device / IO (R/W only), region 1 is
//               normal RAM; regions 2 and 3 are disabled (lo > hi).
// =====================================================================
package neo_mmu_pkg;
    import neo_contract_types_pkg::*;

    // Default platform map; CPU integrations may override all four regions by parameters.
    // ========== Default PMA Map ==========
    localparam logic [55:0] DEFAULT_PMA_LO[0:3] = '{
        56'h0000_1000_0000,
        56'h0000_8000_0000,
        56'h1,
        56'h1
    };
    localparam logic [55:0] DEFAULT_PMA_HI[0:3] = '{
        56'h0000_1fff_ffff,
        56'h007f_ffff_ffff,
        56'h0,
        56'h0
    };
    localparam logic [7:0] DEFAULT_PMA_ATTR[0:3] = '{8'd1, 8'd0, 8'd0, 8'd0};
    localparam logic [3:0] DEFAULT_PMA_PERM[0:3] = '{4'b0011, 4'b1111, 4'b0, 4'b0};
    //access code
    localparam logic [1:0] ACC_FETCH = 2'd0, ACC_READ = 2'd1, ACC_WRITE = 2'd2, ACC_ATOMIC = 2'd3;
    // ========== H Extension ==========
    // hv marks a hypervisor load/store (HLV / HSV / HLVX): it is translated as a virtualized access (V=1: VS-stage then G-stage) with the
    // nominal privilege hstatus.SPVP, whatever the hart's own mode is. mstatus.MPRV with MPV does the same for ordinary data accesses
    // of M-mode (MPP != M). Context bits: status[17] MPRV, [12:11] MPP, [39] MPV; hstatus[7] SPVP.
    // Privilege that the access is performed with (MPRV only applies to data accesses).
    function automatic logic [1:0] eff_priv_h(input neo_context_t c, input logic [1:0] access,
                                              input logic hv);
        if(hv) return (c.hstatus[7])? 2'd1 : 2'd0;
        if(access != ACC_FETCH && c.priv == 2'd3 && c.status[17]) return c.status[12:11];
        return c.priv;
    endfunction

    function automatic logic [1:0] eff_priv(input neo_context_t c, input logic [1:0] access);
        return eff_priv_h(c, access, 1'b0);
    endfunction
    // translated as V=1 (two-stage)
    function automatic logic eff_virt(input neo_context_t c, input logic [1:0] access,
                                      input logic hv);
        if(hv) return 1'b1;
        if(access != ACC_FETCH && c.priv == 2'd3 && c.status[17] && c.status[12:11] != 2'd3)
            return c.status[39];
        return c.virtualized && c.priv != 2'd3;
    endfunction

    function automatic logic [3:0] s1_mode(input neo_context_t c, input logic ev);
        return (ev)? c.vsatp[63:60] : c.satp[63:60];
    endfunction

    function automatic logic [15:0] s1_asid(input neo_context_t c, input logic ev);
        return (ev)? c.vsatp[59:44] : c.satp[59:44];
    endfunction

    function automatic logic [13:0] g_vmid(input neo_context_t c);
        return c.hgatp[57:44];
    endfunction

    function automatic logic g_bare(input neo_context_t c);
        return c.hgatp[63:60] == 4'd0;
    endfunction

    function automatic logic s1_bare(input neo_context_t c, input logic ev, input logic [1:0] ep);
        return (ev)? (c.vsatp[63:60] == 4'd0) : (ep == 2'd3 || c.satp[63:60] == 4'd0);
    endfunction
    // no translation at all
    function automatic logic is_bare_h(input neo_context_t c, input logic [1:0] access,
                                       input logic hv);
        logic       ev;
        logic [1:0] ep;
        ev = eff_virt(c, access, hv);
        ep = eff_priv_h(c, access, hv);
        return (ev)? (s1_bare(c, 1'b1, ep) && g_bare(c)) : s1_bare(c, 1'b0, ep);
    endfunction

    function automatic logic is_bare(input neo_context_t c, input logic [1:0] access);
        return is_bare_h(c, access, 1'b0);
    endfunction
    // Smnpm/Ssnpm: apply only to explicit data addresses, before triggers and
    // translation. HLVX and effective MXR emulate instruction accesses and bypass
    // masking. M-mode has no Smmpm; MPRV still selects the effective S/U policy.
    function automatic logic [63:0] mask_pointer(input neo_context_t c, input logic [63:0] a,
                                                 input logic [1:0] access, input logic hv,
                                                                                              input logic hx);
        logic [1:0] ep;
        logic [1:0] pmm;
        logic       ev;
        logic       mxr;
        logic       physical;
        ep  = eff_priv_h(c, access, hv);
        ev  = eff_virt(c, access, hv);
        mxr = c.status[19] || (ev && c.vsstatus[19]);
        pmm = 2'b00;
        if(ep == 2'd1) pmm = (ev)? c.henvcfg[33:32] : c.menvcfg[33:32];
        else if(ep == 2'd0) pmm = (hv && c.priv == 2'd0)? c.hstatus[49:48] : c.senvcfg[33:32];
        physical = s1_bare(c, ev, ep);
        if(access == ACC_FETCH || hx || mxr) return a;
        case (pmm)
            2'b10: return {{7{!physical && a[56]}}, a[56:0]};
            2'b11: return {{16{!physical && a[47]}}, a[47:0]};
            default: return a;
        endcase
    endfunction

    // ========== Levels / Address Range ==========
    function automatic int s1_levels(input neo_context_t c, input logic ev); //mode 9 = Sv48
        return (s1_mode(c, ev) == 4'd9)? 4 : 3;
    endfunction

    function automatic int levels_of(input neo_context_t c);
        return s1_levels(c, 1'b0);
    endfunction

    function automatic int g_levels(input neo_context_t c);
        return (c.hgatp[63:60] == 4'd9)? 4 : 3;
    endfunction
    // guest-physical address range of the G-stage (Sv39x4: 41 bits, Sv48x4: 50 bits)
    function automatic logic gpa_ok(input neo_context_t c, input logic [63:0] a);
        if(c.hgatp[63:60] == 4'd9) return a[63:50] == 14'b0;
        if(c.hgatp[63:60] == 4'd8) return a[63:41] == 23'b0;
        return a[63:56] == 8'b0;
    endfunction
    // Sv39 / Sv48 canonical form of the virtual address
    function automatic logic canonical(input logic [63:0] va, input int levels);
        if(levels == 4) return va[63:48] == {16{va[47]}};
        return va[63:39] == {25{va[38]}};
    endfunction
    // address check of a request that hits an entry: stage-1 canonical form, or the guest-physical range when stage 1 is bare under V=1
    function automatic logic va_ok(input neo_context_t c, input logic ev, input logic [1:0] ep,
                                   input logic [63:0] va);
        if(!ev) return (s1_bare(c, 1'b0, ep))? (va[63:56] == 8'b0) : canonical(va, s1_levels(c, 1'b0));
        if(s1_bare(c, 1'b1, ep)) return gpa_ok(c, va);
        return canonical(va, s1_levels(c, 1'b1));
    endfunction
    // ========== Permission Checks ==========
    // Leaf PTE permission check including the A/D (Svade) rules.
    function automatic logic perm_ok(input logic [7:0] p, input logic [1:0] access,
                                     input logic [1:0] priv, input logic sum, input logic mxr);
        logic ok;
        case (access)
            ACC_FETCH: ok = p[2];
            ACC_READ: ok = p[0] || (mxr && p[2]);
            ACC_WRITE: ok = p[1];
            default: ok = p[1] && p[0];
        endcase
        if(priv == 2'd0) ok = ok && p[3];
        else if(priv == 2'd1) ok = ok && (!p[3] || (sum && access != ACC_FETCH));
        ok = ok && p[5] && (access < 2'd2 || p[6]);
        return ok;
    endfunction
    // Permission check of a cached two-stage (or one-stage) translation. perm1 = stage-1 leaf bits, perm2 = G-stage leaf bits.
    // V=1: stage 1 uses vsstatus.SUM and MXR (vsstatus.MXR or mstatus.MXR); the G-stage treats every access as a user access and uses mstatus.MXR.
    // HLVX: the execute permission of both stages makes the page readable.
    function automatic logic tlb_perm_ok(input neo_context_t c, input logic ev, input logic [1:0] ep,
                                         input logic hx, input logic [1:0] access, input logic s1b,
                                                                              input logic gb, input logic [7:0] perm1,
                                                                              input logic [7:0] perm2, input logic cbo = 0);
        logic [1:0] acc;
        logic       ok;
        acc = (hx)? ACC_FETCH : (cbo ? ACC_READ : access);
        ok  = 1;
        if(!s1b)
            ok = ok && perm_ok(
                    perm1,
                    acc,
                    ep,
                    ev ? c.vsstatus[18] : c.status[18],
                    ev ? (c.vsstatus[19] | c.status[19]) : c.status[19]
                );
        if(ev && !gb) ok = ok && perm_ok(perm2, acc, 2'd0, 1'b0, c.status[19]);
        return ok;
    endfunction

    // ========== Fault Causes ==========
    function automatic logic [63:0] page_fault_cause(input logic [1:0] access); //12 13 15
        return (access == ACC_FETCH)? 64'd12 : (access == ACC_READ ? 64'd13 : 64'd15);
    endfunction

    function automatic logic [63:0] guest_fault_cause(input logic [1:0] access); //20 21 23
        return (access == ACC_FETCH)? 64'd20 : (access == ACC_READ ? 64'd21 : 64'd23);
    endfunction

    function automatic logic [63:0] access_fault_cause(input logic [1:0] access); //1 5 7
        return (access == ACC_FETCH)? 64'd1 : (access == ACC_READ ? 64'd5 : 64'd7);
    endfunction

    function automatic logic pmp_class_ok(input logic [3:0] pp, input logic [1:0] access,
                                          input logic cbo = 0);
        if(cbo) return pp[0] || pp[1]; //cbo 有R或W就好
        case (access)
            ACC_FETCH: return pp[2];
            ACC_READ: return pp[0];
            ACC_WRITE: return pp[1];
            default: return pp[3] && pp[0] && pp[1];
        endcase
    endfunction

endpackage
