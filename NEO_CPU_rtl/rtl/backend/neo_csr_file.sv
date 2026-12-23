// =====================================================================
// File        : neo_csr_file.sv
// Author      : Neo Tsai
// Description : All CSRs of every hart, SYSTEM instructions and trap entry.
//               An operation comes early and waits. It reports PREPARED, and when
//               the ROB head names it, it runs in one cycle: read CSR, write CSR,
//               old value goes out as the result.
//               k_q : IDLE -> PREP (report) -> AWAIT (wait head) -> OUT -> IDLE
//                     before OUT it may stop in
//                     INV (SFENCE, wait MMU), FEN (fence, wait stores),
//                     CTR (counter write, wait PMU).
//               State of one hart is one struct s_q. Next state in 3 steps:
//               s_ret (retire flags) -> s_run (trap or head) -> s_d (dirty, overflow).
//               Have : M/S/U, H (V mode, vs* CSRs), PMP + Smepmp, Sstc, Sscofpmf,
//                      Sdtrig (4 mcontrol6), Svinval, F/D/V state.
//               No   : debug mode CSRs, mstatush, Smstateen.
//               mcycle / minstret / mhpmcounter are in neo_pmu, only the events and
//               the write value are here.
// Interface   : operation / head / trap in; result, done, prepared, context out;
//               invalidate to MMU, counter write to PMU, irq / perf control.
// Note        : fence_i_* 沒在用(FENCE 都走 order unit),output 直接接 0
//               mtinst / htinst always 0, that is allowed
// =====================================================================
module neo_csr_file #(
    parameter bit ENABLE_FP         = 0,
    parameter bit ENABLE_V          = ENABLE_FP
) (
    // ========== Clock / Reset ==========
    input  logic                                                clk_i,
    input  logic                                                rst_ni,

    // ========== Control / Flush ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_quiescent_o,
    output logic                                                init_done_o,
    input  neo_contract_types_pkg::neo_flush_t                  ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_flush_ack_o,

    // ========== Head / Operation ==========
    input  logic                                                head_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_req_t               head_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                head_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                operation_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_scalar_exec_t            operation_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                operation_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                done_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t               done_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                done_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Trap ==========
    input  logic                                                trap_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_trap_t                   trap_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                trap_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Context / Retire ==========
    output neo_contract_types_pkg::neo_context_t                context_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t                 retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== MMU Invalidate ==========
    output logic                                                invalidate_valid_o,
    output neo_contract_types_pkg::neo_translation_invalidate_t invalidate_bits_o,
    input  logic                                                invalidate_ready_i,
    input  logic                                                invalidated_valid_i,
    input  neo_contract_types_pkg::neo_order_rsp_t              invalidated_bits_i,
    output logic                                                invalidated_ready_o,

    // ========== Result ==========
    output logic                                                result_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_result_t                 result_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                result_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== PMP / IRQ ==========
    output logic [63:0]                                         pmp_config_o[0:neo_contract_types_pkg::NEO_HARTS*80-1],
    input  neo_contract_types_pkg::neo_irq_t                    irq_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        store_empty_i,

    // ========== FENCE.I (not used) ==========
    output logic                                                fence_i_valid_o,
    output neo_contract_types_pkg::neo_head_req_t               fence_i_bits_o,
    input  logic                                                fence_i_ready_i,
    input  logic                                                fence_i_done_valid_i,
    input  neo_contract_types_pkg::neo_head_rsp_t               fence_i_done_bits_i,
    output logic                                                fence_i_done_ready_o,

    // ========== FP Dirty / Trap Done ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        fp_dirty_i,
    output logic                                                trap_done_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t               trap_done_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                trap_done_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== IRQ / Perf Control ==========
    output neo_contract_types_pkg::neo_irq_control_t            irq_control_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_perf_control_t           perf_control_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Counters (neo_pmu) ==========
    input  logic [63:0]                                         counter_i[0:neo_contract_types_pkg::NEO_HARTS*32-1],
    output logic                                                counter_write_valid_o,
    output neo_contract_types_pkg::neo_counter_req_t            counter_write_bits_o,
    input  logic                                                counter_write_ready_i,
    input  logic                                                counter_written_valid_i,
    input  neo_contract_types_pkg::neo_counter_rsp_t            counter_written_bits_i,
    output logic                                                counter_written_ready_o,
    input  logic [63:0]                                         time_value_i,

    // ========== Prepared ==========
    output logic                                                prepared_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_completion_t             prepared_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                prepared_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Misc ==========
    input  logic [63:0]                                         hart_id_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [31:0]                                         counter_overflow_i[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // ========== Types ==========
    localparam logic [1:0] PU = 2'd0;
    localparam logic [1:0] PS = 2'd1;
    localparam logic [1:0] PM = 2'd3;
    localparam logic [2:0] K_IDLE  = 3'd0;
    localparam logic [2:0] K_PREP  = 3'd1;
    localparam logic [2:0] K_AWAIT = 3'd2;
    localparam logic [2:0] K_INV   = 3'd3;
    localparam logic [2:0] K_OUT   = 3'd4;
    localparam logic [2:0] K_FEN   = 3'd5;
    localparam logic [2:0] K_CTR   = 3'd7;
    typedef struct packed {
        logic [1:0]        priv;
        logic              sie;
        logic              mie;
        logic              spie;
        logic              mpie;
        logic              spp;
        logic              mprv;
        logic              sum;
        logic              mxr;
        logic              tvm;
        logic              tw;
        logic              tsr;
        logic [1:0]        mpp;
        logic [63:0]       medeleg;
        logic [63:0]       mideleg;
        logic [63:0]       mie_r;
        logic [63:0]       mtvec;
        logic [63:0]       mscratch;
        logic [63:0]       mepc;
        logic [63:0]       mcause;
        logic [63:0]       mtval;
        logic [63:0]       mcounteren;
        logic [63:0]       scounteren;
        logic [63:0]       mcountinhibit;
        logic [63:0]       menvcfg;
        logic [63:0]       senvcfg;
        logic [63:0]       mseccfg;
        logic              ssip;
        logic              stip;
        logic              seip;
        logic              lcof;
        logic [63:0]       stimecmp;
        logic [63:0]       satp;
        logic [63:0]       stvec;
        logic [63:0]       sscratch;
        logic [63:0]       sepc;
        logic [63:0]       scause;
        logic [63:0]       stval;
        logic [63:0]       mcycle;
        logic [63:0]       minstret;
        logic [15:0]       ctx_version;
        logic [1:0]        fs;
        logic [4:0]        fflags;
        logic [2:0]        frm;
        logic [28:0][63:0] hpmevent;
        logic [1:0]        tsel;
        logic [3:0][63:0]  tdata1; // triggers
        logic [3:0][63:0]  tdata2;
        logic [63:0]       vtype;
        logic [15:0]       vl;
        logic [8:0]        vstart;
        logic [1:0]        vxrm;
        logic              vxsat;
        logic [1:0]        vs;
        // H
        logic              v;      // V mode
        logic              mpv;
        logic              mgva;
        logic              hgva;
        logic              spv;
        logic              spvp;
        logic              hu;
        logic              vtvm;
        logic              vtw;
        logic              vtsr;
        logic [5:0]        vgein;
        logic [1:0]        hupmm;  // hstatus
        logic [63:0]       hedeleg;
        logic [63:0]       hideleg;
        logic [63:0]       hvip;
        logic [63:0]       hgeie;
        logic [63:0]       hcounteren;
        logic [63:0]       htimedelta;
        logic [63:0]       htval;
        logic [63:0]       htinst;
        logic [63:0]       hgatp;
        logic [63:0]       henvcfg;
        logic [63:0]       mtval2;
        logic [63:0]       mtinst;
        logic [63:0]       vsatp;
        logic [63:0]       vstvec;
        logic [63:0]       vsscratch;
        logic [63:0]       vsepc;
        logic [63:0]       vscause;
        logic [63:0]       vstval;
        logic [63:0]       vstimecmp;
        logic              vsie_b;
        logic              vspie;
        logic              vsspp;
        logic              vssum;
        logic              vsmxr;
        logic [1:0]        vsfs;   // vsstatus
        logic [1:0]        vsvs;
    } hs_t;

    // ========== Masks ==========
    localparam logic [63:0] SSTATUS_MASK = 64'h0000_0003_0000_0000 | (64'h1 << 1) | (64'h1 << 5) |
        (64'h1 << 8) | (64'h1 << 18) | (64'h1 << 19) |
        (ENABLE_FP ? ((64'h3 << 13) | (64'h1 << 63)) : 64'h0) |
        (ENABLE_V ? ((64'h3 << 9) | (64'h1 << 63)) : 64'h0);
    //A B C H I M S U, F D, V
    localparam logic [63:0] MISA = (64'd2 << 62) | (64'd1 << 0) | (64'd1 << 1) | (64'd1 << 2) | (64'd1 << 7) |
        (64'd1 << 8) | (64'd1 << 12) | (64'd1 << 18) | (64'd1 << 20) |
        (ENABLE_FP ? ((64'd1 << 5) | (64'd1 << 3)) : 64'd0) | (ENABLE_V ? (64'd1 << 21) : 64'd0);
    //VSSI 2, VSTI 6, VSEI 10, SGEI 12
    localparam logic [63:0] HMASK        = (64'd1 << 2) | (64'd1 << 6) | (64'd1 << 10) | (64'd1 << 12);
    localparam logic [63:0] HIDELEG_MASK = (64'd1 << 2) | (64'd1 << 6) | (64'd1 << 10);
    localparam logic [63:0] SIP_MASK     = (64'd1 << 1) | (64'd1 << 5) | (64'd1 << 9) | (64'd1 << 13);
    localparam logic [63:0] MIE_MASK     = SIP_MASK | (64'd1 << 3) | (64'd1 << 7) | (64'd1 << 11) | HMASK;
    localparam logic [63:0] MIDELEG_MASK = SIP_MASK;
    // + VS ecall 10, guest page fault 20 21 23, virtual instruction 22
    localparam logic [63:0] MEDELEG_MASK = 64'hb3ff | (64'd1 << 10) | (64'hf << 20);
    localparam logic [63:0] HEDELEG_MASK = 64'hb1ff;
    localparam logic [63:0] HGEIE_MASK   = {32'b0, 31'h7fff_ffff, 1'b0};   //GEILEN = 31

    // ========== State ==========
    hs_t                         s_q[0:NEO_HARTS-1];
    hs_t                         s_ret[0:NEO_HARTS-1];
    hs_t                         s_trap[0:NEO_HARTS-1];
    hs_t                         s_exec[0:NEO_HARTS-1];
    hs_t                         s_run[0:NEO_HARTS-1];
    hs_t                         s_d[0:NEO_HARTS-1];
    logic [63:0]                 pmpaddr_q[0:NEO_HARTS-1][0:63];
    logic [63:0]                 pmpcfg_q[0:NEO_HARTS-1][0:7];    //pmpcfg0 2 4 ... 14
    logic                        pmp_lock[0:NEO_HARTS-1];         //some rule is locked

    // ========== Operation Slot ==========
    logic [2:0]                  k_q[0:NEO_HARTS-1];
    neo_scalar_exec_t            op_q[0:NEO_HARTS-1];
    logic                        k_wait[0:NEO_HARTS-1];           //running, a trap must wait
    logic                        op_take[0:NEO_HARTS-1];
    logic                        op_kill[0:NEO_HARTS-1];
    logic                        op_report[0:NEO_HARTS-1];
    logic                        op_end[0:NEO_HARTS-1];           //INV / FEN / CTR is over
    logic                        trap_go[0:NEO_HARTS-1];
    logic                        head_go[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]        blocked;
    // output registers
    logic                        pv_q[0:NEO_HARTS-1];
    neo_completion_t             pq_q[0:NEO_HARTS-1];
    logic                        res_v_q[0:NEO_HARTS-1];
    neo_result_t                 res_q[0:NEO_HARTS-1];
    logic                        done_v_q[0:NEO_HARTS-1];
    neo_head_rsp_t               done_q[0:NEO_HARTS-1];
    logic                        tdone_v_q[0:NEO_HARTS-1];
    neo_head_rsp_t               tdone_q[0:NEO_HARTS-1];

    // ========== Execute At Head ==========
    logic [31:0]                 x_insn[0:NEO_HARTS-1];
    logic [11:0]                 x_csr[0:NEO_HARTS-1];
    logic [2:0]                  x_f3[0:NEO_HARTS-1];
    logic                        x_is_csr[0:NEO_HARTS-1];
    logic                        x_is_vset[0:NEO_HARTS-1];
    logic                        x_is_sys[0:NEO_HARTS-1];
    logic                        x_is_fence[0:NEO_HARTS-1];
    logic                        x_is_inv[0:NEO_HARTS-1];         //SFENCE / HFENCE
    logic [63:0]                 csr_src[0:NEO_HARTS-1];
    logic [65:0]                 csr_rd[0:NEO_HARTS-1];           //{virtual, legal, value}
    logic                        csr_dowrite[0:NEO_HARTS-1];
    logic                        csr_bad[0:NEO_HARTS-1];
    logic                        csr_we[0:NEO_HARTS-1];
    logic [63:0]                 csr_rmw[0:NEO_HARTS-1];
    logic [63:0]                 csr_new[0:NEO_HARTS-1];
    logic                        we_pmpcfg[0:NEO_HARTS-1];
    logic                        we_pmpaddr[0:NEO_HARTS-1];
    logic                        we_seccfg[0:NEO_HARTS-1];
    logic                        we_ctr[0:NEO_HARTS-1];
    logic [7:0]                  pmpcfg_byte_ok[0:NEO_HARTS-1];
    logic [5:0]                  pmpaddr_i[0:NEO_HARTS-1];
    logic [7:0]                  pmp_own[0:NEO_HARTS-1];          //cfg of this address and of the next one
    logic [7:0]                  pmp_next[0:NEO_HARTS-1];
    logic                        pmpaddr_ok[0:NEO_HARTS-1];
    logic [80:0]                 vset_out[0:NEO_HARTS-1];
    neo_fault_t                  x_fault[0:NEO_HARTS-1];
    logic [63:0]                 x_old[0:NEO_HARTS-1];            //result data
    logic [63:0]                 x_target[0:NEO_HARTS-1];
    logic [2:0]                  x_next[0:NEO_HARTS-1];           //next k_q

    // ========== Counter Write ==========
    logic [63:0]                 ctr_h[0:NEO_HARTS-1][0:31];
    logic                        ctr_pend_q[0:NEO_HARTS-1];
    logic [4:0]                  ctr_idx_q[0:NEO_HARTS-1];
    logic [63:0]                 ctr_data_q[0:NEO_HARTS-1];
    logic [1:0]                  ctr_rr_q;
    int                          ctr_pick;                        //hart on the port, -1 none
    logic                        ctr_sent;

    // ========== MMU Invalidate ==========
    logic                        inv_v_q;
    neo_translation_invalidate_t inv_q;
    neo_translation_invalidate_t inv_d;
    logic [31:0]                 inv_insn;
    logic [1:0]                  inv_h_q;
    logic                        inv_wait_q[0:NEO_HARTS-1];
    logic [1:0]                  inv_rr_q;
    int                          inv_pick;

    // ========== CSR Views ==========
    function automatic logic [63:0] mstatus_of(input hs_t s);
        logic [63:0] v;
        v        = '0;
        v[1]     = s.sie;
        v[3]     = s.mie;
        v[5]     = s.spie;
        v[7]     = s.mpie;
        v[8]     = s.spp;
        v[12:11] = s.mpp;
        v[17]    = s.mprv;
        v[18]    = s.sum;
        v[19]    = s.mxr;
        v[20]    = s.tvm;
        v[21]    = s.tw;
        v[22]    = s.tsr;
        v[33:32] = 2'd2;
        v[35:34] = 2'd2;
        v[38]    = s.mgva;
        v[39]    = s.mpv;
        if(ENABLE_FP) v[14:13] = s.fs;
        if(ENABLE_V)  v[10:9]  = s.vs;
        v[63]    = (ENABLE_FP && s.fs == 2'd3) || (ENABLE_V && s.vs == 2'd3);
        return v;
    endfunction

    //status of the guest, sstatus when V = 1
    function automatic logic [63:0] vsstatus_of(input hs_t s);
        logic [63:0] v;
        v        = '0;
        v[1]     = s.vsie_b;
        v[5]     = s.vspie;
        v[8]     = s.vsspp;
        v[18]    = s.vssum;
        v[19]    = s.vsmxr;
        v[33:32] = 2'd2;
        if(ENABLE_FP) v[14:13] = s.vsfs;
        if(ENABLE_V)  v[10:9]  = s.vsvs;
        v[63]    = (ENABLE_FP && s.vsfs == 2'd3) || (ENABLE_V && s.vsvs == 2'd3);
        return v;
    endfunction

    function automatic logic [63:0] hstatus_of(input hs_t s);
        logic [63:0] v;
        v        = '0;
        v[5]     = s.hgva;
        v[6]     = s.spv;
        v[7]     = s.spvp;
        v[8]     = s.hu;
        v[17:12] = s.vgein;
        v[20]    = s.vtvm;
        v[21]    = s.vtw;
        v[22]    = s.vtsr;
        v[33:32] = 2'd2;
        v[49:48] = s.hupmm;
        return v;
    endfunction

    //timer: compare with stimecmp when STCE = 1, else the software bit
    function automatic logic stip_eff(input hs_t s, input logic [63:0] time_v);
        return (s.menvcfg[63])? (time_v >= s.stimecmp) : s.stip;
    endfunction

    function automatic logic vstip_eff(input hs_t s, input logic [63:0] time_v);
        return s.hvip[6] | (s.henvcfg[63] && (time_v + s.htimedelta) >= s.vstimecmp);
    endfunction

    function automatic logic [63:0] hip_of(input hs_t s, input neo_irq_t irq,
                                           input logic [63:0] time_v);
        logic [63:0] v;
        v     = '0;
        v[2]  = s.hvip[2];
        v[6]  = vstip_eff(s, time_v);
        v[10] = s.hvip[10] | (s.vgein != 0 && (s.vgein <= 31 && irq.guest_ext[s.vgein]));
        v[12] = |(irq.guest_ext & s.hgeie & 64'h0000_0000_ffff_fffe);
        return v;
    endfunction

    function automatic logic [63:0] mip_of(input hs_t s, input neo_irq_t irq,
                                           input logic [63:0] time_v);
        logic [63:0] v;
        v     = '0;
        v[1]  = s.ssip | irq.ssip;
        v[3]  = irq.msip;
        v[5]  = stip_eff(s, time_v) | (!s.menvcfg[63] && irq.stip);
        v[7]  = irq.mtip;
        v[9]  = s.seip | irq.seip;
        v[11] = irq.meip;
        v[13] = s.lcof;
        return v | hip_of(s, irq, time_v);
    endfunction

    function automatic logic [63:0] vsip_of(input hs_t s, input neo_irq_t irq,
                                            input logic [63:0] time_v);
        logic [63:0] hip;
        hip = hip_of(s, irq, time_v);
        return (hip & s.hideleg & HIDELEG_MASK) >> 1;
    endfunction

    function automatic logic [63:0] vsie_of(input hs_t s);
        return (s.mie_r & s.hideleg & HIDELEG_MASK) >> 1;
    endfunction

    //VS and SGEI always go to HS
    function automatic logic [63:0] mideleg_of(input hs_t s);
        return s.mideleg | HMASK;
    endfunction

    // ========== CSR Address ==========
    function automatic logic is_pmpaddr(input logic [11:0] a);
        return a >= 12'h3b0 && a <= 12'h3ef;
    endfunction

    function automatic logic is_pmpcfg(input logic [11:0] a);
        return a >= 12'h3a0 && a <= 12'h3af;
    endfunction

    //mcycle minstret mhpmcounter3~31
    function automatic logic is_counter(input logic [11:0] a);
        return a == 12'hb00 || (a >= 12'hb02 && a <= 12'hb1f);
    endfunction

    function automatic logic csr_writable(input logic [11:0] a);
        return a[11:10] != 2'b11;
    endfunction

    //V = 1: S CSR -> vs CSR
    function automatic logic [11:0] csr_alias(input hs_t s, input logic [11:0] a);
        if(!s.v) return a;
        case (a)
            12'h100: return 12'h200;
            12'h104: return 12'h204;
            12'h105: return 12'h205;
            12'h140: return 12'h240;
            12'h141: return 12'h241;
            12'h142: return 12'h242;
            12'h143: return 12'h243;
            12'h144: return 12'h244;
            12'h180: return 12'h280;
            12'h14d: return 12'h24d;
            default: return a;
        endcase
    endfunction

    //FP / vector unit is off. V = 1 needs both status on
    function automatic logic fs_off(input hs_t s);
        return !ENABLE_FP || s.fs == 2'd0 || (s.v && s.vsfs == 2'd0);
    endfunction

    function automatic logic vs_off(input hs_t s);
        return !ENABLE_V || s.vs == 2'd0 || (s.v && s.vsvs == 2'd0);
    endfunction

    // ========== CSR Read ==========
    // {virtual, legal, value}. Not legal: virtual = 1 cause 22, else illegal instruction
    function automatic logic [65:0] csr_read(
        input hs_t s, input logic [1:0] h, input logic [11:0] a0, input neo_irq_t irq,
        input logic [63:0] time_v, input logic [63:0] hart_id, input logic [63:0] ctr[0:31]);
        logic [63:0] v;
        logic        ok;
        logic        virt;
        logic [11:0] a;
        v    = '0;
        ok   = 1;
        virt = 0;
        a    = csr_alias(s, a0);
        //a0[9:8] : 0 U, 1 S, 2 H, 3 M
        if(s.v && a0[9:8] == 2'd3) ok = 0;
        else if(s.v && (a0[9:8] == 2'd2 || (a0[9:8] == 2'd1 && s.priv == PU))) begin
            ok   = 0;
            virt = 1;
        end
        else if(!s.v && a0[9:8] == 2'd2 && s.priv == PU)     ok = 0;
        else if(!s.v && a0[9:8] != 2'd2 && a0[9:8] > s.priv) ok = 0;
        //unit is off
        if(a inside {12'h001, 12'h002, 12'h003} && fs_off(s)) ok = 0;
        if(a inside {12'h008, 12'h009, 12'h00a, 12'h00f, 12'hc20, 12'hc21, 12'hc22} && vs_off(s)) ok = 0;
        //tvm
        if((a == 12'h180 || a == 12'h680) && s.priv == PS && !s.v && s.tvm) ok = 0;
        //cycle time instret hpmcounter : mcounteren, hcounteren, scounteren
        if(a >= 12'hc00 && a <= 12'hc1f && s.priv != PM && !s.mcounteren[a[4:0]]) ok = 0;
        else if(a >= 12'hc00 && a <= 12'hc1f && s.v && !s.hcounteren[a[4:0]]) begin
            ok   = 0;
            virt = 1;
        end
        else if(a >= 12'hc00 && a <= 12'hc1f && s.priv == PU && !s.scounteren[a[4:0]]) begin
            ok   = 0;
            virt = s.v;
        end
        case (a)
            12'h001: v = {59'b0, s.fflags};
            12'h002: v = {61'b0, s.frm};
            12'h003: v = {56'b0, s.frm, s.fflags};
            12'h008: v = {55'b0, s.vstart};
            12'h009: v = {63'b0, s.vxsat};
            12'h00a: v = {62'b0, s.vxrm};
            12'h00f: v = {61'b0, s.vxrm, s.vxsat};
            12'hc20: v = {48'b0, s.vl};
            12'hc21: v = s.vtype;
            12'hc22: v = 64'd32;
            //scountovf
            12'hda0: begin
                for (int i = 3; i < 32; i++)
                    if(s.priv == PM || (s.mcounteren[i] && (!s.v || s.hcounteren[i])))
                        v[i] = s.hpmevent[i-3][63];
            end
            12'h300: v = mstatus_of(s);
            12'h301: v = MISA;
            12'h302: v = s.medeleg;
            12'h303: v = mideleg_of(s);
            12'h304: v = s.mie_r;
            12'h305: v = s.mtvec;
            12'h306: v = {32'b0, s.mcounteren[31:0]};
            12'h320: v = {32'b0, s.mcountinhibit[31:0]};
            12'h340: v = s.mscratch;
            12'h341: v = s.mepc;
            12'h342: v = s.mcause;
            12'h343: v = s.mtval;
            12'h344: v = mip_of(s, irq, time_v);
            12'h34a: v = s.mtinst;
            12'h34b: v = s.mtval2;
            12'h14d: begin
                v = s.stimecmp;
                if(s.priv == PS && !(s.menvcfg[63] && s.mcounteren[1])) ok = 0;
            end
            12'h24d: begin
                v = s.vstimecmp;
                if(s.v && !(s.menvcfg[63] && s.mcounteren[1])) ok = 0;
                else if(s.v && !s.henvcfg[63]) begin
                    ok   = 0;
                    virt = 1;
                end
            end
            12'h30a: v = s.menvcfg;
            12'h747: v = s.mseccfg;
            12'h7a0: v = {62'b0, s.tsel};
            12'h7a1: v = s.tdata1[s.tsel];
            12'h7a2: v = s.tdata2[s.tsel];
            12'h7a3: v = 64'b0;
            12'h7a4: v = 64'h40;                         //tinfo: mcontrol6 only
            12'hf11, 12'hf12, 12'hf13, 12'hf15: v = '0;
            12'hf14: v = hart_id;
            12'h100: v = mstatus_of(s) & SSTATUS_MASK;
            12'h104: v = s.mie_r & s.mideleg & SIP_MASK;
            12'h105: v = s.stvec;
            12'h106: v = {32'b0, s.scounteren[31:0]};
            12'h10a: v = s.senvcfg;
            12'h140: v = s.sscratch;
            12'h141: v = s.sepc;
            12'h142: v = s.scause;
            12'h143: v = s.stval;
            12'h144: v = mip_of(s, irq, time_v) & s.mideleg & SIP_MASK;
            12'h180: v = s.satp;
            12'hc01: v = time_v + (s.v ? s.htimedelta : 64'b0);
            //h* and vs*
            12'h600: v = hstatus_of(s);
            12'h602: v = s.hedeleg;
            12'h603: v = s.hideleg;
            12'h604: v = s.mie_r & HMASK;
            12'h605: v = s.htimedelta;
            12'h606: v = {32'b0, s.hcounteren[31:0]};
            12'h607: v = s.hgeie;
            12'h60a: v = s.henvcfg;
            12'h643: v = s.htval;
            12'h644: v = hip_of(s, irq, time_v);
            12'h645: v = s.hvip & HIDELEG_MASK;
            12'h64a: v = s.htinst;
            12'h680: v = s.hgatp;
            12'he12: v = irq.guest_ext & HGEIE_MASK;
            12'h200: v = vsstatus_of(s);
            12'h204: v = vsie_of(s);
            12'h205: v = s.vstvec;
            12'h240: v = s.vsscratch;
            12'h241: v = s.vsepc;
            12'h242: v = s.vscause;
            12'h243: v = s.vstval;
            12'h244: v = vsip_of(s, irq, time_v);
            12'h280: begin
                v = s.vsatp;
                if(s.v && s.priv == PS && s.vtvm) begin
                    ok   = 0;
                    virt = 1;
                end
            end
            default: begin
                if(is_counter(a) || a == 12'hc00 || (a >= 12'hc02 && a <= 12'hc1f)) v = ctr[a[4:0]];
                else if(a >= 12'h323 && a <= 12'h33f)
                    v = s.hpmevent[$unsigned(5'(a-12'h323))];
                else if(is_pmpcfg(a)) v = (a[0])? 64'b0 : pmpcfg_q[h][a[3:1]];
                else if(is_pmpaddr(a)) v = pmpaddr_q[h][a[5:0]-6'h30];
                else begin
                    ok   = 0;
                    virt = 0;
                end
            end
        endcase
        if(ok) virt = 0;
        return {virt, ok, v};
    endfunction

    // ========== CSR Write ==========
    //new state. PMP, mseccfg and counters are written outside
    function automatic hs_t csr_write(input hs_t s, input logic [11:0] a0, input logic [63:0] d);
        hs_t         n;
        logic [11:0] a;
        n = s;
        a = csr_alias(s, a0);
        case (a)
            //mstatus sstatus
            12'h300, 12'h100: begin
                if(a == 12'h300) begin
                    n.mie  = d[3];
                    n.mpie = d[7];
                    n.mprv = d[17];
                    n.tvm  = d[20];
                    n.tw   = d[21];
                    n.tsr  = d[22];
                    n.mgva = d[38];
                    n.mpv  = d[39];
                    if(d[12:11] != 2'd2) n.mpp = d[12:11];
                end
                n.sie  = d[1];
                n.spie = d[5];
                n.spp  = d[8];
                n.sum  = d[18];
                n.mxr  = d[19];
                if(ENABLE_FP) n.fs = d[14:13];
                if(ENABLE_V) n.vs = d[10:9];
            end
            12'h001: begin
                n.fflags = d[4:0];
                n.fs     = 2'd3;
                if(s.v) n.vsfs = 2'd3;
            end
            12'h002: begin
                n.frm = d[2:0];
                n.fs  = 2'd3;
                if(s.v) n.vsfs = 2'd3;
            end
            12'h003: begin
                n.fflags = d[4:0];
                n.frm    = d[7:5];
                n.fs     = 2'd3;
                if(s.v) n.vsfs = 2'd3;
            end
            12'h008: begin
                n.vstart = d[8:0];
                n.vs     = 2'd3;
                if(s.v) n.vsvs = 2'd3;
            end
            12'h009: begin
                n.vxsat = d[0];
                n.vs    = 2'd3;
                if(s.v) n.vsvs = 2'd3;
            end
            12'h00a: begin
                n.vxrm = d[1:0];
                n.vs   = 2'd3;
                if(s.v) n.vsvs = 2'd3;
            end
            12'h00f: begin
                n.vxsat = d[0];
                n.vxrm  = d[2:1];
                n.vs    = 2'd3;
                if(s.v) n.vsvs = 2'd3;
            end
            12'h302: n.medeleg = d & MEDELEG_MASK;
            12'h303: n.mideleg = d & MIDELEG_MASK;
            12'h304: n.mie_r = d & MIE_MASK;
            12'h104: n.mie_r = (s.mie_r & ~(s.mideleg & SIP_MASK)) | (d & s.mideleg & SIP_MASK);
            12'h305: n.mtvec = {d[63:2], 1'b0, d[0]};
            12'h105: n.stvec = {d[63:2], 1'b0, d[0]};
            12'h306: n.mcounteren = d & (64'hffff_ffff);
            12'h106: n.scounteren = d & (64'hffff_ffff);
            12'h320: n.mcountinhibit = d & (64'hffff_fffd);
            12'h340: n.mscratch = d;
            12'h140: n.sscratch = d;
            12'h341: n.mepc = {d[63:1], 1'b0};
            12'h141: n.sepc = {d[63:1], 1'b0};
            12'h342: n.mcause = d;
            12'h142: n.scause = d;
            12'h343: n.mtval = d;
            12'h143: n.stval = d;
            12'h344: begin
                n.ssip = d[1];
                if(!s.menvcfg[63]) n.stip = d[5];
                n.seip    = d[9];
                n.lcof    = d[13];
                n.hvip[2] = d[2];
            end
            12'h14d: n.stimecmp = d;
            12'h144: begin
                if(s.mideleg[1]) n.ssip = d[1];
                if(s.mideleg[13]) n.lcof = d[13];
            end
            12'h30a: begin
                n.menvcfg        = d;
                n.menvcfg[33:32] = (d[33:32] == 2'b01)? 2'b00 : d[33:32];
            end
            12'h10a: begin
                n.senvcfg        = d;
                n.senvcfg[33:32] = (d[33:32] == 2'b01)? 2'b00 : d[33:32];
            end
            12'h747: n.mseccfg = d;
            12'h7a0: if(d < 64'd4) n.tsel = d[1:0];
            12'h7a1: begin
                //mcontrol6 : M S U, X W R, match = >= < only. action is always breakpoint
                n.tdata1[s.tsel] = 64'b0;
                if(d[63:60] == 4'd6 && (d[10:7] == 4'd0 || d[10:7] == 4'd2 || d[10:7] == 4'd3)) begin
                    n.tdata1[s.tsel][63:60] = 4'd6;
                    n.tdata1[s.tsel][10:6]  = d[10:6];
                    n.tdata1[s.tsel][4:0]   = d[4:0];
                end
            end
            12'h7a2: n.tdata2[s.tsel] = d;
            12'h180: if(d[63:60] == 4'd0 || d[63:60] == 4'd8 || d[63:60] == 4'd9) n.satp = d;
            //h* and vs*
            12'h200: begin
                n.vsie_b = d[1];
                n.vspie  = d[5];
                n.vsspp  = d[8];
                n.vssum  = d[18];
                n.vsmxr  = d[19];
                if(ENABLE_FP) n.vsfs = d[14:13];
                if(ENABLE_V) n.vsvs = d[10:9];
            end
            12'h204:
                n.mie_r = (s.mie_r & ~(s.hideleg & HIDELEG_MASK)) | ((d << 1) & s.hideleg & HIDELEG_MASK);
            12'h205: n.vstvec = {d[63:2], 1'b0, d[0]};
            12'h240: n.vsscratch = d;
            12'h241: n.vsepc = {d[63:1], 1'b0};
            12'h242: n.vscause = d;
            12'h243: n.vstval = d;
            12'h244: if(s.hideleg[2]) n.hvip[2] = d[1];
            12'h280: if(d[63:60] == 4'd0 || d[63:60] == 4'd8 || d[63:60] == 4'd9) n.vsatp = d;
            12'h24d: n.vstimecmp = d;
            12'h600: begin
                n.hgva = d[5];
                n.spv  = d[6];
                n.spvp = d[7];
                n.hu   = d[8];
                if(d[17:12] <= 6'd31) n.vgein = d[17:12];
                n.vtvm  = d[20];
                n.vtw   = d[21];
                n.vtsr  = d[22];
                n.hupmm = (d[49:48] == 2'b01)? 2'b00 : d[49:48];
            end
            12'h602: n.hedeleg = d & HEDELEG_MASK;
            12'h603: n.hideleg = d & HIDELEG_MASK;
            12'h604: n.mie_r = (s.mie_r & ~HMASK) | (d & HMASK);
            12'h605: n.htimedelta = d;
            12'h606: n.hcounteren = d & (64'hffff_ffff);
            12'h607: n.hgeie = d & HGEIE_MASK;
            12'h60a: begin
                n.henvcfg[63:61] = d[63:61] & s.menvcfg[63:61];
                n.henvcfg[7:0]   = d[7:0] & 8'hf1;
                n.henvcfg[33:32] = (d[33:32] == 2'b01)? 2'b00 : d[33:32];
            end
            12'h643: n.htval = d;
            12'h644: n.hvip[2] = d[2];
            12'h645: n.hvip = d & HIDELEG_MASK;
            12'h64a: n.htinst = d;
            12'h680: if(d[63:60] == 4'd0 || d[63:60] == 4'd8 || d[63:60] == 4'd9)
                n.hgatp = {d[63:46], d[45:44], d[43:2], 2'b00};
            12'h34a: n.mtinst = d;
            12'h34b: n.mtval2 = d;
            default: if(a >= 12'h323 && a <= 12'h33f)
                n.hpmevent[$unsigned(5'(a-12'h323))] = d & 64'hfc00_0000_0000_0fff;
        endcase
        return n;
    endfunction

    //the translation context changed, old translations of younger uops are wrong
    function automatic logic ctx_changed(input hs_t a, input hs_t b);
        return a.priv != b.priv || a.satp != b.satp || a.mprv != b.mprv || a.sum != b.sum ||
            a.mxr != b.mxr || a.mpp != b.mpp || a.menvcfg != b.menvcfg || a.senvcfg != b.senvcfg ||
            a.hupmm != b.hupmm || a.mseccfg != b.mseccfg || a.v != b.v || a.mpv != b.mpv ||
            a.vsatp != b.vsatp || a.hgatp != b.hgatp || a.henvcfg != b.henvcfg || a.vssum != b.vssum ||
            a.vsmxr != b.vsmxr || a.spvp != b.spvp || a.hu != b.hu;
    endfunction

    // ========== Trap Entry ==========
    //0 M, 1 HS, 2 VS
    function automatic logic [1:0] trap_level(input hs_t s, input logic [63:0] cause,
                                              input logic is_irq);
        logic [5:0]  code;
        logic        hs;
        logic [63:0] mi;
        code = cause[5:0];
        mi   = mideleg_of(s);
        hs   = (s.priv != PM) && (is_irq ? mi[code] : s.medeleg[code]);
        if(!hs) return 2'd0;
        if(s.v && (is_irq ? s.hideleg[code] : s.hedeleg[code])) return 2'd2;
        return 2'd1;
    endfunction

    //tval is a virtual address
    function automatic logic is_va_cause(input logic [5:0] code);
        return code inside {6'd0, 6'd1, 6'd3, 6'd4, 6'd5, 6'd6, 6'd7, 6'd12, 6'd13, 6'd15, 6'd20, 6'd21,
                            6'd23};
    endfunction

    function automatic hs_t take_trap(input hs_t s, input logic [63:0] pc, input logic [63:0] cause,
                                      input logic [63:0] tval, input logic is_irq,
                                                                        input neo_fault_t f);
        hs_t        n;
        logic [1:0] lvl;
        logic [5:0] code;
        logic       gvaf;
        n    = s;
        code = cause[5:0];
        lvl  = trap_level(s, cause, is_irq);
        gvaf = !is_irq && (f.gva || (s.v && is_va_cause(code)));
        if(lvl == 2'd2) begin
            n.vsepc   = {pc[63:1], 1'b0};
            n.vscause = (is_irq)? {1'b1, 57'b0, code - 6'd1} : cause;
            n.vstval  = tval;
            n.vsspp   = s.priv[0];
            n.vspie   = s.vsie_b;
            n.vsie_b  = 0;
            n.priv    = PS;
        end
        else if(lvl == 2'd1) begin
            n.sepc   = {pc[63:1], 1'b0};
            n.scause = (is_irq)? {1'b1, cause[62:0]} : cause;
            n.stval  = tval;
            n.spp    = s.priv[0];
            n.spie   = s.sie;
            n.sie    = 0;
            n.priv   = PS;
            n.spv    = s.v;
            n.hgva   = gvaf;
            n.htval  = f.htval;
            n.htinst = 64'b0;
            n.v      = 0;
            if(s.v) n.spvp = s.priv[0];
        end
        else begin
            n.mepc   = {pc[63:1], 1'b0};
            n.mcause = (is_irq)? {1'b1, cause[62:0]} : cause;
            n.mtval  = tval;
            n.mpp    = s.priv;
            n.mpie   = s.mie;
            n.mie    = 0;
            n.priv   = PM;
            n.mpv    = s.v;
            n.mgva   = gvaf;
            n.mtval2 = f.htval;
            n.mtinst = 64'b0;
            n.v      = 0;
        end
        return n;
    endfunction

    function automatic logic [63:0] trap_target(input hs_t s, input logic [63:0] cause,
                                                input logic is_irq);
        logic [1:0]  lvl;
        logic [5:0]  code;
        logic [63:0] tv;
        logic [5:0]  vcode;
        code  = cause[5:0];
        lvl   = trap_level(s, cause, is_irq);
        tv    = (lvl == 2'd2)? s.vstvec : ((lvl == 2'd1) ? s.stvec : s.mtvec);
        vcode = (lvl == 2'd2)? code - 6'd1 : code;
        return (is_irq && tv[0])? ({tv[63:2], 2'b0} + {56'b0, vcode, 2'b0}) : {tv[63:2], 2'b0};
    endfunction

    // ========== SYSTEM Instructions ==========
    function automatic neo_fault_t insn_fault(input logic [5:0] cause, input logic [63:0] tval);
        neo_fault_t f;
        f       = '0;
        f.valid = 1;
        f.cause = 64'(cause);
        f.tval  = tval;
        return f;
    endfunction

    //cause 2 illegal, 22 virtual instruction
    function automatic neo_fault_t illegal(input logic [31:0] insn);
        return insn_fault(6'd2, {32'b0, insn});
    endfunction

    function automatic neo_fault_t virtual_instr(input logic [31:0] insn);
        return insn_fault(6'd22, {32'b0, insn});
    endfunction

    //SFENCE.VMA SINVAL.VMA HFENCE.VVMA HFENCE.GVMA
    function automatic logic is_inval(input logic [31:0] insn);
        return insn[31:25] inside {7'h09, 7'h0b, 7'h11, 7'h31};
    endfunction

    //valid = 0 : no fault
    function automatic neo_fault_t sys_fault(input hs_t s, input logic [31:0] insn, input logic [63:0] pc);
        logic user;
        logic svm;
        user = s.priv == PU;
        svm  = s.priv == PS && s.tvm;
        //ECALL
        if(insn == 32'h00000073 && s.priv == PM) return insn_fault(6'd11, 64'b0);
        if(insn == 32'h00000073 && s.priv == PS) return insn_fault(s.v ? 6'd10 : 6'd9, 64'b0);
        if(insn == 32'h00000073)                 return insn_fault(6'd8, 64'b0);
        //EBREAK
        if(insn == 32'h00100073) return insn_fault(6'd3, pc);
        //MRET
        if(insn == 32'h30200073) return (s.priv != PM)? illegal(insn) : '0;
        //SRET
        if(insn == 32'h10200073 && s.v) return (user || s.vtsr)? virtual_instr(insn) : '0;
        if(insn == 32'h10200073)        return (user || (s.priv == PS && s.tsr))? illegal(insn) : '0;
        //WFI
        if(insn == 32'h10500073 && s.priv != PM && s.tw)       return illegal(insn);
        if(insn == 32'h10500073 && s.v && (user || s.vtw))     return virtual_instr(insn);
        if(insn == 32'h10500073)                               return (user)? illegal(insn) : '0;
        //SFENCE.VMA SINVAL.VMA
        if(insn[31:25] inside {7'h09, 7'h0b} && s.v) return (user || s.vtvm)? virtual_instr(insn) : '0;
        if(insn[31:25] inside {7'h09, 7'h0b})        return (user || svm)? illegal(insn) : '0;
        //HFENCE
        if(insn[31:25] inside {7'h11, 7'h31} && s.v) return virtual_instr(insn);
        if(insn[31:25] inside {7'h11, 7'h31})        return (user || (insn[31:25] == 7'h31 && svm))? illegal(insn) : '0;
        //SFENCE.W.INVAL SFENCE.INVAL.IR, do nothing
        if(insn[31:25] == 7'h0c && user) return (s.v)? virtual_instr(insn) : illegal(insn);
        if(insn[31:25] == 7'h0c)         return '0;
        return illegal(insn);
    endfunction

    //MRET / SRET, no fault here
    function automatic hs_t sys_state(input hs_t s, input logic [31:0] insn);
        hs_t n;
        n = s;
        if(insn == 32'h30200073) begin
            n.priv = s.mpp;
            n.mie  = s.mpie;
            n.mpie = 1;
            n.mpp  = PU;
            n.v    = (s.mpp != PM)? s.mpv : 1'b0;
            n.mpv  = 0;
            if(s.mpp != PM) n.mprv = 0;
        end
        else if(insn == 32'h10200073 && s.v) begin
            n.priv   = (s.vsspp)? PS : PU;
            n.vsie_b = s.vspie;
            n.vspie  = 1;
            n.vsspp  = 0;
        end
        else if(insn == 32'h10200073) begin
            n.priv = (s.spp)? PS : PU;
            n.sie  = s.spie;
            n.spie = 1;
            n.spp  = 0;
            n.mprv = 0;
            n.v    = s.spv;
            n.spv  = 0;
        end
        return n;
    endfunction

    function automatic logic [63:0] sys_target(input hs_t s, input logic [31:0] insn, input logic [63:0] next_pc);
        if(insn == 32'h30200073) return s.mepc;
        if(insn == 32'h10200073) return (s.v)? s.vsepc : s.sepc;
        return next_pc;
    endfunction

    function automatic neo_head_op_t head_op_of(input logic [31:0] insn);
        if(insn[6:0] == 7'h0f) return (insn[14:12] == 3'd1)? NEO_HEAD_OP_FENCE_I : NEO_HEAD_OP_FENCE;
        if(insn[14:12] != 0) return NEO_HEAD_OP_CSR;
        if(insn == 32'h10500073) return NEO_HEAD_OP_WFI;
        if(insn[31:20] == 12'h302 || insn[31:20] == 12'h102) return NEO_HEAD_OP_XRET;
        if(is_inval(insn)) return NEO_HEAD_OP_SFENCE;
        return NEO_HEAD_OP_CSR;
    endfunction

    // ========== vset ==========
    //{valid, vtype, vl}, VLEN 256 ELEN 64
    function automatic logic [80:0] vset_apply(input hs_t s, input logic [31:0] insn,
                                               input logic [63:0] rs1v, input logic [63:0] rs2v);
        logic [63:0] vt;
        logic [63:0] avl;
        logic [4:0]  rs1;
        logic [4:0]  rd;
        logic        keep;
        logic        ill;
        int lmul, sew, vlmax, old_vlmax, vl_n;
        logic [63:0] vt_n;
        rs1  = insn[19:15];
        rd   = insn[11:7];
        keep = 0;
        if(insn[31:30] == 2'b11) vt = {54'b0, insn[29:20]};
        else if(!insn[31]) vt = {53'b0, insn[30:20]};
        else vt = rs2v;
        if(insn[31:30] == 2'b11) avl = {59'b0, rs1};
        else if(rs1 != 5'd0) avl = rs1v;
        else if(rd != 5'd0) avl = 64'hffff_ffff_ffff_ffff;
        else begin
            avl  = 64'(s.vl);
            keep = 1;
        end
        lmul  = (vt[2:0] < 3'd4)? int'(vt[2:0]) : int'(vt[2:0]) - 8;
        sew   = int'(vt[5:3]);
        ill   = (vt[63:8] != 0) || vt[2:0] == 3'd4 || sew > 3 || lmul < (sew - 3);
        vlmax = (ill)? 0 : (1 << (5 - sew + lmul));
        if(keep) begin
            int olm, ose;
            olm       = (s.vtype[2:0] < 3'd4)? int'(s.vtype[2:0]) : int'(s.vtype[2:0]) - 8;
            ose       = int'(s.vtype[5:3]);
            old_vlmax = (s.vtype[63])? -1 : (1 << (5 - ose + olm));
            if(old_vlmax != vlmax) ill = 1;
        end
        if(ill) begin
            vt_n = 64'h8000_0000_0000_0000;
            vl_n = 0;
        end
        else begin
            vt_n = vt;
            vl_n = (avl > 64'(vlmax))? vlmax : int'(avl);
        end
        return {1'b1, vt_n, 16'(vl_n)};
    endfunction

    // ========== Result ==========
    function automatic neo_result_t make_result(input neo_scalar_exec_t e, input logic [63:0] old,
                                                input neo_status_t st, input neo_fault_t f);
        neo_result_t r;
        r                        = '0;
        r.id                     = e.op.id;
        r.id.part                = 0;
        r.dst                    = e.op.dst;
        r.status                 = st;
        r.last_part              = 1;
        r.architectural_terminal = 1;
        r.next_pc_valid          = 1;
        r.next_pc                = e.op.pc + 64'(e.op.length_bytes);
        r.fault                  = f;
        r.data[63:0]             = old;
        if(st == NEO_STATUS_OK && e.op.dst.valid) r.byte_enable = 32'hff;
        return r;
    endfunction

    // ========== Slot Control ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) k_wait[h] = k_q[h] >= K_INV;   //INV OUT FEN CTR
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            operation_ready_o[h] = init_done_o && k_q[h] == K_IDLE;
            head_ready_o[h]      = init_done_o && k_q[h] == K_AWAIT && !pv_q[h] && head_valid_i[h] &&
                head_bits_i[h].id == op_q[h].op.id.arch;
            trap_ready_o[h]      = init_done_o && !k_wait[h] && !tdone_v_q[h];
        end
    end

    //trap first
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            trap_go[h] = trap_valid_i[h] && trap_ready_o[h];
            head_go[h] = head_valid_i[h] && head_ready_o[h] && !trap_go[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            op_take[h]   = operation_valid_i[h] && operation_ready_o[h] &&
                !killed(operation_bits_i[h].op.id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h]);
            op_kill[h]   = (k_q[h] == K_PREP || k_q[h] == K_AWAIT) &&
                killed(op_q[h].op.id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h]);
            op_report[h] = k_q[h] == K_PREP && !op_kill[h] && (!pv_q[h] || prepared_ready_i[h]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            op_end[h] = 0;
            if(k_q[h] == K_FEN && store_empty_i[h]) op_end[h] = 1;
            if(k_q[h] == K_CTR && !ctr_pend_q[h] && counter_written_valid_i && int'(counter_written_bits_i.tag) == h) op_end[h] = 1;
            if(k_q[h] == K_INV && invalidated_valid_i && int'(invalidated_bits_i.tag[1:0]) == h) op_end[h] = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) k_q[h] <= K_IDLE;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(trap_go[h])                                            k_q[h] <= K_IDLE;
                else if(head_go[h])                                       k_q[h] <= x_next[h];
                else if(op_kill[h])                                       k_q[h] <= K_IDLE;
                else if(op_take[h])                                       k_q[h] <= K_PREP;
                else if(op_report[h])                                     k_q[h] <= K_AWAIT;
                else if(op_end[h])                                        k_q[h] <= K_OUT;
                else if(k_q[h] == K_OUT && !res_v_q[h] && !done_v_q[h]) k_q[h] <= K_IDLE;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) op_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) if(op_take[h]) op_q[h] <= operation_bits_i[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) blocked[h] = pv_q[h] || res_v_q[h] || done_v_q[h] || tdone_v_q[h] || k_wait[h];
    end

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && k_q[h] == K_IDLE && !pv_q[h] && !res_v_q[h] &&
                !done_v_q[h] && !tdone_v_q[h] && !operation_valid_i[h];
    end

    // ========== Decode At Head ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            x_insn[h]     = op_q[h].op.insn;
            x_csr[h]      = x_insn[h][31:20];
            x_f3[h]       = x_insn[h][14:12];
            x_is_csr[h]   = x_insn[h][6:0] == 7'h73 && x_f3[h] != 0;
            x_is_sys[h]   = x_insn[h][6:0] == 7'h73 && x_f3[h] == 0;
            x_is_vset[h]  = x_insn[h][6:0] == 7'h57;
            x_is_fence[h] = x_insn[h][6:0] == 7'h0f;
            x_is_inv[h]   = x_is_sys[h] && is_inval(x_insn[h]);
        end
    end

    // ========== CSR Instruction ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) ctr_h[h][i] = counter_i[h*32+i];
    end

    //csrrs / csrrc with rs1 = x0 do not write
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            csr_src[h]     = (x_f3[h][2])? {59'b0, x_insn[h][19:15]} : op_q[h].operand[0];
            csr_rd[h]      = csr_read(s_ret[h], 2'(h), x_csr[h], irq_i[h], time_value_i, hart_id_i[h], ctr_h[h]);
            csr_dowrite[h] = x_f3[h][1:0] == 2'b01 || x_insn[h][19:15] != 0;
            csr_bad[h]     = !csr_rd[h][64] || (csr_dowrite[h] && !csr_writable(x_csr[h]));
            csr_we[h]      = head_go[h] && x_is_csr[h] && csr_dowrite[h] && !csr_bad[h];
        end
    end

    //mip / sip : set and clear use the software bits only, not the outside level
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            csr_rmw[h] = csr_rd[h][63:0];
            if(x_csr[h] == 12'h344 || (x_csr[h] == 12'h144 && !s_ret[h].v)) begin
                csr_rmw[h][9] = s_ret[h].seip;
                csr_rmw[h][1] = s_ret[h].ssip;
                if(!s_ret[h].menvcfg[63]) csr_rmw[h][5] = s_ret[h].stip;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            case (x_f3[h][1:0])
                2'b01: csr_new[h] = csr_src[h];
                2'b10: csr_new[h] = csr_rmw[h] | csr_src[h];
                default: csr_new[h] = csr_rmw[h] & ~csr_src[h];
            endcase
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            we_pmpcfg[h]  = csr_we[h] && is_pmpcfg(x_csr[h]);
            we_pmpaddr[h] = csr_we[h] && is_pmpaddr(x_csr[h]);
            we_seccfg[h]  = csr_we[h] && x_csr[h] == 12'h747;
            we_ctr[h]     = csr_we[h] && is_counter(x_csr[h]);
        end
    end

    // ========== PMP ==========
    // Smepmp : RLB (mseccfg[2]) opens the lock. With MML and no RLB, a new locked rule with X is ignored, but RWX = 111 is ok
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int b = 0; b < 8; b++)
                pmpcfg_byte_ok[h][b] = (!pmpcfg_q[h][x_csr[h][3:1]][b*8+7] || s_ret[h].mseccfg[2]) &&
                    !(s_ret[h].mseccfg[0] && !s_ret[h].mseccfg[2] && csr_new[h][b*8+7] && csr_new[h][b*8+2] &&
                      !(csr_new[h][b*8] && csr_new[h][b*8+1]));
    end

    //odd pmpcfg does not exist in RV64
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 8; i++) pmpcfg_q[h][i] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int b = 0; b < 8; b++)
                    if(we_pmpcfg[h] && !x_csr[h][0] && pmpcfg_byte_ok[h][b])
                        pmpcfg_q[h][x_csr[h][3:1]][b*8+:8] <= {csr_new[h][b*8+7], 2'b0, csr_new[h][b*8+3+:2], csr_new[h][b*8+:3]};
    end

    //locked by itself, or by the next rule when that one is TOR
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            pmpaddr_i[h]  = x_csr[h][5:0] - 6'h30;
            pmp_own[h]    = pmpcfg_q[h][pmpaddr_i[h]/8][(pmpaddr_i[h]%8)*8+:8];
            pmp_next[h]   = (pmpaddr_i[h] == 63)? 8'b0 :
                pmpcfg_q[h][$unsigned(3'((pmpaddr_i[h]+1)/8))][((pmpaddr_i[h]+1)%8)*8+:8];
            pmpaddr_ok[h] = s_ret[h].mseccfg[2] || !(pmp_own[h][7] || (pmp_next[h][7] && pmp_next[h][4:3] == 2'b01));
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 64; i++) pmpaddr_q[h][i] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(we_pmpaddr[h] && pmpaddr_ok[h]) pmpaddr_q[h][pmpaddr_i[h]] <= {10'b0, csr_new[h][53:0]};
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            pmp_lock[h] = 0;
            for (int k = 0; k < 8; k++)
                for (int b = 0; b < 8; b++) if(pmpcfg_q[h][k][b*8+7]) pmp_lock[h] = 1;
        end
    end

    // ========== Execute ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            vset_out[h] = vset_apply(s_ret[h], x_insn[h], op_q[h].operand[0], op_q[h].operand[1]);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            x_fault[h] = '0;
            if(x_is_csr[h] && csr_bad[h])                x_fault[h] = (csr_rd[h][65])? virtual_instr(x_insn[h]) : illegal(x_insn[h]);
            else if(x_is_vset[h] && vs_off(s_ret[h])) x_fault[h] = illegal(x_insn[h]);
            else if(x_is_sys[h])                         x_fault[h] = sys_fault(s_ret[h], x_insn[h], op_q[h].op.pc);
        end
    end

    //CSR old value or vl
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            x_old[h] = 64'b0;
            if(x_fault[h].valid)  x_old[h] = 64'b0;
            else if(x_is_csr[h])  x_old[h] = csr_rd[h][63:0];
            else if(x_is_vset[h]) x_old[h] = 64'(vset_out[h][15:0]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            x_target[h] = op_q[h].op.pc + 64'(op_q[h].op.length_bytes);
            if(x_fault[h].valid)  x_target[h] = 64'b0;
            else if(x_is_sys[h]) x_target[h] = sys_target(s_ret[h], x_insn[h], op_q[h].op.pc + 64'(op_q[h].op.length_bytes));
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            x_next[h] = K_OUT;
            if(x_fault[h].valid)   x_next[h] = K_OUT;
            else if(we_ctr[h])     x_next[h] = K_CTR;
            else if(x_is_fence[h]) x_next[h] = K_FEN;
            else if(x_is_inv[h])   x_next[h] = K_INV;
        end
    end

    // ========== Next State ==========
    //1. retire : vector and FP flags
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            s_ret[h] = s_q[h];
            //vstart = 0 after a vector instruction, a fault only first load may change vl
            for (int i = 0; i < 8; i++)
                if(ENABLE_V && retire_valid_i[h] && i < int'(retire_bits_i[h].count) && retire_bits_i[h].vector_state[i].valid) begin
                    s_ret[h].vstart = 0;
                    s_ret[h].vs     = 2'd3;
                    if(retire_bits_i[h].vector_state[i].update_vl) s_ret[h].vl = retire_bits_i[h].vector_state[i].new_vl;
                end
            if(ENABLE_V && retire_valid_i[h] && retire_bits_i[h].vxsat) begin
                s_ret[h].vxsat = 1;
                s_ret[h].vs    = 2'd3;
                if(s_q[h].v) s_ret[h].vsvs = 2'd3;
            end
            if(ENABLE_FP && retire_valid_i[h] && retire_bits_i[h].fflags != 0) begin
                s_ret[h].fflags = s_q[h].fflags | retire_bits_i[h].fflags;
                if(s_q[h].fs != 2'd0) s_ret[h].fs   = 2'd3;
                if(s_q[h].v)          s_ret[h].vsfs = 2'd3;
            end
            if(ENABLE_FP && fp_dirty_i[h] && s_q[h].fs != 2'd0) s_ret[h].fs = 2'd3;
        end
    end

    //2a. trap. A vector instruction starts again at the fault element
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            s_trap[h] = take_trap(s_ret[h], trap_bits_i[h].pc, trap_bits_i[h].fault.cause, trap_bits_i[h].fault.tval,
                                  trap_bits_i[h].is_interrupt, trap_bits_i[h].fault);
            if(ENABLE_V && trap_bits_i[h].vector_state.valid) begin
                s_trap[h].vstart = trap_bits_i[h].vector_state.vstart[8:0];
                s_trap[h].vs     = 2'd3;
                if(s_trap[h].v) s_trap[h].vsvs = 2'd3;
            end
        end
    end

    //2b. head. mseccfg : MML and MMWP can only be set, RLB can not be set when some rule is locked
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            s_exec[h] = s_ret[h];
            if(x_fault[h].valid) s_exec[h] = s_ret[h];
            else if(we_seccfg[h])
                s_exec[h].mseccfg = {
                    61'b0,
                    (s_ret[h].mseccfg[2] || !pmp_lock[h]) ? csr_new[h][2] : 1'b0,
                    s_ret[h].mseccfg[1] | csr_new[h][1],
                    s_ret[h].mseccfg[0] | csr_new[h][0]
                };
            else if(csr_we[h] && !we_pmpcfg[h] && !we_pmpaddr[h] && !we_ctr[h])
                s_exec[h] = csr_write(s_ret[h], x_csr[h], csr_new[h]);
            else if(x_is_vset[h]) begin
                s_exec[h].vtype  = vset_out[h][79:16];
                s_exec[h].vl     = vset_out[h][15:0];
                s_exec[h].vstart = 0;
                s_exec[h].vs     = 2'd3;
                if(s_ret[h].v) s_exec[h].vsvs = 2'd3;
            end
            else if(x_is_sys[h]) s_exec[h] = sys_state(s_ret[h], x_insn[h]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) s_run[h] = (trap_go[h])? s_trap[h] : (head_go[h] ? s_exec[h] : s_ret[h]);
    end

    //3. V = 1 : a unit that gets dirty is also dirty in vsstatus. Counter overflow wins over a software clear
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            s_d[h] = s_run[h];
            if(ENABLE_FP && s_run[h].v && s_run[h].vsfs != 0 &&
               ((fp_dirty_i[h] && s_run[h].fs != 0) || (retire_valid_i[h] && retire_bits_i[h].fflags != 0)))
                s_d[h].vsfs = 2'd3;
            if(ENABLE_V && s_run[h].v && s_run[h].vsvs != 0) begin
                if(s_run[h].vs == 2'd3 && s_q[h].vs != 2'd3)  s_d[h].vsvs = 2'd3;
                if(retire_valid_i[h] && retire_bits_i[h].vxsat) s_d[h].vsvs = 2'd3;
                for (int i = 0; i < 8; i++)
                    if(retire_valid_i[h] && i < int'(retire_bits_i[h].count) && retire_bits_i[h].vector_state[i].valid)
                        s_d[h].vsvs = 2'd3;
            end
            s_d[h].ctx_version = s_q[h].ctx_version +
                16'(we_pmpcfg[h] || we_pmpaddr[h] || ctx_changed(s_q[h], s_run[h]));
            for (int i = 3; i < 32; i++)
                if(counter_overflow_i[h][i]) begin
                    s_d[h].hpmevent[i-3][63] = 1;
                    s_d[h].lcof              = 1;
                end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                s_q[h]             <= '0;
                s_q[h].priv        <= PM;
                s_q[h].ctx_version <= 16'd1;
                s_q[h].vtype       <= 64'h8000_0000_0000_0000;
                s_q[h].stimecmp    <= '1;
            end
        else for (int h = 0; h < NEO_HARTS; h++) s_q[h] <= s_d[h];
    end

    // ========== Prepared ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) pv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(op_report[h])             pv_q[h] <= 1;
                else if(prepared_ready_i[h]) pv_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) pq_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(op_report[h]) begin
                    pq_q[h]                <= '0;
                    pq_q[h].id             <= op_q[h].op.id;
                    pq_q[h].id.part        <= 0;
                    pq_q[h].status         <= NEO_STATUS_OK;
                    pq_q[h].kind           <= NEO_COMPLETION_KIND_PREPARED;
                    pq_q[h].head_ready     <= 1;
                    pq_q[h].needs_head     <= 1;
                    pq_q[h].head_operation <= head_op_of(x_insn[h]);
                end
    end

    // ========== Result / Done ==========
    //INV FEN CTR : data now, valid later
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) res_v_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(op_end[h] || (head_go[h] && x_next[h] == K_OUT)) res_v_q[h] <= 1;
                else if(result_ready_i[h])                          res_v_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) done_v_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(op_end[h] || (head_go[h] && x_next[h] == K_OUT)) done_v_q[h] <= 1;
                else if(done_ready_i[h])                            done_v_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) res_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(head_go[h])
                    res_q[h] <= make_result(op_q[h], x_old[h], x_fault[h].valid ? NEO_STATUS_FAULT : NEO_STATUS_OK, x_fault[h]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) done_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(head_go[h]) begin
                    done_q[h]           <= '0;
                    done_q[h].id        <= op_q[h].op.id.arch;
                    done_q[h].status    <= (x_fault[h].valid)? NEO_STATUS_FAULT : NEO_STATUS_OK;
                    done_q[h].fault     <= x_fault[h];
                    done_q[h].target_pc <= x_target[h];
                end
    end

    // ========== Trap Done ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) tdone_v_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(trap_go[h])                tdone_v_q[h] <= 1;
                else if(trap_done_ready_i[h]) tdone_v_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) tdone_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(trap_go[h]) begin
                    tdone_q[h]           <= '0;
                    tdone_q[h].id        <= trap_bits_i[h].id;
                    tdone_q[h].status    <= NEO_STATUS_OK;
                    tdone_q[h].target_pc <= trap_target(s_ret[h], trap_bits_i[h].fault.cause, trap_bits_i[h].is_interrupt);
                end
    end

    //valid = 0 : bits are 0
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            prepared_valid_o[h]  = pv_q[h];
            prepared_bits_o[h]   = (pv_q[h])? pq_q[h] : '0;
            result_valid_o[h]    = res_v_q[h];
            result_bits_o[h]     = (res_v_q[h])? res_q[h] : '0;
            done_valid_o[h]      = done_v_q[h];
            done_bits_o[h]       = (done_v_q[h])? done_q[h] : '0;
            trap_done_valid_o[h] = tdone_v_q[h];
            trap_done_bits_o[h]  = (tdone_v_q[h])? tdone_q[h] : '0;
        end
    end

    // ========== Counter Write ==========
    // the new value goes to neo_pmu, one hart at a time
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) ctr_pend_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(we_ctr[h])                       ctr_pend_q[h] <= 1;
                else if(ctr_sent && ctr_pick == h) ctr_pend_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                ctr_idx_q[h]  <= 0;
                ctr_data_q[h] <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(we_ctr[h]) begin
                    ctr_idx_q[h]  <= x_csr[h][4:0];
                    ctr_data_q[h] <= csr_new[h];
                end
    end

    always_comb begin
        int h;
        h        = 0;
        ctr_pick = -1;
        for (int n = 0; n < NEO_HARTS; n++) begin
            h = (int'(ctr_rr_q) + n) % NEO_HARTS;
            if(ctr_pick < 0 && k_q[h[1:0]] == K_CTR && ctr_pend_q[h[1:0]]) ctr_pick = h;
        end
    end

    assign ctr_sent = counter_write_valid_o && counter_write_ready_i;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       ctr_rr_q <= 0;
        else if(ctr_sent) ctr_rr_q <= neo_hart_next(2'(ctr_pick));
    end

    assign counter_written_ready_o = 1;
    assign counter_write_valid_o   = ctr_pick >= 0;

    always_comb begin
        counter_write_bits_o = '0;
        if(ctr_pick >= 0) begin
            counter_write_bits_o.tag       = 16'(ctr_pick);
            counter_write_bits_o.hart      = 2'(ctr_pick);
            counter_write_bits_o.operation = 2'd0;
            counter_write_bits_o.index     = ctr_idx_q[ctr_pick[1:0]];
            counter_write_bits_o.data      = ctr_data_q[ctr_pick[1:0]];
        end
    end

    // ========== MMU Invalidate ==========
    //one hart at a time
    always_comb begin
        int h;
        h        = 0;
        inv_pick = -1;
        for (int n = 0; n < NEO_HARTS; n++) begin
            h = (int'(inv_rr_q) + n) % NEO_HARTS;
            if((!inv_v_q || invalidate_ready_i) && inv_pick < 0 && k_q[h[1:0]] == K_INV && inv_wait_q[h[1:0]] &&
               !(inv_v_q && int'(inv_h_q) == h))
                inv_pick = h;
        end
    end

    // kind 0 : normal, 1 : guest (VS stage of this VMID), 2 : G stage (one VMID or all)
    always_comb begin
        inv_insn = op_q[inv_pick[1:0]].op.insn;
        inv_d    = '0;
        if(inv_pick >= 0) begin
            inv_d.hart        = 2'(inv_pick);
            inv_d.transaction = 16'(inv_pick);
            inv_d.va          = op_q[inv_pick[1:0]].operand[0];
            inv_d.asid        = op_q[inv_pick[1:0]].operand[1][15:0];
            inv_d.all_va      = inv_insn[19:15] == 0;
            inv_d.all_asid    = inv_insn[24:20] == 0;
            inv_d.vmid        = s_q[inv_pick[1:0]].hgatp[57:44];
            if(inv_insn[31:25] == 7'h31) begin
                inv_d.kind     = 2'd2;
                inv_d.vmid     = op_q[inv_pick[1:0]].operand[1][13:0];
                inv_d.all_vmid = inv_insn[24:20] == 0;
                inv_d.all_va   = 1;
                inv_d.all_asid = 1;
            end
            else if(inv_insn[31:25] == 7'h11 || s_q[inv_pick[1:0]].v) inv_d.kind = 2'd1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) inv_wait_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(inv_pick == h)                            inv_wait_q[h] <= 0;
                else if(head_go[h] && x_next[h] == K_INV) inv_wait_q[h] <= 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                 inv_v_q <= 0;
        else if(inv_pick >= 0)      inv_v_q <= 1;
        else if(invalidate_ready_i) inv_v_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            inv_q    <= '0;
            inv_h_q  <= 0;
            inv_rr_q <= 0;
        end
        else if(inv_pick >= 0) begin
            inv_q    <= inv_d;
            inv_h_q  <= 2'(inv_pick);
            inv_rr_q <= neo_hart_next(2'(inv_pick));
        end
    end

    assign invalidate_valid_o  = inv_v_q;
    assign invalidate_bits_o   = (inv_v_q)? inv_q : '0;
    assign invalidated_ready_o = 1;

    //沒在用
    assign fence_i_valid_o      = 0;
    assign fence_i_bits_o       = '0;
    assign fence_i_done_ready_o = 1;

    // ========== Context ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            context_o[h]             = '0;
            context_o[h].hart        = 2'(h);
            context_o[h].priv        = s_q[h].priv;
            context_o[h].satp        = s_q[h].satp;
            context_o[h].status      = mstatus_of(s_q[h]);
            context_o[h].virtualized = s_q[h].v;
            context_o[h].vsatp       = s_q[h].vsatp;
            context_o[h].hgatp       = s_q[h].hgatp;
            context_o[h].vsstatus    = vsstatus_of(s_q[h]);
            context_o[h].hstatus     = hstatus_of(s_q[h]);
            context_o[h].henvcfg     = s_q[h].henvcfg;
            context_o[h].ctx_version = s_q[h].ctx_version;
            context_o[h].frm         = s_q[h].frm;
            context_o[h].menvcfg     = s_q[h].menvcfg;
            context_o[h].senvcfg     = s_q[h].senvcfg;
            context_o[h].mseccfg     = s_q[h].mseccfg;
            context_o[h].vl          = s_q[h].vl;
            context_o[h].vtype       = s_q[h].vtype;
            context_o[h].vstart      = 16'(s_q[h].vstart);
            context_o[h].vxrm        = s_q[h].vxrm;
            for (int i = 0; i < 4; i++) begin
                context_o[h].tdata1[i] = s_q[h].tdata1[i];
                context_o[h].tdata2[i] = s_q[h].tdata2[i];
            end
        end
    end

    //pmpaddr0~63, then pmpcfg0~15
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int i = 0; i < 64; i++) pmp_config_o[h*80+i]    = pmpaddr_q[h][i];
            for (int k = 0; k < 16; k++) pmp_config_o[h*80+64+k] = (k[0])? 64'b0 : pmpcfg_q[h][k/2];
        end
    end

    // ========== IRQ / Perf Control ==========
    //hvip : all pending bits set by software
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            irq_control_o[h]          = '0;
            irq_control_o[h].mie      = s_q[h].mie_r;
            irq_control_o[h].mideleg  = mideleg_of(s_q[h]);
            irq_control_o[h].hideleg  = s_q[h].hideleg;
            irq_control_o[h].hgeie    = s_q[h].hgeie;
            irq_control_o[h].vgein    = s_q[h].vgein;
            irq_control_o[h].vsie     = s_q[h].mie_r & HMASK;
            irq_control_o[h].hvip[1]  = s_q[h].ssip;
            irq_control_o[h].hvip[2]  = s_q[h].hvip[2];
            irq_control_o[h].hvip[5]  = stip_eff(s_q[h], time_value_i);
            irq_control_o[h].hvip[6]  = vstip_eff(s_q[h], time_value_i);
            irq_control_o[h].hvip[9]  = s_q[h].seip;
            irq_control_o[h].hvip[10] = s_q[h].hvip[10];
            irq_control_o[h].hvip[13] = s_q[h].lcof;
        end
    end

    //filter bit 0 U, 1 S, 2 M, 3 VU, 4 VS
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            perf_control_o[h]                  = '0;
            perf_control_o[h].inhibit          = s_q[h].mcountinhibit[31:0];
            perf_control_o[h].selector         = s_q[h].hpmevent;
            perf_control_o[h].privilege_filter = '1;
            for (int i = 3; i < 32; i++) begin
                perf_control_o[h].privilege_filter[i][0] = !s_q[h].hpmevent[i-3][60];
                perf_control_o[h].privilege_filter[i][1] = !s_q[h].hpmevent[i-3][61];
                perf_control_o[h].privilege_filter[i][2] = !s_q[h].hpmevent[i-3][62];
                perf_control_o[h].privilege_filter[i][3] = !s_q[h].hpmevent[i-3][58];
                perf_control_o[h].privilege_filter[i][4] = !s_q[h].hpmevent[i-3][59];
            end
        end
    end

`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_csr_file_checks.svh"
`endif
`endif

endmodule
