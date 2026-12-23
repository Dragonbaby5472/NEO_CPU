// =====================================================================
// File        : neo_int_iq.sv
// Author      : Neo Tsai
// Description : Integer issue queue of one issue slot: 16 entries, one grant per
//               cycle, oldest ready first (age matrix).
//               Timing structure:
//               - Selection reads registered state only: valid, issued, the two
//               source-ready bits and the per-class issue permission (registered
//               credit counters in the cluster). Wakeups, flush and enqueue only
//               change the next state.
//               - The wakeup-select loop is one cycle: the granted entry's destination
//               is broadcast in the same cycle (grant_wake_o) to both queues of the
//               cluster for single-cycle integer operations, so a dependent can be
//               granted on the next cycle.
//               - An entry stays allocated after its grant until the register-read
//               stage confirms it (rr_done_i); a register-read cancel (rr_cancel_i, an
//               operand that turned out to be missing) re-arms it with the failing
//               sources not ready.
//               Load-to-load fast path (L2L): a load whose base comes straight from a
//               load in the same pair and whose offset is 0..63 (l2l_ok) also wakes on
//               l2l_wake_* (the cluster's prediction of the load that takes LS0 in the
//               next cycle), one cycle before the normal load wakeup. If its register
//               read then accepts the base as a load now in LS1 (rr_l2l_i), the entry
//               stays allocated until EX (ex_done_i frees it; ex_cancel_i re-arms it
//               with the base not ready). An entry that is ready only through that
//               lane (l2lr) is not borrowed by the other slot.
//               Sources: only src[0] and src[1] carry integer operands. The
//               register-read stage reads every integer register directly (the
//               register file is logically one, banked by writer cluster), so a source
//               of any cluster is ready on a local wakeup, a global wakeup (a register
//               write anywhere, also the source of the dispatch probe), an early
//               wakeup of another cluster (its grant / multiplier / speculative load
//               wakeup, one cycle later than inside that cluster) or the probe.
// Interface   : enqueue from rename (ENQ ports), wakeups (local / direct / global /
//               early / L2L), primary grant + register read, cross grant to the other
//               slot, memory-side grant (MEM_SLOT).
// =====================================================================
module neo_int_iq #(
    parameter int DEPTH                  = 16,
    parameter int CLUSTER_ID             = 0,
    parameter bit ENABLE_FP              = 0,
    parameter int NLW                    = 6,
    parameter int NEW                    = 16,
    parameter int ENQ                    = 2,
    localparam int SW = $clog2(DEPTH)
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Enqueue From Rename ==========
    // Enqueue is an event, up to ENQ per cycle (port 0 older): rename takes the entries from free_o (registered) before
    // it sends the uops.
    input  logic                                         enqueue_valid_i[0:ENQ-1],
    input  neo_contract_types_pkg::neo_uop_t             enqueue_bits_i[0:ENQ-1],
    output logic [SW:0]                                  free_o,
    input  logic [1:0]                                   enqueue_source_ready_i[0:ENQ-1],
    // ready, unissued entries of the previous cycle (rename's steering load balance)
    output logic [SW:0]                                  ready_o,
    // unissued loads (class C_LD, ready or not) of the previous cycle: the cluster's load pressure (rename D1)
    output logic [SW:0]                                  load_count_o,

    // ========== Wakeups ==========
    input  logic                                         local_wake_valid_i[0:NLW-1],
    input  neo_contract_types_pkg::neo_phys_ref_t        local_wake_i[0:NLW-1],
    // Two local queues expose registered producer tags independently of grant.
    // Compare in parallel with selection; the late grant only gates one bit.
    input  logic [DEPTH-1:0]                             direct_wake_grant_i[0:1],
    input  neo_contract_types_pkg::neo_phys_ref_t        direct_wake_dst_i[0:1][0:DEPTH-1],
    output logic [DEPTH-1:0]                             direct_wake_grant_o,
    output neo_contract_types_pkg::neo_phys_ref_t        direct_wake_dst_o[0:DEPTH-1],
    input  logic                                         global_wake_valid_i[0:31],
    input  neo_contract_types_pkg::neo_wakeup_t          global_wake_i[0:31],
    input  logic                                         early_wake_valid_i[0:NEW-1],
    input  neo_contract_types_pkg::neo_phys_ref_t        early_wake_i[0:NEW-1],
    // L2L: the load expected in LS0 next cycle in this cluster (0) and in the partner (1), unregistered
    input  logic                                         l2l_wake_valid_i[0:1],
    input  neo_contract_types_pkg::neo_phys_ref_t        l2l_wake_i[0:1],

    // ========== Primary Grant / Register Read ==========
    input  logic [6:0]                                   class_allow_i,
    output logic                                         grant_valid_o,
    output logic [6:0]                                   grant_class_o,
    output logic                                         grant_wake_valid_o,
    output neo_contract_types_pkg::neo_phys_ref_t        grant_wake_o,

    output logic                                         rr_valid_o,
    output neo_contract_types_pkg::neo_uop_t             rr_bits_o,
    output logic [6:0]                                   rr_class_o,
    input  logic                                         rr_done_i,
    input  logic                                         rr_cancel_i,
    input  logic [1:0]                                   rr_cancel_src_i,
    // L2L: the register read done this cycle is a load whose base is in LS1; its outcome comes from EX in the next cycle
    input  logic                                         rr_l2l_i,
    input  logic                                         ex_done_i,
    input  logic                                         ex_cancel_i,

    // ========== Cross Grant (other slot) ==========
    // Optional second grant to the other slot of the same cluster, for a ready operation of a class that slot can
    // take now (cross_allow_i: registered credits of that slot). The cluster asserts enable only when that slot's own
    // queue grants nothing.
    input  logic                                         cross_enable_i,
    input  logic [6:0]                                   cross_allow_i,
    output logic                                         cross_grant_valid_o,
    output logic [6:0]                                   cross_grant_class_o,
    output logic                                         cross_grant_wake_valid_o,
    output neo_contract_types_pkg::neo_phys_ref_t        cross_grant_wake_o,
    output logic                                         cross_rr_valid_o,
    output neo_contract_types_pkg::neo_uop_t             cross_rr_bits_o,
    output logic [6:0]                                   cross_rr_class_o,
    input  logic                                         cross_rr_done_i,
    input  logic                                         cross_rr_cancel_i,
    input  logic [1:0]                                   cross_rr_cancel_src_i,
    // ========== Memory Side (MEM_SLOT) ==========
    // MEM_SLOT: the memory-side grant (registered credits of the slot's memory path in mem_allow_i) and its register read
    input  logic [6:0]                                   mem_allow_i
`ifndef SYNTHESIS
        = '0
`endif
    ,
    output logic                                  mem_grant_valid_o,
    output logic [6:0]                            mem_grant_class_o,
    output logic                                  mem_rr_valid_o,
    output neo_contract_types_pkg::neo_uop_t      mem_rr_bits_o,
    output logic [6:0]                            mem_rr_class_o,
    input  logic                                  mem_rr_done_i
`ifndef SYNTHESIS
        = 0
`endif
    ,
    input  logic                                  mem_rr_cancel_i
`ifndef SYNTHESIS
        = 0
`endif
    ,
    input  logic [1:0]                            mem_rr_cancel_src_i
`ifndef SYNTHESIS
        = '0
`endif
    ,
    // L2L register read accepted on the memory side (MEM_SLOT: L2L loads are memory-side operations)
    input  logic                                  mem_rr_l2l_i
`ifndef SYNTHESIS
        = 0
`endif
);
    // MEM_SLOT (2026-12-18): the queue grants up to two operations per cycle, one to its execution slot's ALU side as
    // before and one to the slot's memory side: the oldest ready load or store address with a single integer source
    // (mslot: no src[1], so one register-read port). Loads and store addresses then no longer take the slot's only
    // grant from the ALU chain (a FP load spread over the clusters delayed the loop's address increments and store
    // addresses, linear_alg). Other memory operations (store data, atomics, memory-renaming loads) keep the primary grant
    // and go to the same memory path, so the primary grant takes a memory-class entry only in a cycle without a memory-
    // side candidate (both come from registered state: one memory operation per slot and cycle, as before).
    // L2L_FIRST (2026-12-01): while an entry is ready through the L2L lane (l2lr), the primary grant goes to such an entry
    // (the oldest of them) ahead of older ready entries, which the other slot may still borrow. The lane's readiness lasts
    // one cycle (a miss costs the load a cycle, as its normal wakeup comes one cycle later) and a pointer chase is the
    // chain the loop waits for; the older operation it passes (mostly a branch or a sibling load) is rarely critical.
    // The choice uses a registered flag (l2lp_q: some entry will be l2l-ready), one gate before the age matrix.
    // IND_FIRST (2026-12-01): a pointer induction (an ALU step rd == rs1, or rd == rs1/rs2 register-register, of a register
    // the hart last used as a load/store base; rename IND_PTR marks it in mdp_wait) takes the primary grant ahead of older
    // ready entries, which the other slot may still borrow: the loop's address chain does not wait behind the previous
    // iteration's branch, load and store. Registered flag (indp_q: some entry will be ready and induction), one gate
    // before the age matrix, as L2L_FIRST. Every induction (counters too) starves branches in tight loops (the other slot
    // cannot take a branch), so only rename-marked pointer steps qualify.

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // C_MEM: store address/data and atomics (they queue for the LSU); C_LD: loads (the LSU always takes them)
    localparam int C_INT = 0, C_MUL = 1, C_DIV = 2, C_BR = 3, C_MEM = 4, C_SYS = 5, C_LD = 6; //class bit idx
    localparam logic [6:0] MEM_CLASSES = (7'b1 << C_MEM) | (7'b1 << C_LD);

    // ========== Entries ==========
    logic [DEPTH-1:0]     valid_q;
    logic [DEPTH-1:0]     valid_d;
    logic [DEPTH-1:0]     valid_n;                  //before release, for free count
    logic [DEPTH-1:0]     issued_q;
    logic [DEPTH-1:0]     issued_d;
    logic [DEPTH-1:0]     fast_q;                   //single cycle int/br, 可以直接wake
    logic [DEPTH-1:0]     fast_d;
    logic [6:0]           cls_q[0:DEPTH-1];
    logic [6:0]           cls_d[0:DEPTH-1];
    neo_uop_t             op_q[0:DEPTH-1];
    neo_uop_t             op_d[0:DEPTH-1];
    logic [1:0]           rdy_q[0:DEPTH-1];
    logic [1:0]           rdy_d[0:DEPTH-1];
    logic [1:0]           rdy_w[0:DEPTH-1];         //after cancel and normal wakeup
    logic [DEPTH-1:0]     ready_all_q;
    // age_q[i][j]: entry i was enqueued before entry j
    logic [DEPTH-1:0]     age_q[0:DEPTH-1];
    logic [DEPTH-1:0]     age_d[0:DEPTH-1];
    // MEM_SLOT: entries the memory side may take (set at enqueue), its candidates and grant
    logic [DEPTH-1:0]     ms_q;
    logic [DEPTH-1:0]     ms_d;
    // L2L state: entry is a candidate (static), entry's base is ready only through the L2L lane; the entry held for EX
    logic [DEPTH-1:0]     l2l_ok_q;
    logic [DEPTH-1:0]     l2l_ok_d;
    logic [DEPTH-1:0]     l2lr_q;
    logic [DEPTH-1:0]     l2lr_d;
    logic                 l2lp_q;                   //some entry is l2lr and ready
    logic [DEPTH-1:0]     ind_q;                    //pointer induction
    logic [DEPTH-1:0]     ind_d;
    logic                 indp_q;                   //some entry is ind and ready
    logic [DEPTH-1:0]     will_ready;               //can be granted next cycle

    // ========== Select ==========
    logic                 ind_gate;
    logic [DEPTH-1:0]     can_go;                   //valid, ready, not issued
    logic [DEPTH-1:0]     is_mem;
    logic [DEPTH-1:0]     elig_all;
    logic [DEPTH-1:0]     elig;
    logic [DEPTH-1:0]     grant;
    logic [DEPTH-1:0]     cross_all;
    logic [DEPTH-1:0]     cross_elig;
    logic [DEPTH-1:0]     cross_grant;
    logic [DEPTH-1:0]     m_elig;
    logic [DEPTH-1:0]     m_grant;
    logic [DEPTH-1:0]     m_blk;                    //older memory side op exists
    logic [DEPTH-1:0]     any_grant;

    // ========== Wake / Cancel ==========
    logic [1:0]           src_hit[0:DEPTH-1];       //normal wakeup
    logic [1:0]           src_clear[0:DEPTH-1];     //register read says not ready
    logic [DEPTH-1:0]     rearm;                    //canceled, issue again
    logic [DEPTH-1:0]     l2l_set;
    logic [DEPTH-1:0]     kill;

    // ========== Enqueue ==========
    // enqueue slots: the n-th free entry of valid_q, and the entry each enqueue port writes
    logic [ENQ-1:0]       request_;
    logic [SW-1:0]        nth_free[0:ENQ-1];
    logic                 nth_ok[0:ENQ-1];
    logic [SW-1:0]        slot[0:ENQ-1];
    logic                 slot_ok[0:ENQ-1];
    logic                 enq_fire[0:ENQ-1];
    logic [6:0]           enq_cls[0:ENQ-1];
    logic                 enq_fast[0:ENQ-1];
    logic [1:0]           enq_rdy[0:ENQ-1];
    logic                 enq_l2l[0:ENQ-1];         //base is ready only by l2l
    logic [ENQ-1:0]       enq_here[0:DEPTH-1];      //port e writes entry i

    // ========== Register Read Stage ==========
    logic                 rr_v_q;
    neo_uop_t             rr_q;
    neo_uop_t             rr_d;
    logic [6:0]           rr_cls_q;
    logic [6:0]           rr_cls_d;
    logic [SW-1:0]        rr_e_q;
    logic [SW-1:0]        rr_e_d;
    logic                 cross_rr_v_q;
    neo_uop_t             cross_rr_q;
    neo_uop_t             cross_rr_d;
    logic [SW-1:0]        cross_rr_e_q;
    logic [SW-1:0]        cross_rr_e_d;
    logic [6:0]           cross_rr_cls_q;
    logic [6:0]           cross_rr_cls_d;
    logic                 mrr_v_q;
    neo_uop_t             mrr_q;
    neo_uop_t             mrr_d;
    logic [SW-1:0]        mrr_e_q;
    logic [SW-1:0]        mrr_e_d;
    logic [6:0]           mrr_cls_q;
    logic [6:0]           mrr_cls_d;
    logic                 ex_v_q;
    logic [SW-1:0]        ex_e_q;
    logic                 rr_free;                  //entry leaves the queue
    logic                 cross_rr_free;
    logic                 mrr_free;
    logic                 ex_free;
    logic                 rr_freed_q;
    logic                 cross_rr_freed_q;
    logic                 mrr_freed_q;
    logic                 ex_freed_q;

    // ========== Counts ==========
    logic [SW:0]          free_q;
    logic [SW:0]          freed;
    logic [SW:0]          ready_q;
    logic [SW:0]          ldc_q;
    logic [DEPTH-1:0]     wait_load;
    logic [NEO_HARTS-1:0] blocked;                  //per hart, to flush_ack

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

    // ========== Helpers ==========
    function automatic logic tag_eq(input neo_phys_ref_t a, input neo_phys_ref_t b);
        return a.index == b.index && a.version == b.version && a.file == b.file;
    endfunction

    function automatic logic remote_ref(input neo_phys_ref_t p);
        return !is_zero(p) && p.index[8:7] != 2'(CLUSTER_ID);
    endfunction

    function automatic logic [6:0] op_class(input neo_uop_t op);
        logic [6:0] c;
        c = 7'b1 << C_INT;  // anything not claimed below executes (or faults) in the ALU
        case (op.fu)
            NEO_FU_MUL: c = 7'b1 << C_MUL;
            NEO_FU_DIV: c = 7'b1 << C_DIV;
            NEO_FU_BR: c = 7'b1 << C_BR;
            NEO_FU_LOAD: c = 7'b1 << C_LD;
            NEO_FU_STA, NEO_FU_STD, NEO_FU_AMO: c = 7'b1 << C_MEM;
            NEO_FU_CSR, NEO_FU_SYSTEM, NEO_FU_FENCE: c = 7'b1 << C_SYS;
            NEO_FU_FP: if(ENABLE_FP) c = 7'b1 << C_SYS; //fp 也走 sys
            default: ;
        endcase
        return c;
    endfunction

    function automatic logic induction(input neo_uop_t op);
        logic [4:0] rd;
        logic [4:0] rs1;
        logic [4:0] rs2;
        rd  = op.insn[11:7];
        rs1 = op.insn[19:15];
        rs2 = op.insn[24:20];
        return op_class(op) == (7'b1 << C_INT) && rd != 0 && op.dst.valid &&
            (((op.insn[6:0] == 7'b0010011 || op.insn[6:0] == 7'b0011011) && rd == rs1) ||
             ((op.insn[6:0] == 7'b0110011 || op.insn[6:0] == 7'b0111011) && op.insn[31:25] != 7'b0000001 &&
              (rd == rs1 || rd == rs2)));
    endfunction

    // MEM_SLOT: a load, store address or store data with at most one integer source goes to the memory side (its one
    // register-read port reads the source that is not zero: src[0] of a load / store address, src[1] of store data)
    function automatic logic mslot(input neo_uop_t op);
        return
            (((op.fu == NEO_FU_LOAD || (op.fu == NEO_FU_STA && op.memory_role == 2'd1)) && is_zero(op.src[1])) ||
             (op.fu == NEO_FU_STD && is_zero(op.src[0])));
    endfunction

    // a load the L2L path may serve: integer destination, base register, offset 0..63, not a hypervisor access
    // (with MEM_SLOT only memory-side loads: the L2L register read and EX check are the memory side's)
    function automatic logic l2l_cand(input neo_uop_t op);
        return op.fu == NEO_FU_LOAD && op.dst.valid && op.dst.file == NEO_REGFILE_GPR && !is_zero(op.dst) &&
            !is_zero(op.src[0]) && op.imm[63:6] == '0 && !is_hlsv(op.insn) && !is_hlvx(op.insn) && mslot(op);
    endfunction

    // A wakeup lane that names source p
    function automatic logic local_hit(input neo_phys_ref_t p);
        logic hit;
        hit = 0;
        for (int w = 0; w < NLW; w++)
            if(w >= 2 && local_wake_valid_i[w] && tag_eq(local_wake_i[w], p)) hit = 1;
        for (int q = 0; q < 2; q++)
                for (int i = 0; i < DEPTH; i++)
                    if(tag_eq(direct_wake_dst_i[q][i], p) && direct_wake_grant_i[q][i]) hit = 1;
        // another cluster's early wakeups can only name that cluster's registers
        if(remote_ref(p))
            for (int w = 0; w < NEW; w++) if(early_wake_valid_i[w] && tag_eq(early_wake_i[w], p)) hit = 1;
        return hit;
    endfunction

    function automatic logic global_hit(input neo_phys_ref_t p);
        logic hit;
        hit = 0;
        for (int w = 0; w < 32; w++)
            if(global_wake_valid_i[w] && !global_wake_i[w].cancel && global_wake_i[w].physical.valid &&
               tag_eq(global_wake_i[w].physical, p))
                hit = 1;
        return hit;
    endfunction

    function automatic logic l2l_hit(input neo_phys_ref_t p);
        logic hit;
        hit = 0;
        for (int w = 0; w < 2; w++) if(l2l_wake_valid_i[w] && tag_eq(l2l_wake_i[w], p)) hit = 1;
        return hit;
    endfunction

    // ========== Selection (registered state only) ==========
    assign ind_gate = indp_q && !l2lp_q && class_allow_i[C_INT]; //l2l first wins over ind first

    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            can_go[i] = valid_q[i] && !issued_q[i] && ready_all_q[i];
            is_mem[i] = |(cls_q[i] & MEM_CLASSES);
        end
    end

    // ========== Memory Side Grant ==========
    // MEM_SLOT: every ready memory-class operation is a memory candidate (m_elig; registered state and credits only),
    // served in age order: the memory side grants the oldest when it is a memory-side operation; when the oldest is
    // one only the ALU side executes (a load renamed from a store, an atomic), the memory side waits and the ALU side
    // may take it. An ALU-side memory candidate is held only behind an older memory-side one (m_blk), so neither side
    // starves the other and the slot still executes one memory operation per cycle.
    always_comb begin
        for (int i = 0; i < DEPTH; i++)
            m_elig[i] = can_go[i] && |(cls_q[i] & MEM_CLASSES & mem_allow_i) && (!l2lp_q || l2lr_q[i]);
    end

    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            m_blk[i] = 0;
            for (int j = 0; j < DEPTH; j++) if(j != i && m_elig[j] && age_q[j][i] && ms_q[j]) m_blk[i] = 1;
        end
    end

    //oldest only
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            m_grant[i] = m_elig[i] && ms_q[i];
            for (int j = 0; j < DEPTH; j++) if(j != i && m_elig[j] && age_q[j][i]) m_grant[i] = 0;
        end
    end

    // ========== Primary Grant ==========
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            elig_all[i] = can_go[i] && |(cls_q[i] & class_allow_i);
            elig[i]     = elig_all[i] && (!ind_gate || ind_q[i]) && !ms_q[i] && (!is_mem[i] || (m_elig[i] && !m_blk[i]));
        end
    end

    //age matrix: no older eligible
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            grant[i] = elig[i];
            for (int j = 0; j < DEPTH; j++) if(j != i && elig[j] && age_q[j][i]) grant[i] = 0;
        end
    end

    // ========== Cross Grant ==========
    // Borrow the other execution slot for an additional ready operation.
    // The primary grant remains unchanged; both selections use registered
    // readiness and the same queue-local age matrix.
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            cross_all[i]  = can_go[i] && |(cls_q[i] & cross_allow_i) && !grant[i] && !l2lr_q[i] && !ms_q[i];
            cross_elig[i] = cross_enable_i && cross_all[i] && !m_grant[i];
        end
    end

    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            cross_grant[i] = cross_elig[i];
            for (int j = 0; j < DEPTH; j++) if(j != i && cross_elig[j] && age_q[j][i]) cross_grant[i] = 0;
        end
    end

    assign any_grant = grant | cross_grant | m_grant;

    // ========== Grant Out ==========
    always_comb begin
        grant_valid_o      = |elig;
        grant_class_o      = '0;
        grant_wake_valid_o = 0;
        grant_wake_o       = '0;
        for (int i = 0; i < DEPTH; i++)
            if(grant[i]) begin
                grant_class_o      |= cls_q[i];
                grant_wake_valid_o |= fast_q[i];
                grant_wake_o       |= op_q[i].dst;
            end
    end

    always_comb begin
        cross_grant_valid_o      = |cross_grant;
        cross_grant_class_o      = '0;
        cross_grant_wake_valid_o = 0;
        cross_grant_wake_o       = '0;
        for (int i = 0; i < DEPTH; i++)
            if(cross_grant[i]) begin
                cross_grant_class_o      |= cls_q[i];
                cross_grant_wake_valid_o |= fast_q[i];
                cross_grant_wake_o       |= op_q[i].dst;
            end
    end

    always_comb begin
        mem_grant_valid_o = |m_grant;
        mem_grant_class_o = '0;
        for (int i = 0; i < DEPTH; i++) if(m_grant[i]) mem_grant_class_o |= cls_q[i];
    end

    for (genvar i = 0; i < DEPTH; i++) begin : g_direct_wake
        assign direct_wake_dst_o[i]   = op_q[i].dst;
        assign direct_wake_grant_o[i] = (grant[i] || cross_grant[i]) && fast_q[i];
    end

    // ========== Wake / Cancel ==========
    always_comb begin
        for (int i = 0; i < DEPTH; i++)
            for (int k = 0; k < 2; k++) src_hit[i][k] = valid_q[i] && (local_hit(op_q[i].src[k]) || global_hit(op_q[i].src[k]));
    end

    // register-read outcome of the entry granted last cycle
    // L2L: the producer did not confirm in LS1, so the base will not be in its result register in time
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            src_clear[i] = 0;
            if(rr_v_q && rr_cancel_i && rr_e_q == SW'(i))                   src_clear[i] |= rr_cancel_src_i;
            if(cross_rr_v_q && cross_rr_cancel_i && cross_rr_e_q == SW'(i)) src_clear[i] |= cross_rr_cancel_src_i;
            if(mrr_v_q && mem_rr_cancel_i && mrr_e_q == SW'(i))             src_clear[i] |= mem_rr_cancel_src_i;
            if(ex_v_q && ex_cancel_i && ex_e_q == SW'(i))                   src_clear[i] |= 2'b01;
        end
    end

    always_comb begin
        for (int i = 0; i < DEPTH; i++)
            rearm[i] = (rr_v_q && rr_cancel_i && rr_e_q == SW'(i)) || (cross_rr_v_q && cross_rr_cancel_i && cross_rr_e_q == SW'(i)) ||
                       (mrr_v_q && mem_rr_cancel_i && mrr_e_q == SW'(i)) || (ex_v_q && ex_cancel_i && ex_e_q == SW'(i));
    end

    //cancel before wakeup, wakeup this cycle wins
    always_comb begin
        for (int i = 0; i < DEPTH; i++) rdy_w[i] = (rdy_q[i] & ~src_clear[i]) | src_hit[i];
    end

    always_comb begin
        for (int i = 0; i < DEPTH; i++) l2l_set[i] = valid_q[i] && l2l_ok_q[i] && !rdy_w[i][0] && l2l_hit(op_q[i].src[0]);
    end

    always_comb begin
        for (int i = 0; i < DEPTH; i++) kill[i] = valid_q[i] && killed_harts(op_q[i].id.arch, ctrl_flush_i, ctrl_flush_valid_i);
    end

    // ========== Enqueue Slots (registered state only) ==========
    // Port e writes the free entry after those of the older valid ports. Neither a flush, a register-read outcome nor
    // an earlier port's flush check moves the slot: those only gate the write. An entry freed this cycle is reused from
    // the next one (the credit in free_o counts it then).
    always_comb begin
        int rank_; //free entries below i
        for (int e = 0; e < ENQ; e++) begin
            nth_free[e] = '0;
            nth_ok[e]   = 0;
        end
        for (int i = 0; i < DEPTH; i++) begin
            rank_ = $countones(~valid_q & ((DEPTH'(1) << i) - DEPTH'(1)));
            for (int e = 0; e < ENQ; e++)
                if(!valid_q[i] && rank_ == e) begin
                    nth_free[e] |= SW'(i);
                    nth_ok[e]   = 1;
                end
        end
    end

    always_comb begin
        for (int e = 0; e < ENQ; e++) request_[e] = enqueue_valid_i[e];
    end

    always_comb begin
        int c; //older valid ports
        for (int e = 0; e < ENQ; e++) begin
            c          = $countones(request_ & ((ENQ'(1) << e) - ENQ'(1)));
            slot[e]    = '0;
            slot_ok[e] = 0;
            for (int m = 0; m < ENQ; m++)
                if(m == c) begin
                    slot[e]    = nth_free[m];
                    slot_ok[e] = nth_ok[m];
                end
        end
    end

    // ========== Enqueue ==========
    always_comb begin
        for (int e = 0; e < ENQ; e++)
            enq_fire[e] = enqueue_valid_i[e] && init_done_o && slot_ok[e] &&
                !killed_harts(enqueue_bits_i[e].id.arch, ctrl_flush_i, ctrl_flush_valid_i);
    end

    always_comb begin
        for (int i = 0; i < DEPTH; i++)
            for (int e = 0; e < ENQ; e++) enq_here[i][e] = enq_fire[e] && slot[e] == SW'(i);
    end

    always_comb begin
        for (int e = 0; e < ENQ; e++) begin
            enq_cls[e]  = op_class(enqueue_bits_i[e]);
            enq_fast[e] = (enq_cls[e] == (7'b1 << C_INT) || enq_cls[e] == (7'b1 << C_BR)) && enqueue_bits_i[e].dst.valid &&
                enqueue_bits_i[e].dst.file == NEO_REGFILE_GPR && !is_zero(enqueue_bits_i[e].dst) && !remote_ref(enqueue_bits_i[e].dst);
        end
    end

    always_comb begin
        for (int e = 0; e < ENQ; e++) begin
            for (int k = 0; k < 2; k++)
                enq_rdy[e][k] = is_zero(enqueue_bits_i[e].src[k]) || enqueue_source_ready_i[e][k] ||
                    local_hit(enqueue_bits_i[e].src[k]) || global_hit(enqueue_bits_i[e].src[k]);
            enq_l2l[e] = l2l_cand(enqueue_bits_i[e]) && !enq_rdy[e][0] && l2l_hit(enqueue_bits_i[e].src[0]);
        end
    end

    // ========== Valid ==========
    // flush: an entry that is not in flight to the register-read stage leaves now; an issued one is retired by the
    // register-read stage, which drops killed operations
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            if(|enq_here[i])                                    valid_n[i] = 1;
            else if(kill[i] && !issued_q[i] && !any_grant[i])   valid_n[i] = 0;
            else                                                valid_n[i] = valid_q[i];
        end
    end

    assign rr_free       = rr_v_q && rr_done_i && !rr_l2l_i;
    assign cross_rr_free = cross_rr_v_q && cross_rr_done_i;
    assign mrr_free      = mrr_v_q && mem_rr_done_i && !mem_rr_l2l_i;
    assign ex_free       = ex_v_q && ex_done_i;

    //free count does not use this one, it is added one cycle later
    always_comb begin
        valid_d = valid_n;
        if(rr_free)       valid_d[rr_e_q]       = 0;
        if(cross_rr_free) valid_d[cross_rr_e_q] = 0;
        if(mrr_free)      valid_d[mrr_e_q]      = 0;
        if(ex_free)       valid_d[ex_e_q]       = 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) valid_q <= '0;
        else        valid_q <= valid_d;
    end

    // ========== Issued ==========
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            if(|enq_here[i])      issued_d[i] = 0;
            else if(any_grant[i]) issued_d[i] = 1;
            else if(rearm[i])     issued_d[i] = 0;
            else                  issued_d[i] = issued_q[i];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) issued_q <= '0;
        else        issued_q <= issued_d;
    end

    // ========== Ready ==========
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            rdy_d[i] = rdy_w[i];
            if(l2l_set[i]) rdy_d[i][0] = 1;
            for (int e = 0; e < ENQ; e++) if(enq_here[i][e]) rdy_d[i] = {enq_rdy[e][1], enq_rdy[e][0] || enq_l2l[e]};
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < DEPTH; i++) rdy_q[i] <= '0;
        else        for (int i = 0; i < DEPTH; i++) rdy_q[i] <= rdy_d[i];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ready_all_q <= '0;
        else        for (int i = 0; i < DEPTH; i++) ready_all_q[i] <= &rdy_d[i];
    end

    // L2L readiness of the base; a normal wakeup (or a cancel that cleared it) ends the L2L-only state
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            l2lr_d[i] = l2lr_q[i];
            if(valid_q[i] && (!rdy_w[i][0] || src_hit[i][0])) l2lr_d[i] = 0;
            if(l2l_set[i])                                    l2lr_d[i] = 1;
            for (int e = 0; e < ENQ; e++) if(enq_here[i][e])  l2lr_d[i] = enq_l2l[e];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) l2lr_q <= '0;
        else        l2lr_q <= l2lr_d;
    end

    //flags for next cycle select
    always_comb begin
        for (int i = 0; i < DEPTH; i++) will_ready[i] = valid_n[i] && !issued_d[i] && (&rdy_d[i]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            l2lp_q <= 0;
            indp_q <= 0;
        end
        else begin
            l2lp_q <= |(l2lr_d & will_ready);
            indp_q <= |(ind_d & will_ready);
        end
    end

    // ========== Age ==========
    //new one is youngest, port 0 older than port 1
    always_comb begin
        for (int i = 0; i < DEPTH; i++) age_d[i] = age_q[i];
        for (int e = 0; e < ENQ; e++)
            for (int j = 0; j < DEPTH; j++)
                if(enq_fire[e]) begin
                    age_d[j][slot[e]] = SW'(j) != slot[e];
                    age_d[slot[e]][j] = 0;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < DEPTH; i++) age_q[i] <= '0;
        else        for (int i = 0; i < DEPTH; i++) age_q[i] <= age_d[i];
    end

    // ========== Entry Info ==========
    //written at enqueue, no change after
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            op_d[i]     = op_q[i];
            cls_d[i]    = cls_q[i];
            fast_d[i]   = fast_q[i];
            ms_d[i]     = ms_q[i];
            ind_d[i]    = ind_q[i];
            l2l_ok_d[i] = l2l_ok_q[i];
            for (int e = 0; e < ENQ; e++)
                if(enq_here[i][e]) begin
                    op_d[i]     = enqueue_bits_i[e];
                    cls_d[i]    = enq_cls[e];
                    fast_d[i]   = enq_fast[e];
                    ms_d[i]     = mslot(enqueue_bits_i[e]);
                    ind_d[i]    = induction(enqueue_bits_i[e]) && enqueue_bits_i[e].mdp_wait;
                    l2l_ok_d[i] = l2l_cand(enqueue_bits_i[e]);
                end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            fast_q   <= '0;
            ms_q     <= '0;
            ind_q    <= '0;
            l2l_ok_q <= '0;
        end
        else begin
            fast_q   <= fast_d;
            ms_q     <= ms_d;
            ind_q    <= ind_d;
            l2l_ok_q <= l2l_ok_d;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < DEPTH; i++) cls_q[i] <= '0;
        else        for (int i = 0; i < DEPTH; i++) cls_q[i] <= cls_d[i];
    end

    //payload no reset
    always_ff @(posedge clk_i) begin
        for (int i = 0; i < DEPTH; i++) op_q[i] <= op_d[i];
    end

    // ========== Register Read: Primary ==========
    //onehot select, just or
    always_comb begin
        rr_d     = '0;
        rr_cls_d = '0;
        rr_e_d   = '0;
        for (int i = 0; i < DEPTH; i++)
            if(grant[i]) begin
                rr_d     |= op_q[i];
                rr_cls_d |= cls_q[i];
                rr_e_d   |= SW'(i);
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rr_v_q <= 0;
        else        rr_v_q <= grant_valid_o;
    end

    always_ff @(posedge clk_i) begin
        rr_q     <= rr_d;
        rr_cls_q <= rr_cls_d;
        rr_e_q   <= rr_e_d;
    end

    // ========== Register Read: Cross ==========
    always_comb begin
        cross_rr_d     = '0;
        cross_rr_cls_d = '0;
        cross_rr_e_d   = '0;
        for (int i = 0; i < DEPTH; i++)
            if(cross_grant[i]) begin
                cross_rr_d     |= op_q[i];
                cross_rr_cls_d |= cls_q[i];
                cross_rr_e_d   |= SW'(i);
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) cross_rr_v_q <= 0;
        else        cross_rr_v_q <= cross_grant_valid_o;
    end

    always_ff @(posedge clk_i) begin
        cross_rr_q     <= cross_rr_d;
        cross_rr_cls_q <= cross_rr_cls_d;
        cross_rr_e_q   <= cross_rr_e_d;
    end

    // ========== Register Read: Memory Side ==========
    always_comb begin
        mrr_d     = '0;
        mrr_cls_d = '0;
        mrr_e_d   = '0;
        for (int i = 0; i < DEPTH; i++)
            if(m_grant[i]) begin
                mrr_d     |= op_q[i];
                mrr_cls_d |= cls_q[i];
                mrr_e_d   |= SW'(i);
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) mrr_v_q <= 0;
        else        mrr_v_q <= mem_grant_valid_o;
    end

    always_ff @(posedge clk_i) begin
        mrr_q     <= mrr_d;
        mrr_cls_q <= mrr_cls_d;
        mrr_e_q   <= mrr_e_d;
    end

    // the L2L EX check belongs to the register read that accepted the producer (the memory side with MEM_SLOT)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ex_v_q <= 0;
        else        ex_v_q <= mrr_v_q && mem_rr_done_i && mem_rr_l2l_i;
    end

    always_ff @(posedge clk_i) begin
        if(mrr_v_q && mem_rr_done_i && mem_rr_l2l_i) ex_e_q <= mrr_e_q;
    end

    // ========== Free Count ==========
    // The free count excludes both RR releases until their registered results
    // are added. A canceled operation stays allocated and is re-armed.
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) free_q <= (SW + 1)'(DEPTH);
        else        free_q <= (SW + 1)'(DEPTH - $countones(valid_n));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            rr_freed_q       <= 0;
            cross_rr_freed_q <= 0;
            mrr_freed_q      <= 0;
            ex_freed_q       <= 0;
        end
        else begin
            rr_freed_q       <= rr_free;
            cross_rr_freed_q <= cross_rr_free;
            mrr_freed_q      <= mrr_free;
            ex_freed_q       <= ex_free;
        end
    end

    assign freed  = (SW + 1)'(rr_freed_q) + (SW + 1)'(cross_rr_freed_q) + (SW + 1)'(ex_freed_q) + (SW + 1)'(mrr_freed_q);
    assign free_o = (init_done_o)? free_q + freed : '0;

    // ========== Ready / Load Count ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ready_q <= '0;
        else        ready_q <= (SW + 1)'($countones(elig_all));
    end

    always_comb begin
        for (int i = 0; i < DEPTH; i++) wait_load[i] = valid_q[i] && !issued_q[i] && cls_q[i][C_LD];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ldc_q <= '0;
        else        ldc_q <= (SW + 1)'($countones(wait_load));
    end

    assign ready_o      = ready_q;
    assign load_count_o = ldc_q;

    // ========== Outputs ==========
    assign rr_valid_o       = rr_v_q;
    assign rr_bits_o        = (rr_v_q)? rr_q : '0;
    assign rr_class_o       = rr_cls_q;
    assign cross_rr_valid_o = cross_rr_v_q;
    assign cross_rr_bits_o  = (cross_rr_v_q)? cross_rr_q : '0;
    assign cross_rr_class_o = cross_rr_cls_q;
    assign mem_rr_valid_o   = mrr_v_q;
    assign mem_rr_bits_o    = (mrr_v_q)? mrr_q : '0;
    assign mem_rr_class_o   = mrr_cls_q;

    // ========== Quiesce / Flush ==========
    always_comb begin
        ctrl_quiescent_o = ctrl_quiesce_req_i;
        for (int i = 0; i < DEPTH; i++) if(valid_q[i])         ctrl_quiescent_o[op_q[i].id.arch.hart]           = 0;
        for (int e = 0; e < ENQ; e++)   if(enqueue_valid_i[e]) ctrl_quiescent_o[enqueue_bits_i[e].id.arch.hart] = 0;
    end

    always_comb begin
        blocked = '0;
        for (int i = 0; i < DEPTH; i++) if(kill[i]) blocked[op_q[i].id.arch.hart] = 1;
    end
`ifndef SYNTHESIS
    // only the first two sources carry integer operands
    for (genvar e = 0; e < ENQ; e++)
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            enqueue_valid_i[e] |-> is_zero(enqueue_bits_i[e].src[2]) && is_zero(enqueue_bits_i[e].src[3]));
    assert property (@(posedge clk_i) disable iff (!rst_ni) $onehot0(grant));
    assert property (@(posedge clk_i) disable iff (!rst_ni) $onehot0(cross_grant));
    assert property (@(posedge clk_i) disable iff (!rst_ni) !(|(grant & cross_grant)));
    // the credit guarantees an entry for every enqueue
    always @(posedge clk_i)
        if(rst_ni && init_done_o) begin
            int n;
            n = 0;
            for (int e = 0; e < ENQ; e++) n += int'(enqueue_valid_i[e]);
            assert (n <= DEPTH - $countones(valid_q)) else $fatal(1, "issue queue enqueue without a free entry");
        end
    assert property (@(posedge clk_i) disable iff (!rst_ni) !(rr_done_i && rr_cancel_i));
    // L2L: the EX outcome comes exactly one cycle after an L2L register read, for an entry still allocated and issued
    assert property (@(posedge clk_i) disable iff (!rst_ni) (ex_done_i || ex_cancel_i) |-> ex_v_q && !(ex_done_i && ex_cancel_i));
    assert property (@(posedge clk_i) disable iff (!rst_ni) ex_v_q |-> valid_q[ex_e_q] && issued_q[ex_e_q] && (ex_done_i || ex_cancel_i));
    assert property (@(posedge clk_i) disable iff (!rst_ni) ex_v_q && rr_v_q |-> rr_e_q != ex_e_q);
    assert property (@(posedge clk_i) disable iff (!rst_ni) !(cross_rr_done_i && cross_rr_cancel_i));
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        rr_v_q && cross_rr_v_q |-> rr_e_q != cross_rr_e_q);
    // MEM_SLOT: one memory-side grant, never an entry another grant takes, at most one memory operation per cycle
    assert property (@(posedge clk_i) disable iff (!rst_ni) $onehot0(m_grant));
    assert property (@(posedge clk_i) disable iff (!rst_ni) !(|(m_grant & (grant | cross_grant))));
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        |m_grant |-> !(grant_valid_o && |(grant_class_o & MEM_CLASSES)));
    assert property (@(posedge clk_i) disable iff (!rst_ni) !(mem_rr_done_i && mem_rr_cancel_i));
    assert property (@(posedge clk_i) disable iff (!rst_ni) (mem_rr_done_i || mem_rr_cancel_i) |-> mrr_v_q);
    assert property (@(posedge clk_i) disable iff (!rst_ni) mem_rr_l2l_i |-> mrr_v_q && mem_rr_done_i);
    assert property (@(posedge clk_i) disable iff (!rst_ni) !rr_l2l_i);
    assert property (@(posedge clk_i) disable iff (!rst_ni) mrr_v_q && rr_v_q |-> mrr_e_q != rr_e_q);
    assert property (@(posedge clk_i) disable iff (!rst_ni) mrr_v_q && cross_rr_v_q |-> mrr_e_q != cross_rr_e_q);
    assert property (@(posedge clk_i) disable iff (!rst_ni) ex_v_q && mrr_v_q |-> mrr_e_q != ex_e_q);
`endif

endmodule
