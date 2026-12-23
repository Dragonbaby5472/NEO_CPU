// =====================================================================
// File        : neo_load_unit.sv
// Author      : Neo Tsai
// Description : Load unit of one integer cluster: a fixed-latency hit pipeline in
//               front of a slow path (neo_load_pipe, FAST = 0).
//               LS0  a load of this cluster's memory ports: data micro-TLB probe
//               (side-effect-free lookup), L1D micro-tag + bank grant, room in the
//               slow path and on the cluster's load lane. Taken: the speculative
//               wakeup is registered. Not possible (TLB probe miss, no bank, split /
//               faulting / predicted-dependent load, ...): straight to the slow path.
//               LS1  physical line to the L1D (hit answer), forward query and
//               load-queue launch. All clean (L1D hit, no store the load must wait
//               for, launch and forward taken, not flushed): confirm is registered.
//               Otherwise the load goes to the slow path, which repeats every step
//               (the hit pipeline left no state behind: the launch only happens on a
//               confirm).
//               LS2  forward merge (the store queue / committed-store buffer answer
//               arrives now), extension, load-queue report; the result register drives
//               the cluster's load lane in the next cycle. The cluster learns the
//               result two cycles ahead (wake, at the end of LS0) and one cycle ahead
//               (confirm); a load that wakes its consumers and then goes to the slow
//               path only costs them a register-read cancel.
//               Load buffer (2026-12-17, replaces the per-hart staging FIFO and the
//               replay buffer): every load of this cluster's two ports takes an entry
//               (RBN) in the cycle it arrives and keeps it until it leaves: confirmed
//               at LS1, handed to the slow path, or killed. LS0 picks the oldest ready
//               entry (an age matrix written at arrival; harts alternate), or a port
//               load in its arrival cycle when that one is older. A load LS0 cannot
//               take now (bank, lane credit, FP result room, a full slow path) stays
//               ready in its entry and yields LS0 for one cycle; one diverted at LS1
//               goes back to its own entry with the cause it waits for. So no load
//               ever moves to an in-order structure or behind a younger load of
//               another unit, and the buffer needs no room check at LS0 or LS1. The
//               cluster grants a load only while this buffer has an entry for it and
//               for every load it already granted that has not arrived yet (free_o,
//               registered; see neo_integer_cluster), the issue queue's back-pressure
//               instead of a reservation at rename. A load that hits but must wait for
//               a store's data (or found the forward / launch lane busy) waits in its
//               entry. A load waiting for store data sleeps until store data arrives
//               for its hart, so store-to-load forwarding costs the store data's
//               arrival plus the hit pipeline. A load whose micro-tag misses passes
//               LS1 without a bank read to learn its line: when a miss on that line is
//               already in progress it sleeps until that miss's MSHR is released
//               (MISS_WAKE: the L1D names the MSHR at LS1 and reports each release;
//               the line is then present and the micro-tag trained by the served
//               waiter, so the retry hits), then retries the hit pipeline; otherwise
//               the slow path takes the miss. A sleeping load is not ready, so it is
//               never announced (prewake) and never wakes consumers.
//               Liveness: the hit pipeline wins the shared forward port and launch
//               lane unless the slow path's request is older or has waited three
//               cycles. A hart whose loads made no progress here for 64 cycles while
//               the slow path or this buffer is full flushes its youngest load
//               (nuke_*), see below.
//               The cluster's load lane never stalls: a hit pipeline load takes one of
//               the lane's completion-queue entries at LS0 (lane_credit_i returns
//               them), and gives it back at LS1 when it goes to the slow path. The
//               slow path's results leave on slow_* (elastic, routed to the cluster's
//               shared lane) and share the load-queue report lane, with priority to
//               LS2.
//               Load-to-load (L2L): a port load marked l2l has no address yet. Its
//               base is the result in an LS2 result register now (this unit's out_q,
//               or the pair partner's: partner_base_i); LS0 looks it up at
//               {base[63:6], base[5:0] + imm[5:0]} (the TLB, set, micro-tag hash take
//               base bits straight from the register; only chunk and the 16-byte check
//               wait for the six-bit add). A carry out of bit 5 means the lookup used
//               the wrong line: LS0 leaves that load on its port, so it is staged with
//               the full address and takes the hit pipeline from the staging FIFO next
//               (one cycle later, as without L2L). Whatever LS0 captures (LS1, slow
//               path, replay buffer, staging FIFO through port_va_o) carries the full
//               sum. Memory dependence (MDP, store sets): rename marks a load that is
//               predicted to depend on an older store with mdp_wait and that store's
//               sequence number (mdp_ssn). LS0 holds such a load while that store's
//               address is not in the store queue after this cycle (mdp_noa_next_i):
//               it passes LS1 into the replay buffer, which wakes it in the cycle
//               after the address arrives. A predicted load whose forward then finds
//               store data missing while its predicted store's data is missing waits
//               for exactly that data (mdp_nod_next_i) instead of any store data of
//               its hart, so the forward costs the data's arrival plus the hit
//               pipeline. A wait is dropped when the store turns out not to be older
//               than the load (a stale prediction: its ssn slot holds a younger
//               store), when the slot is published again, or after 63 cycles. Without
//               MDP the wait table below is used (Alpha 21264 style). Forward-wait
//               training (FWT, MDP): a load that was not predicted to wait and whose
//               LS1 forward finds an older matching store's data missing reports {load
//               pc, that store's pc} (from the store queue's waiter, one cycle later);
//               rename puts both into one store set, so the next instance waits for
//               exactly that store's data (and may be memory-renamed).
//               FP loads (FP_FAST): a load with an FPR destination takes the hit
//               pipeline like a GPR load. It needs no wakeup or lane credit of the
//               cluster: at LS0 it takes an entry of a small FP result FIFO (FQN), and
//               from LS2 its result leaves on slow_* (to the FP cluster, like a
//               slow-path result), alternating with the slow path's results.
// Interface   : cluster memory ports, data micro-TLB probe, L1D fast port, forward /
//               launch lanes, slow path (neo_load_pipe), cluster load lane, wakeups,
//               L2L partner base, MDP inputs, nuke.
// Note        : s1_slot is assigned but never read.
// =====================================================================
module neo_load_unit #(
    parameter int CID          = 0,
    parameter int LANE_CREDITS = 8,
    // load buffer entries (every load of the cluster's ports from arrival until it leaves the hit pipeline)
    parameter int RBN          = 16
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

    // loads of this cluster's two memory ports (0, 1): an event without a ready, each takes a load buffer entry now
    input  logic                                         in_valid_i[0:1],
    input  neo_contract_types_pkg::neo_mem_op_t          in_bits_i[0:1],
    // LS0 took the port's load in its arrival cycle (observability)
    output logic                                         in_ready_o[0:1],
    // free load buffer entries after this cycle (registered): the cluster's load grant budget
    output logic [4:0]                                   free_o,
    // L2L: port l's load forms its address from this unit's (0) or the partner's (1) LS2 result register
    input  logic                                         in_l2l_i[0:1],
    input  logic                                         in_l2l_partner_i[0:1],
    input  logic [63:0]                                  partner_base_i,
    input  neo_contract_types_pkg::neo_phys_ref_t        partner_base_tag_i,
    input  logic                                         partner_base_valid_i,
    output logic [63:0]                                  base_o,
    output neo_contract_types_pkg::neo_phys_ref_t        base_tag_o,
    output logic                                         base_valid_o,
    // the address of each port's load as staged (the full L2L sum for an L2L load)
    output logic [63:0]                                  port_va_o[0:1],

    // ========== Micro-TLB Probe ==========
    output logic                                         probe_valid_o,
    output logic [1:0]                                   probe_hart_o,
    output logic [63:0]                                  probe_va_o,
    output logic [2:0]                                   probe_size_o,
    input  logic                                         probe_hit_i,
    input  logic [55:0]                                  probe_pa_i,
    input  logic [7:0]                                   probe_pma_i,

    // ========== L1D Fast Port ==========
    output logic                                         load_valid_o,
    output logic [5:0]                                   load_set_o,
    output logic [1:0]                                   load_chunk_o,
    output logic [7:0]                                   load_hash_o,
    input  logic                                         load_grant_i,
    input  logic                                         load_predicted_i,
    // LS1: a miss on the load's line is in progress; the micro-tag learned a line in the last cycle (a fill was served)
    input  logic                                         load_pending_i,
    input  logic                                         utag_train_i,
    // LS1: the MSHR of that miss (with load_pending_i); the MSHRs released in the last cycle (registered one-hot)
    input  logic [3:0]                                   load_pending_mshr_i,
    input  logic [15:0]                                  mshr_release_i,
    // load-miss allocation request (registered at LS1, held until answered) and the L1D's answer (see neo_l1d)
    output logic                                         lalloc_valid_o,
    output logic [49:0]                                  lalloc_line_o,
    output logic [7:0]                                   lalloc_hash_o,
    output logic [1:0]                                   lalloc_hart_o,
    input  logic                                         lalloc_ack_i,
    input  logic [1:0]                                   lalloc_res_i,
    input  logic [3:0]                                   lalloc_mshr_i,
    output logic [49:0]                                  load_line_o,
    output logic [15:0]                                  load_be_o,
    input  logic                                         load_hit_i,
    // LS1: the line is there but a cache write took its index in the read cycle (the load retries from the buffer)
    input  logic                                         load_retry_i,
    input  logic [127:0]                                 load_data_i,
    // LS1: the hit line was brought in by a prefetch (first fast-port hit)
    input  logic                                         load_pfhit_i,
    // L1D prefetcher training (registered, one cycle after LS1): a load's first pass through LS1 (not a replay, not a
    // load held for a store address, not flushed), whether its line was present and its first hit on a prefetched
    // line, with the PC hash, virtual address, physical page and micro-tag hash
    output logic                                         pft_valid_o,
    output logic                                         pft_present_o,
    output logic                                         pft_pfhit_o,
    output logic [1:0]                                   pft_hart_o,
    output logic [12:0]                                  pft_pch_o,
    output logic [39:0]                                  pft_va_o,
    output logic [43:0]                                  pft_ppn_o,
    output logic [7:0]                                   pft_hash_o,
    output logic [7:0]                                   pft_vhi_o,
    // cross-page prefetch: a line VA to translate in an idle LS0 cycle (xp_take_o: taken in this cycle) and its result,
    // registered: a micro-TLB probe hit on a plain cacheable page (anything else is dropped); never a load, a wakeup, a
    // replay-buffer, load-queue or MDP entry
    input  logic                                         xp_valid_i,
    input  logic [63:0]                                  xp_va_i,
    input  logic [1:0]                                   xp_hart_i,
    output logic                                         xp_take_o,
    output logic                                         xr_valid_o,
    output logic [49:0]                                  xr_line_o,
    output logic [7:0]                                   xr_hash_o,
    output logic [1:0]                                   xr_hart_o,

    output logic                                         translation_valid_o,
    output neo_contract_types_pkg::neo_tlb_req_t         translation_bits_o,
    input  logic                                         translation_ready_i,
    input  logic                                         translated_valid_i,
    input  neo_contract_types_pkg::neo_tlb_rsp_t         translated_bits_i,
    output logic                                         translated_ready_o,
    output logic                                         read_valid_o,
    output neo_contract_types_pkg::neo_data_read_req_t   read_bits_o,
    input  logic                                         read_ready_i,
    input  logic                                         read_response_valid_i,
    input  neo_contract_types_pkg::neo_data_rsp_t        read_response_bits_i,
    output logic                                         read_response_ready_o,

    // ========== Forward / Launch ==========
    output logic                                         forward_valid_o,
    output neo_contract_types_pkg::neo_forward_req_t     forward_bits_o,
    input  logic                                         forward_ready_i,
    input  logic                                         forward_wait_i,
    // the store queue's older store whose matching data is missing (pc[16:1]), for forward-wait training
    input  logic                                         forward_waiter_valid_i,
    input  logic [15:0]                                  forward_waiter_pc_i,
    output logic                                         fwd_train_valid_o,
    output logic [63:0]                                  fwd_train_load_pc_o,
    output logic [63:0]                                  fwd_train_store_pc_o,
    input  logic                                         forwarded_valid_i,
    input  neo_contract_types_pkg::neo_forward_rsp_t     forwarded_bits_i,
    output logic                                         forwarded_ready_o,
    output logic                                         launched_valid_o,
    output neo_contract_types_pkg::neo_mem_op_t          launched_bits_o,
    input  logic                                         launched_ready_i,
    output logic                                         report_valid_o,
    output neo_contract_types_pkg::neo_data_rsp_t        report_bits_o,
    output logic                                         device_candidate_valid_o,
    output neo_contract_types_pkg::neo_mem_op_t          device_candidate_bits_o,
    input  logic                                         device_candidate_ready_i,
    // MDP, per hart and store sequence number: the store's address is missing in the store queue (registered, and after
    // this edge), its data is missing after this edge, the number was published again on this edge, the store's seq[15:0]
    input  logic [63:0]                                  mdp_noa_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [63:0]                                  mdp_noa_next_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [63:0]                                  mdp_nod_next_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [63:0]                                  mdp_pub_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [15:0]                                  mdp_seq_i[0:neo_contract_types_pkg::NEO_HARTS-1][0:63],
    // MDP training: a predicted (or shadow / renamed) load leaves LS2. Kind: 1 forwarded nothing, 2 forwarded, 3 its
    // value matched its renamed source, 4 a shadow load's value differed, 5 a renamed load's value differed
    output logic                                         mdp_train_valid_o,
    output logic [2:0]                                   mdp_train_kind_o,
    output logic [63:0]                                  mdp_train_pc_o,
    // with report_valid_o: a renamed load's value differed from its renamed source (the load queue replays it)
    output logic                                         report_fail_o,

    // ========== Nuke ==========
    // Deadlock breaker: a hart whose loads made no progress here for 64 cycles (escape) while the slow path is full and
    // its youngest live load there is younger than a load of the hart waiting in the replay buffer or the staging FIFO
    // asks the load queue to replay that youngest load (flushing it and everything younger), so the slow path makes room
    // for the older one. Younger loads waiting for store data that an older load produces can otherwise hold every slot.
    output logic                                         nuke_valid_o,
    output neo_contract_types_pkg::neo_redirect_t        nuke_bits_o,

    output logic                                         fast_valid_o,
    output neo_contract_types_pkg::neo_result_t          fast_bits_o,
    input  logic                                         lane_credit_i,
    // store data arrived in the store queue for this hart (wakes replayed loads waiting for it)
    input  logic                                         store_data_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Slow Path Result ==========
    output logic                                         slow_valid_o,
    output neo_contract_types_pkg::neo_result_t          slow_bits_o,
    input  logic                                         slow_ready_i,
    // the load expected in LS0 in the next cycle when it already waits here (a lone ready buffered load that LS0 does not
    // take now): registered like wake_*, for the cluster's fixed-latency wakeup
    output logic                                         prewake_valid_o,
    output neo_contract_types_pkg::neo_phys_ref_t        prewake_bits_o,
    // loads left waiting for LS0 after this cycle (registered: ready in the buffer or left on a port; 2 = two or more, or
    // HM_PRED predicts misses: no load is announced before LS0)
    output logic [1:0]                                   backlog_o,

    // ========== Wakeup / Confirm ==========
    output logic                                         wake_valid_o,
    output neo_contract_types_pkg::neo_phys_ref_t        wake_bits_o,
    output logic                                         confirm_valid_o,
    output neo_contract_types_pkg::neo_phys_ref_t        confirm_bits_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int RB_IDX_W = (RBN > 1)? $clog2(RBN) : 1;
    localparam int NW       = $clog2(RBN + 1);
    localparam int CW       = $clog2(LANE_CREDITS + 1);
    localparam int FQN      = 4;   // FP result FIFO

    // what a load needs in the buffer, others are rebuilt by lb_unpack
    typedef struct packed {
        neo_uop_id_t   id;
        neo_phys_ref_t dst;
        logic [63:0]   pc;
        logic [31:0]   insn;
        logic [2:0]    len;
        logic [2:0]    msize;
        logic          msigned;
        logic [63:0]   va;
        logic          fv;
        logic [63:0]   fcause;
        logic [63:0]   ftval;      // renamed load has no fault, its value is here
        logic [15:0]   htok;
        logic          mdpw;
        logic [5:0]    mdps;
        logic [1:0]    mdpr;
    } lb_t;

    typedef struct packed {
        neo_uop_id_t   id;
        neo_phys_ref_t dst;
        neo_status_t   status;
        logic [63:0]   next_pc;
        logic [63:0]   data;
    } fq_entry_t;

    // ========== Load Buffer ==========
    // a load keeps its entry until it leaves this unit
    logic                 rb_v_q[0:RBN-1];
    logic [RBN-1:0]       rb_v_d;
    lb_t                  rb_q[0:RBN-1];
    neo_mem_op_t          rb_x[0:RBN-1];
    logic [1:0]           rb_h[0:RBN-1];        // hart
    logic [5:0]           rb_ssn[0:RBN-1];      // store it waits for
    logic                 rb_inf_q[0:RBN-1];    // in LS0 / LS1 now
    logic                 rb_fr_q[0:RBN-1];     // new, never in LS1
    logic                 rb_sp_q[0:RBN-1];     // only the slow path can do it
    logic [3:0]           rb_wait_q[0:RBN-1];   // cycles to wait
    logic                 rb_kh_q[0:RBN-1];     // will hit, can wake early
    logic [RBN-1:0]       rb_kh_v;
    logic [NW-1:0]        free_q;
    int                   rb_nfree;
    // ----- wait for a store -----
    logic                 rb_hold_q[0:RBN-1];
    logic                 rb_blk_q[0:RBN-1];
    logic                 rb_ond_q[0:RBN-1];    // 1 waits for data, 0 for address
    logic [5:0]           rb_hc_q[0:RBN-1];
    // ----- wait for a miss -----
    logic                 rb_mw_q[0:RBN-1];
    logic [3:0]           rb_mi_q[0:RBN-1];     // MSHR
    logic [6:0]           rb_mc_q[0:RBN-1];     // timeout
    logic                 rb_ap_q[0:RBN-1];     // asked for an MSHR, no answer yet
    logic                 rb_al_q[0:RBN-1];     // asked before
    logic                 rb_fs_q[0:RBN-1];     // go to the slow path
    logic                 rb_ack[0:RBN-1];
    // ----- age -----
    logic [RBN-1:0]       rb_older_q[0:RBN-1];  // [i][j] : j is older than i
    logic [RBN-1:0]       rb_younger_q[0:RBN-1];
    logic [31:0]          age_seq[0:RBN-1];
    logic                 age_new[0:RBN-1];
    // ========== LS0 ==========
    logic [63:0]          l2l_fast[0:1];        // for lookup
    logic [63:0]          l2l_full[0:1];
    logic                 l2l_carry[0:1];       // goes to another page
    logic                 l2l_on[0:1];
    logic                 l2l_restage;
    int                   al_slot[0:1];
    logic                 arrive[0:1];
    logic [RBN-1:0]       rb_ready;
    logic [RBN-1:0]       rb_select;
    int                   rb_pick;
    logic                 rb_take[0:RBN-1];
    logic [1:0]           hrr_q;
    logic                 in_rr_q;
    neo_mem_op_t          candidate[0:RBN+1];   // buffer, then the 2 ports
    logic [RBN+1:0]       choice;
    logic [RBN+1:0]       plain_;
    logic [RBN+1:0]       hold_;
    int                   pick;                 // 0, 1 port, 3 buffer, -1 none
    neo_mem_op_t          ls0_m;                // with lookup address
    neo_mem_op_t          ls0_op;               // with full address
    logic                 ls0_plain;
    logic                 ls0_fast;
    logic                 ls0_probe;
    logic                 ls0_hold;
    logic                 ls0_slow;
    logic                 ls0_dead_pick;
    logic                 ls0_others;           // someone else wants LS0
    logic                 in_took;
    logic                 ls0_took;
    logic [CW-1:0]        cred_q;
    logic [2:0]           fcred_q;
    logic                 wake_v_q;
    neo_phys_ref_t        wake_q;
    logic [1:0]           backlog_q;
    logic [RBN-1:0]       pw_rc;
    logic                 pw_v_q;
    neo_phys_ref_t        pw_q;
    neo_phys_ref_t        pw_dst;
    // ========== LS1 ==========
    logic                 s1_v_q;
    neo_mem_op_t          s1_q;
    logic [55:0]          s1_pa_q;
    logic                 s1_probe_q;           // no bank read
    logic                 s1_hold_q;            // waits for a store
    logic                 s1_al_q;
    logic                 s1_rp_q;              // not the first time in LS1
    logic [RB_IDX_W-1:0]  s1_slot_q;
    logic                 s1_dead;
    logic                 s1_cand;
    logic                 s1_confirm;
    logic                 s1_divert;
    logic                 s1_quick;
    logic                 s1_dwait;             // store data is not here
    logic                 s1_miss;
    logic                 s1_alloc;
    logic                 s1_abusy;
    logic                 s1_want_rb;
    logic                 s1_rb;                // back to the buffer
    logic                 s1_sp;                // to the slow path
    logic                 alt_q;
    logic [1:0]           sp_starve_q;
    neo_mem_op_t          s1_launch;
    neo_forward_req_t     s1_forward;
    logic                 conf_v_q;
    neo_phys_ref_t        conf_q;
    logic                 la_v_q;               // MSHR request
    logic [49:0]          la_line_q;
    logic [7:0]           la_hash_q;
    logic [1:0]           la_hart_q;
    logic [RB_IDX_W-1:0]  la_slot_q;
    logic                 ft_v_q;               // forward wait training
    logic [63:0]          ft_lpc_q;
    logic [15:0]          ft_spc_q;
    // ========== LS2 ==========
    logic                 s2_v_q;
    neo_mem_op_t          s2_q;
    logic [127:0]         s2_data_q;
    logic [15:0]          s2_align_q;
    logic                 s2_fwd;
    logic [63:0]          s2_merged;
    logic [63:0]          s2_value;
    logic                 s2_shadow;
    logic                 s2_mm;                // renamed source is wrong
    logic                 s2_fail;
    neo_result_t          out_d;
    logic                 out_v_q;
    neo_result_t          out_q;
    // ----- FP results -----
    fq_entry_t            fq_q[0:FQN-1];
    logic [2:0]           fq_n_q;
    logic [1:0]           fq_rd_q;
    logic [1:0]           fq_wr_q;
    logic                 fq_pri_q;
    logic                 fq_push;
    logic                 fq_pop;
    neo_result_t          fq_head;
    // ========== Slow Path ==========
    logic                 sp_v;
    logic                 sp_r;
    neo_mem_op_t          sp_b;
    logic                 sp_tr_v;
    logic                 sp_tr_r;
    neo_tlb_req_t         sp_tr_b;
    logic                 sp_fw_v;
    logic                 sp_fw_r;
    neo_forward_req_t     sp_fw_b;
    logic                 sp_l_v;
    logic                 sp_l_r;
    neo_mem_op_t          sp_l_b;
    logic                 sp_res_v;
    logic                 sp_res_r;
    neo_result_t          sp_res_b;
    logic                 sp_out;
    logic                 sp_init;
    logic [2:0]           sp_free;
    logic [NEO_HARTS-1:0] sp_quiet;
    logic [NEO_HARTS-1:0] sp_ack;
    logic                 sp_young_v[0:NEO_HARTS-1];
    neo_mem_op_t          sp_young[0:NEO_HARTS-1];
    // ========== Control ==========
    logic                 own_init;
    logic [NEO_HARTS-1:0] own_ack;
    logic [NEO_HARTS-1:0] blocked;
    logic [NEO_HARTS-1:0] holds;
    logic [6:0]           starve_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] escape;

    // ========== Functions ==========
    function automatic logic dead(input neo_mem_op_t m);
        return killed_harts(m.op.id.arch, ctrl_flush_i, ctrl_flush_valid_i);
    endfunction

    function automatic logic fp_load(input neo_mem_op_t m);
        return m.op.dst.valid && m.op.dst.file == NEO_REGFILE_FPR;
    endfunction

    function automatic logic gpr_load(input neo_mem_op_t m);
        return m.op.dst.valid && m.op.dst.file == NEO_REGFILE_GPR && !is_zero(m.op.dst);
    endfunction

    function automatic logic [15:0] mask_of(input neo_mem_op_t op, input logic [55:0] pa);
        return 16'((17'd1 << (1 << int'(op.op.mem_size))) - 17'd1) << int'(pa[3:0]);
    endfunction

    function automatic logic [63:0] extend(input neo_mem_op_t op, input logic [63:0] d);
        case (op.op.mem_size)
            0:       return (op.op.mem_signed)? {{56{d[7]}}, d[7:0]} : {56'b0, d[7:0]};
            1:       return (op.op.mem_signed)? {{48{d[15]}}, d[15:0]} : {48'b0, d[15:0]};
            2:       return (op.op.mem_signed)? {{32{d[31]}}, d[31:0]} : {32'b0, d[31:0]};
            default: return d;
        endcase
    endfunction

    // hit pipeline can do this load : no fault, not split, not hypervisor, and GPR is in our cluster
    function automatic logic hit_able(input neo_mem_op_t m);
        return !m.fault.valid && int'(m.va[3:0]) + (1 << int'(m.op.mem_size)) <= 16 && !is_hlsv(m.op.insn) && !is_hlvx(m.op.insn) &&
            ((gpr_load(m) && m.op.dst.index[8:7] == 2'(CID)) || m.op.mdp_mr == 2'd2 || fp_load(m));
    endfunction

    // predicted store has no address or data yet
    function automatic logic mdp_wait_now(input neo_mem_op_t m);
        return m.op.mdp_wait && mdp_noa_next_i[m.op.id.arch.hart][m.op.mdp_ssn];
    endfunction

    // store number can wrap, so check that store is really older
    function automatic logic mdp_older(input neo_mem_op_t m);
        logic [15:0] d;
        d = m.op.id.arch.seq[15:0] - mdp_seq_i[m.op.id.arch.hart][m.op.mdp_ssn];
        return d != 0 && !d[15];
    endfunction

    function automatic lb_t lb_pack(input neo_mem_op_t m, input logic [63:0] va);
        lb_t c;
        c.id      = m.op.id;
        c.dst     = m.op.dst;
        c.pc      = m.op.pc;
        c.insn    = m.op.insn;
        c.len     = m.op.length_bytes;
        c.msize   = m.op.mem_size;
        c.msigned = m.op.mem_signed;
        c.va      = va;
        c.fv      = m.fault.valid;
        c.fcause  = m.fault.cause;
        c.ftval   = (m.op.mdp_mr == 2'd2 && !m.fault.valid)? m.data[63:0] : m.fault.tval;
        c.htok    = m.op.history_token;
        c.mdpw    = m.op.mdp_wait;
        c.mdps    = m.op.mdp_ssn;
        c.mdpr    = m.op.mdp_mr;
        return c;
    endfunction

    function automatic neo_mem_op_t lb_unpack(input lb_t c);
        neo_mem_op_t m;
        m                  = '0;
        m.op.id            = c.id;
        m.op.dst           = c.dst;
        m.op.pc            = c.pc;
        m.op.insn          = c.insn;
        m.op.fu            = NEO_FU_LOAD;
        m.op.length_bytes  = c.len;
        m.op.mem_size      = c.msize;
        m.op.mem_signed    = c.msigned;
        m.op.history_token = c.htok;
        m.op.mdp_wait      = c.mdpw;
        m.op.mdp_ssn       = c.mdps;
        m.op.mdp_mr        = c.mdpr;
        m.va               = c.va;
        m.fault.valid      = c.fv;
        m.fault.cause      = c.fcause;
        if(c.mdpr == 2'd2 && !c.fv) m.data[63:0] = c.ftval;
        else                          m.fault.tval = c.ftval;
        return m;
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o (own_init)
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (own_ack)
    );

    assign init_done_o      = own_init && sp_init;
    assign ctrl_flush_ack_o = own_ack & sp_ack;

    // ========== LS0 : L2L Address ==========
    // base is the result register. Lookup only needs a 6 bit add and maybe the next line, other page -> try again
    assign base_o       = out_q.data[63:0];
    assign base_tag_o   = out_q.dst;
    assign base_valid_o = out_v_q && out_q.status == NEO_STATUS_OK;

    always_comb begin
        logic [63:0] b;
        logic [6:0]  sum;
        for (int l = 0; l < 2; l++) begin
            b            = (in_l2l_partner_i[l])? partner_base_i : out_q.data[63:0];
            sum          = {1'b0, b[5:0]} + {1'b0, in_bits_i[l].op.imm[5:0]};
            l2l_on[l]    = in_valid_i[l] && in_l2l_i[l];
            l2l_fast[l]  = {b[63:12], sum[6] ? b[11:6] + 6'd1 : b[11:6], sum[5:0]};
            l2l_carry[l] = sum[6] && (&b[11:6]);
            l2l_full[l]  = b + in_bits_i[l].op.imm;
            port_va_o[l] = (l2l_on[l])? l2l_full[l] : in_bits_i[l].va;
        end
    end

    // ========== LS0 : Buffer Pick ==========
    always_comb begin
        for (int r = 0; r < RBN; r++) begin
            rb_x[r]    = lb_unpack(rb_q[r]);
            rb_h[r]    = rb_x[r].op.id.arch.hart;
            rb_ssn[r]  = rb_x[r].op.mdp_ssn;
            rb_kh_v[r] = rb_kh_q[r];
        end
    end

    // slow path load only competes if the slow path has room
    always_comb begin
        rb_nfree = 0;
        for (int r = 0; r < RBN; r++) begin
            rb_ready[r] = rb_v_q[r] && !rb_inf_q[r] && rb_wait_q[r] == 0 && !rb_blk_q[r] && !rb_mw_q[r] &&
                (!(rb_sp_q[r] || rb_fs_q[r]) || sp_r);
            if(!rb_v_q[r]) rb_nfree++;
        end
    end

    // harts take turns, and the oldest one in this hart
    always_comb begin
        logic [RBN-1:0]       of_hart[0:NEO_HARTS-1];
        logic [NEO_HARTS-1:0] hrdy;
        logic [1:0]           hsel;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int r = 0; r < RBN; r++) of_hart[h][r] = rb_ready[r] && rb_h[r] == 2'(h);
            hrdy[h] = |of_hart[h];
        end
        hsel = hrr_q;
        for (int k = NEO_HARTS - 1; k >= 0; k--) if(hrdy[(int'(hrr_q)+k)%NEO_HARTS]) hsel = 2'((int'(hrr_q) + k) % NEO_HARTS);
        rb_pick = -1;
        for (int r = 0; r < RBN; r++) begin
            rb_select[r] = of_hart[hsel][r] && !(|(of_hart[hsel] & rb_older_q[r]));
            if(rb_select[r]) rb_pick = r;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) hrr_q <= 0;
        else        hrr_q <= neo_hart_next(hrr_q);
    end

    // ========== LS0 : Pick ==========
    // new load checks its predicted store here. L2L to another page can not look up now
    always_comb begin
        logic wait_store;
        logic ok;
        for (int r = 0; r < RBN; r++) candidate[r] = rb_x[r];
        for (int l = 0; l < 2; l++) begin
            candidate[RBN+l] = in_bits_i[l];
            if(l2l_on[l]) candidate[RBN+l].va = l2l_fast[l];
        end
        for (int c = 0; c < RBN + 2; c++) begin
            wait_store = mdp_wait_now(candidate[c]);
            ok         = hit_able(candidate[c]) && !dead(candidate[c]);
            if(c < RBN) begin
                wait_store = wait_store && rb_fr_q[c % RBN];
                ok         = ok && !rb_fs_q[c % RBN];
            end
            else if(l2l_on[(c + 2 - RBN) % 2] && l2l_carry[(c + 2 - RBN) % 2]) ok = 0;
            plain_[c] = ok && !wait_store;
            hold_[c]  = ok && wait_store;
        end
    end

    // buffer first, then the ports. But an older port load of the same hart goes before it
    always_comb begin
        logic [RBN+1:0] older;
        choice          = '0;
        choice[RBN-1:0] = rb_select;
        if(!(|rb_select)) begin
            choice[RBN]   = in_valid_i[0] && (!in_rr_q || !in_valid_i[1]);
            choice[RBN+1] = in_valid_i[1] && (in_rr_q || !in_valid_i[0]);
        end
        for (int l = 0; l < 2; l++) begin
            for (int c = 0; c < RBN + 2; c++)
                older[c] = in_bits_i[l].op.id.arch.hart == candidate[c].op.id.arch.hart &&
                    seq_younger(candidate[c].op.id.arch.seq, in_bits_i[l].op.id.arch.seq);
            if(in_valid_i[l] && (|(choice & older))) begin
                choice        = '0;
                choice[RBN+l] = 1;
            end
        end
    end

    always_comb begin
        pick = -1;
        if(|choice[RBN-1:0]) pick = 3;
        for (int l = 0; l < 2; l++) if(choice[RBN+l]) pick = l;
        for (int r = 0; r < RBN; r++) rb_take[r] = rb_v_q[r] && pick == 3 && rb_pick == r;
    end

    always_comb begin
        ls0_m = '0;
        for (int c = 0; c < RBN + 2; c++) ls0_m |= candidate[c] & {$bits(neo_mem_op_t){choice[c]}};
        ls0_op = ls0_m;
        for (int l = 0; l < 2; l++) if(l2l_on[l] && choice[RBN+l]) ls0_op.va = l2l_full[l];
    end

    // ----- lookup -----
    // cross page prefetch can use the probe when no load wants it
    always_comb begin
        ls0_plain     = |(choice & plain_);
        xp_take_o     = xp_valid_i && sp_init && !(|rb_ready) && !in_valid_i[0] && !in_valid_i[1];
        probe_valid_o = ls0_plain || xp_take_o;
        probe_hart_o  = ls0_m.op.id.arch.hart | (xp_take_o ? xp_hart_i : 2'b0);
        probe_va_o    = ls0_m.va | (xp_take_o ? {xp_va_i[63:6], 6'b0} : 64'b0);
        probe_size_o  = ls0_m.op.mem_size | (xp_take_o ? 3'd3 : 3'd0);
        load_valid_o  = ls0_plain && probe_hit_i && probe_pma_i == 0;
        load_set_o    = ls0_m.va[11:6];
        load_chunk_o  = ls0_m.va[5:4];
        load_hash_o   = utag_hash(ls0_m.va);
    end

    // fast  : read the bank, will hit
    // probe : micro tag miss, go to LS1 only to see the line
    // hold  : wait for a store, LS1 sends it back to the buffer
    // slow  : hit pipeline can not do it
    always_comb begin
        ls0_fast      = load_valid_o && load_grant_i && sp_init && (fp_load(ls0_op) ? fcred_q != 0 : cred_q != 0);
        ls0_probe     = load_valid_o && !load_predicted_i && sp_init;
        ls0_hold      = (|(choice & hold_)) && sp_init;
        l2l_restage   = (pick == 0 && l2l_on[0] && l2l_carry[0]) || (pick == 1 && l2l_on[1] && l2l_carry[1]);
        ls0_slow      = pick >= 0 && !load_valid_o && !ls0_hold && sp_r && !s1_sp && !l2l_restage;
        ls0_dead_pick = dead(ls0_m) && !ls0_plain;
        in_took       = ls0_fast || ls0_probe || ls0_hold || ls0_slow;
        ls0_took      = in_took || ls0_dead_pick;
        ls0_others    = (|(rb_ready & ~(pick == 3 ? rb_select : '0))) || (in_valid_i[0] && pick != 0) || (in_valid_i[1] && pick != 1);
    end

    // port load always gets an entry, only if it does not go to the slow path now
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            in_ready_o[l] = pick == l && ls0_took;
            arrive[l]     = in_valid_i[l] && !(pick == l && (ls0_slow || ls0_dead_pick));
        end
        // port 0 lowest free one, port 1 highest
        al_slot[0] = 0;
        al_slot[1] = 0;
        for (int r = RBN - 1; r >= 0; r--) if(!rb_v_q[r]) al_slot[0] = r;
        for (int r = 0; r < RBN; r++) if(!rb_v_q[r]) al_slot[1] = r;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                               in_rr_q <= 0;
        else if(pick >= 0 && pick < 2 && in_ready_o[pick[1:0]]) in_rr_q <= !1'(pick);
    end

    // ----- credits -----
    // come back if LS1 does not confirm
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) cred_q <= CW'(LANE_CREDITS);
        else
            cred_q <= cred_q - CW'(ls0_fast && !fp_load(ls0_op)) + CW'(s1_v_q && !s1_probe_q && !s1_confirm && !fp_load(s1_q)) +
                CW'(lane_credit_i);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) fcred_q <= 3'(FQN);
        else
            fcred_q <= fcred_q - 3'(ls0_fast && fp_load(ls0_op)) + 3'(fq_pop) + 3'(s1_v_q && !s1_probe_q && !s1_confirm && fp_load(s1_q));
    end

    // ----- early wakeup -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) wake_v_q <= 0;
        else        wake_v_q <= ls0_fast && gpr_load(ls0_op) && !(pick == 3 && (|(rb_select & ~rb_kh_v)));
    end

    always_ff @(posedge clk_i) begin
        wake_q <= ls0_op.op.dst;
    end

    assign wake_valid_o = wake_v_q;
    assign wake_bits_o  = wake_q;

    // ----- prewake -----
    // only one is ready and it will hit -> tell the cluster one cycle earlier
    always_comb begin
        pw_dst = '0;
        for (int r = 0; r < RBN; r++) begin
            pw_rc[r] = rb_ready[r] && !(pick == 3 && rb_pick == r) && !rb_fs_q[r] && !rb_sp_q[r] && rb_kh_q[r];
            if(pw_rc[r]) pw_dst |= rb_x[r].op.dst;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) pw_v_q <= 0;
        else        pw_v_q <= (|pw_rc) && !(|(pw_rc & (pw_rc - 1'b1)));
    end

    always_ff @(posedge clk_i) begin
        pw_q <= pw_dst;
    end

    assign prewake_valid_o = pw_v_q;
    assign prewake_bits_o  = pw_q;

    // ----- backlog -----
    // loads that still want LS0. Count both cases first, LS0 result is late
    always_ff @(posedge clk_i or negedge rst_ni) begin
        logic [2:0] n_took;
        logic [2:0] n_kept;
        if(!rst_ni) backlog_q <= 0;
        else begin
            n_kept    = 3'(in_valid_i[0]) + 3'(in_valid_i[1]) + 3'(|rb_ready);
            n_took    = 3'(in_valid_i[0] && pick != 0) + 3'(in_valid_i[1] && pick != 1) +
                3'((|(rb_ready & ~rb_select)) || (pick != 3 && (|rb_ready)));
            backlog_q <= (ls0_took)? (n_took >= 3'd2 ? 2'd2 : n_took[1:0]) : (n_kept >= 3'd2 ? 2'd2 : n_kept[1:0]);
        end
    end

    assign backlog_o = backlog_q;

    // ========== Load Buffer : Entry ==========
    // order in one cycle : timers -> LS0 -> LS1 -> new load
    always_comb begin
        for (int r = 0; r < RBN; r++) rb_v_d[r] = rb_v_q[r] && !dead(rb_x[r]) && !(rb_take[r] && (ls0_slow || ls0_dead_pick));
        if(s1_confirm || s1_sp) rb_v_d[s1_slot_q] = 0;
        for (int l = 0; l < 2; l++) if(arrive[l]) rb_v_d[al_slot[l]] = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            free_q <= NW'(RBN);
            for (int r = 0; r < RBN; r++) rb_v_q[r] <= 0;
        end
        else begin
            free_q <= NW'(RBN - $countones(rb_v_d));
            for (int r = 0; r < RBN; r++) rb_v_q[r] <= rb_v_d[r];
        end
    end

    assign free_o = 5'(free_q);

    always_ff @(posedge clk_i) begin
        for (int l = 0; l < 2; l++) if(arrive[l]) rb_q[al_slot[l]] <= lb_pack(in_bits_i[l], port_va_o[l]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_inf_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) if(rb_take[r] && in_took && !ls0_slow && !ls0_dead_pick) rb_inf_q[r] <= 1;
            if(s1_rb) rb_inf_q[s1_slot_q] <= 0;
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_inf_q[al_slot[l]] <= pick == l && in_took;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_fr_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) if(rb_take[r] && in_took && !ls0_slow && !ls0_dead_pick) rb_fr_q[r] <= 0;
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_fr_q[al_slot[l]] <= !(pick == l && in_took);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_sp_q[r] <= 0;
        else
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_sp_q[al_slot[l]] <= !hit_able(in_bits_i[l]);
    end

    // LS0 could not take it : let others go first for one cycle.
    // Store data is not here : sleep until some store data comes (or timeout)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_wait_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) begin
                if(rb_take[r] && !ls0_took)                                                               rb_wait_q[r] <= 4'(ls0_others);
                else if(rb_v_q[r] && rb_wait_q[r] != 0 && (store_data_i[rb_h[r]] || utag_train_i)) rb_wait_q[r] <= 4'd0;
                else if(rb_v_q[r] && rb_wait_q[r] != 0)                                                rb_wait_q[r] <= rb_wait_q[r] - 1'b1;
            end
            if(s1_rb && !s1_hold_q && !s1_dwait && s1_cand && forward_wait_i && !store_data_i[s1_q.op.id.arch.hart])
                rb_wait_q[s1_slot_q] <= 4'd15;
            else if(s1_rb) rb_wait_q[s1_slot_q] <= (s1_abusy)? 4'd2 : 4'd0;
            for (int l = 0; l < 2; l++)
                if(arrive[l]) rb_wait_q[al_slot[l]] <= 4'(pick == l && !in_took && ls0_others && !l2l_restage);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_kh_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) if(rb_mw_q[r] && !rb_ap_q[r] && mshr_release_i[rb_mi_q[r]]) rb_kh_q[r] <= 1;
            if(s1_rb) rb_kh_q[s1_slot_q] <= s1_quick || s1_hold_q || s1_dwait;
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_kh_q[al_slot[l]] <= 1;
        end
    end

    // ----- age -----
    // computed when a load arrives, so LS0 does not compare seq
    always_comb begin
        for (int r = 0; r < RBN; r++) begin
            age_seq[r] = rb_x[r].op.id.arch.seq;
            age_new[r] = 0;
            for (int l = 0; l < 2; l++)
                if(arrive[l] && al_slot[l] == r) begin
                    age_seq[r] = in_bits_i[l].op.id.arch.seq;
                    age_new[r] = 1;
                end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < RBN; i++) begin
                rb_older_q[i]   <= '0;
                rb_younger_q[i] <= '0;
            end
        else
            for (int i = 0; i < RBN; i++)
                for (int j = 0; j < RBN; j++)
                    if(age_new[i] || age_new[j]) begin
                        rb_older_q[i][j]   <= i != j && (seq_younger(age_seq[i], age_seq[j]) || (age_seq[i] == age_seq[j] && j < i));
                        rb_younger_q[i][j] <= i != j && (seq_younger(age_seq[j], age_seq[i]) || (age_seq[i] == age_seq[j] && j < i));
                    end
    end

    // ========== Load Buffer : Wait Store ==========
    // ends when the store has it, or the store number is used again, or 63 cycles
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_blk_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++)
                rb_blk_q[r] <= rb_blk_q[r] && (rb_ond_q[r] ? mdp_nod_next_i[rb_h[r]][rb_ssn[r]] : mdp_noa_next_i[rb_h[r]][rb_ssn[r]]) &&
                    !mdp_pub_i[rb_h[r]][rb_ssn[r]] && rb_hc_q[r] != 6'd63;
            if(s1_rb)
                rb_blk_q[s1_slot_q] <= s1_dwait || (s1_hold_q && mdp_older(s1_q) &&
                    mdp_noa_next_i[s1_q.op.id.arch.hart][s1_q.op.mdp_ssn] && !mdp_pub_i[s1_q.op.id.arch.hart][s1_q.op.mdp_ssn]);
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_blk_q[al_slot[l]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_hc_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) rb_hc_q[r] <= (rb_blk_q[r])? rb_hc_q[r] + 6'd1 : 6'd0;
            if(s1_rb) rb_hc_q[s1_slot_q] <= 0;
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_hc_q[al_slot[l]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) begin
                rb_hold_q[r] <= 0;
                rb_ond_q[r]  <= 0;
            end
        else begin
            if(s1_rb) begin
                rb_hold_q[s1_slot_q] <= s1_hold_q;
                rb_ond_q[s1_slot_q]  <= s1_dwait;
            end
            for (int l = 0; l < 2; l++)
                if(arrive[l]) begin
                    rb_hold_q[al_slot[l]] <= 0;
                    rb_ond_q[al_slot[l]]  <= 0;
                end
        end
    end

    // ========== Load Buffer : Wait Miss ==========
    // sleep until the MSHR is released. L1D answer : 0 try again, 1 wait for this MSHR, 2 line is here
    always_comb begin
        for (int r = 0; r < RBN; r++) rb_ack[r] = lalloc_ack_i && la_slot_q == RB_IDX_W'(r) && rb_v_q[r] && rb_ap_q[r];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_mw_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) begin
                if(rb_mw_q[r] && ((!rb_ap_q[r] && mshr_release_i[rb_mi_q[r]]) || rb_mc_q[r] == '1)) rb_mw_q[r] <= 0;
                if(rb_ack[r] && (lalloc_res_i != 2'd1 || mshr_release_i[lalloc_mshr_i]))                  rb_mw_q[r] <= 0;
            end
            if(s1_rb) rb_mw_q[s1_slot_q] <= s1_alloc || (!s1_hold_q && !s1_dwait && !load_hit_i && !load_retry_i && load_pending_i);
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_mw_q[al_slot[l]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_mc_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) if(rb_mw_q[r]) rb_mc_q[r] <= rb_mc_q[r] + 7'd1;
            if(s1_rb) rb_mc_q[s1_slot_q] <= 0;
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_mc_q[al_slot[l]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_mi_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) if(rb_ack[r]) rb_mi_q[r] <= lalloc_mshr_i;
            if(s1_rb) rb_mi_q[s1_slot_q] <= load_pending_mshr_i;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_ap_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) if(rb_ack[r]) rb_ap_q[r] <= 0;
            if(s1_rb) rb_ap_q[s1_slot_q] <= s1_alloc;
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_ap_q[al_slot[l]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_al_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) if(rb_ack[r] && lalloc_res_i == 2'd0) rb_al_q[r] <= 0;
            if(s1_rb) rb_al_q[s1_slot_q] <= s1_al_q || s1_alloc;
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_al_q[al_slot[l]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < RBN; r++) rb_fs_q[r] <= 0;
        else begin
            for (int r = 0; r < RBN; r++) if(rb_ack[r] && lalloc_res_i == 2'd2) rb_fs_q[r] <= 1;
            if(s1_rb) rb_fs_q[s1_slot_q] <= 0;
            for (int l = 0; l < 2; l++) if(arrive[l]) rb_fs_q[al_slot[l]] <= 0;
        end
    end

    // ========== LS1 : Register ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            s1_v_q     <= 0;
            s1_probe_q <= 0;
            s1_hold_q  <= 0;
            s1_al_q    <= 0;
            s1_rp_q    <= 0;
            s1_slot_q  <= 0;
        end
        else begin
            s1_v_q     <= ls0_fast || ls0_probe || ls0_hold;
            s1_probe_q <= ls0_probe || ls0_hold;
            s1_hold_q  <= ls0_hold;
            s1_al_q    <= pick == 3 && rb_pick >= 0 && rb_al_q[rb_pick[RB_IDX_W-1:0]];
            s1_rp_q    <= pick == 3 && !rb_fr_q[rb_pick[RB_IDX_W-1:0]];
            s1_slot_q  <= (pick == 3)? RB_IDX_W'(rb_pick) : RB_IDX_W'(al_slot[pick == 1]);
        end
    end

    always_ff @(posedge clk_i) begin
        if(ls0_fast || ls0_probe || ls0_hold) begin
            s1_q    <= ls0_op;
            s1_pa_q <= probe_pa_i;
        end
    end

    // ========== LS1 : Hit or Not ==========
    // Forward port and launch lane are shared with the slow path : older one first, other hart takes turns.
    // Slow path always wins after 3 cycles
    function automatic logic s1_wins(input neo_arch_id_t other);
        return sp_starve_q != 3 && (other.hart == s1_q.op.id.arch.hart ? seq_younger(other.seq, s1_q.op.id.arch.seq) : alt_q);
    endfunction

    always_comb begin
        s1_dead    = s1_v_q && dead(s1_q);
        s1_cand    = s1_v_q && !s1_hold_q && load_hit_i && !s1_dead && (!sp_fw_v || s1_wins(sp_fw_b.id.arch)) &&
            (!sp_l_v || s1_wins(sp_l_b.op.id.arch));
        s1_confirm = s1_cand && forward_ready_i && !forward_wait_i && launched_ready_i;
        s1_divert  = s1_v_q && !s1_confirm && !s1_dead;
        s1_quick   = s1_divert && (load_hit_i || load_retry_i); // line is here, try again soon
    end

    always_comb begin
        s1_dwait = s1_quick && !s1_hold_q && s1_cand && forward_wait_i && s1_q.op.mdp_wait && mdp_older(s1_q) &&
            mdp_nod_next_i[s1_q.op.id.arch.hart][s1_q.op.mdp_ssn] && !mdp_pub_i[s1_q.op.id.arch.hart][s1_q.op.mdp_ssn];
        // no MSHR for this line -> ask for one, only one request each time
        s1_miss    = s1_divert && !s1_hold_q && !load_hit_i && !load_retry_i && !load_pending_i && !s1_al_q;
        s1_alloc   = s1_miss && (!la_v_q || lalloc_ack_i);
        s1_abusy   = s1_miss && la_v_q && !lalloc_ack_i;
        s1_want_rb = s1_quick || (!load_hit_i && load_pending_i) || !sp_r || s1_hold_q || s1_alloc || s1_abusy;
        s1_rb      = s1_divert && s1_want_rb;
        s1_sp      = s1_divert && !s1_want_rb;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) alt_q <= 0;
        else        alt_q <= !alt_q;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                                              sp_starve_q <= 0;
        else if(!((sp_fw_v && !sp_fw_r) || (sp_l_v && !sp_l_r))) sp_starve_q <= 0;
        else if(sp_starve_q != 3)                                                sp_starve_q <= sp_starve_q + 1'b1;
    end

    // ----- forward / launch -----
    always_comb begin
        s1_forward             = '0;
        s1_forward.id          = s1_q.op.id;
        s1_forward.pa          = {s1_pa_q[55:4], 4'b0};
        s1_forward.byte_enable = mask_of(s1_q, s1_pa_q);
        s1_launch              = s1_q;
        s1_launch.pa           = s1_pa_q;
        s1_launch.byte_enable  = mask_of(s1_q, s1_pa_q);
        s1_launch.attributes   = 0;
        load_line_o            = s1_pa_q[55:6];
        load_be_o              = mask_of(s1_q, s1_pa_q);
    end

    always_comb begin
        forward_valid_o  = (s1_cand)? s1_confirm : sp_fw_v;
        forward_bits_o   = (s1_cand)? s1_forward : sp_fw_b;
        launched_valid_o = (s1_cand)? s1_confirm : sp_l_v;
        launched_bits_o  = (s1_cand)? s1_launch : sp_l_b;
        sp_fw_r          = !s1_cand && forward_ready_i;
        sp_l_r           = !s1_cand && launched_ready_i;
    end

    // ----- confirm the wakeup -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) conf_v_q <= 0;
        else        conf_v_q <= s1_confirm && gpr_load(s1_q);
    end

    always_ff @(posedge clk_i) begin
        conf_q <= s1_q.op.dst;
    end

    assign confirm_valid_o = conf_v_q;
    assign confirm_bits_o  = conf_q;

    // ----- MSHR request -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                   la_v_q <= 0;
        else if(s1_alloc && s1_rb) la_v_q <= 1;
        else if(lalloc_ack_i)       la_v_q <= 0;
    end

    always_ff @(posedge clk_i) begin
        if(s1_alloc && s1_rb) begin
            la_line_q <= s1_pa_q[55:6];
            la_hash_q <= utag_hash(s1_q.va);
            la_hart_q <= s1_q.op.id.arch.hart;
            la_slot_q <= s1_slot_q;
        end
    end

    assign lalloc_valid_o = la_v_q;
    assign lalloc_line_o  = la_line_q;
    assign lalloc_hash_o  = la_hash_q;
    assign lalloc_hart_o  = la_hart_q;

    // ----- forward wait training -----
    // no prediction, but store data was not here
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ft_v_q <= 0;
        else
            ft_v_q <= s1_cand && !s1_hold_q && forward_wait_i && forward_waiter_valid_i && !s1_q.op.mdp_wait && s1_q.op.mdp_mr == 0;
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            ft_lpc_q <= s1_q.op.pc;
            ft_spc_q <= forward_waiter_pc_i;
        end
    end

    assign fwd_train_valid_o    = ft_v_q;
    assign fwd_train_load_pc_o  = ft_lpc_q;
    assign fwd_train_store_pc_o = {47'b0, ft_spc_q, 1'b0};

    // ----- prefetch training -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) pft_valid_o <= 0;
        else        pft_valid_o <= s1_v_q && !s1_hold_q && !s1_rp_q && !s1_dead;
    end

    always_ff @(posedge clk_i) begin
        pft_present_o <= load_hit_i || load_retry_i;
        pft_pfhit_o   <= load_pfhit_i;
        pft_hart_o    <= s1_q.op.id.arch.hart;
        pft_pch_o     <= s1_q.op.pc[13:1] ^ s1_q.op.pc[26:14];
        pft_va_o      <= s1_q.va[39:0];
        pft_vhi_o     <= s1_q.va[47:40];
        pft_ppn_o     <= s1_pa_q[55:12];
        pft_hash_o    <= utag_hash(s1_q.va);
    end

    // cross page prefetch : only a hit on a normal page goes on
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) xr_valid_o <= 0;
        else        xr_valid_o <= xp_take_o && probe_hit_i && probe_pma_i == 0;
    end

    always_ff @(posedge clk_i) begin
        xr_line_o <= probe_pa_i[55:6];
        xr_hash_o <= utag_hash(xp_va_i);
        xr_hart_o <= xp_hart_i;
    end

    // ========== LS2 : Data ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) s2_v_q <= 0;
        else        s2_v_q <= s1_confirm;
    end

    always_ff @(posedge clk_i) begin
        if(s1_confirm) begin
            s2_q       <= launched_bits_o;
            s2_data_q  <= load_data_i;
            s2_align_q <= 16'b1 << launched_bits_o.pa[3:0];
        end
    end

    // shift both sources first, forward or cache is the last mux
    always_comb begin
        logic [7:0] cache_byte;
        logic [7:0] forward_byte;
        logic       forward_valid;
        s2_fwd = forwarded_valid_i && forwarded_bits_i.id == s2_q.op.id;
        for (int b = 0; b < 8; b++) begin
            cache_byte    = '0;
            forward_byte  = '0;
            forward_valid = 0;
            for (int o = 0; o < 16; o++)
                if(b + o < 16) begin
                    cache_byte    |= s2_data_q[(b+o)*8+:8] & {8{s2_align_q[o]}};
                    forward_byte  |= forwarded_bits_i.data[(b+o)*8+:8] & {8{s2_align_q[o]}};
                    forward_valid |= forwarded_bits_i.byte_valid[b+o] && s2_align_q[o];
                end
            s2_merged[b*8+:8] = (s2_fwd && forward_valid)? forward_byte : cache_byte;
        end
        s2_value = extend(s2_q, s2_merged);
    end

    // Memory renaming check.
    // mr = 2 : the value was used already, compare it. Wrong -> load queue replays
    // mr = 1 : only look if the store was the predicted one
    always_comb begin
        s2_shadow = s2_q.op.mdp_mr == 2'd1 && s2_fwd && forwarded_bits_i.supplier_valid;
        if(s2_q.op.mdp_mr == 2'd2) s2_mm = !dead(s2_q) && s2_value != s2_q.data[63:0];
        else                         s2_mm = s2_shadow && forwarded_bits_i.supplier_seq != mdp_seq_i[s2_q.op.id.arch.hart][s2_q.op.mdp_ssn];
        s2_fail   = s2_q.op.mdp_mr == 2'd2 && s2_mm;
    end

    always_comb begin
        out_d                        = '0;
        out_d.id                     = s2_q.op.id;
        out_d.id.part                = 0;
        out_d.dst                    = s2_q.op.dst;
        out_d.last_part              = 1;
        out_d.architectural_terminal = 1;
        out_d.next_pc_valid          = 1;
        out_d.next_pc                = s2_q.op.pc + 64'(s2_q.op.length_bytes);
        out_d.data[63:0]             = s2_value;
        if(s2_fail)          out_d.status = NEO_STATUS_RETRY;
        else if(dead(s2_q)) out_d.status = NEO_STATUS_CANCELED;
        else                  out_d.status = NEO_STATUS_OK;
        if(out_d.status == NEO_STATUS_OK && s2_q.op.dst.valid) out_d.byte_enable = 32'hff;
    end

    // ----- train -----
    // 1 cache, 2 forwarded, 3 renaming right, 4 / 5 wrong
    always_comb begin
        mdp_train_valid_o = s2_v_q && (s2_q.op.mdp_wait || s2_q.op.mdp_mr != 0) && !dead(s2_q);
        mdp_train_pc_o    = s2_q.op.pc;
        if(s2_q.op.mdp_mr == 2'd2)                              mdp_train_kind_o = (s2_mm)? 3'd5 : 3'd3;
        else if(s2_shadow)                                       mdp_train_kind_o = (s2_mm)? 3'd4 : 3'd3;
        else if(s2_fwd && (|forwarded_bits_i.byte_valid)) mdp_train_kind_o = 3'd2;
        else                                                      mdp_train_kind_o = 3'd1;
    end

    // ========== Result : GPR ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) out_v_q <= 0;
        else        out_v_q <= s2_v_q && !fp_load(s2_q);
    end

    always_ff @(posedge clk_i) begin
        if(s2_v_q) out_q <= out_d;
    end

    assign fast_valid_o = out_v_q;
    assign fast_bits_o  = (out_v_q)? out_q : '0;

    // ========== Result : FP FIFO ==========
    assign fq_push = s2_v_q && fp_load(s2_q);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            fq_n_q  <= 0;
            fq_wr_q <= 0;
            fq_rd_q <= 0;
        end
        else begin
            fq_n_q <= fq_n_q + 3'(fq_push) - 3'(fq_pop);
            if(fq_push) fq_wr_q <= fq_wr_q + 2'd1;
            if(fq_pop)  fq_rd_q <= fq_rd_q + 2'd1;
        end
    end

    always_ff @(posedge clk_i) begin
        if(fq_push)
            fq_q[fq_wr_q] <= '{id: out_d.id, dst: out_d.dst, status: out_d.status, next_pc: out_d.next_pc, data: out_d.data[63:0]};
    end

    always_comb begin
        fq_head                        = '0;
        fq_head.id                     = fq_q[fq_rd_q].id;
        fq_head.dst                    = fq_q[fq_rd_q].dst;
        fq_head.status                 = fq_q[fq_rd_q].status;
        fq_head.last_part              = 1;
        fq_head.architectural_terminal = 1;
        fq_head.next_pc_valid          = 1;
        fq_head.next_pc                = fq_q[fq_rd_q].next_pc;
        fq_head.data[63:0]             = fq_q[fq_rd_q].data;
        if(fq_head.status == NEO_STATUS_OK && fq_head.dst.valid) fq_head.byte_enable = 32'hff;
        if(killed_harts(fq_head.id.arch, ctrl_flush_i, ctrl_flush_valid_i)) fq_head.status = NEO_STATUS_CANCELED;
    end

    // ========== Result : slow_* ==========
    // FP FIFO and slow path take turns. Slow path waits for LS2, they share the report lane
    always_comb begin
        sp_out       = sp_res_v && !s2_v_q && (fq_n_q == 0 || fq_pri_q);
        sp_res_r     = slow_ready_i && !s2_v_q && (fq_n_q == 0 || fq_pri_q);
        fq_pop       = fq_n_q != 0 && !sp_out && slow_ready_i;
        slow_valid_o = sp_out || fq_n_q != 0;
        if(sp_out)            slow_bits_o = sp_res_b;
        else if(fq_n_q != 0) slow_bits_o = fq_head;
        else                  slow_bits_o = '0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                                       fq_pri_q <= 0;
        else if(sp_res_v && !s2_v_q && fq_n_q != 0 && slow_ready_i) fq_pri_q <= !fq_pri_q;
    end

    // ----- report to load queue -----
    // RETRY = renamed value is wrong, tell it with fail
    always_comb begin
        report_bits_o        = '0;
        report_bits_o.id     = s2_q.op.id;
        report_bits_o.status = (s2_fail)? NEO_STATUS_OK : out_d.status;
        report_valid_o       = s2_v_q;
        report_fail_o        = s2_v_q && s2_fail;
        if(!s2_v_q && sp_res_v && sp_res_r) begin
            report_valid_o       = 1;
            report_bits_o.id     = sp_res_b.id;
            report_bits_o.status = (sp_res_b.status == NEO_STATUS_RETRY)? NEO_STATUS_OK : sp_res_b.status;
            report_fail_o        = sp_res_b.status == NEO_STATUS_RETRY;
        end
    end

    // ========== Slow Path ==========
    always_comb begin
        sp_v             = s1_sp || ls0_slow;
        sp_b             = (s1_sp)? s1_q : ls0_op;
        sp_b.op.mdp_wait = sp_b.op.mdp_wait && mdp_older(sp_b);
    end

    always_comb begin
        translation_valid_o           = sp_tr_v;
        translation_bits_o            = sp_tr_b;
        translation_bits_o.tag[13:12] = sp_tr_b.hart;
        sp_tr_r                       = translation_ready_i;
    end

    assign forwarded_ready_o = 1;

    neo_load_pipe u_slow (
        .young_valid_o             (sp_young_v),
        .young_op_o                (sp_young),
        .mdp_noa_i,
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o          (sp_quiet),
        .init_done_o               (sp_init),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o          (sp_ack),
        .memory_valid_i            (sp_v),
        .memory_bits_i             (sp_b),
        .memory_ready_o            (sp_r),
        .translation_valid_o       (sp_tr_v),
        .translation_bits_o        (sp_tr_b),
        .translation_ready_i       (sp_tr_r),
        .translated_valid_i,
        .translated_bits_i,
        .translated_ready_o,
        .read_valid_o,
        .read_bits_o,
        .read_ready_i,
        .read_response_valid_i,
        .read_response_bits_i,
        .read_response_ready_o,
        .forward_valid_o           (sp_fw_v),
        .forward_bits_o            (sp_fw_b),
        .forward_ready_i           (sp_fw_r),
        .forwarded_valid_i,
        .forwarded_bits_i,
        .forwarded_ready_o         (),
        .result_valid_o            (sp_res_v),
        .result_bits_o             (sp_res_b),
        .result_ready_i            (sp_res_r),
        .device_candidate_valid_o,
        .device_candidate_bits_o,
        .device_candidate_ready_i,
        .launched_valid_o          (sp_l_v),
        .launched_bits_o           (sp_l_b),
        .launched_ready_i          (sp_l_r),
        .free_o                    (sp_free)
    );

    // ========== Starvation ==========
    // hart has loads here but none is done in 64 cycles
    always_comb begin
        holds = '0;
        for (int r = 0; r < RBN; r++) if(rb_v_q[r]) holds[rb_h[r]] = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) starve_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(!holds[h] || (fast_valid_o && fast_bits_o.id.arch.hart == 2'(h)) ||
                   (slow_valid_o && slow_ready_i && slow_bits_o.id.arch.hart == 2'(h))) starve_q[h] <= '0;
                else if(!starve_q[h][6])                                                   starve_q[h] <= starve_q[h] + 7'd1;
            end
    end

    // The older load may be still in the issue queue and can not enter a full buffer
    // -> flush the youngest one here. Same for a full slow path
    always_comb begin
        logic           older;
        logic           miss;
        logic [RBN-1:0] cand;
        logic [RBN-1:0] youngest;
        neo_mem_op_t    victim;
        neo_mem_op_t    y;
        nuke_valid_o = 0;
        victim       = '0;
        for (int h = NEO_HARTS - 1; h >= 0; h--) begin
            escape[h] = starve_q[h][6];
            older     = 0;
            miss      = 0;
            for (int r = 0; r < RBN; r++) begin
                if(rb_v_q[r] && rb_h[r] == 2'(h) && !dead(rb_x[r]) && seq_younger(sp_young[h].op.id.arch.seq, rb_x[r].op.id.arch.seq)) older = 1;
                if(rb_v_q[r] && rb_h[r] == 2'(h) && (rb_mw_q[r] || rb_ap_q[r])) miss = 1;
                cand[r] = rb_v_q[r] && !rb_inf_q[r] && rb_h[r] == 2'(h) && !dead(rb_x[r]);
            end
            y = '0;
            for (int r = 0; r < RBN; r++) begin
                youngest[r] = cand[r] && !(|(cand & rb_younger_q[r]));
                y          |= rb_x[r] & {$bits(neo_mem_op_t){youngest[r]}};
            end
            if(escape[h] && rb_nfree == 0 && !miss && (|youngest)) begin
                nuke_valid_o = 1;
                victim       = y;
            end
            if(escape[h] && sp_free == 0 && sp_young_v[h] && older) begin
                nuke_valid_o = 1;
                victim       = sp_young[h];
            end
        end
        nuke_bits_o = '0;
        if(nuke_valid_o) begin
            nuke_bits_o.id                      = victim.op.id.arch;
            nuke_bits_o.target                  = victim.op.pc;
            nuke_bits_o.kill_equal              = 1;
            nuke_bits_o.reason                  = NEO_FLUSH_REASON_MEM_REPLAY;
            nuke_bits_o.predictor.history_token = victim.op.history_token;
            nuke_bits_o.predictor.pc            = victim.op.pc;
        end
    end

    // ========== Quiesce ==========
    always_comb begin
        fq_entry_t e;
        blocked          = '0;
        ctrl_quiescent_o = ctrl_quiesce_req_i & sp_quiet;
        if(s1_v_q) ctrl_quiescent_o[s1_q.op.id.arch.hart] = 0;
        if(s2_v_q) ctrl_quiescent_o[s2_q.op.id.arch.hart] = 0;
        if(out_v_q) ctrl_quiescent_o[out_q.id.arch.hart] = 0;
        if(s1_v_q && dead(s1_q)) blocked[s1_q.op.id.arch.hart] = 1;
        if(s2_v_q && dead(s2_q)) blocked[s2_q.op.id.arch.hart] = 1;
        for (int k = 0; k < FQN; k++) begin
            e = fq_q[2'(fq_rd_q+2'(k))];
            if(k < int'(fq_n_q)) begin
                ctrl_quiescent_o[e.id.arch.hart] = 0;
                if(killed_harts(e.id.arch, ctrl_flush_i, ctrl_flush_valid_i)) blocked[e.id.arch.hart] = 1;
            end
        end
        for (int r = 0; r < RBN; r++)
            if(rb_v_q[r]) begin
                ctrl_quiescent_o[rb_h[r]] = 0;
                if(dead(rb_x[r])) blocked[rb_h[r]] = 1;
            end
        for (int l = 0; l < 2; l++) if(in_valid_i[l]) ctrl_quiescent_o[in_bits_i[l].op.id.arch.hart] = 0;
    end

    initial assert (RBN >= 4 && RBN <= 31);
`ifndef SYNTHESIS
    always_ff @(posedge clk_i)
        if(rst_ni && xp_take_o && pick >= 0) $error("neo_load_unit: cross-page prefetch took an LS0 cycle a load wanted");

    always_ff @(posedge clk_i)
        if(rst_ni && ($isunknown(escape) || $isunknown(nuke_valid_o) || $isunknown(free_o)))
            $error("neo_load_unit: escape/nuke/free unknown");
`endif
`ifndef SYNTHESIS
    // L2L: the base register holds the base's result when an L2L load is on a port (the cluster saw the LS1 confirm)
    for (genvar l = 0; l < 2; l++) begin : g_l2l_check
        assert property (@(posedge clk_i) disable iff (!rst_ni) in_valid_i[l] && in_l2l_i[l] && !dead(in_bits_i[l]) |->
            (in_l2l_partner_i[l] ? (partner_base_valid_i && partner_base_tag_i.index == in_bits_i[l].op.src[0].index &&
                                    partner_base_tag_i.version == in_bits_i[l].op.src[0].version) :
                                   (base_valid_o && out_q.dst.index == in_bits_i[l].op.src[0].index &&
                                    out_q.dst.version == in_bits_i[l].op.src[0].version)))
        else $error("L2L load %h: base register does not hold its base", in_bits_i[l].op.pc);
        assert property (@(posedge clk_i) disable iff (!rst_ni) l2l_on[l] && !l2l_carry[l] |-> l2l_fast[l] == l2l_full[l]);
    end
    // Load buffer: a port load always finds a free entry (the cluster grants against free_o), the two ports never share
    // one, the free count matches, the age matrix matches the entries' sequence numbers, and a buffered pick is the oldest
    // ready load of its hart
    always_ff @(posedge clk_i)
        if(rst_ni) begin
            for (int l = 0; l < 2; l++)
                if(arrive[l] && rb_v_q[al_slot[l]])
                    $error("neo_load_unit %0d: port %0d load %h arrived with no free buffer entry", CID, l, in_bits_i[l].op.pc);
            if(arrive[0] && arrive[1] && al_slot[0] == al_slot[1])
                $error("neo_load_unit %0d: both ports took buffer entry %0d", CID, al_slot[0]);
            if(int'(free_q) != rb_nfree) $error("neo_load_unit %0d: free count %0d, %0d entries free", CID, free_q, rb_nfree);
            for (int i = 0; i < RBN; i++)
                for (int j = 0; j < RBN; j++)
                    if(i != j && rb_v_q[i] && rb_v_q[j] &&
                       rb_older_q[i][j] != (seq_younger(rb_x[i].op.id.arch.seq, rb_x[j].op.id.arch.seq) ||
                                            (rb_x[i].op.id.arch.seq == rb_x[j].op.id.arch.seq && j < i)))
                        $error("neo_load_unit %0d: age matrix [%0d][%0d] wrong", CID, i, j);
            if(pick == 3)
                for (int r = 0; r < RBN; r++)
                    if(rb_ready[r] && r != rb_pick && rb_x[r].op.id.arch.hart == rb_x[rb_pick].op.id.arch.hart &&
                       seq_younger(rb_x[rb_pick].op.id.arch.seq, rb_x[r].op.id.arch.seq))
                        $error("neo_load_unit %0d: LS0 took entry %0d while older ready entry %0d of its hart waits", CID, rb_pick, r);
        end
    initial assert (LANE_CREDITS >= 1);
    // the cluster's load lane is credit-managed: never more hit-pipeline loads in flight than it has entries
    assert property (@(posedge clk_i) disable iff (!rst_ni) int'(cred_q) <= LANE_CREDITS);
    // FP results never overflow their FIFO: credits plus waiting results plus loads in LS1/LS2 stay at FQN
    assert property (@(posedge clk_i) disable iff (!rst_ni) int'(fq_n_q) <= FQN && int'(fcred_q) <= FQN);
    assert property (@(posedge clk_i) disable iff (!rst_ni) int'(fcred_q) + int'(fq_n_q) +
        int'(s1_v_q && !s1_probe_q && fp_load(s1_q)) + int'(s2_v_q && fp_load(s2_q)) == FQN);

    // the forward answer of a confirmed load arrives in LS2
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        s2_v_q |-> forwarded_valid_i && forwarded_bits_i.id == s2_q.op.id);
`endif

endmodule
