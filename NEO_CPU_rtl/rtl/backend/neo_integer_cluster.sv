// =====================================================================
// File        : neo_integer_cluster.sv
// Author      : Neo Tsai
// Description : Integer cluster: two issue slots, each with its own 16-entry issue
//               queue, sharing one register file, one multiplier and one divider. Each
//               slot's ALU also resolves branches.
//               Pipeline of an issue slot (each stage one cycle, none of them can
//               stall):
//               I: issue queue grant (age matrix over registered ready bits);
//               single-cycle integer ops wake dependents here
//               RR: register read: any cluster's register-file bank, or a bypass (this
//               cluster's EX results, or any cluster's write lanes). A source that is
//               not there cancels the operation back into its issue-queue entry, which
//               is kept until this stage confirms it.
//               EX: ALU (with the result-register bypass; it also resolves branches),
//               multiplier/divider input, the AGU or the system port. A mispredicted
//               branch's redirect leaves from a register one cycle later.
//               W: one register-file write port per result lane; register wakeups and
//               completions leave here
//               A consumer granted one cycle after its single-cycle producer executes
//               on the producer's result register.
//               Nothing downstream of a grant has a ready signal. Every grant first
//               takes the room it will need: a completion-queue entry of its slot
//               (integer, multiply, divide, branch), an entry of the slot's AGU or
//               system queue, or of the shared branch-update queue; the counters are
//               registered and gate the grant through class_allow. The multiplier and
//               divider are owned by slot (cycle parity) so both queues never pick
//               them in the same cycle; the multiplier then has a fixed latency and
//               wakes its dependents from the EX stage. Results of the multiplier and
//               divider share one write lane (the multiplier's slot in it is fixed,
//               the divider takes free cycles).
//               The four clusters' register files form one logical integer register
//               file: each bank is written only by its own cluster's lanes, and every
//               cluster's register-read stage reads every bank (gread_*) and sees
//               every cluster's write lanes 0..3 (wlane_*). A producer in another
//               cluster wakes its consumers here one cycle later than in its own
//               cluster (early_wake_*, registered once by the complex), so a dependent
//               pays one cycle across clusters and nothing inside one. The
//               register-file network only carries the vector unit's reads.
//               Pairs (PAIRED, clusters 0+1 and 2+3): the partner cluster's producers
//               act as this cluster's own. Its wakeup lanes reach this cluster's issue
//               queues unregistered, its EX-stage results, multiplier and load
//               confirms count as available in register read, and its result
//               registers, multiplier, load register and load lane are EX bypass
//               sources, so a dependent in the partner cluster issues back to back as
//               in its own. Only the other pair pays the registered cycle.
//               Load-to-load (L2L): a load whose base is a load of this pair, with an
//               offset of 0..63, issues one cycle earlier. The prediction of the load
//               that takes LS0 next cycle (lew_d) wakes it without a register (the L2L
//               lane, to both clusters of the pair), so it is granted while its
//               producer is in LS0. Its register read accepts the base when the
//               producer's LS0 wakeup (lane 6) names it, i.e. the producer is in LS1;
//               in EX it does no address work and checks the producer's LS1 confirm
//               (else it cancels back into its queue entry, which the queue kept); on
//               the load port it carries l2l, and the load unit forms its address in
//               LS0 from the producer's LS2 result register: three cycles from LS0 to
//               LS0.
//               Loads: a load leaving EX for an empty memory queue wakes its local
//               consumers with the hit latency assumed (lanes 7/8); one granted two
//               cycles after the load's LS0 sees the LS1 confirm in RR and takes the
//               data straight from lane 0 in EX, so a dependent load issues its
//               address four cycles after the first (EX, LS0, LS1, LS2). Without a
//               confirm in time the consumer cancels in RR and the load unit's own LS0
//               wakeup (lane 6) wakes it again.
// Interface   : dispatch from rename, global register read / write lanes / early
//               wakeups between the four clusters, pair links, network bank ports,
//               memory / load / system ports, branch update + redirect, completions.
// Note        : div_rdy 只有宣告沒用到；cf_head_tag、ce0_head_tag 接出來沒讀。
//               execute_* / selected_ready / dispatch_ready_o 是留給 monitor
//               的名字。
// =====================================================================
module neo_integer_cluster #(
    parameter int IQ_DEPTH                  = 16,
    parameter int CLUSTER_ID                = 0,
    // classes a queue's second ready operation may take to the cluster's other slot when that slot is idle
    // (bit C_INT integer, C_BR branch, C_MEM store/atomic, C_LD load)
    parameter logic [6:0] CROSS_CLASS       = 7'b1011001,
    parameter bit ENABLE_FP                 = 0,
    // global read ports per cluster (4 without the memory sides)
    localparam int NRP = 6
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,
    input  logic                                         cross_enable_i,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Dispatch From Rename ==========
    // two enqueue events per issue queue and cycle (port q*2+e, e = 0 older); rename takes the entries from
    // dispatch_free_o first
    input  logic                                         dispatch_valid_i[0:3],
    input  neo_contract_types_pkg::neo_uop_t             dispatch_bits_i[0:3],
    output logic [$clog2(IQ_DEPTH):0]                    dispatch_free_o[0:1],
    output logic [$clog2(IQ_DEPTH):0]                    queue_ready_o[0:1],
    // load pressure (rename D1, registered): unissued loads in both issue queues + loads granted and not yet at the load
    // unit + the load unit's occupied buffer entries (31 - load_free_i: a constant offset, equal in every cluster)
    output logic [6:0]                                   load_press_o,
    // the destinations of this cycle's publications (allocated when published)
    input  logic                                         allocate_valid_i[0:7],
    input  neo_contract_types_pkg::neo_phys_ref_t        allocate_bits_i[0:7],
    // ========== External Results / Completions ==========
    input  logic                                         external_result_valid_i[0:3],
    input  neo_contract_types_pkg::neo_result_t          external_result_bits_i[0:3],
    output logic                                         external_result_ready_o[0:3],
    output logic                                         complete_valid_o[0:15],
    output neo_contract_types_pkg::neo_completion_t      complete_bits_o[0:15],
    input  logic                                         complete_ready_i[0:15],
    output logic                                         result_event_valid_o[0:1],
    output neo_contract_types_pkg::neo_result_t          result_event_bits_o[0:1],
    // ========== Logical Register File (between clusters) ==========
    // global register read: this cluster's register-read sources (index p*2+k), every cluster's sources at this bank
    // (index c*4+p*2+k) with this bank's answers, and each bank's answers to this cluster (index bank*4+p*2+k)
    output neo_contract_types_pkg::neo_phys_ref_t        gread_ref_o[0:NRP-1],
    input  neo_contract_types_pkg::neo_phys_ref_t        gread_ref_i[0:4*NRP-1],
    output logic [63:0]                                  gread_data_o[0:4*NRP-1],
    output logic                                         gread_hit_o[0:4*NRP-1],
    input  logic [63:0]                                  gread_data_i[0:4*NRP-1],
    input  logic                                         gread_hit_i[0:4*NRP-1],
    // write lanes 0..3 (ALU 0/1, multiplier/divider, load) as register-read bypass sources of every cluster (c*4+w)
    output logic                                         wlane_valid_o[0:3],
    output neo_contract_types_pkg::neo_phys_ref_t        wlane_dst_o[0:3],
    output logic [63:0]                                  wlane_data_o[0:3],
    input  logic                                         wlane_valid_i[0:15],
    input  neo_contract_types_pkg::neo_phys_ref_t        wlane_dst_i[0:15],
    input  logic [63:0]                                  wlane_data_i[0:15],
    // early wakeups: 0/1 single-cycle grants of slot 0/1, 2 multiplier in EX, 3 speculative load wakeup; the inputs are
    // every cluster's (c*4+w), registered once
    output logic                                         early_wake_valid_o[0:3],
    output neo_contract_types_pkg::neo_phys_ref_t        early_wake_o[0:3],
    input  logic                                         early_wake_valid_i[0:15],
    input  neo_contract_types_pkg::neo_phys_ref_t        early_wake_i[0:15],
    // ========== Pair Links (PAIRED) ==========
    // pair (PAIRED): this cluster's local wakeup lanes (unregistered); its EX-stage ALU destinations, the multiplier
    // result due next cycle, the registered and the direct load confirm (lane 0 credit checked); bypass data 0/1 ALU
    // result registers, 2 multiplier, 3 load register e0, 4 load lane 0. The inputs are the partner's.
    output logic                                         pair_wake_valid_o[0:8],
    output neo_contract_types_pkg::neo_phys_ref_t        pair_wake_o[0:8],
    output logic                                         pair_avail_valid_o[0:4],
    output neo_contract_types_pkg::neo_phys_ref_t        pair_avail_o[0:4],
    output logic [63:0]                                  pair_data_o[0:4],
    input  logic                                         pair_wake_valid_i[0:8],
    input  neo_contract_types_pkg::neo_phys_ref_t        pair_wake_i[0:8],
    input  logic                                         pair_avail_valid_i[0:4],
    input  neo_contract_types_pkg::neo_phys_ref_t        pair_avail_i[0:4],
    input  logic [63:0]                                  pair_data_i[0:4],
    // L2L: the load this cluster expects in LS0 next cycle (unregistered), for the partner's queues; the partner's
    output logic                                         pair_l2l_valid_o,
    output neo_contract_types_pkg::neo_phys_ref_t        pair_l2l_o,
    input  logic                                         pair_l2l_valid_i,
    input  neo_contract_types_pkg::neo_phys_ref_t        pair_l2l_i,
    // per hart: load addresses are used unmasked (no pointer masking), so the L2L address may be formed in the load unit
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] l2l_enable_i,
    // ========== Network Bank Ports / Probes / Global Wakeups ==========
    input  logic                                         bank_request_valid_i[0:5],
    output logic                                         bank_request_ready_o[0:5],
    input  neo_contract_types_pkg::neo_rf_read_req_t     bank_request_bits_i[0:5],
    output logic                                         bank_response_valid_o[0:5],
    input  logic                                         bank_response_ready_i[0:5],
    output neo_contract_types_pkg::neo_rf_read_rsp_t     bank_response_bits_o[0:5],
    output neo_contract_types_pkg::neo_phys_ref_t        network_probe_o[0:15],
    input  logic                                         network_probe_ready_i[0:15],
    output logic                                         network_wakeup_valid_o[0:7],
    output neo_contract_types_pkg::neo_wakeup_t          network_wakeup_bits_o[0:7],
    input  logic                                         global_wakeup_valid_i[0:31],
    input  neo_contract_types_pkg::neo_wakeup_t          global_wakeup_bits_i[0:31],
    // ========== Memory / Load / System Ports ==========
    output logic                                         memory_valid_o[0:1],
    input  logic                                         memory_ready_i[0:1],
    output neo_contract_types_pkg::neo_mem_op_t          memory_bits_o[0:1],
    // loads leave on their own port, one cycle after EX, without a ready: the load unit takes the load or the LSU stages
    // it (rename reserved the staging room), so a load never queues behind a store
    output logic                                         load_valid_o[0:1],
    output neo_contract_types_pkg::neo_mem_op_t          load_bits_o[0:1],
    // L2L: the load's address is its base's load result (in this cluster's load unit, or the partner's) plus imm[5:0];
    // load_bits_o.va is not valid for it
    output logic                                         load_l2l_o[0:1],
    output logic                                         load_l2l_partner_o[0:1],
    output logic                                         system_valid_o[0:1],
    input  logic                                         system_ready_i[0:1],
    output neo_contract_types_pkg::neo_scalar_exec_t     system_bits_o[0:1],
    // ========== Branch Update / Redirect / Ext Part ==========
    output logic                                         update_valid_o,
    input  logic                                         update_ready_i,
    output neo_contract_types_pkg::neo_branch_update_t   update_bits_o,
    // a mispredicted branch of each slot, one cycle after its EX stage (an event: recovery keeps the oldest per hart)
    output logic                                         redirect_valid_o[0:1],
    output neo_contract_types_pkg::neo_redirect_t        redirect_bits_o[0:1],
    output logic                                         ext_part_valid_o,
    output neo_contract_types_pkg::neo_completion_t      ext_part_bits_o,
    input  logic                                         ext_part_ready_i,
    // ========== Load Unit Feedback ==========
    // Speculative load wakeup from this cluster's load pipe: a load result for load_wake_bits_i is expected on external
    // lane 0 two cycles later; load_confirm_bits_i, one cycle before it arrives, says that it really comes.
    input  logic                                         load_wake_valid_i,
    input  neo_contract_types_pkg::neo_phys_ref_t        load_wake_bits_i,
    // loads waiting for this cluster's load unit after the last cycle (buffered or left on a port; 2 = more)
    input  logic [1:0]                                   load_backlog_i,
    // free entries of this cluster's load buffer after the last cycle (registered there): loads are granted against them
    // (unconnected: no limit)
    input  logic [4:0]                                   load_free_i
`ifndef SYNTHESIS
        = 5'd31
`endif
    ,
    // the unit's own announcement of a waiting load that takes LS0 in this cycle (wakeup lane 8)
    input  logic                                       load_prewake_valid_i,
    input  neo_contract_types_pkg::neo_phys_ref_t      load_prewake_bits_i,
    input  logic                                       load_confirm_valid_i,
    input  neo_contract_types_pkg::neo_phys_ref_t      load_confirm_bits_i,
    // lane 0 (the load unit's hit results) is credit-managed by the load unit: one completion entry left
    output logic                                       load_lane_credit_o
);
    // loads leave on load_* (neo_lsu_complex load_op_*); without it they share the memory queue and port with the stores
    // load-to-load fast path (needs the PAIRED wiring of pair_l2l_*, and the load unit's L2L)
    // MEM_SLOT (2026-12-18): each execution slot gets a memory side next to its ALU side. The slot's queue grants the
    // oldest ready load / store address / store data (one integer source) there in addition to its ALU-side grant; the
    // memory side has its own register read (one source: global read ports 4/5 of this cluster) and EX stage (index 2+p of the stage
    // arrays) and feeds the slot's memory queue and load port, which see at most one memory operation per cycle as before

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // C_MEM: store address/data and atomics (memory queue, credit); C_LD: loads (their own port, the load buffer's room)
    localparam int C_INT = 0, C_MUL = 1, C_DIV = 2, C_BR = 3, C_MEM = 4, C_SYS = 5, C_LD = 6; //class bit
    localparam logic [6:0] NEEDS_COMPLETION = 7'b0001111; //int mul div br
    // local wakeup lanes: 0/1 grants of slot 0/1, 2 multiplier in EX, 3 shared-lane write, 4 external lane 0 arrival,
    // 5 external lanes 1..3 write, 6 speculative load wakeup; without the network (no global wakeups) also 7/8 the ALU
    // writes, for consumers that enter a queue after their producer's grant
    // 7/8 the fixed-latency load wakeup (7: a load from the ports or EX that reaches LS0 next, 8: one that waits in
    // the load unit)
    localparam int NLW = 9;
    // with a partner, its nine local lanes follow this cluster's own
    localparam int NLWT = NLW + 9; //+partner 9
    // write ports: 0/1 ALU of slot 0/1, 2 shared (MUL/DIV/BR), 3 external lane 0, 4 external lanes 1..3
    localparam int NWP = 5; //0,1 alu 2 shared 3 ext0 4 ext1~3
    // EQ0: the fast-load lane's completion queue; the load unit holds one credit per entry from LS0 until the completion
    // leaves (about six cycles), so eight entries sustain one load per cycle (neo_load_unit LANE_CREDITS must match)
    // BQ: branch updates waiting for the BPU, which takes every cluster's head each cycle; eight entries cover the
    // grant-to-pop credit loop with both slots issuing branches, so the credit does not hold a ready branch back
    localparam int CQ = 8, EQ = 4, EQ0 = 8, MQ = 4, SQ = 2, BQ = 8; //queue depth 看上面

    // ========== Stage Signals (names kept for the monitors) ==========
    // register read and EX stage arrays: 0/1 the ALU sides of slot 0/1, 2/3 their memory sides (MEM_SLOT)
    logic             selected_valid[0:3];
    logic             selected_ready[0:1]; //monitor only
    logic             execute_valid[0:1];
    logic             execute_ready[0:1];
    neo_uop_t         selected[0:3];
    neo_scalar_exec_t execute[0:3];
    logic [6:0]       rr_cls[0:3];
    logic [6:0]       g_cls[0:1];
    logic [6:0]       allow[0:1];
    logic             g_v[0:1];
    logic             gw_v[0:1];
    logic             rr_done[0:3];
    logic             rr_cancel[0:3];
    logic             rr_kill[0:3];
    // MEM_SLOT: the memory-side grants and register reads of the queues, own-queue register reads per stage index
    localparam logic [6:0] MEM_CLASSES = (7'b1 << C_MEM) | (7'b1 << C_LD);
    localparam logic [6:0] XCLASS = CROSS_CLASS & ~MEM_CLASSES;
    logic                m_g_v[0:1];
    logic                m_sel_v[0:1];
    logic                own_sel_v[0:3];
    logic [6:0]          m_g_cls[0:1];
    logic [6:0]          m_rr_cls[0:1];
    neo_uop_t            m_sel[0:1];
    // the memory operation of slot q in EX (its ALU side or its memory side; never both)
    logic                mex_v[0:1];
    logic                mex_l2l[0:1];
    logic                mex_l2lp[0:1];
    logic                mex_l2l_cancel[0:1];
    logic [6:0]          mex_cls[0:1];
    neo_scalar_exec_t    mexe[0:1];
    neo_uop_t            mrr_sel[0:1];
    logic                iq_g_v[0:1];
    logic                iq_gw_v[0:1];
    logic                iq_selected_v[0:1];
    logic [IQ_DEPTH-1:0] direct_wake_grant[0:1];
    neo_phys_ref_t       direct_wake_dst[0:1][0:IQ_DEPTH-1];
    logic [6:0]          iq_g_cls[0:1];
    logic [6:0]          iq_rr_cls[0:1];
    logic [6:0]          cross_g_cls[0:1];
    logic [6:0]          cross_rr_cls[0:1];
    neo_phys_ref_t       iq_gw[0:1];
    neo_phys_ref_t       cross_gw[0:1];
    neo_uop_t            iq_selected[0:1];
    neo_uop_t            cross_selected[0:1];
    logic                cross_g_v[0:1];
    logic                cross_gw_v[0:1];
    logic                cross_selected_v[0:1];
    logic [1:0]          rr_csrc[0:3];
    neo_phys_ref_t       gw[0:1];
    logic                lw_v[0:NLWT-1];
    neo_phys_ref_t       lw[0:NLWT-1];
    logic                ew_v[0:15];
    neo_phys_ref_t       probe[0:15];
    logic                probe_ready[0:15];
    logic                local_probe_ready[0:15];

    // RR -> EX
    logic                ex_v_q[0:3];
    neo_scalar_exec_t    ex_q[0:3];
    logic [6:0]          ex_cls_q[0:3];
    // 0 captured, 1 ALU0 result, 2 ALU1 result, 3 multiplier result, 4 load (e0), 5 load lane 0; 6..10 the partner's
    // (pair_data_i 0..4)
    logic [3:0]          ex_sel_q[0:3][0:1];
    logic [3:0]          ex_sel_d[0:3][0:1];
    logic [63:0]         ex_data[0:3][0:1];  //value from register file or write lane
    logic [1:0]          src_ok[0:3];        //source is ready, without l2l
    logic                ex_fast[0:1];       //alu / branch in EX
    logic                lc_ok;              //registered confirm, lane 0 has room
    logic                conf_ok;            //confirm of this cycle
    logic          lc_v_q;
    neo_phys_ref_t lc_q;
    // L2L: register read accepted the base in LS1 (own load unit / partner's); EX outcome; the port's flags
    logic          rr_l2l[0:3];
    logic          rr_l2lp[0:3];
    logic          ex_l2l_q[0:3];
    logic          ex_l2lp_q[0:3];
    logic          l2l_conf[0:3];
    logic          l2l_ex_done[0:3];
    logic          l2l_ex_cancel[0:3];
    logic          ldp_l2l_q[0:1];
    logic          ldp_l2lp_q[0:1];
    // ages registered one stage ahead for lew_d: EX slot 0 is younger than slot 1; port 1 is younger than port 0
    logic          ex_y0_q;
    logic          pt_y1_q;
    // Fixed-latency load wakeup (as Zen/Intel schedulers): a load leaving EX reaches LS0 in the next cycle; assuming the
    // hit pipeline, its consumers are woken here so that one granted two cycles after its LS0 reads the confirm in RR and
    // the load data straight from lane 0 in EX (load-to-use 4: AGU, LS0, LS1, LS2). A load that is late or leaves the hit
    // pipeline only costs its consumers a register-read cancel; LS0's own wakeup (lane 6) wakes them again.
    // The load unit takes one load per cycle: a waiting one (staged or replayed) first, else the older of the two port
    // loads; a port load it leaves is staged and goes first in the next cycle. lew_* names the load expected in LS0 in
    // the next cycle, from the unit's count of waiting loads after the last cycle (load_backlog_i, registered there), the
    // loads on the load ports now and the loads in EX.
    logic          lew_v_q;
    logic          lew_v_d;
    neo_phys_ref_t lew_q;
    neo_phys_ref_t lew_d;
    // the L2L lanes into this cluster's queues: own prediction (0), the partner's (1)
    logic          l2l_wv[0:1];
    neo_phys_ref_t l2l_w[0:1];
    // loads on their way to the load unit (the load port, one cycle after EX)
    logic          ldp_v_q[0:1];
    neo_mem_op_t   ldp_q[0:1];
    neo_mem_op_t   agu_op[0:1];

    // load room
    logic [5:0]                ld_room;
    logic [2:0]                ld_fly;             //loads on the way
    logic [$clog2(IQ_DEPTH):0] iq_ldc[0:1];
    logic [1:0]                enq_ready[0:1][0:1];

    // load wakeup prediction
    logic                      ex_ld[0:1];         //load in EX
    logic                      ex_wk[0:1];
    logic                      pt_wk[0:1];         //pt = port
    logic                      ex_same;            //same hart
    logic                      pt_same;
    logic                      ex_first;           //older one in EX
    logic                      port_any;
    logic                      port_both;
    logic                      from_port;
    logic                      port_sel;
    logic                      lew_none;           //not known here

    // register-read sources (index p*2+k): this cluster's bank, another cluster's bank (by the source's cluster bits)
    // (index p*2+k for the ALU sides, 4+q for the memory side of slot q: its base, the one source it reads)
    neo_phys_ref_t rd_ref[0:NRP-1];
    neo_phys_ref_t prf_ref[0:4*NRP-1];
    logic [63:0]   rd_data[0:NRP-1];
    logic [63:0]   rm_data[0:NRP-1];
    logic [63:0]   prf_data[0:4*NRP-1];
    logic          rd_hit[0:NRP-1];
    logic          rm_hit[0:NRP-1];
    logic          prf_hit[0:4*NRP-1];
    // units
    logic             alu_v[0:1];
    logic             alu_out_v[0:1];
    neo_result_t      alu_res[0:1];
    logic             mul_v;
    logic             mul_out_v;
    logic             div_v;
    logic             div_rdy; //not use
    logic             div_out_v;
    logic             div_take;
    neo_scalar_exec_t mul_in;
    neo_scalar_exec_t div_in;
    neo_result_t      mul_res;
    neo_result_t      div_res;
    logic             msh_v_q[0:2];
    logic             msh_own_q[0:2];
    logic             div_own_q;
    // branches resolve in the ALU's EX stage; the predictor update waits in a queue for the frontend (bq)
    typedef struct packed {
        struct packed {neo_uop_id_t id;} op;
        logic               send; // a resolved branch (not a fault)
        neo_branch_update_t update;
    } branch_update_entry_t;
    neo_branch_outcome_t  br_out[0:1];
    logic                 br_wait_q[0:1];
    logic                 rd_v_q[0:1];
    neo_redirect_t        rd_q[0:1];
    neo_phys_ref_t        msh_dst_q[0:2];
    logic                 init[0:8];
    logic [NEO_HARTS-1:0] quiet[0:8];
    logic [NEO_HARTS-1:0] acks[0:8];

    // queues in front of stalling units
    logic                mq_push[0:1][0:0];
    logic                sq_push[0:1][0:0];
    logic                bq_push[0:1];
    logic                bq_push_tag[0:1];
    logic                mq_pv[0:1];
    logic                mq_freed[0:1];
    logic                sq_pv[0:1];
    logic                sq_freed[0:1];
    neo_scalar_exec_t    sq_head[0:1];
    branch_update_entry_t bq_in[0:1], bq_head;
    logic                 bq_pv;
    logic                 bq_freed;
    logic [NEO_HARTS-1:0] mq_occ[0:1];
    logic [NEO_HARTS-1:0] mq_blk[0:1];
    logic [NEO_HARTS-1:0] sq_occ[0:1];
    logic [NEO_HARTS-1:0] sq_blk[0:1];
    logic [NEO_HARTS-1:0] bq_occ;
    logic [NEO_HARTS-1:0] bq_blk;

    // write lanes
    logic            wp_v[0:NWP-1];
    logic            wp_wake[0:NWP-1];
    logic            wp_fast[0:NWP-1];
    neo_result_t     wp[0:NWP-1];
    neo_status_t     wp_status[0:NWP-1];
    neo_status_t     wp_st[0:NWP-1];         //final status for completion
    logic            prf_write_valid[0:NWP-1];
    logic            bank_valid[0:5];
    logic            shared_own;             //slot that owns the shared lane
    logic            wp_needs[0:NWP-1];
    logic            e0_v_q;
    logic            e1_v_q;
    logic            sk_v_q[1:3];
    logic            sk_mv[1:3];
    neo_result_t     e0_q;
    neo_result_t     e1_q;
    neo_result_t     sk_q[1:3];
    logic [1:0]      e1_lane_q;
    logic [1:0]      e1_rr_q;

    // completions
    logic                 cf_push[0:1][0:1];
    logic                 ce0_push[0:0];
    logic                 ce1_push[0:0];
    neo_completion_t      cf_bits[0:1][0:1];
    neo_completion_t      ce0_bits[0:0];
    neo_completion_t      ce1_bits[0:0];
    logic [1:0]           cf_tag[0:1][0:1];
    logic [1:0]           ce0_tag[0:0];
    logic [1:0]           ce1_tag[0:0];
    logic                 cf_pv[0:1];
    logic                 ce0_pv;
    logic                 ce1_pv;
    neo_completion_t      cf_head[0:1];
    neo_completion_t      ce0_head;
    neo_completion_t      ce1_head;
    logic [1:0]           cf_head_tag[0:1];  //沒讀
    logic [1:0]           ce0_head_tag;      //沒讀
    logic [1:0]           ce1_head_tag;
    logic                 cf_pop[0:1];
    logic                 ce0_pop;
    logic                 ce1_pop;
    logic                 ce1_to0;
    logic                 ce1_part;
    logic                 ce1_ready;
    logic                 p0_hold_q;
    logic                 p0_hold_ce1_q;
    logic                 p0_ce1;
    logic                 p0_rr_q;
    logic [NEO_HARTS-1:0] cf_occ[0:1];
    logic [NEO_HARTS-1:0] cf_blk[0:1];
    logic [NEO_HARTS-1:0] ce0_occ;
    logic [NEO_HARTS-1:0] ce0_blk;
    logic [NEO_HARTS-1:0] ce1_occ;
    logic [NEO_HARTS-1:0] ce1_blk;

    // credits (all registered)
    logic [3:0]           cred_q[0:1];
    logic [3:0]           mcred_q[0:1];
    logic [3:0]           scred_q[0:1];
    logic [3:0]           bcred_q;
    logic [3:0]           ecred0_q;
    logic [3:0]           ecred1_q;
    logic                 div_free_q;
    logic                 par_q;
    logic [3:0]           cred_d[0:1];
    logic [3:0]           mcred_d[0:1];
    logic [3:0]           scred_d[0:1];
    logic [3:0]           bcred_d;
    logic [3:0]           ecred0_d;
    logic [3:0]           ecred1_d;
    logic                 back[0:3];         //register read failed, give credit back
    logic                 e1_move;           //a skid register goes to e1
    logic                 ext_fire[0:3];
    logic [NEO_HARTS-1:0] local_blocked;
    logic [NEO_HARTS-1:0] local_occupied;
    logic [NEO_HARTS-1:0] local_ack;

    // ========== Helpers ==========
    function automatic logic tag_eq(input neo_phys_ref_t a, input neo_phys_ref_t b);
        return a.valid && b.valid && a.index == b.index && a.version == b.version && a.file == b.file;
    endfunction

    function automatic logic remote_ref(input neo_phys_ref_t p);
        return !is_zero(p) && p.index[8:7] != 2'(CLUSTER_ID);
    endfunction

    function automatic logic wakes(input neo_phys_ref_t p);
        return p.valid && p.file == NEO_REGFILE_GPR && !is_zero(p);
    endfunction

    function automatic neo_completion_t completion(input neo_result_t r, input neo_status_t status);
        neo_completion_t c;
        c               = '0;
        c.id            = r.id;
        c.status        = status;
        c.fault         = r.fault;
        c.last_part     = r.last_part;
        c.fflags        = r.fflags;
        c.next_pc_valid = r.next_pc_valid;
        c.next_pc       = r.next_pc;
        c.branch_taken  = r.branch_taken;
        c.kind          = (r.architectural_terminal)? NEO_COMPLETION_KIND_TERMINAL : NEO_COMPLETION_KIND_PART;
        if(status == NEO_STATUS_CANCELED || status == NEO_STATUS_STALE) begin
            c.fault  = '0;
            c.fflags = '0;
        end
        return c;
    endfunction

    // read port of stage index p, source k
    function automatic int rdi(input int p, input int k);
        return (p < 2)? p * 2 + k : 4 + (p - 2);
    endfunction

    // Address generation (the former neo_agu stage, now part of EX). A misaligned access that stays inside one aligned
    // 16-byte chunk executes in hardware; one that crosses a chunk boundary is split in the LSU; a misaligned
    // atomic raises the address-misaligned exception. Device accesses are checked after translation.
    function automatic neo_mem_op_t agu(input neo_scalar_exec_t x);
        neo_mem_op_t m;
        logic        store_access;
        logic [63:0] alignment_mask;
        m              = '0;
        m.op           = x.op;
        m.va           = x.operand[0] + x.op.imm;
        m.data[63:0]   = x.operand[1];
        // LOAD funct3 bit2 selects zero extension, not a 16-byte access
        m.op.mem_size  = {1'b0, x.op.mem_size[1:0]};
        m.byte_enable  = 16'hffff >> (16 - (1 << m.op.mem_size));
        alignment_mask = (64'b1 << m.op.mem_size) - 1;
        store_access   = (m.op.fu inside {NEO_FU_STA, NEO_FU_STD, NEO_FU_AMO}) &&
            !(m.op.fu == NEO_FU_AMO && m.op.insn[6:0] == 7'h2f && m.op.insn[31:27] == 2);
        if(m.op.fu == NEO_FU_AMO && m.op.insn[6:0] == 7'h0f)
            alignment_mask = 0;  // CBO.*: block aligned down
        if((m.va & alignment_mask) != 0 && m.op.fu == NEO_FU_AMO) begin
            m.fault.valid = 1;
            m.fault.cause = (store_access)? 6 : 4;
            m.fault.tval  = m.va;
        end
        return m;
    endfunction

    // ========== I: Issue Queues ==========
    // Load grants (2026-12-17): every load takes an entry of the load unit's buffer when it reaches the load port. Slot p
    // grants a load only while the buffer's free entries (load_free_i, registered at the end of the last cycle) exceed
    // the loads already granted and not yet arrived (in register read, EX or on the port) by more than p, so both slots may
    // grant in one cycle. Everything here is registered: a load the buffer has no room for waits in the issue queue
    // (out of order, other classes keep issuing), as XiangShan's load issue queue waits for its pipeline.
    always_comb begin
        ld_fly = 0;
        for (int q = 0; q < 4; q++)
            ld_fly = ld_fly + 3'(selected_valid[q] && rr_cls[q][C_LD]) + 3'(ex_v_q[q] && ex_cls_q[q][C_LD]);
        for (int q = 0; q < 2; q++) ld_fly = ld_fly + 3'(ldp_v_q[q]);
    end

    assign ld_room = {1'b0, load_free_i} - {3'b0, ld_fly};

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) load_press_o <= '0;
        else        load_press_o <= 7'(iq_ldc[0]) + 7'(iq_ldc[1]) + 7'(ld_fly) + 7'(5'd31 - load_free_i);
    end

    // dispatch probe answers per queue and enqueue port (some tools do not take an assignment pattern in a port connection)
    for (genvar p = 0; p < 2; p++) begin : g_execution
        assign enq_ready[p][0] = {probe_ready[p*8+1], probe_ready[p*8]};
        assign enq_ready[p][1] = {probe_ready[p*8+5], probe_ready[p*8+4]};
        for (genvar s = 0; s < 4; s++) begin
            assign probe[p*8+s]   = dispatch_bits_i[p*2].src[s];
            assign probe[p*8+4+s] = dispatch_bits_i[p*2+1].src[s];
        end
        always_comb begin
            allow[p]        = '0;
            allow[p][C_INT] = cred_q[p] != 0;
            allow[p][C_MUL] = cred_q[p] != 0 && par_q == 1'(p);
            allow[p][C_DIV] = cred_q[p] != 0 && par_q == 1'(p) && div_free_q;
            allow[p][C_BR]  = cred_q[p] != 0 && (p == 0 ? bcred_q != 0 : bcred_q >= 2);
            allow[p][C_MEM] = mcred_q[p] != 0;
            allow[p][C_SYS] = scred_q[p] != 0;
            allow[p][C_LD]  = !ld_room[5] && ld_room > 6'(p);
        end

        neo_int_iq #(
            .DEPTH          (IQ_DEPTH),
            .CLUSTER_ID     (CLUSTER_ID),
            .ENABLE_FP      (ENABLE_FP),
            .NLW            (NLWT),
            .NEW            (16)) u_iq (
            .clk_i,
            .rst_ni,
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o         (quiet[p]),
            .init_done_o              (init[p]),
            .ctrl_flush_i,
            .ctrl_flush_valid_i,
            .ctrl_flush_ack_o         (acks[p]),
            .enqueue_valid_i          (dispatch_valid_i[p*2:p*2+1]),
            .enqueue_bits_i           (dispatch_bits_i[p*2:p*2+1]),
            .free_o                   (dispatch_free_o[p]),
            .ready_o                  (queue_ready_o[p]),
            .load_count_o             (iq_ldc[p]),
            .enqueue_source_ready_i   (enq_ready[p]),
            .local_wake_valid_i       (lw_v),
            .local_wake_i             (lw),
            .direct_wake_grant_i      (direct_wake_grant),
            .direct_wake_dst_i        (direct_wake_dst),
            .direct_wake_grant_o      (direct_wake_grant[p]),
            .direct_wake_dst_o        (direct_wake_dst[p]),
            .global_wake_valid_i      (global_wakeup_valid_i),
            .global_wake_i            (global_wakeup_bits_i),
            .early_wake_valid_i       (ew_v),
            .early_wake_i             (early_wake_i),
            .l2l_wake_valid_i         (l2l_wv),
            .l2l_wake_i               (l2l_w),
            .class_allow_i            (allow[p]),
            .grant_valid_o            (iq_g_v[p]),
            .grant_class_o            (iq_g_cls[p]),
            .grant_wake_valid_o       (iq_gw_v[p]),
            .grant_wake_o             (iq_gw[p]),
            .rr_valid_o               (iq_selected_v[p]),
            .rr_bits_o                (iq_selected[p]),
            .rr_class_o               (iq_rr_cls[p]),
            .rr_done_i                (rr_done[p] && iq_selected_v[p]),
            .rr_cancel_i              (rr_cancel[p] && iq_selected_v[p]),
            .rr_cancel_src_i          (rr_csrc[p]),
            .rr_l2l_i                 (rr_l2l[p]),
            .ex_done_i                (l2l_ex_done[p] || l2l_ex_done[2+p]),
            .ex_cancel_i              (l2l_ex_cancel[p] || l2l_ex_cancel[2+p]),
            .cross_enable_i           (cross_enable_i && !iq_g_v[1-p]),
            .cross_allow_i            (allow[1-p] & XCLASS),
            .cross_grant_valid_o      (cross_g_v[p]),
            .cross_grant_class_o      (cross_g_cls[p]),
            .cross_grant_wake_valid_o (cross_gw_v[p]),
            .cross_grant_wake_o       (cross_gw[p]),
            .cross_rr_valid_o         (cross_selected_v[p]),
            .cross_rr_bits_o          (cross_selected[p]),
            .cross_rr_class_o         (cross_rr_cls[p]),
            .cross_rr_done_i          (rr_done[1-p] && cross_selected_v[p]),
            .cross_rr_cancel_i        (rr_cancel[1-p] && cross_selected_v[p]),
            .cross_rr_cancel_src_i    (rr_csrc[1-p]),
            .mem_allow_i              (allow[p] & MEM_CLASSES),
            .mem_grant_valid_o        (m_g_v[p]),
            .mem_grant_class_o        (m_g_cls[p]),
            .mem_rr_valid_o           (m_sel_v[p]),
            .mem_rr_bits_o            (m_sel[p]),
            .mem_rr_class_o           (m_rr_cls[p]),
            .mem_rr_done_i            (rr_done[2+p] && m_sel_v[p]),
            .mem_rr_cancel_i          (rr_cancel[2+p] && m_sel_v[p]),
            .mem_rr_cancel_src_i      (rr_csrc[2+p]),
            .mem_rr_l2l_i             (rr_l2l[2+p])
        );
        // A borrowed grant uses this physical slot's credit, bypass and RR path;
        // the originating IQ owns its entry until this slot confirms or cancels.
        assign g_v[p]              = iq_g_v[p] || cross_g_v[1-p];
        assign g_cls[p]            = (iq_g_v[p])? iq_g_cls[p] : cross_g_cls[1-p];
        assign gw_v[p]             = iq_gw_v[p] || cross_gw_v[1-p];
        assign gw[p]               = (iq_gw_v[p])? iq_gw[p] : cross_gw[1-p];
        assign selected_valid[p]   = iq_selected_v[p] || cross_selected_v[1-p];
        assign selected[p]         = (iq_selected_v[p])? iq_selected[p] : cross_selected[1-p];
        assign rr_cls[p]           = (iq_selected_v[p])? iq_rr_cls[p] : (cross_selected_v[1-p] ? cross_rr_cls[1-p] : '0);
        assign selected_ready[p]   = 1;
        assign own_sel_v[p]        = iq_selected_v[p];
        // the memory side: the queue's memory-side register read (one source; the second is zero by construction)
        assign selected_valid[2+p] = m_sel_v[p];
        assign selected[2+p]       = m_sel[p];
        assign rr_cls[2+p]         = (m_sel_v[p])? m_rr_cls[p] : '0;
        assign own_sel_v[2+p]      = m_sel_v[p];
        // the memory operation of this slot in register read (for the EX-stage age of the two slots' memory operations)
        assign mrr_sel[p]          = (m_sel_v[p])? selected[2+p] : selected[p];
    end
    for (genvar p = 0; p < 16; p++) begin
        assign network_probe_o[p] = probe[p];
        assign probe_ready[p]     = network_probe_ready_i[p];
    end

    // ========== Local Wakeups ==========
    always_comb begin
        for (int w = 0; w < NLWT; w++) begin
            lw_v[w] = 0;
            lw[w]   = '0;
        end
        //0 1 grant
        for (int p = 0; p < 2; p++) begin
            lw_v[p] = gw_v[p];
            lw[p]   = gw[p];
        end
        // the multiplier result reaches the bypass three cycles after EX: a consumer granted next cycle meets it there
        for (int p = 0; p < 2; p++)
            if(ex_v_q[p] && ex_cls_q[p][C_MUL] && wakes(ex_q[p].op.dst)) begin
                lw_v[2] = 1;
                lw[2]   = ex_q[p].op.dst;
            end
        //shared lane write
        lw_v[3] = wp_fast[2];
        lw[3]   = wp[2].dst;
        // a memory result is written on the next edge: a consumer granted next cycle reads it from the register file
        lw_v[4] = ext_fire[0] && external_result_bits_i[0].status == NEO_STATUS_OK && !external_result_bits_i[0].fault.valid &&
            external_result_bits_i[0].byte_enable == 32'hff && wakes(external_result_bits_i[0].dst);
        lw[4]   = external_result_bits_i[0].dst;
        lw_v[5] = wp_fast[4];
        lw[5]   = wp[4].dst;
        //6 7 8 load
        lw_v[6] = load_wake_valid_i && wakes(load_wake_bits_i);
        lw[6]   = load_wake_bits_i;
        lw_v[7] = lew_v_q;
        lw[7]   = lew_q;
        lw_v[8] = load_prewake_valid_i && wakes(load_prewake_bits_i);
        lw[8]   = load_prewake_bits_i;
        //partner
        for (int w = 0; w < 9; w++) begin
            lw_v[NLW+w] = pair_wake_valid_i[w];
            lw[NLW+w]   = pair_wake_i[w];
        end
    end

    // the lanes this cluster's own producers drive, for the partner
    for (genvar w = 0; w < 9; w++) begin : g_pair_wake
        assign pair_wake_valid_o[w] = w < NLW && lw_v[w];
        assign pair_wake_o[w]       = (w < NLW)? lw[w] : '0;
    end
    assign pair_l2l_valid_o = lew_v_d;
    assign pair_l2l_o       = lew_d;

    //l2l wake to our queues: 0 own, 1 partner
    assign l2l_wv[0] = lew_v_d;
    assign l2l_w[0]  = lew_d;
    assign l2l_wv[1] = pair_l2l_valid_i;
    assign l2l_w[1]  = pair_l2l_i;

    // other clusters' early wakeups (this cluster's own producers wake their consumers through the local lanes)
    // (the partner's arrive unregistered on the local lanes instead)
    for (genvar w = 0; w < 16; w++)
        assign ew_v[w] = w / 4 != CLUSTER_ID && w / 4 != (CLUSTER_ID ^ 1) && early_wake_valid_i[w];
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            early_wake_valid_o[p] = gw_v[p];
            early_wake_o[p]       = gw[p];
        end
        early_wake_valid_o[2] = lw_v[2]; //mul
        early_wake_o[2]       = lw[2];
        early_wake_valid_o[3] = lw_v[6]; //load
        early_wake_o[3]       = lw[6];
    end

    // ========== RR: Register Read ==========
    for (genvar p = 0; p < 2; p++) begin : g_rr
        for (genvar k = 0; k < 2; k++) assign rd_ref[p*2+k] = selected[p].src[k];
        begin : g_mrd
            // the one source of a memory-side operation (store data: src[1]; at most one of the two is not zero)
            assign rd_ref[4+p] = (is_zero(selected[2+p].src[0]))? selected[2+p].src[1] : selected[2+p].src[0];
        end
    end
    for (genvar j = 0; j < NRP; j++) begin : g_gread
        assign gread_ref_o[j] = rd_ref[j];
        assign rd_data[j]     = prf_data[CLUSTER_ID*NRP+j];
        assign rd_hit[j]      = prf_hit[CLUSTER_ID*NRP+j];
        // the bank that holds the source answers on this cluster's port of it
        assign rm_data[j]     = gread_data_i[int'(rd_ref[j].index[8:7])*NRP+j];
        assign rm_hit[j]      = gread_hit_i[int'(rd_ref[j].index[8:7])*NRP+j];
    end
    for (genvar r = 0; r < 4 * NRP; r++) begin : g_bank_read
        if(r / NRP == CLUSTER_ID) assign prf_ref[r] = rd_ref[r%NRP];
        else assign prf_ref[r] = gread_ref_i[r];
        assign gread_data_o[r] = prf_data[r];
        assign gread_hit_o[r]  = prf_hit[r];
    end
    // this cluster's write lanes 0..3 for the other clusters' register-read stages
    for (genvar w = 0; w < 4; w++) begin : g_wlane
        assign wlane_valid_o[w] = wp_fast[w];
        assign wlane_dst_o[w]   = wp[w].dst;
        assign wlane_data_o[w]  = wp[w].data[63:0];
    end

    // ========== Bypass Sources ==========
    // a confirmed load lands in the e0 register next cycle (lane 0 has room: its credit is registered here)
    // a load confirmed now arrives on lane 0 in the next cycle, when this operation is in EX (two credits: the
    // lane may take one this cycle and still has room then)
    always_comb begin
        for (int q = 0; q < 2; q++) ex_fast[q] = ex_v_q[q] && (ex_cls_q[q][C_INT] || ex_cls_q[q][C_BR]);
        lc_ok   = lc_v_q && ecred0_q != 0;
        conf_ok = load_confirm_valid_i && ecred0_q >= 2 && wakes(load_confirm_bits_i);
    end

    // the partner's producers that count as available in register read (as this cluster's own: EX-stage ALU results,
    // the multiplier result due next cycle, the registered and the direct load confirm)
    always_comb begin
        for (int q = 0; q < 2; q++) begin
            pair_avail_valid_o[q] = ex_fast[q];
            pair_avail_o[q]       = ex_q[q].op.dst;
        end
        pair_avail_valid_o[2] = msh_v_q[1];
        pair_avail_o[2]       = msh_dst_q[1];
        pair_avail_valid_o[3] = lc_ok;
        pair_avail_o[3]       = lc_q;
        pair_avail_valid_o[4] = conf_ok;
        pair_avail_o[4]       = load_confirm_bits_i;
    end

    always_comb begin
        pair_data_o[0] = alu_res[0].data[63:0];
        pair_data_o[1] = alu_res[1].data[63:0];
        pair_data_o[2] = mul_res.data[63:0];
        pair_data_o[3] = e0_q.data[63:0];
        pair_data_o[4] = external_result_bits_i[0].data[63:0];
    end

    // a load the L2L path may serve (as neo_int_iq l2l_cand), of a hart without pointer masking
    function automatic logic l2l_load(input neo_uop_t op);
        return op.fu == NEO_FU_LOAD && op.dst.valid && op.dst.file == NEO_REGFILE_GPR &&
            !is_zero(op.dst) && !is_zero(op.src[0]) && op.imm[63:6] == '0 && !is_hlsv(op.insn) && !is_hlvx(op.insn) &&
            l2l_enable_i[op.id.arch.hart];
    endfunction

    function automatic logic partner_ref(input neo_phys_ref_t s);
        return !is_zero(s) && s.index[8:7] == 2'(CLUSTER_ID ^ 1);
    endfunction

    // the partner's bypass source that names s (1 + index into pair_data_i), else 0; the latest listed wins, as locally
    function automatic logic [2:0] pair_sel(input neo_phys_ref_t s); //0 = none
        logic [2:0] sel;
        sel = 0;
        if(partner_ref(s))
            for (int a = 0; a < 5; a++) if(pair_avail_valid_i[a] && tag_eq(pair_avail_i[a], s)) sel = 3'(a + 1);
        return sel;
    endfunction

    // another cluster's write lane that names source s this cycle
    function automatic logic wlane_hit(input neo_phys_ref_t s);
        logic hit;
        hit = 0;
        for (int w = 0; w < 16; w++)
            if(w / 4 != CLUSTER_ID && wlane_valid_i[w] && tag_eq(wlane_dst_i[w], s)) hit = 1;
        return hit;
    endfunction

    // this cluster's write lane 0..3 that names source s
    function automatic logic own_lane_hit(input neo_phys_ref_t s);
        logic hit;
        hit = 0;
        for (int w = 0; w < 4; w++) if(wp_fast[w] && tag_eq(wp[w].dst, s)) hit = 1;
        return hit;
    endfunction

    // ========== RR: Source Check ==========
    always_comb begin
        for (int p = 0; p < 4; p++) rr_kill[p] = selected_valid[p] && killed_harts(selected[p].id.arch, ctrl_flush_i, ctrl_flush_valid_i);
    end

    //0 captured, others see ex_sel_q. Later one wins, all copies are equal
    always_comb begin
        neo_phys_ref_t s;
        for (int p = 0; p < 4; p++)
            for (int k = 0; k < 2; k++) begin
                s              = selected[p].src[k];
                ex_sel_d[p][k] = 0;
                if(remote_ref(s) && pair_sel(s) != 0) ex_sel_d[p][k] = 4'(5 + int'(pair_sel(s)));
                if(!remote_ref(s) && !is_zero(s)) begin
                    if(ex_fast[0] && tag_eq(ex_q[0].op.dst, s))     ex_sel_d[p][k] = 1;
                    if(ex_fast[1] && tag_eq(ex_q[1].op.dst, s))     ex_sel_d[p][k] = 2;
                    if(msh_v_q[1] && tag_eq(msh_dst_q[1], s))       ex_sel_d[p][k] = 3;
                    if(lc_ok && tag_eq(lc_q, s))                    ex_sel_d[p][k] = 4;
                    if(conf_ok && tag_eq(load_confirm_bits_i, s))   ex_sel_d[p][k] = 5;
                end
            end
    end

    //x0, register file, write lane, or bypass in EX
    always_comb begin
        neo_phys_ref_t s;
        for (int p = 0; p < 4; p++)
            for (int k = 0; k < 2; k++) begin
                s = selected[p].src[k];
                if(is_zero(s))         src_ok[p][k] = 1;
                else if(remote_ref(s)) src_ok[p][k] = rm_hit[rdi(p, k)] || wlane_hit(s) || ex_sel_d[p][k] != 0;
                else                   src_ok[p][k] = rd_hit[rdi(p, k)] || own_lane_hit(s) || ex_sel_d[p][k] != 0;
            end
    end

    // L2L: a load of this queue whose base is not available yet but is a load in LS1 of this pair
    // (with MEM_SLOT only memory sides read L2L loads)
    always_comb begin
        neo_phys_ref_t b;
        logic          cand;
        for (int p = 0; p < 4; p++) begin
            b    = selected[p].src[0];
            cand = own_sel_v[p] && p >= 2 && !rr_kill[p] && !src_ok[p][0] && src_ok[p][1] && l2l_load(selected[p]);
            rr_l2lp[p] = cand && partner_ref(b) && pair_wake_valid_i[6] && tag_eq(pair_wake_i[6], b);
            rr_l2l[p]  = rr_l2lp[p] || (cand && b.index[8:7] == 2'(CLUSTER_ID) && load_wake_valid_i &&
                wakes(load_wake_bits_i) && tag_eq(load_wake_bits_i, b));
        end
    end

    always_comb begin
        for (int p = 0; p < 4; p++) begin
            rr_csrc[p]   = {!src_ok[p][1], !(src_ok[p][0] || rr_l2l[p])};
            rr_cancel[p] = selected_valid[p] && !rr_kill[p] && rr_csrc[p] != 0;
            rr_done[p]   = selected_valid[p] && !rr_cancel[p];
        end
    end

    // ========== RR -> EX ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 4; p++) begin
                ex_v_q[p]    <= 0;
                ex_cls_q[p]  <= '0;
                ex_l2l_q[p]  <= 0;
                ex_l2lp_q[p] <= 0;
            end
        else
            for (int p = 0; p < 4; p++) begin
                ex_v_q[p]    <= rr_done[p] && !rr_kill[p];
                ex_cls_q[p]  <= rr_cls[p];
                ex_l2l_q[p]  <= rr_l2l[p];
                ex_l2lp_q[p] <= rr_l2lp[p];
            end
    end

    // operand capture: the newest copy wins only where the bypass at EX does not apply (all copies are equal)
    always_comb begin
        neo_phys_ref_t s;
        for (int p = 0; p < 4; p++)
            for (int k = 0; k < 2; k++) begin
                s             = selected[p].src[k];
                ex_data[p][k] = '0;
                if(remote_ref(s)) begin
                    ex_data[p][k] = rm_data[rdi(p, k)];
                    for (int w = 0; w < 16; w++)
                        if(w / 4 != CLUSTER_ID && wlane_valid_i[w] && tag_eq(wlane_dst_i[w], s)) ex_data[p][k] = wlane_data_i[w];
                end
                else if(!is_zero(s)) begin
                    ex_data[p][k] = rd_data[rdi(p, k)];
                    for (int w = 0; w < 4; w++) if(wp_fast[w] && tag_eq(wp[w].dst, s)) ex_data[p][k] = wp[w].data[63:0];
                end
            end
    end

    always_ff @(posedge clk_i) begin
        for (int p = 0; p < 4; p++) begin
            ex_q[p]                <= '0;
            ex_q[p].op             <= selected[p];
            ex_q[p].op.bypass_hint <= '0;
            for (int k = 0; k < 2; k++) ex_q[p].operand[k] <= ex_data[p][k];
        end
    end

    always_ff @(posedge clk_i) begin
        for (int p = 0; p < 4; p++) for (int k = 0; k < 2; k++) ex_sel_q[p][k] <= ex_sel_d[p][k];
    end

    always_ff @(posedge clk_i) begin
        ex_y0_q <= seq_younger(mrr_sel[0].id.arch.seq, mrr_sel[1].id.arch.seq);
        pt_y1_q <= seq_younger(mexe[1].op.id.arch.seq, mexe[0].op.id.arch.seq);
    end

    // ========== EX ==========
    // L2L: the producer's LS1 confirm arrives now (direct confirm, this cluster's or the partner's): its result register
    // holds the base in the next cycle, when this load is in LS0. Without it the load goes back to its queue entry.
    always_comb
        for (int p = 0; p < 4; p++) begin
            neo_phys_ref_t b;
            logic          killed;
            b           = ex_q[p].op.src[0];
            killed      = killed_harts(ex_q[p].op.id.arch, ctrl_flush_i, ctrl_flush_valid_i);
            l2l_conf[p] = (ex_l2lp_q[p])? (pair_avail_valid_i[4] && tag_eq(pair_avail_i[4], b)) :
                (load_confirm_valid_i && wakes(load_confirm_bits_i) && tag_eq(load_confirm_bits_i, b));
            l2l_ex_done[p]   = ex_v_q[p] && ex_l2l_q[p] && (l2l_conf[p] || killed);
            l2l_ex_cancel[p] = ex_v_q[p] && ex_l2l_q[p] && !l2l_conf[p] && !killed;
        end

    // ========== EX: Bypass ==========
    always_comb begin
        for (int p = 0; p < 4; p++) begin
            execute[p] = ex_q[p];
            for (int k = 0; k < 2; k++)
                case (ex_sel_q[p][k])
                    4'd1: execute[p].operand[k] = alu_res[0].data[63:0];
                    4'd2: execute[p].operand[k] = alu_res[1].data[63:0];
                    4'd3: execute[p].operand[k] = mul_res.data[63:0];
                    4'd4: execute[p].operand[k] = e0_q.data[63:0];
                    4'd5: execute[p].operand[k] = external_result_bits_i[0].data[63:0];
                    4'd6: execute[p].operand[k] = pair_data_i[0];
                    4'd7: execute[p].operand[k] = pair_data_i[1];
                    4'd8: execute[p].operand[k] = pair_data_i[2];
                    4'd9: execute[p].operand[k] = pair_data_i[3];
                    4'd10: execute[p].operand[k] = pair_data_i[4];
                    default: ;
                endcase
        end
    end

    // ========== EX: To Units ==========
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            execute_valid[p] = ex_v_q[p];
            execute_ready[p] = 1;
            alu_v[p]         = ex_fast[p];
            mq_push[p][0]    = mex_v[p] && mex_cls[p][C_MEM];
            sq_push[p][0]    = ex_v_q[p] && ex_cls_q[p][C_SYS];
            bq_push[p]       = ex_v_q[p] && ex_cls_q[p][C_BR];
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            load_valid_o[p]       = ldp_v_q[p];
            load_bits_o[p]        = (ldp_v_q[p])? ldp_q[p] : '0;
            load_l2l_o[p]         = ldp_v_q[p] && ldp_l2l_q[p];
            load_l2l_partner_o[p] = ldp_v_q[p] && ldp_l2lp_q[p];
        end
    end

    // the cycle parity gives the multiplier and the divider to one slot at a time
    assign mul_v  = (ex_v_q[0] && ex_cls_q[0][C_MUL]) || (ex_v_q[1] && ex_cls_q[1][C_MUL]);
    assign mul_in = (ex_v_q[1] && ex_cls_q[1][C_MUL])? execute[1] : execute[0];
    assign div_v  = (ex_v_q[0] && ex_cls_q[0][C_DIV]) || (ex_v_q[1] && ex_cls_q[1][C_DIV]);
    assign div_in = (ex_v_q[1] && ex_cls_q[1][C_DIV])? execute[1] : execute[0];

    // the memory operation of slot q in EX: its memory side's if there is one, else its ALU side's (the queue grants a
    // memory-class operation on one side per cycle)
    always_comb
        for (int q = 0; q < 2; q++) begin
            int m;
            m                 = (ex_v_q[2+q])? 2 + q : q;
            mex_v[q]          = ex_v_q[m];
            mex_cls[q]        = ex_cls_q[m];
            mexe[q]           = execute[m];
            mex_l2l[q]        = ex_l2l_q[m];
            mex_l2lp[q]       = ex_l2lp_q[m];
            mex_l2l_cancel[q] = l2l_ex_cancel[m];
        end

    for (genvar p = 0; p < 2; p++) begin : g_alu
        neo_int_alu u_alu (
            .clk_i,
            .rst_ni,
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o (quiet[2+p]),
            .init_done_o      (init[2+p]),
            .ctrl_flush_i,
            .ctrl_flush_valid_i,
            .ctrl_flush_ack_o (acks[2+p]),
            .execute_valid_i  (alu_v[p]),
            .execute_bits_i   (execute[p]),
            .execute_ready_o  (),
            .result_valid_o   (alu_out_v[p]),
            .result_bits_o    (alu_res[p]),
            .result_ready_i   (1'b1)
        );
    end

    neo_int_mul u_mul ( //shared by 2 slots
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o (quiet[4]),
        .init_done_o      (init[4]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o (acks[4]),
        .execute_valid_i  (mul_v),
        .execute_ready_o  (),
        .execute_bits_i   (mul_in),
        .result_valid_o   (mul_out_v),
        .result_ready_i   (1'b1),
        .result_bits_o    (mul_res)
    );

    neo_int_div u_div ( //one div, 慢慢跑
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o (quiet[5]),
        .init_done_o      (init[5]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o (acks[5]),
        .execute_valid_i  (div_v),
        .execute_ready_o  (),
        .execute_bits_i   (div_in),
        .result_valid_o   (div_out_v),
        .result_ready_i   (div_take),
        .result_bits_o    (div_res)
    );

    // ========== Branches (resolved in EX) ==========
    // The ALU writes the link value and completes the branch on the slot's lane. A mispredicted branch leaves a redirect
    // one cycle after EX (no ready: recovery keeps the oldest per hart) and completes with redirect_wait, so the ROB does
    // not let anything younger retire before its cut is installed. The predictor update queues for the frontend in an
    // entry the grant reserved.
    for (genvar p = 0; p < 2; p++) begin : g_branch
        logic br_live;
        always_comb begin
            neo_uop_t op;
            op        = execute[p].op;
            br_out[p] = branch_outcome(op, execute[p].operand[0], execute[p].operand[1]);
            br_live   = ex_v_q[p] && ex_cls_q[p][C_BR] &&
                !killed_harts(op.id.arch, ctrl_flush_i, ctrl_flush_valid_i);
            bq_in[p]                      = '0;
            bq_in[p].op.id                = op.id;
            bq_in[p].send                 = br_live && !br_out[p].illegal && !(br_out[p].taken && br_out[p].target[0]);
            bq_in[p].update.id            = op.id.arch;
            bq_in[p].update.pc            = op.pc;
            bq_in[p].update.target        = br_out[p].target;
            bq_in[p].update.taken         = br_out[p].taken;
            bq_in[p].update.mispredict    = br_out[p].mispredict;
            bq_in[p].update.history_token = op.history_token;
            bq_in[p].update.kind          = neo_predictor_pkg::branch_kind(op.insn, op.length_bytes);
            bq_in[p].update.indirect      = op.insn[6:0] == 7'h67;
        end
        always_ff @(posedge clk_i or negedge rst_ni)
            if(!rst_ni) begin
                rd_v_q[p]    <= 0;
                br_wait_q[p] <= 0;
            end
            else begin
                rd_v_q[p]    <= br_live && br_out[p].mispredict;
                br_wait_q[p] <= br_live && br_out[p].mispredict;
            end
        always_ff @(posedge clk_i)
            if(ex_v_q[p] && ex_cls_q[p][C_BR]) begin
                rd_q[p].id                      <= execute[p].op.id.arch;
                rd_q[p].target                  <= br_out[p].successor;
                rd_q[p].kill_equal              <= 0;
                rd_q[p].reason                  <= NEO_FLUSH_REASON_BRANCH;
                rd_q[p].predictor.history_token <= execute[p].op.history_token;
                rd_q[p].predictor.pc            <= execute[p].op.pc;
                rd_q[p].predictor.branch        <= 1;
                rd_q[p].predictor.taken         <= br_out[p].taken;
                rd_q[p].predictor.kind          <= bq_in[p].update.kind;
            end
        assign redirect_valid_o[p] = rd_v_q[p];
        assign redirect_bits_o[p]  = (rd_v_q[p])? rd_q[p] : '0;
    end

    assign bq_push_tag[0] = 1'b0;
    assign bq_push_tag[1] = 1'b1;
    neo_exec_fifo #(
        .T     (branch_update_entry_t),
        .DEPTH (BQ),
        .NPUSH (2)
    ) u_bq (
        .clk_i,
        .rst_ni,
        .flush_i       (ctrl_flush_i),
        .flush_valid_i (ctrl_flush_valid_i),
        .push_valid_i  (bq_push),
        .push_bits_i   (bq_in),
        .push_tag_i    (bq_push_tag),
        .pop_valid_o   (bq_pv),
        .pop_bits_o    (bq_head),
        .pop_tag_o     (),
        .pop_ready_i   (update_ready_i || !bq_head.send),
        .freed_o       (bq_freed),
        .freed_dead_o  (),
        .freed_tag_o   (),
        .occupied_o    (bq_occ),
        .blocked_o     (bq_blk)
    );
    assign update_valid_o = bq_pv && bq_head.send;
    assign update_bits_o  = (update_valid_o)? bq_head.update : '0;
    assign init[6]        = 1;
    assign quiet[6]       = '1;
    assign acks[6]        = '1;

    // memory operations: the address is computed in EX and the queue head is the memory port (one register)
    for (genvar p = 0; p < 2; p++) begin : g_agu
        neo_mem_op_t      mem_op[0:0];
        neo_scalar_exec_t sys_op[0:0];
        logic             zero_tag[0:0];
        assign agu_op[p]   = agu(mexe[p]);
        assign mem_op[0]   = agu_op[p];
        assign sys_op[0]   = execute[p];
        assign zero_tag[0] = 1'b0;
        neo_exec_fifo #(
            .T     (neo_mem_op_t),
            .DEPTH (MQ),
            .NPUSH (1)
        ) u_mq (
            .clk_i,
            .rst_ni,
            .flush_i       (ctrl_flush_i),
            .flush_valid_i (ctrl_flush_valid_i),
            .push_valid_i  (mq_push[p]),
            .push_bits_i   (mem_op),
            .push_tag_i    (zero_tag),
            .pop_valid_o   (mq_pv[p]),
            .pop_bits_o    (memory_bits_o[p]),
            .pop_tag_o     (),
            .pop_ready_i   (memory_ready_i[p]),
            .freed_o       (mq_freed[p]),
            .freed_dead_o  (),
            .freed_tag_o   (),
            .occupied_o    (mq_occ[p]),
            .blocked_o     (mq_blk[p])
        );
        assign memory_valid_o[p] = mq_pv[p];
        neo_exec_fifo #(
            .DEPTH (SQ),
            .NPUSH (1)
        ) u_sq (
            .clk_i,
            .rst_ni,
            .flush_i       (ctrl_flush_i),
            .flush_valid_i (ctrl_flush_valid_i),
            .push_valid_i  (sq_push[p]),
            .push_bits_i   (sys_op),
            .push_tag_i    (zero_tag),
            .pop_valid_o   (sq_pv[p]),
            .pop_bits_o    (sq_head[p]),
            .pop_tag_o     (),
            .pop_ready_i   (system_ready_i[p]),
            .freed_o       (sq_freed[p]),
            .freed_dead_o  (),
            .freed_tag_o   (),
            .occupied_o    (sq_occ[p]),
            .blocked_o     (sq_blk[p])
        );
        assign system_valid_o[p] = sq_pv[p];
        assign system_bits_o[p]  = sq_head[p];
    end
    assign init[7]                    = 1;
    assign quiet[7]                   = '1;
    assign acks[7]                    = '1;

    // ========== W: Write Lanes ==========
    // shared lane: the multiplier's fixed slot first, then the divider
    assign div_take                   = div_out_v && !mul_out_v;

    // external lane 0 is registered as it arrives; lanes 1..3 go through one-entry skid registers into lane 4
    assign external_result_ready_o[0] = init_done_o && ecred0_q != 0;

    //rr pick one of lane 1..3
    always_comb begin
        int l;
        e1_move = 0;
        for (int i = 1; i < 4; i++) sk_mv[i] = 0;
        for (int off = 0; off < 3; off++) begin
            l = 1 + (int'(e1_rr_q) + off) % 3;
            if(ecred1_q != 0 && !e1_move && sk_v_q[l[1:0]]) begin
                sk_mv[l[1:0]] = 1;
                e1_move       = 1;
            end
        end
    end

    always_comb begin
        for (int l = 1; l < 4; l++) external_result_ready_o[l] = init_done_o && (!sk_v_q[l] || sk_mv[l]);
    end

    always_comb begin
        for (int l = 0; l < 4; l++) ext_fire[l] = external_result_valid_i[l] && external_result_ready_o[l];
    end

    always_comb begin
        wp_v[0] = alu_out_v[0];
        wp[0]   = alu_res[0];
        wp_v[1] = alu_out_v[1];
        wp[1]   = alu_res[1];
        wp_v[2] = mul_out_v || div_take;
        wp[2]   = (mul_out_v)? mul_res : div_res;
        wp_v[3] = e0_v_q;
        wp[3]   = e0_q;
        wp_v[4] = e1_v_q;
        wp[4]   = e1_q;
    end

    // Wakeup and bypass of a lane come from its registered result alone. The register file's version check is left
    // out: a result whose register was reallocated belongs to a killed operation, whose consumers are killed too, and
    // the version in every source tag keeps it from matching a live consumer. The register write and the ready
    // table's wakeup (network_wakeup_*) keep the full check.
    always_comb begin
        for (int w = 0; w < NWP; w++) begin
            wp_needs[w] = wp_v[w] && !is_zero(wp[w].dst) && wp[w].status == NEO_STATUS_OK && !wp[w].fault.valid;
            wp_fast[w]  = wp_needs[w] && wp[w].byte_enable == 32'hff && wakes(wp[w].dst);
        end
    end

    // ========== Register File ==========
    for (genvar w = 0; w < NWP; w++) assign prf_write_valid[w] = wp_needs[w];
    // without the network every source is local and nothing reads this register file from outside (the bank ports carry
    // the vector unit's reads)
    for (genvar b = 0; b < 6; b++) assign bank_valid[b] = bank_request_valid_i[b];

    neo_int_prf #(
        .CLUSTER_ID (CLUSTER_ID),
        .NWP        (NWP),
        .GR         (4 * NRP)
    ) u_prf (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o      (quiet[8]),
        .init_done_o           (init[8]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o      (acks[8]),
        .allocate_valid_i,
        .allocate_bits_i,
        .probe_i               (probe),
        .probe_ready_o         (local_probe_ready),
        .read_ref_i            (prf_ref),
        .read_data_o           (prf_data),
        .read_hit_o            (prf_hit),
        .write_valid_i         (prf_write_valid),
        .write_bits_i          (wp),
        .write_status_o        (wp_status),
        .write_wake_o          (wp_wake),
        .bank_valid_i          (bank_valid),
        .bank_ready_o          (bank_request_ready_o),
        .bank_bits_i           (bank_request_bits_i),
        .bank_response_valid_o (bank_response_valid_o),
        .bank_response_ready_i (bank_response_ready_i),
        .bank_response_bits_o  (bank_response_bits_o)
    );

    // ========== Completions ==========
    always_comb begin
        for (int w = 0; w < NWP; w++) begin
            wp_st[w] = (wp_needs[w])? wp_status[w] : wp[w].status;
            if(killed_harts(wp[w].id.arch, ctrl_flush_i, ctrl_flush_valid_i)) wp_st[w] = NEO_STATUS_CANCELED;
        end
    end

    assign shared_own = (mul_out_v)? msh_own_q[2] : div_own_q;

    //slot queue: 0 alu, 1 shared lane
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            cf_push[p][0]               = wp_v[p];
            cf_bits[p][0]               = completion(wp[p], wp_st[p]);
            cf_bits[p][0].redirect_wait = br_wait_q[p] && wp_st[p] == NEO_STATUS_OK;
            cf_tag[p][0]                = '0;
            cf_push[p][1]               = wp_v[2] && shared_own == 1'(p);
            cf_bits[p][1]               = completion(wp[2], wp_st[2]);
            cf_tag[p][1]                = '0;
        end
    end

    //external lane queues
    always_comb begin
        ce0_push[0] = wp_v[3];
        ce0_bits[0] = completion(wp[3], wp_st[3]);
        ce0_tag[0]  = '0;
        ce1_push[0] = wp_v[4];
        ce1_bits[0] = completion(wp[4], wp_st[4]);
        ce1_tag[0]  = e1_lane_q;
    end

    // result observations (every integer result once), in the order of the slot's completion queue
    for (genvar p = 0; p < 2; p++) begin : g_event
        logic        ev_push[0:1];
        neo_result_t ev_bits[0:1];
        assign ev_push[0] = cf_push[p][0];
        assign ev_bits[0] = wp[p];
        assign ev_push[1] = cf_push[p][1];
        assign ev_bits[1] = wp[2];
        neo_event_fifo #(
            .DEPTH (CQ),
            .NPUSH (2)
        ) u_event (
            .clk_i,
            .rst_ni,
            .push_valid_i (ev_push),
            .push_bits_i  (ev_bits),
            .pop_valid_o  (result_event_valid_o[p]),
            .pop_bits_o   (result_event_bits_o[p])
        );
    end

    for (genvar p = 0; p < 2; p++) begin : g_cf
        neo_completion_fifo #(
            .DEPTH (CQ),
            .NPUSH (2)
        ) u_cf (
            .clk_i,
            .rst_ni,
            .flush_i       (ctrl_flush_i),
            .flush_valid_i (ctrl_flush_valid_i),
            .push_valid_i  (cf_push[p]),
            .push_bits_i   (cf_bits[p]),
            .push_tag_i    (cf_tag[p]),
            .pop_valid_o   (cf_pv[p]),
            .pop_bits_o    (cf_head[p]),
            .pop_tag_o     (cf_head_tag[p]),
            .pop_ready_i   (complete_ready_i[4+p]),
            .occupied_o    (cf_occ[p]),
            .blocked_o     (cf_blk[p])
        );
        assign cf_pop[p] = cf_pv[p] && complete_ready_i[4+p];
    end

    neo_completion_fifo #(
        .DEPTH (EQ0),
        .NPUSH (1)
    ) u_ce0 (
        .clk_i,
        .rst_ni,
        .flush_i       (ctrl_flush_i),
        .flush_valid_i (ctrl_flush_valid_i),
        .push_valid_i  (ce0_push),
        .push_bits_i   (ce0_bits),
        .push_tag_i    (ce0_tag),
        .pop_valid_o   (ce0_pv),
        .pop_bits_o    (ce0_head),
        .pop_tag_o     (ce0_head_tag),
        .pop_ready_i   (complete_ready_i[0] && !p0_ce1),
        .occupied_o    (ce0_occ),
        .blocked_o     (ce0_blk)
    );
    // completion port 0 carries lane 0 and the terminal completions of lanes 2 and 3 (memory/CSR/FP results routed to
    // this cluster), alternating when both wait
    // A completion offered on port 0 and not taken stays offered: the port keeps its source while that source still holds
    // the entry (a flush may remove it), even if the other source fills meanwhile.
    assign ce1_to0            = ce1_pv && ce1_head.kind != NEO_COMPLETION_KIND_PART && ce1_head_tag != 2'd1;
    assign p0_ce1             = (p0_hold_q && (p0_hold_ce1_q ? ce1_to0 : ce0_pv))? p0_hold_ce1_q : ce1_to0 && (!ce0_pv || p0_rr_q);
    assign ce0_pop            = ce0_pv && !p0_ce1 && complete_ready_i[0];
    assign load_lane_credit_o = ce0_pop;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                         p0_rr_q <= 0;
        else if(complete_ready_i[0] && (ce0_pv || ce1_to0)) p0_rr_q <= !p0_ce1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            p0_hold_q     <= 0;
            p0_hold_ce1_q <= 0;
        end
        else begin
            p0_hold_q     <= (ce0_pv || ce1_to0) && !complete_ready_i[0];
            p0_hold_ce1_q <= p0_ce1;
        end
    end

    // lanes 1..3: a PART completion of lane 1 leaves on ext_part (PARTs of lanes 2/3 have no consumer)
    assign ce1_part  = ce1_head.kind == NEO_COMPLETION_KIND_PART;
    assign ce1_ready = (ce1_part)? (ce1_head_tag != 2'd1 || ext_part_ready_i) :
        (ce1_head_tag == 2'd1 ? complete_ready_i[1] : p0_ce1 && complete_ready_i[0]);

    neo_completion_fifo #(
        .DEPTH (EQ),
        .NPUSH (1)
    ) u_ce1 (
        .clk_i,
        .rst_ni,
        .flush_i       (ctrl_flush_i),
        .flush_valid_i (ctrl_flush_valid_i),
        .push_valid_i  (ce1_push),
        .push_bits_i   (ce1_bits),
        .push_tag_i    (ce1_tag),
        .pop_valid_o   (ce1_pv),
        .pop_bits_o    (ce1_head),
        .pop_tag_o     (ce1_head_tag),
        .pop_ready_i   (ce1_ready),
        .occupied_o    (ce1_occ),
        .blocked_o     (ce1_blk)
    );
    assign ce1_pop = ce1_pv && ce1_ready;

    always_comb begin
        for (int c = 0; c < 16; c++) begin
            complete_valid_o[c] = 0;
            complete_bits_o[c]  = '0;
        end
        complete_valid_o[0] = ce0_pv || ce1_to0;
        complete_bits_o[0]  = (p0_ce1)? ce1_head : ce0_head;
        for (int p = 0; p < 2; p++) begin
            complete_valid_o[4+p] = cf_pv[p];
            complete_bits_o[4+p]  = cf_head[p];
        end
        if(ce1_pv && !ce1_part && ce1_head_tag == 2'd1) begin
            complete_valid_o[1] = 1;
            complete_bits_o[1]  = ce1_head;
        end
    end

    assign ext_part_valid_o = ce1_pv && ce1_part && ce1_head_tag == 2'd1;
    assign ext_part_bits_o  = (ext_part_valid_o)? ce1_head : '0;

    // ========== Register Wakeups To Other Clusters ==========
    //0 ext0, 1 ext1~3, 2 shared, 4 5 alu, 3 6 7 not use
    always_comb begin
        int src;
        for (int w = 0; w < 8; w++) begin
            case (w)
                0: src = 3;
                1: src = 4;
                2: src = 2;
                4: src = 0;
                5: src = 1;
                default: src = -1;
            endcase
            network_wakeup_valid_o[w] = 0;
            network_wakeup_bits_o[w]  = '0;
            if(src >= 0 && wp_wake[src]) begin
                network_wakeup_valid_o[w]         = 1;
                network_wakeup_bits_o[w].physical = wp[src].dst;
                network_wakeup_bits_o[w].producer = wp[src].id;
            end
        end
    end

    // ========== Fixed-Latency Load Wakeup ==========
    // Everything here starts at registers (the EX stage, the load ports, the unit's backlog count); the flush only gates
    // the wakeup's valid.
    //   LS0 now:  a waiting load if there is one, else the older load on the ports
    //   LS0 next: more than one waiting  -> not known here (LS0's own wakeup, lane 6, covers it)
    //             one waiting            -> the first load on the ports (it is staged now); none there: the older in EX
    //             none waiting           -> the port load the unit leaves now (the younger of two); else the older in EX
    // Two loads of different harts are served alternately by the unit: not predicted.
    always_comb begin
        for (int q = 0; q < 2; q++) begin
            ex_ld[q] = mex_v[q] && mex_cls[q][C_LD] && !mex_l2l_cancel[q];
            ex_wk[q] = wakes(mexe[q].op.dst) && !killed_harts(mexe[q].op.id.arch, ctrl_flush_i, ctrl_flush_valid_i);
            pt_wk[q] = wakes(ldp_q[q].op.dst) && !killed_harts(ldp_q[q].op.id.arch, ctrl_flush_i, ctrl_flush_valid_i);
        end
    end

    // the older of the two loads in EX; the younger of the two on the ports
    always_comb begin
        ex_same   = mexe[0].op.id.arch.hart == mexe[1].op.id.arch.hart;
        pt_same   = ldp_q[0].op.id.arch.hart == ldp_q[1].op.id.arch.hart;
        ex_first  = (ex_ld[0] && ex_ld[1])? ex_y0_q : ex_ld[1];
        port_any  = ldp_v_q[0] || ldp_v_q[1];
        port_both = ldp_v_q[0] && ldp_v_q[1];
    end

    always_comb begin
        from_port = 0;
        port_sel  = 0;
        if(load_backlog_i == 2'd1) begin
            from_port = port_any;
            port_sel  = !ldp_v_q[0];
        end
        else if(load_backlog_i == 2'd0 && port_both) begin
            from_port = 1;
            port_sel  = pt_y1_q;
        end
    end

    always_comb begin
        lew_none = 0;
        if(load_backlog_i >= 2'd2)                                lew_none = 1;
        if(load_backlog_i == 2'd0 && port_both && !pt_same)       lew_none = 1;
        if(!from_port && ex_ld[0] && ex_ld[1] && !ex_same)        lew_none = 1;
    end

    always_comb begin
        if(from_port) begin
            lew_d   = ldp_q[port_sel].op.dst;
            lew_v_d = !lew_none && pt_wk[port_sel];
        end
        else begin
            lew_d   = mexe[ex_first].op.dst;
            lew_v_d = !lew_none && (ex_ld[0] || ex_ld[1]) && ex_wk[ex_first];
        end
    end

    // ========== Credits / Sequencing State ==========
    //-1 at grant, +1 when canceled or done
    always_comb begin
        for (int p = 0; p < 4; p++) back[p] = selected_valid[p] && (rr_cancel[p] || rr_kill[p]);
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            cred_d[p] = cred_q[p];
            if(g_v[p] && |(g_cls[p] & NEEDS_COMPLETION))   cred_d[p] = cred_d[p] - 1'b1;
            if(back[p] && |(rr_cls[p] & NEEDS_COMPLETION)) cred_d[p] = cred_d[p] + 1'b1;
            if(cf_pop[p])                                  cred_d[p] = cred_d[p] + 1'b1;
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            mcred_d[p] = mcred_q[p];
            if(g_v[p] && g_cls[p][C_MEM])       mcred_d[p] = mcred_d[p] - 1'b1;
            if(back[p] && rr_cls[p][C_MEM])     mcred_d[p] = mcred_d[p] + 1'b1;
            if(mq_freed[p])                     mcred_d[p] = mcred_d[p] + 1'b1;
            if(m_g_v[p] && m_g_cls[p][C_MEM])   mcred_d[p] = mcred_d[p] - 1'b1;
            if(back[2+p] && rr_cls[2+p][C_MEM]) mcred_d[p] = mcred_d[p] + 1'b1;
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            scred_d[p] = scred_q[p];
            if(g_v[p] && g_cls[p][C_SYS])   scred_d[p] = scred_d[p] - 1'b1;
            if(back[p] && rr_cls[p][C_SYS]) scred_d[p] = scred_d[p] + 1'b1;
            if(sq_freed[p])                 scred_d[p] = scred_d[p] + 1'b1;
        end
    end

    //branch queue is shared by 2 slots
    always_comb begin
        bcred_d = bcred_q;
        for (int p = 0; p < 2; p++) begin
            if(g_v[p] && g_cls[p][C_BR])   bcred_d = bcred_d - 1'b1;
            if(back[p] && rr_cls[p][C_BR]) bcred_d = bcred_d + 1'b1;
        end
        if(bq_freed) bcred_d = bcred_d + 1'b1;
    end

    always_comb begin
        ecred0_d = ecred0_q;
        if(ext_fire[0]) ecred0_d = ecred0_d - 1'b1;
        if(ce0_pop)     ecred0_d = ecred0_d + 1'b1;
    end

    always_comb begin
        ecred1_d = ecred1_q;
        if(e1_move) ecred1_d = ecred1_d - 1'b1;
        if(ce1_pop) ecred1_d = ecred1_d + 1'b1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int p = 0; p < 2; p++) begin
                cred_q[p]  <= 4'(CQ);
                mcred_q[p] <= 4'(MQ);
                scred_q[p] <= 4'(SQ);
            end
            bcred_q  <= 4'(BQ);
            ecred0_q <= 4'(EQ0);
            ecred1_q <= 4'(EQ);
        end
        else begin
            for (int p = 0; p < 2; p++) begin
                cred_q[p]  <= cred_d[p];
                mcred_q[p] <= mcred_d[p];
                scred_q[p] <= scred_d[p];
            end
            bcred_q  <= bcred_d;
            ecred0_q <= ecred0_d;
            ecred1_q <= ecred1_d;
        end
    end

    // ========== Mul / Div ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) par_q <= 0;
        else        par_q <= !par_q;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) div_free_q <= 1;
        else begin
            for (int p = 0; p < 2; p++) begin
                if(g_v[p] && g_cls[p][C_DIV])   div_free_q <= 0;
                if(back[p] && rr_cls[p][C_DIV]) div_free_q <= 1;
            end
            if(div_take) div_free_q <= 1;
        end
    end

    // multiplier shadow pipeline: destination and owning slot of each stage (fixed three-cycle latency)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 3; i++) msh_v_q[i] <= 0;
        else begin
            msh_v_q[0] <= mul_v;
            msh_v_q[1] <= msh_v_q[0];
            msh_v_q[2] <= msh_v_q[1];
        end
    end

    always_ff @(posedge clk_i) begin
        msh_dst_q[0] <= mul_in.op.dst;
        msh_dst_q[1] <= msh_dst_q[0];
        msh_dst_q[2] <= msh_dst_q[1];
    end

    always_ff @(posedge clk_i) begin
        msh_own_q[0] <= ex_v_q[1] && ex_cls_q[1][C_MUL];
        msh_own_q[1] <= msh_own_q[0];
        msh_own_q[2] <= msh_own_q[1];
    end

    always_ff @(posedge clk_i) begin
        if(div_v) div_own_q <= ex_v_q[1] && ex_cls_q[1][C_DIV];
    end

    // ========== Load Port ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int q = 0; q < 2; q++) begin
                ldp_v_q[q]    <= 0;
                ldp_l2l_q[q]  <= 0;
                ldp_l2lp_q[q] <= 0;
            end
        else
            for (int q = 0; q < 2; q++) begin
                ldp_v_q[q]    <= ex_ld[q] && !(mex_l2l[q] && !(ex_v_q[2+q] ? l2l_conf[2+q] : l2l_conf[q]));
                ldp_l2l_q[q]  <= mex_l2l[q];
                ldp_l2lp_q[q] <= mex_l2lp[q];
            end
    end

    always_ff @(posedge clk_i) begin
        for (int q = 0; q < 2; q++) if(mex_v[q] && mex_cls[q][C_LD]) ldp_q[q] <= agu_op[q];
    end

    // ========== Load Confirm / Wake ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            lc_v_q  <= 0;
            lew_v_q <= 0;
        end
        else begin
            lc_v_q  <= load_confirm_valid_i && wakes(load_confirm_bits_i);
            lew_v_q <= lew_v_d;
        end
    end

    always_ff @(posedge clk_i) begin
        lc_q  <= load_confirm_bits_i;
        lew_q <= lew_d;
    end

    // ========== External Lanes ==========
    //lane 0
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) e0_v_q <= 0;
        else        e0_v_q <= ext_fire[0];
    end

    always_ff @(posedge clk_i) begin
        if(ext_fire[0]) e0_q <= external_result_bits_i[0];
    end

    //lane 1..3 -> skid -> e1
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int l = 1; l < 4; l++) sk_v_q[l] <= 0;
        else
            for (int l = 1; l < 4; l++) begin
                if(ext_fire[l])   sk_v_q[l] <= 1;
                else if(sk_mv[l]) sk_v_q[l] <= 0;
            end
    end

    always_ff @(posedge clk_i) begin
        for (int l = 1; l < 4; l++) if(ext_fire[l]) sk_q[l] <= external_result_bits_i[l];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) e1_v_q <= 0;
        else        e1_v_q <= e1_move;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) e1_rr_q <= 0;
        else        for (int l = 1; l < 4; l++) if(sk_mv[l]) e1_rr_q <= 2'(l % 3);
    end

    always_ff @(posedge clk_i) begin
        for (int l = 1; l < 4; l++)
            if(sk_mv[l]) begin
                e1_q      <= sk_q[l];
                e1_lane_q <= 2'(l);
            end
    end

    // ========== Flush / Quiescence ==========
    //killed one still here, hold the ack
    // a killed load on the load port is dropped there in this cycle
    always_comb begin
        local_blocked = mq_blk[0] | mq_blk[1] | sq_blk[0] | sq_blk[1] | bq_blk | cf_blk[0] | cf_blk[1] | ce0_blk | ce1_blk;
        for (int p = 0; p < 4; p++) begin
            if(rr_kill[p]) local_blocked[selected[p].id.arch.hart] = 1;
            if(ex_v_q[p] && killed_harts(ex_q[p].op.id.arch, ctrl_flush_i, ctrl_flush_valid_i)) local_blocked[ex_q[p].op.id.arch.hart] = 1;
        end
        for (int p = 0; p < 2; p++)
            if(ldp_v_q[p] && killed_harts(ldp_q[p].op.id.arch, ctrl_flush_i, ctrl_flush_valid_i)) local_blocked[ldp_q[p].op.id.arch.hart] = 1;
        for (int l = 1; l < 4; l++)
            if(sk_v_q[l] && sk_q[l].status != NEO_STATUS_CANCELED && killed_harts(sk_q[l].id.arch, ctrl_flush_i, ctrl_flush_valid_i))
                local_blocked[sk_q[l].id.arch.hart] = 1;
    end

    //anything still here, not quiet
    always_comb begin
        local_occupied = mq_occ[0] | mq_occ[1] | sq_occ[0] | sq_occ[1] | bq_occ | cf_occ[0] | cf_occ[1] | ce0_occ | ce1_occ;
        for (int p = 0; p < 4; p++) begin
            if(selected_valid[p]) local_occupied[selected[p].id.arch.hart] = 1;
            if(ex_v_q[p])         local_occupied[ex_q[p].op.id.arch.hart]  = 1;
        end
        for (int p = 0; p < 2; p++) begin
            if(rd_v_q[p])  local_occupied[rd_q[p].id.hart]          = 1;
            if(ldp_v_q[p]) local_occupied[ldp_q[p].op.id.arch.hart] = 1;
        end
        if(e0_v_q) local_occupied[e0_q.id.arch.hart] = 1;
        if(e1_v_q) local_occupied[e1_q.id.arch.hart] = 1;
        for (int l = 1; l < 4; l++) if(sk_v_q[l])                  local_occupied[sk_q[l].id.arch.hart]                   = 1;
        for (int l = 0; l < 4; l++) if(external_result_valid_i[l]) local_occupied[external_result_bits_i[l].id.arch.hart] = 1;
    end

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (local_blocked),
        .ack_o     (local_ack)
    );

    always_comb begin
        init_done_o = 1;
        for (int m = 0; m < 9; m++) init_done_o &= init[m];
    end

    always_comb begin
        ctrl_flush_ack_o = local_ack;
        for (int m = 0; m < 9; m++) ctrl_flush_ack_o &= acks[m];
    end

    always_comb begin
        ctrl_quiescent_o = ctrl_quiesce_req_i & ~local_occupied;
        for (int m = 0; m < 9; m++) ctrl_quiescent_o &= quiet[m];
    end
`ifndef SYNTHESIS
    for (genvar p = 0; p < 2; p++) begin : g_cross_assert
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            !(iq_g_v[p] && cross_g_v[1-p]));
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            !(iq_selected_v[p] && cross_selected_v[1-p]));
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            cross_g_v[p] |-> cross_enable_i && !iq_g_v[1-p] && |(cross_g_cls[p] & allow[1-p] & XCLASS));
        // MEM_SLOT: one memory operation per slot and stage
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            !(selected_valid[2+p] && selected_valid[p] && |(rr_cls[p] & MEM_CLASSES)));
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            !(ex_v_q[2+p] && ex_v_q[p] && |(ex_cls_q[p] & MEM_CLASSES)));
    end
    // ========== Stats / Checks (sim only) ==========
    // +neo_cluster_stats: grants, register-read cancels and remote-source reads per cluster at the end of simulation
    longint unsigned st_grant, st_cancel, st_remote;

    always @(posedge clk_i or negedge rst_ni)
        if(!rst_ni) begin
            st_grant  <= 0;
            st_cancel <= 0;
            st_remote <= 0;
        end
        else begin
            st_grant <= st_grant + longint'(g_v[0]) + longint'(g_v[1]) + longint'(m_g_v[0]) +
                longint'(m_g_v[1]);
            st_cancel <= st_cancel + longint'(rr_cancel[0]) + longint'(rr_cancel[1]) + longint'(rr_cancel[2]) +
                longint'(rr_cancel[3]);
            begin
                longint unsigned n;
                n = 0;
                for (int p = 0; p < 2; p++)
                    for (int k = 0; k < 2; k++) if(rr_done[p] && remote_ref(selected[p].src[k])) n++;
                st_remote <= st_remote + n;
            end
        end
    final
        if($test$plusargs("neo_cluster_stats"))
            $display(
                    "NEO_CLUSTER_STATS cluster=%0d grants=%0d rr_cancels=%0d remote_reads=%0d",
                    CLUSTER_ID,
                    st_grant,
                    st_cancel,
                    st_remote
                );
    // External lanes carry terminal results, except lane 1: the vector subsystem's scalar results are PART publications whose
    // acknowledgment leaves on ext_part_*.
    for (genvar p = 0; p < 4; p++)
        if(p != 1) begin : g_external_terminal
            assert property (@(posedge clk_i) disable iff (!rst_ni)
                external_result_valid_i[p] |-> external_result_bits_i[p].architectural_terminal);
        end
    // the multiplier and divider see at most one operation per cycle; their latency is the one the shadow assumes
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        !(ex_v_q[0] && ex_cls_q[0][C_MUL] && ex_v_q[1] && ex_cls_q[1][C_MUL]));
    assert property (@(posedge clk_i) disable iff (!rst_ni) mul_out_v == msh_v_q[2]);
    // load-wakeup protocol: a confirmed load arrives on lane 0 in the next cycle
    assert property (@(posedge clk_i) disable iff (!rst_ni) lc_v_q &&
                     ecred0_q != 0 |-> external_result_valid_i[0] && tag_eq(external_result_bits_i[0].dst, lc_q))
    else $error("load confirmed for %h but lane 0 does not deliver it", lc_q);
    assert property (@(posedge clk_i) disable iff (!rst_ni) div_v |-> u_div.execute_ready_o);
    for (genvar p = 0; p < 2; p++) begin : g_check_alu
        assert
            property (@(posedge clk_i) disable iff (!rst_ni) alu_v[p] |-> g_alu[p].u_alu.execute_ready_o);
    end
`ifdef NEO_RTL_ASSERTIONS
    // the shared cluster checks see dispatch as a channel that is always ready (it is an event against the free count)
    logic dispatch_ready_o[0:3];
    assign dispatch_ready_o = '{default: 1'b1};
    `include "neo_alu_cluster_checks.svh"
`endif
`endif

endmodule
