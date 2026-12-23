// =====================================================================
// File        : neo_lsu_complex.sv
// Author      : Neo Tsai
// Description : Private integration of the speculative LSU: ingress router, store
//               translation, translation mux, four load pipes, store queue,
//               committed-store buffer, load queue and L1D. It replaces neo_scalar_lsu
//               behind the same architectural interfaces (operation lanes in,
//               completions, load results and head-service responses out) and adds the
//               L1D line/probe channels.
//               Interaction rules enforced here (see docs/RTL_LSU_IMPLEMENTATION.md):
//               * a store's address is offered to the load queue only after the store
//               queue accepted it;
//               * rename publication reserves at most 32 stores and 32 loads per hart
//               until retirement/squash. Each load reserves two LQ footprints, so
//               SQ32/LQ64/FIFO32 cannot be filled by younger operations that exclude
//               an older publisher;
//               * a flush drops killed entries from the load buffers, and killed
//               operations that are still in an offer are drained while the flush is
//               held.
//               Atomics: an AMO/LR/SC is translated like a store, reported PREPARED,
//               and executes only when the ROB head names it AND the committed-store
//               buffer of its hart is empty (so older stores are already in the L1D);
//               the read-modify-write itself runs inside the L1D (see neo_l1d).
//               Non-zero PMA loads/stores are authorized by neo_device_unit at the ROB
//               head. Normal NC uses the coherent line path; only Device IO uses
//               64-bit AXI4. AMOs to Device memory fault. FENCE ordering is provided
//               to the CSR file through store_empty_o.
// Interface   : operation lanes in, completions / load results / head-service
//               responses out, translation, L1D line / probe channels, device and NC
//               paths, vector memory.
// Note        : See docs/RTL_LSU_IMPLEMENTATION.md for the interaction
//               rules.
// =====================================================================
module neo_lsu_complex #(
    parameter int ST_DEPTH          = 32,
    parameter int LD_DEPTH          = 64,
    // load buffer entries per load unit (neo_load_unit RBN): every load of the cluster's ports from arrival until it leaves
    // the hit pipeline; the cluster grants loads against its free entries (load_free_o)
    parameter int LB_DEPTH          = 16,
    parameter bit ENABLE_VEC_CHUNKS = 0,
    // operation lanes (store address / data, atomics): the eight cluster memory ports, plus one for the scalar FP unit's
    // store data when the execution complex gives it its own lane (NOP 9: lane 8)
    parameter int NOP               = 8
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

    // ========== Rename Publish ==========
    input  logic                                         publish_valid_i[0:1],
    input  neo_contract_types_pkg::neo_rename_publish_t  publish_bits_i[0:1],

    // ========== Operation Lanes ==========
    input  logic                                         operation_valid_i[0:NOP-1],
    output logic                                         operation_ready_o[0:NOP-1],
    input  neo_contract_types_pkg::neo_mem_op_t          operation_bits_i[0:NOP-1],
    // loads (port 2c+l: integer cluster c, issue slot l), an event without a ready: the load takes an entry of the
    // cluster's load buffer, which the cluster granted it against load_free_o. The operation lanes above carry store
    // addresses, store data and atomics only.
    input  logic                                         load_op_valid_i[0:7],
    input  neo_contract_types_pkg::neo_mem_op_t          load_op_bits_i[0:7],
    // L2L loads (va not valid): base in the cluster's load unit or in the pair partner's
    input  logic                                         load_op_l2l_i[0:7],
    input  logic                                         load_op_l2l_partner_i[0:7],
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Translation ==========
    output logic                                         translation_valid_o[0:3],
    input  logic                                         translation_ready_i[0:3],
    output neo_contract_types_pkg::neo_tlb_req_t         translation_bits_o[0:3],
    input  logic                                         translated_valid_i[0:3],
    output logic                                         translated_ready_o[0:3],
    input  neo_contract_types_pkg::neo_tlb_rsp_t         translated_bits_i[0:3],

    // ========== Line / Probe ==========
    output logic                                         line_valid_o[0:1],
    input  logic                                         line_ready_i[0:1],
    output neo_contract_types_pkg::neo_line_req_t        line_bits_o[0:1],
    input  logic                                         line_response_valid_i[0:1],
    output logic                                         line_response_ready_o[0:1],
    input  neo_contract_types_pkg::neo_line_rsp_t        line_response_bits_i[0:1],
    input  logic                                         probe_valid_i[0:1],
    output logic                                         probe_ready_o[0:1],
    input  neo_contract_types_pkg::neo_probe_req_t       probe_bits_i[0:1],
    output logic                                         probe_response_valid_o[0:1],
    input  logic                                         probe_response_ready_i[0:1],
    output neo_contract_types_pkg::neo_probe_rsp_t       probe_response_bits_o[0:1],
    output logic                                         prepared_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         prepared_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_completion_t      prepared_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Head Service ==========
    input  logic                                         head_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_req_t        head_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         done_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         done_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t        done_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Results / Completions ==========
    output logic                                         result_valid_o[0:3],
    input  logic                                         result_ready_i[0:3],
    output neo_contract_types_pkg::neo_result_t          result_bits_o[0:3],
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         replay_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         replay_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_redirect_t        replay_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // Memory-order retire hold (2026-12-07), per hart, like recovery's hold: nothing it kills may retire. A store whose
    // resolved address still waits for the load queue holds everything younger than the store; a replay the load queue
    // raised but recovery has not yet taken holds the replayed load and everything younger. A store may report terminal
    // (SENIOR) as soon as the store queue has its address, so without this hold a younger overlapping load could retire
    // before the load queue's replay reaches recovery.
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] mem_hold_valid_o,
    output neo_contract_types_pkg::neo_redirect_t        mem_hold_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] store_empty_o,
    input  logic                                         vmem_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_mem_op_t          vmem_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         vmem_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         vmem_result_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_result_t          vmem_result_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         vmem_result_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         ptw_valid_i,
    output logic                                         ptw_ready_o,
    input  neo_contract_types_pkg::neo_atomic_req_t      ptw_bits_i,
    output logic                                         ptw_response_valid_o,
    input  logic                                         ptw_response_ready_i,
    output neo_contract_types_pkg::neo_data_rsp_t        ptw_response_bits_o,
    output logic                                         io_aw_valid_o,
    input  logic                                         io_aw_ready_i,
    output neo_contract_types_pkg::neo_axi_io_aw_t       io_aw_bits_o,
    output logic                                         io_w_valid_o,
    input  logic                                         io_w_ready_i,
    output neo_contract_types_pkg::neo_axi_io_w_t        io_w_bits_o,
    input  logic                                         io_b_valid_i,
    output logic                                         io_b_ready_o,
    input  neo_contract_types_pkg::neo_axi_io_b_t        io_b_bits_i,
    output logic                                         io_ar_valid_o,
    input  logic                                         io_ar_ready_i,
    output neo_contract_types_pkg::neo_axi_io_ar_t       io_ar_bits_o,
    input  logic                                         io_r_valid_i,
    output logic                                         io_r_ready_o,
    input  neo_contract_types_pkg::neo_axi_io_r_t        io_r_bits_i,
    output logic                                         device_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         device_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_device_req_t      device_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         device_response_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         device_response_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_data_rsp_t        device_response_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         machine_error_valid_o[0:6],
    output neo_contract_types_pkg::neo_machine_error_t   machine_error_bits_o[0:6],
    input  logic                                         chunk_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_vec_mem_req_t     chunk_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         chunk_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         chunk_response_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_vec_mem_rsp_t     chunk_response_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         chunk_response_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // Load units (one per integer cluster c, fed by operation lanes 2c and 2c+1): data micro-TLB probes, hit-pipeline
    // results on each cluster's load lane (credit-managed: lane_credit returns an entry), speculative wakeup / confirm.
    output logic                                         tlb_probe_valid_o[0:3],
    output logic [1:0]                                   tlb_probe_hart_o[0:3],
    output logic [63:0]                                  tlb_probe_va_o[0:3],
    output logic [2:0]                                   tlb_probe_size_o[0:3],
    input  logic                                         tlb_probe_hit_i[0:3],
    input  logic [55:0]                                  tlb_probe_pa_i[0:3],
    input  logic [7:0]                                   tlb_probe_pma_i[0:3],
    // L1D prefetch cross-page translation by the shared L2 TLB (see neo_l1d_prefetch xl_*, neo_tlb_l2 PF)
    output logic                                         pf_tlb_valid_o,
    output logic [1:0]                                   pf_tlb_hart_o,
    output logic [63:0]                                  pf_tlb_va_o,
    output logic [15:0]                                  pf_tlb_tag_o,
    input  logic                                         pf_tlb_ready_i,
    input  logic                                         pf_tlb_rsp_valid_i,
    input  logic [49:0]                                  pf_tlb_rsp_line_i,
    input  logic [1:0]                                   pf_tlb_rsp_hart_i,
    input  logic [15:0]                                  pf_tlb_rsp_tag_i,
    output logic                                         load_fast_valid_o[0:3],
    output neo_contract_types_pkg::neo_result_t          load_fast_bits_o[0:3],
    input  logic                                         load_lane_credit_i[0:3],
    output logic [1:0]                                   load_backlog_o[0:3],
    // free load buffer entries per load unit (registered): the cluster's load grant budget
    output logic [4:0]                                   load_free_o[0:3],
    output logic                                         load_prewake_valid_o[0:3],
    output neo_contract_types_pkg::neo_phys_ref_t        load_prewake_bits_o[0:3],
    output logic                                         load_wake_valid_o[0:3],
    output neo_contract_types_pkg::neo_phys_ref_t        load_wake_bits_o[0:3],
    output logic                                         load_confirm_valid_o[0:3],
    output neo_contract_types_pkg::neo_phys_ref_t        load_confirm_bits_o[0:3],
    // retired stores still in the store queue, for rename's store capacity (see neo_store_queue SENIOR)
    output logic [5:0]                                   store_senior_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // killed loads still holding LSU room after rename freed their tokens: none since the load buffers (2026-12-17; the
    // cluster grants against the buffer's free entries), kept for rename's interface
    output logic [5:0]                                   load_stale_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // store-set training for rename (registered, one per cycle): 0 violation (load pc, store pc), 1 a predicted load
    // that forwarded nothing, 2 a predicted load that forwarded
    output logic                                         mdp_train_valid_o,
    output logic [2:0]                                   mdp_train_kind_o,
    output logic [63:0]                                  mdp_train_load_pc_o,
    output logic [63:0]                                  mdp_train_store_pc_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int SN  = 8;             // store address ring, each hart
    localparam int SNW = $clog2(SN);
    // translation state of one store / atomic
    localparam logic [1:0] T_IDLE  = 0;
    localparam logic [1:0] T_REQ   = 1;
    localparam logic [1:0] T_WAIT  = 2;
    localparam logic [1:0] T_READY = 3;
    // atomic state
    localparam logic [3:0] AS_IDLE  = 0;
    localparam logic [3:0] AS_PREP  = 1; // tell ROB it is prepared
    localparam logic [3:0] AS_AWAIT = 2; // wait to be ROB head
    localparam logic [3:0] AS_EMPTY = 3; // wait older stores
    localparam logic [3:0] AS_REQ   = 4;
    localparam logic [3:0] AS_RSP   = 5;
    localparam logic [3:0] AS_OUT   = 6;
    localparam logic [3:0] AS_DREQ  = 7; // set dirty bit first
    localparam logic [3:0] AS_DWAIT = 8;

    // ========== Ingress ==========
    logic [1:0]           op_hart[0:NOP-1];
    logic                 op_live[0:NOP-1];
    logic                 op_sta[0:NOP-1];
    logic                 op_std[0:NOP-1];
    logic                 op_amo[0:NOP-1];
    logic [NOP-1:0]       sta_before[0:NOP-1];  // same kind on the earlier ports
    logic [NOP-1:0]       amo_before[0:NOP-1];
    logic [NOP-1:0]       std_before[0:NOP-1];
    logic                 take_amo[0:NOP-1];
    logic                 sta_ok[0:NEO_HARTS-1];
    logic [1:0]           sta_room[0:NEO_HARTS-1];
    logic                 amo_ok[0:NEO_HARTS-1];
    logic                 amo_go[0:NOP-1];
    logic                 std_go[0:NOP-1];
    logic                 std_lane[0:NOP-1];
    logic                 ing_sta[0:NOP-1];
    logic                 ing_rank[0:NOP-1];
    // ========== Store Address Ring ==========
    logic [1:0]           rs_q[0:NEO_HARTS-1][0:SN-1];
    neo_mem_op_t          rop_q[0:NEO_HARTS-1][0:SN-1];
    logic                 rdead_q[0:NEO_HARTS-1][0:SN-1];
    logic [SNW-1:0]       rhead_q[0:NEO_HARTS-1];
    logic [SNW-1:0]       rtail_q[0:NEO_HARTS-1];
    logic [SNW:0]         rcount_q[0:NEO_HARTS-1];
    logic                 rdead_now[0:NEO_HARTS-1][0:SN-1];
    logic                 rhit[0:NEO_HARTS-1][0:SN-1]; // answer for this slot
    logic [1:0]           rpush[0:NEO_HARTS-1];
    int                   rpop[0:NEO_HARTS-1];
    logic                 rreq_v[0:NEO_HARTS-1];       // oldest one to translate
    logic [SNW-1:0]       rreq[0:NEO_HARTS-1];
    logic                 rg_v[0:NEO_HARTS-1][0:1];
    logic [SNW-1:0]       rg_slot[0:NEO_HARTS-1][0:1];
    logic [1:0]           rg_lane[0:NEO_HARTS-1][0:1];
    // ----- request on hold -----
    logic                 sth_q[0:NEO_HARTS-1];
    logic                 sth_ramo_q[0:NEO_HARTS-1];
    logic [SNW-1:0]       sth_slot_q[0:NEO_HARTS-1];
    logic [15:0]          sth_ctx_q[0:NEO_HARTS-1];
    logic                 ramo_sel[0:NEO_HARTS-1];
    logic                 str_v[0:NEO_HARTS-1];
    logic                 str_r[0:NEO_HARTS-1];
    neo_tlb_req_t         str_b[0:NEO_HARTS-1];
    // ----- to store queue / load queue -----
    logic                 sa_v[0:1];
    logic                 sa_r[0:1];
    neo_mem_op_t          sa_b[0:1];
    logic                 sd_v[0:1];
    logic                 sd_r[0:1];
    neo_mem_op_t          sd_b[0:1];
    logic                 sd_arrive[0:NEO_HARTS-1];
    logic                 sr_pend_q[0:1];
    neo_mem_op_t          sr_hold_q[0:1];
    logic                 ls_r[0:1];
    // ========== Load Units ==========
    logic [NEO_HARTS-1:0] lp_ack[0:3];
    logic [NEO_HARTS-1:0] lp_quiet[0:3];
    logic                 lp_init[0:3];
    logic                 lu_in_v[0:3][0:1];
    logic                 lu_in_r[0:3][0:1];
    neo_mem_op_t          lu_in_b[0:3][0:1];
    logic                 l1a_v[0:3];
    logic                 l1a_r[0:3];
    neo_mem_op_t          l1a_b[0:3];
    logic                 l1p_v[0:3];
    logic                 l1p_r[0:3];
    neo_data_rsp_t        l1p_b[0:3];
    // ----- L2L -----
    logic                 lu_l2l[0:3][0:1];
    logic                 lu_l2lp[0:3][0:1];
    logic                 lu_base_v[0:3];
    logic [63:0]          lu_base[0:3];
    neo_phys_ref_t        lu_base_tag[0:3];
    logic [63:0]          lu_port_va[0:3][0:1];
    // ----- L1D hit pipe -----
    logic                 lu_ld_v[0:3];
    logic                 lu_ld_g[0:3];
    logic                 lu_ld_p[0:3];
    logic                 lu_ld_hit[0:3];
    logic                 lu_ld_pend[0:3];
    logic [3:0]           lu_ld_pm[0:3];
    logic                 lu_ld_retry[0:3];
    logic                 lu_ld_pfhit[0:3];
    logic [5:0]           lu_ld_set[0:3];
    logic [1:0]           lu_ld_chunk[0:3];
    logic [7:0]           lu_ld_hash[0:3];
    logic [49:0]          lu_ld_line[0:3];
    logic [15:0]          lu_ld_be[0:3];
    logic [127:0]         lu_ld_data[0:3];
    logic                 utag_train;
    logic [15:0]          mshr_rel;
    logic                 la_v[0:3];
    logic                 la_ack[0:3];
    logic [49:0]          la_line[0:3];
    logic [7:0]           la_hash[0:3];
    logic [1:0]           la_hart[0:3];
    logic [1:0]           la_res[0:3];
    logic [3:0]           la_mshr[0:3];
    // ----- slow path -----
    logic                 ptr_v[0:3];
    logic                 ptr_r[0:3];
    neo_tlb_req_t         ptr_b[0:3];
    logic                 ptl_v[0:3];
    logic                 ptl_r[0:3];
    neo_tlb_rsp_t         ptl_b[0:3];
    logic                 rd_v[0:3];
    logic                 rd_r[0:3];
    neo_data_read_req_t   rd_b[0:3];
    logic                 rp_v[0:3];
    logic                 rp_r[0:3];
    neo_data_rsp_t        rp_b[0:3];
    logic                 pres_v[0:3];
    logic                 pres_r[0:3];
    neo_result_t          pres_b[0:3];
    // ----- forward : store queue + store buffer -----
    logic                 fw_v[0:3];
    logic                 fw_r[0:3];
    neo_forward_req_t     fw_b[0:3];
    logic                 fo_v[0:3];
    logic                 fo_r[0:3];
    neo_forward_rsp_t     fo_b[0:3];
    logic                 sqf_v[0:3];
    logic                 sqf_r[0:3];
    neo_forward_req_t     sqf_b[0:3];
    logic                 sqo_v[0:3];
    logic                 sqo_r[0:3];
    neo_forward_rsp_t     sqo_b[0:3];
    logic                 cbf_v[0:3];
    logic                 cbf_r[0:3];
    neo_forward_req_t     cbf_b[0:3];
    logic                 cbo_v[0:3];
    logic                 cbo_r[0:3];
    neo_forward_rsp_t     cbo_b[0:3];
    logic                 sq_wait[0:3];
    logic                 sq_wtr_v[0:3];
    logic [15:0]          sq_wtr_pc[0:3];
    // ========== Prefetch ==========
    logic                 pft_v[0:3];
    logic                 pft_present[0:3];
    logic                 pft_pfhit[0:3];
    logic [1:0]           pft_hart[0:3];
    logic [12:0]          pft_pch[0:3];
    logic [39:0]          pft_va[0:3];
    logic [43:0]          pft_ppn[0:3];
    logic [7:0]           pft_hash[0:3];
    logic [7:0]           pft_vhi[0:3];
    logic                 xp_v;
    logic [63:0]          xp_va;
    logic [1:0]           xp_hart;
    logic [1:0]           xp_unit;
    logic                 xp_take_u[0:3];
    logic                 xr_v_u[0:3];
    logic [49:0]          xr_line_u[0:3];
    logic [7:0]           xr_hash_u[0:3];
    logic [1:0]           xr_hart_u[0:3];
    logic                 xr_v;
    logic [49:0]          xr_line;
    logic [7:0]           xr_hash;
    logic [1:0]           xr_hart;
    logic                 pf_v;
    logic                 pf_take;
    logic                 pf_hv;
    logic [49:0]          pf_line;
    logic [7:0]           pf_hash;
    logic [1:0]           pf_hart;
    logic                 sth_v[0:1];
    logic [49:0]          sth_line[0:1];
    logic [1:0]           sth_hart[0:1];
    logic                 cbh_v;
    logic [49:0]          cbh_line;
    logic [1:0]           cbh_hart;
    // ========== Store Set ==========
    // one bit for each store number of a hart
    logic                 pub_sta[0:1][0:3];
    logic [63:0]          mdp_pub[0:NEO_HARTS-1];      // published now
    logic [63:0]          mdp_arr_a[0:NEO_HARTS-1];    // address comes now
    logic [63:0]          mdp_arr_d[0:NEO_HARTS-1];    // data comes now
    logic [63:0]          mdp_kill[0:NEO_HARTS-1];
    logic [63:0]          mdp_live_q[0:NEO_HARTS-1];
    logic [63:0]          mdp_live_d[0:NEO_HARTS-1];
    logic [63:0]          mdp_a_q[0:NEO_HARTS-1];      // has address
    logic [63:0]          mdp_a_d[0:NEO_HARTS-1];
    logic [63:0]          mdp_d_q[0:NEO_HARTS-1];      // has data
    logic [63:0]          mdp_d_d[0:NEO_HARTS-1];
    logic [63:0]          mdp_hp_q[0:NEO_HARTS-1];     // has an older store in its set
    logic [63:0]          mdp_hp_d[0:NEO_HARTS-1];
    logic [63:0]          mdp_ach_q[0:NEO_HARTS-1];    // itself and all older ones have address
    logic [63:0]          mdp_ach_d[0:NEO_HARTS-1];
    logic [5:0]           mdp_pv_q[0:NEO_HARTS-1][0:63]; // that older store
    logic [5:0]           mdp_pv_d[0:NEO_HARTS-1][0:63];
    logic [15:0]          mdp_seq_q[0:NEO_HARTS-1][0:63];
    logic [15:0]          mdp_seq_d[0:NEO_HARTS-1][0:63];
    logic [63:0]          mdp_noa[0:NEO_HARTS-1];      // no address
    logic [63:0]          mdp_noa_d[0:NEO_HARTS-1];
    logic [63:0]          mdp_nod_d[0:NEO_HARTS-1];    // no data
    // ----- training -----
    logic                 lu_mt_v[0:3];
    logic [2:0]           lu_mt_k[0:3];
    logic [63:0]          lu_mt_pc[0:3];
    logic                 lu_ft_v[0:3];
    logic [63:0]          lu_ft_lpc[0:3];
    logic [63:0]          lu_ft_spc[0:3];
    logic                 mv_v[0:NEO_HARTS-1];
    neo_redirect_t        mv_b[0:NEO_HARTS-1];
    logic [63:0]          lq_spc[0:NEO_HARTS-1];
    logic                 lq_rmr[0:NEO_HARTS-1];
    logic                 lu_fail[0:3];
    logic                 lu_nuke_v[0:3];
    neo_redirect_t        lu_nuke_b[0:3];
    logic [1:0]           mdp_rr_q;
    logic                 tr_vio;
    logic                 tr_fwd;
    logic                 tr_rep;
    logic [2:0]           tr_kind;
    logic [1:0]           tr_unit;
    logic [63:0]          tr_lpc;
    logic [63:0]          tr_spc;
    // ========== Translation ==========
    // lane h : load unit h, and hart h if there is one (tl_*)
    logic                 lt_v[0:3];
    logic                 lt_r[0:3];
    neo_tlb_req_t         lt_b[0:3];
    logic                 tl_sv[0:3];
    logic                 tl_sr[0:3];
    neo_tlb_req_t         tl_sb[0:3];
    logic                 tl_vv[0:3];
    logic                 tl_vr[0:3];
    neo_tlb_req_t         tl_vb[0:3];
    logic                 tl_dirty_v[0:3];
    logic                 tl_dirty_r[0:3];
    logic                 tl_dwait[0:3];
    logic                 tl_st_wait[0:3];
    logic                 tl_vec_v[0:3];
    logic                 tl_vec_r[0:3];
    logic                 mux_sel[0:3];
    logic                 mux_lock_q[0:3];
    logic                 mux_sel_q[0:3];
    logic [15:0]          mux_ctx_q[0:3];
    logic                 vsel[0:3];
    logic                 vlock_q[0:3];
    logic                 vsel_q[0:3];
    logic                 base_tr_v[0:3];
    logic                 base_tr_r[0:3];
    neo_tlb_req_t         base_tr_b[0:3];
    logic                 tl_hd_v[0:3];
    logic                 tl_hd_r[0:3];
    neo_tlb_req_t         tl_hd_b[0:3];
    logic                 head_tr_v[0:NEO_HARTS-1];
    logic                 head_tr_r[0:NEO_HARTS-1];
    neo_tlb_req_t         head_tr_b[0:NEO_HARTS-1];
    logic                 dirty_v[0:NEO_HARTS-1];
    logic                 dirty_r[0:NEO_HARTS-1];
    neo_tlb_req_t         dirty_b[0:NEO_HARTS-1];
    logic                 dirty_rsp_v[0:NEO_HARTS-1];
    logic                 dirty_rsp_r[0:NEO_HARTS-1];
    neo_tlb_rsp_t         dirty_rsp_b[0:NEO_HARTS-1];
    logic                 vtr_v[0:NEO_HARTS-1];
    logic                 vtr_r[0:NEO_HARTS-1];
    neo_tlb_req_t         vtr_b[0:NEO_HARTS-1];
    logic                 vtr_rsp_v[0:NEO_HARTS-1];
    logic                 vtr_rsp_r[0:NEO_HARTS-1];
    neo_tlb_rsp_t         vtr_rsp_b[0:NEO_HARTS-1];
    logic                 tr_retry[0:NEO_HARTS-1];     // translate again
    // ========== Atomic ==========
    // ----- translation -----
    logic [1:0]           ts_q[0:NEO_HARTS-1];
    neo_mem_op_t          top_q[0:NEO_HARTS-1];
    logic                 tdead_q[0:NEO_HARTS-1];
    logic                 tamo_q[0:NEO_HARTS-1];
    logic                 ts_dead[0:NEO_HARTS-1];
    logic                 ts_done[0:NEO_HARTS-1];
    logic                 amo_start[0:NEO_HARTS-1];
    // ----- execute -----
    logic [3:0]           as_q[0:NEO_HARTS-1];
    neo_mem_op_t          aop_q[0:NEO_HARTS-1];
    logic                 apv_q[0:NEO_HARTS-1];
    logic                 apr[0:NEO_HARTS-1];
    neo_completion_t      apb_q[0:NEO_HARTS-1];
    logic                 adv_q[0:NEO_HARTS-1];
    logic                 adr[0:NEO_HARTS-1];
    neo_head_rsp_t        adb_q[0:NEO_HARTS-1];
    logic                 amo_v_q[0:NEO_HARTS-1];
    neo_result_t          amo_q[0:NEO_HARTS-1];
    logic                 amo_head_ready[0:NEO_HARTS-1];
    logic                 dw_v[0:NEO_HARTS-1];         // answer of dirty request
    logic                 dw_ok[0:NEO_HARTS-1];
    logic                 dw_bad[0:NEO_HARTS-1];
    logic                 amo_rsp[0:NEO_HARTS-1];
    neo_fault_t           end_fault[0:NEO_HARTS-1];
    // ----- L1D atomic port -----
    logic                 at_v;
    logic                 at_r;
    neo_atomic_req_t      at_b;
    logic                 at_lock_q;
    logic [1:0]           at_sel_q;
    logic [1:0]           at_sel;
    logic                 ar_v;
    neo_data_rsp_t        ar_b;
    logic                 px_v;
    logic                 px_r;
    neo_atomic_req_t      px_b;
    logic                 px_special;
    logic                 py_v;
    logic                 py_r;
    neo_data_rsp_t        py_b;
    logic [1:0]           pw_sel;
    logic [1:0]           pw_sel_q;
    logic                 pw_pend_q;
    logic                 dl_at_v;
    logic                 dl_at_r;
    logic                 dl_ar_v;
    logic                 dl_ar_r;
    neo_data_rsp_t        dl_ar_b;
    logic                 na_v;
    logic                 na_r;
    logic                 na_rsp_v;
    logic                 na_rsp_r;
    neo_data_rsp_t        na_rsp_b;
    logic [NEO_HARTS-1:0] na_busy;
    logic [NEO_HARTS-1:0] na_boundary;
    logic [NEO_HARTS-1:0] reservation_clear;
    // ========== Device / NC ==========
    logic                 lu_dc_v[0:3];
    logic                 lu_dc_r[0:3];
    neo_mem_op_t          lu_dc_b[0:3];
    logic                 dc_v[0:NEO_HARTS-1];
    logic                 dcr[0:NEO_HARTS-1];
    neo_mem_op_t          dc_b[0:NEO_HARTS-1];
    logic                 sdv_v[0:1];
    neo_mem_op_t          sdv_b[0:1];
    logic                 sdr[0:1];
    logic                 dsel_lock_q[0:NEO_HARTS-1];
    logic [1:0]           dsel_q[0:NEO_HARTS-1];
    logic [1:0]           dpick[0:NEO_HARTS-1];
    logic                 dfound[0:NEO_HARTS-1];
    logic                 dc_u_v[0:NEO_HARTS-1];
    logic                 dc_u_r[0:NEO_HARTS-1];
    neo_mem_op_t          dc_u_b[0:NEO_HARTS-1];
    logic                 dvh_v[0:NEO_HARTS-1];
    logic                 dvh_r[0:NEO_HARTS-1];
    logic                 dvq_v[0:NEO_HARTS-1];
    logic                 dvq_r[0:NEO_HARTS-1];
    neo_device_req_t      dvq_b[0:NEO_HARTS-1];
    logic                 dvs_v[0:NEO_HARTS-1];
    logic                 dvs_r[0:NEO_HARTS-1];
    neo_data_rsp_t        dvs_b[0:NEO_HARTS-1];
    logic                 dvq_nc[0:NEO_HARTS-1];
    logic                 nq_v[0:NEO_HARTS-1];
    logic                 nq_r[0:NEO_HARTS-1];
    logic                 ns_v[0:NEO_HARTS-1];
    logic                 ns_r[0:NEO_HARTS-1];
    neo_data_rsp_t        ns_b[0:NEO_HARTS-1];
    logic                 iq_v[0:NEO_HARTS-1];
    logic                 iq_r[0:NEO_HARTS-1];
    logic                 is_v[0:NEO_HARTS-1];
    logic                 is_r[0:NEO_HARTS-1];
    neo_data_rsp_t        is_b[0:NEO_HARTS-1];
    logic                 route_nc_q[0:NEO_HARTS-1];
    logic                 an_v[0:NEO_HARTS-1];
    logic                 an_r[0:NEO_HARTS-1];
    neo_device_req_t      an_b[0:NEO_HARTS-1];
    logic                 ans_v[0:NEO_HARTS-1];
    logic                 ans_r[0:NEO_HARTS-1];
    neo_data_rsp_t        ans_b[0:NEO_HARTS-1];
    logic                 nc_vector_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] nc_busy;
    logic                 dev_init;
    logic [NEO_HARTS-1:0] dev_ack;
    logic [NEO_HARTS-1:0] dev_quiet;
    logic [NEO_HARTS-1:0] device_store_drained;
    logic                 dcomp_v[0:NEO_HARTS-1];
    neo_completion_t      dcomp_b[0:NEO_HARTS-1];
    logic                 dev_me_v[0:NEO_HARTS-1];
    neo_machine_error_t   dev_me_b[0:NEO_HARTS-1];
    // ========== Vector ==========
    logic                 vc_v;
    logic                 vc_r;
    neo_vec_cache_req_t   vc_b;
    logic                 vcr_v;
    logic                 vcr_r;
    neo_vec_mem_rsp_t     vcr_b;
    logic                 vat_v;
    logic                 vat_r;
    neo_atomic_req_t      vat_b;
    logic                 vat_rsp_v;
    logic [NEO_HARTS-1:0] vmem_busy;
    logic                 vn_v[0:NEO_HARTS-1];
    logic                 vn_r[0:NEO_HARTS-1];
    neo_device_req_t      vn_b[0:NEO_HARTS-1];
    logic                 vns_v[0:NEO_HARTS-1];
    logic                 vns_r[0:NEO_HARTS-1];
    neo_data_rsp_t        vns_b[0:NEO_HARTS-1];
    // ========== Store Buffer / L1D ==========
    logic                 cm_v[0:1];
    logic                 cm_r[0:1];
    neo_data_write_req_t  cm_b[0:1];
    logic                 w_v[0:1];
    logic                 w_r[0:1];
    neo_data_write_req_t  w_b[0:1];
    logic                 wr_v[0:1];
    logic                 wr_r[0:1];
    neo_data_rsp_t        wr_b[0:1];
    // ----- line port -----
    logic                 dl_v[0:1];
    logic                 dl_r[0:1];
    neo_line_req_t        dl_b[0:1];
    logic                 dlrsp_v[0:1];
    logic                 dlrsp_r[0:1];
    neo_line_rsp_t        dlrsp_b[0:1];
    logic                 al_v;
    logic                 al_r;
    neo_line_req_t        al_b;
    logic                 alrsp_v;
    logic                 alrsp_r;
    logic                 ncm_v;
    logic                 ncm_r;
    neo_line_req_t        ncm_b;
    logic                 ncl_v;
    logic                 ncl_r;
    neo_line_req_t        ncl_b;
    logic                 nclr_v;
    logic                 nclr_r;
    // ========== Completion / Result ==========
    logic                 sqa_v[0:NEO_HARTS-1];
    logic                 sqa_r[0:NEO_HARTS-1];
    logic                 sqd_v[0:NEO_HARTS-1];
    logic                 sqd_r[0:NEO_HARTS-1];
    neo_head_rsp_t        sqd_b[0:NEO_HARTS-1];
    logic                 sqk_v[0:NEO_HARTS-1];
    logic                 sqk_r[0:NEO_HARTS-1];
    neo_completion_t      sqk_b[0:NEO_HARTS-1];
    logic                 pk_v[0:NEO_HARTS-1];
    logic                 pk_r[0:NEO_HARTS-1];
    neo_completion_t      pk_b[0:NEO_HARTS-1];
    logic                 dk_v[0:NEO_HARTS-1];
    logic                 dk_r[0:NEO_HARTS-1];
    neo_head_rsp_t        dk_b[0:NEO_HARTS-1];
    logic                 dvp_v[0:NEO_HARTS-1];
    logic                 dvp_r[0:NEO_HARTS-1];
    neo_completion_t      dvp_b[0:NEO_HARTS-1];
    logic                 dvd_v[0:NEO_HARTS-1];
    logic                 dvd_r[0:NEO_HARTS-1];
    neo_head_rsp_t        dvd_b[0:NEO_HARTS-1];
    logic                 dvr_v[0:NEO_HARTS-1];
    logic                 dvr_r[0:NEO_HARTS-1];
    neo_result_t          dvr_b[0:NEO_HARTS-1];
    logic                 rm_v[0:3];
    logic                 rm_r[0:3];
    neo_result_t          rm_b[0:3];
    logic                 tl_amo_v[0:3];
    neo_result_t          tl_amo_b[0:3];
    logic                 tl_dv_v[0:3];
    logic                 tl_dv_r[0:3];
    neo_result_t          tl_dv_b[0:3];
    // ========== Control ==========
    logic                 init_own;
    logic                 sq_init;
    logic                 cb_init;
    logic                 lq_init;
    logic                 l1_init;
    logic [NEO_HARTS-1:0] sq_ack;
    logic [NEO_HARTS-1:0] cb_ack;
    logic [NEO_HARTS-1:0] lq_ack;
    logic [NEO_HARTS-1:0] l1_ack;
    logic [NEO_HARTS-1:0] own_ack;
    logic [NEO_HARTS-1:0] blocked;
    logic [NEO_HARTS-1:0] sq_quiet;
    logic [NEO_HARTS-1:0] cb_quiet;
    logic [NEO_HARTS-1:0] lq_quiet;
    logic [NEO_HARTS-1:0] l1_quiet;
    logic [NEO_HARTS-1:0] cb_empty;
    logic                 sq_empty[0:NEO_HARTS-1];
    logic                 sq_ret_empty[0:NEO_HARTS-1];
    logic [7:0]           sq_free[0:NEO_HARTS-1];
    logic [7:0]           lq_free[0:NEO_HARTS-1];
    wire                  always_ready_h[0:NEO_HARTS-1] = '{default: 1'b1};

    // ========== Functions ==========
    // Zicbom / Zicboz : M mode always can. S needs menvcfg, U needs senvcfg too, 0 = no fault
    function automatic logic [63:0] cbo_cause(input logic [31:0] insn, input neo_context_t c);
        logic m_ok;
        logic s_ok;
        logic h_ok;
        if(insn[31:20] == 12'h004)       {m_ok, s_ok, h_ok} = {c.menvcfg[7], c.senvcfg[7], c.henvcfg[7]};
        else if(insn[31:20] == 12'h000) {m_ok, s_ok, h_ok} = {|c.menvcfg[5:4], |c.senvcfg[5:4], |c.henvcfg[5:4]};
        else                              {m_ok, s_ok, h_ok} = {c.menvcfg[6], c.senvcfg[6], c.henvcfg[6]};
        if(insn[6:0] != 7'h0f || c.priv == 2'd3) return 0;
        if(!m_ok)                                  return 2;
        if(c.virtualized && !h_ok)                return 22;
        if(c.priv == 2'd0 && !s_ok)               return 2;
        return 0;
    endfunction

    function automatic logic is_cbo(input neo_mem_op_t m);
        return m.op.insn[6:0] == 7'h0f;
    endfunction

    // same as killed(), but with 16 bit seq
    function automatic logic killed16(input logic [15:0] seq, input neo_flush_t f, input logic v);
        logic [15:0] dc;
        logic [15:0] df;
        dc = seq - f.cut_seq[15:0];
        df = seq - f.fence_seq[15:0];
        return v && ((dc != 0 && !dc[15]) || (f.kill_equal && dc == 0)) && !(f.fence_valid && df != 0 && !df[15]);
    endfunction

    function automatic logic dead(input neo_mem_op_t m, input neo_flush_t f, input logic v);
        return killed(m.op.id.arch, f, v);
    endfunction

    function automatic logic [15:0] store_mask(input neo_mem_op_t m, input logic [55:0] pa);
        return 16'((17'd1 << (1 << int'(m.op.mem_size))) - 17'd1) << int'(pa[3:0]);
    endfunction

    function automatic logic misaligned(input neo_mem_op_t m);
        return (m.va & ((64'd1 << m.op.mem_size) - 64'd1)) != 64'd0;
    endfunction

    // fault after translation. cause 5 load, 6 misaligned device store, 7 store
    function automatic neo_fault_t store_fault(input neo_mem_op_t m, input neo_tlb_rsp_t r);
        neo_fault_t f;
        f = m.fault;
        if(r.fault.valid) f = r.fault;
        else if(r.status != NEO_STATUS_OK) begin
            f       = r.fault;
            f.valid = 1;
            f.cause = 7;
            f.tval  = m.va;
        end
        else if(r.pma != 0 && misaligned(m)) begin
            f.valid = 1;
            f.cause = 6;
            f.tval  = m.va;
        end
        return f;
    endfunction

    // atomic can not go to device memory. CBO may be turned off by menvcfg / senvcfg
    function automatic neo_fault_t atomic_fault(input neo_mem_op_t m, input neo_tlb_rsp_t r, input logic amo, input neo_context_t c);
        neo_fault_t f;
        f = m.fault;
        if(r.fault.valid) begin
            f = r.fault;
            if(is_cbo(m)) f.tval = m.va;
        end
        else if(r.status != NEO_STATUS_OK) begin
            f       = r.fault;
            f.valid = 1;
            f.cause = 7;
            f.tval  = m.va;
        end
        else if(r.pma == 1 && amo && !is_cbo(m)) begin
            f.valid = 1;
            f.cause = (m.op.insn[31:27] == 2)? 5 : 7;
            f.tval  = m.va;
        end
        else if(r.pma != 0 && !is_cbo(m) && misaligned(m)) begin
            f.valid = 1;
            f.cause = 6;
            f.tval  = m.va;
        end
        if(cbo_cause(m.op.insn, c) != 0) begin
            f.valid = 1;
            f.cause = cbo_cause(m.op.insn, c);
            f.tval  = 64'(m.op.insn);
        end
        return f;
    endfunction

    function automatic neo_result_t amo_result(input neo_mem_op_t m, input logic [63:0] v, input neo_fault_t f);
        neo_result_t r;
        r                        = '0;
        r.id                     = m.op.id;
        r.id.part                = 0;
        r.dst                    = m.op.dst;
        r.status                 = (f.valid)? NEO_STATUS_FAULT : NEO_STATUS_OK;
        r.last_part              = 1;
        r.architectural_terminal = 1;
        r.next_pc_valid          = 1;
        r.next_pc                = m.op.pc + 64'(m.op.length_bytes);
        r.fault                  = f;
        r.data[63:0]             = v;
        if(!f.valid && m.op.dst.valid) r.byte_enable = 32'hff;
        return r;
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init_own (
        .clk_i,
        .rst_ni,
        .init_done_o (init_own)
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (own_ack)
    );

    always_comb begin
        ctrl_flush_ack_o = own_ack & sq_ack & cb_ack & lq_ack & l1_ack & dev_ack;
        for (int i = 0; i < 4; i++) ctrl_flush_ack_o &= lp_ack[i];
    end

    always_comb begin
        init_done_o = init_own && sq_init && cb_init && lq_init && l1_init && dev_init;
        for (int i = 0; i < 4; i++) init_done_o &= lp_init[i];
    end

    // ========== Ingress : Check ==========
    // Loads use load_op_*, so here is only store address, store data and atomic.
    // Each port counts the earlier ports of the same kind, so all ports are decided at the same time
    always_comb begin
        for (int p = 0; p < NOP; p++) begin
            op_hart[p] = operation_bits_i[p].op.id.arch.hart;
            op_live[p] = operation_valid_i[p] && init_done_o &&
                !dead(operation_bits_i[p], ctrl_flush_i[op_hart[p]], ctrl_flush_valid_i[op_hart[p]]);
            op_sta[p]  = op_live[p] && operation_bits_i[p].op.fu == NEO_FU_STA;
            op_std[p]  = op_live[p] && operation_bits_i[p].op.fu == NEO_FU_STD;
            op_amo[p]  = op_live[p] && operation_bits_i[p].op.fu == NEO_FU_AMO;
        end
    end

    always_comb begin
        for (int p = 0; p < NOP; p++)
            for (int q = 0; q < NOP; q++) begin
                sta_before[p][q] = q < p && op_sta[q] && op_hart[q] == op_hart[p];
                amo_before[p][q] = q < p && op_amo[q] && op_hart[q] == op_hart[p];
                std_before[p][q] = q < p && op_std[q];
            end
    end

    // atomic needs an empty ring and no store address before it
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            sta_ok[h] = ts_q[h] == T_IDLE;
            amo_ok[h] = ts_q[h] == T_IDLE && rcount_q[h] == 0 && as_q[h] == AS_IDLE && !amo_v_q[h];
            if(rcount_q[h] >= (SNW + 1)'(SN))          sta_room[h] = 2'd0;
            else if(rcount_q[h] == (SNW + 1)'(SN - 1)) sta_room[h] = 2'd1;
            else                                         sta_room[h] = 2'd2;
        end
    end

    // an earlier atomic of this hart is taken now
    always_comb begin
        for (int p = 0; p < NOP; p++) begin
            take_amo[p] = 0;
            for (int q = 0; q < NOP; q++)
                if(amo_before[p][q] && amo_ok[op_hart[p]] && !(|(sta_before[p] & ((NOP'(1) << q) - NOP'(1))))) take_amo[p] = 1;
        end
    end

    // ========== Ingress : Take ==========
    // 2 store addresses each hart, 2 store data for all harts, 1 atomic each hart
    always_comb begin
        for (int p = 0; p < NOP; p++) begin
            ing_sta[p]  = op_sta[p] && sta_ok[op_hart[p]] && !take_amo[p] && $countones(sta_before[p]) < int'(sta_room[op_hart[p]]);
            ing_rank[p] = |sta_before[p];
            amo_go[p]   = op_amo[p] && amo_ok[op_hart[p]] && !(|sta_before[p]) && !(|amo_before[p]);
            std_go[p]   = op_std[p] && $countones(std_before[p]) < 2;
            std_lane[p] = $countones(std_before[p]) == 1;
        end
    end

    always_comb begin
        for (int k = 0; k < 2; k++) begin
            sd_v[k] = 0;
            sd_b[k] = '0;
        end
        for (int p = 0; p < NOP; p++)
            if(std_go[p]) begin
                sd_v[std_lane[p]]            = 1;
                sd_b[std_lane[p]]            = operation_bits_i[p];
                sd_b[std_lane[p]].op.id.part = 16'd1;
            end
    end

    always_comb begin
        for (int p = 0; p < NOP; p++) begin
            if(!operation_valid_i[p] || !init_done_o) operation_ready_o[p] = 0;
            else if(op_sta[p])                          operation_ready_o[p] = ing_sta[p];
            else if(op_std[p])                          operation_ready_o[p] = std_go[p] && sd_r[std_lane[p]];
            else if(op_amo[p])                          operation_ready_o[p] = amo_go[p];
            else                                         operation_ready_o[p] = 1; // killed
        end
    end

    // store data comes, loads can try again
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            sd_arrive[h] = 0;
            for (int k = 0; k < 2; k++) if(sd_v[k] && sd_r[k] && int'(sd_b[k].op.id.arch.hart) == h) sd_arrive[h] = 1;
        end
    end

    always_comb begin
        for (int i = 0; i < 4; i++)
            for (int l = 0; l < 2; l++) begin
                lu_in_v[i][l] = load_op_valid_i[2*i+l] && init_done_o &&
                    !killed_harts(load_op_bits_i[2*i+l].op.id.arch, ctrl_flush_i, ctrl_flush_valid_i);
                lu_in_b[i][l] = load_op_bits_i[2*i+l];
                lu_l2l[i][l]  = load_op_l2l_i[2*i+l];
                lu_l2lp[i][l] = load_op_l2l_partner_i[2*i+l];
            end
    end

    // ========== Store Address Ring ==========
    // in -> translate (oldest first, tag 0x110 + slot) -> store queue in order -> pop
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            rpush[h] = 0;
            for (int p = 0; p < NOP; p++) if(ing_sta[p] && int'(op_hart[p]) == h) rpush[h] = rpush[h] + 2'd1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                rhead_q[h]  <= 0;
                rtail_q[h]  <= 0;
                rcount_q[h] <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                rhead_q[h]  <= rhead_q[h] + SNW'(rpop[h]);
                rtail_q[h]  <= rtail_q[h] + SNW'(rpush[h]);
                rcount_q[h] <= rcount_q[h] + (SNW + 1)'(rpush[h]) - (SNW + 1)'(rpop[h]);
            end
    end

    // idle slots at the head are all popped
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            rpop[h] = 0;
            for (int j = 0; j < SN; j++)
                if(rpop[h] == j && (SNW + 1)'(j) < rcount_q[h] && rs_q[h][SNW'(rhead_q[h]+SNW'(j))] == T_IDLE) rpop[h] = j + 1;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < SN; k++) begin
                rdead_now[h][k] = rdead_q[h][k] || dead(rop_q[h][k], ctrl_flush_i[h], ctrl_flush_valid_i[h]);
                rhit[h][k]      = rs_q[h][k] == T_WAIT && translated_valid_i[h] && translated_bits_i[h].tag[8] &&
                    translated_bits_i[h].tag[4] && int'(translated_bits_i[h].tag[SNW-1:0]) == k;
            end
    end

    // killed slot : a request already sent waits for its answer, then it is dropped
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < SN; k++) rs_q[h][k] <= T_IDLE;
        end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                for (int k = 0; k < SN; k++) begin
                    if(rs_q[h][k] == T_REQ && !ramo_sel[h] && rreq_v[h] && int'(rreq[h]) == k && str_r[h]) rs_q[h][k] <= T_WAIT;
                    if(rhit[h][k] && rdead_now[h][k])                                                          rs_q[h][k] <= T_IDLE;
                    else if(rhit[h][k] && tr_retry[h])                                                         rs_q[h][k] <= T_REQ;
                    else if(rhit[h][k])                                                                         rs_q[h][k] <= T_READY;
                    if(rs_q[h][k] == T_READY && rdead_now[h][k])                                               rs_q[h][k] <= T_IDLE;
                end
                for (int j = 0; j < 2; j++) if(rg_v[h][j] && sa_r[rg_lane[h][j][0:0]]) rs_q[h][rg_slot[h][j]] <= T_IDLE;
                // new one goes last, it may use a slot that is free now
                for (int p = 0; p < NOP; p++)
                    if(ing_sta[p] && int'(op_hart[p]) == h)
                        rs_q[h][rtail_q[h]+SNW'(ing_rank[p])] <= (operation_bits_i[p].fault.valid)? T_READY : T_REQ;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < SN; k++) rdead_q[h][k] <= 0;
        end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                for (int p = 0; p < NOP; p++) if(ing_sta[p] && int'(op_hart[p]) == h) rdead_q[h][rtail_q[h]+SNW'(ing_rank[p])] <= 0;
                for (int k = 0; k < SN; k++) if(rs_q[h][k] != T_IDLE && rdead_now[h][k]) rdead_q[h][k] <= 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < SN; k++) rop_q[h][k] <= '0;
        end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                for (int p = 0; p < NOP; p++)
                    if(ing_sta[p] && int'(op_hart[p]) == h) rop_q[h][rtail_q[h]+SNW'(ing_rank[p])] <= operation_bits_i[p];
                for (int k = 0; k < SN; k++)
                    if(rhit[h][k] && !rdead_now[h][k] && !tr_retry[h]) begin
                        rop_q[h][k].pa             <= translated_bits_i[h].pa;
                        rop_q[h][k].attributes     <= translated_bits_i[h].pma;
                        rop_q[h][k].byte_enable    <= store_mask(rop_q[h][k], translated_bits_i[h].pa);
                        rop_q[h][k].dirty_deferred <= translated_bits_i[h].dirty_deferred;
                        rop_q[h][k].fault          <= store_fault(rop_q[h][k], translated_bits_i[h]);
                    end
            end
    end

    // ----- to store queue -----
    // 2 each cycle, in ring order : head slot, then the next one if head is gone
    always_comb begin
        int             n;
        logic [SNW-1:0] k;
        n = 0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int j = 0; j < 2; j++) begin
                rg_v[h][j]    = 0;
                rg_slot[h][j] = 0;
                rg_lane[h][j] = 0;
            end
        for (int h = 0; h < NEO_HARTS; h++)
            for (int j = 0; j < 2; j++) begin
                k = rhead_q[h] + SNW'(j);
                if(n < 2 && (SNW + 1)'(j) < rcount_q[h] && (j == 0 || rg_v[h][0] || rs_q[h][rhead_q[h]] == T_IDLE) &&
                   rs_q[h][k] == T_READY && !rdead_q[h][k] && !sr_pend_q[n[0:0]]) begin
                    rg_v[h][j]    = 1;
                    rg_slot[h][j] = k;
                    rg_lane[h][j] = 2'(n);
                    n++;
                end
            end
    end

    always_comb begin
        for (int k = 0; k < 2; k++) begin
            sa_v[k] = 0;
            sa_b[k] = '0;
        end
        for (int h = 0; h < NEO_HARTS; h++)
            for (int j = 0; j < 2; j++)
                if(rg_v[h][j]) begin
                    sa_v[rg_lane[h][j][0:0]] = 1;
                    sa_b[rg_lane[h][j][0:0]] = rop_q[h][rg_slot[h][j]];
                end
    end

    // ----- then to load queue -----
    // load queue only sees the address after store queue has it
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 2; k++) sr_pend_q[k] <= 0;
        else
            for (int k = 0; k < 2; k++) begin
                if(sa_v[k] && sa_r[k])              sr_pend_q[k] <= 1;
                else if(sr_pend_q[k] && ls_r[k]) sr_pend_q[k] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 2; k++) sr_hold_q[k] <= '0;
        else
            for (int k = 0; k < 2; k++) if(sa_v[k] && sa_r[k]) sr_hold_q[k] <= sa_b[k];
    end

    // ========== Retire Hold ==========
    // address not in load queue yet -> hold everything younger. Replay not taken yet -> hold that load too
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            mem_hold_valid_o[h] = 0;
            mem_hold_o[h]       = '0;
            for (int k = 0; k < 2; k++)
                if(sr_pend_q[k] && int'(sr_hold_q[k].op.id.arch.hart) == h &&
                   (!mem_hold_valid_o[h] || seq_younger(mem_hold_o[h].id.seq, sr_hold_q[k].op.id.arch.seq))) begin
                    mem_hold_valid_o[h] = 1;
                    mem_hold_o[h]       = '0;
                    mem_hold_o[h].id    = sr_hold_q[k].op.id.arch;
                end
            for (int l = 0; l < NEO_HARTS; l++)
                if(replay_valid_o[l] && int'(replay_bits_o[l].id.hart) == h &&
                   (!mem_hold_valid_o[h] || !seq_younger(replay_bits_o[l].id.seq, mem_hold_o[h].id.seq))) begin
                    mem_hold_valid_o[h] = 1;
                    mem_hold_o[h]       = replay_bits_o[l];
                end
        end
    end

    // stores are all in the cache order. Device store may retire before its AXI reply, so count it here
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) store_empty_o[h] = cb_empty[h] && device_store_drained[h] && sq_ret_empty[h];
    end

    assign load_stale_o = '{default: '0};

    // ========== Store Set : Status ==========
    // A predicted load waits for its store while mdp_noa is 1 (address) or mdp_nod is 1 (data).
    // Stores of the same set make a chain, address is known only when all older ones in the chain are known
    always_comb begin
        for (int p = 0; p < 2; p++)
            for (int u = 0; u < 4; u++)
                pub_sta[p][u] = publish_valid_i[p] && u < int'(publish_bits_i[p].count) && publish_bits_i[p].uops[u].fu == NEO_FU_STA &&
                    !publish_bits_i[p].fault[u].valid &&
                    !killed_harts(publish_bits_i[p].uops[u].id.arch, ctrl_flush_i, ctrl_flush_valid_i);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            mdp_pub[h] = '0;
            for (int i = 0; i < 64; i++) begin
                mdp_seq_d[h][i] = mdp_seq_q[h][i];
                mdp_pv_d[h][i]  = mdp_pv_q[h][i];
            end
            for (int p = 0; p < 2; p++)
                for (int u = 0; u < 4; u++)
                    if(pub_sta[p][u] && publish_bits_i[p].uops[u].id.arch.hart == 2'(h)) begin
                        mdp_pub[h][publish_bits_i[p].uops[u].mdp_ssn]   = 1;
                        mdp_seq_d[h][publish_bits_i[p].uops[u].mdp_ssn] = publish_bits_i[p].uops[u].id.arch.seq[15:0];
                        mdp_pv_d[h][publish_bits_i[p].uops[u].mdp_ssn]  = publish_bits_i[p].uops[u].mdp_prev;
                    end
        end
    end

    // address counts when load queue takes it, not earlier. A fault store has no data, so it is done too
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            mdp_arr_a[h] = '0;
            mdp_arr_d[h] = '0;
            for (int k = 0; k < 2; k++) begin
                if(sr_pend_q[k] && ls_r[k] && sr_hold_q[k].op.id.arch.hart == 2'(h)) begin
                    mdp_arr_a[h][sr_hold_q[k].op.mdp_ssn] = 1;
                    if(sr_hold_q[k].fault.valid) mdp_arr_d[h][sr_hold_q[k].op.mdp_ssn] = 1;
                end
                if(sd_v[k] && sd_r[k] && sd_b[k].op.id.arch.hart == 2'(h)) mdp_arr_d[h][sd_b[k].op.mdp_ssn] = 1;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int i = 0; i < 64; i++) mdp_kill[h][i] = killed16(mdp_seq_q[h][i], ctrl_flush_i[h], ctrl_flush_valid_i[h]);
            mdp_live_d[h] = (mdp_live_q[h] & ~mdp_kill[h]) | mdp_pub[h];
            mdp_a_d[h]    = (mdp_a_q[h] | mdp_arr_a[h]) & ~mdp_pub[h];
            mdp_d_d[h]    = (mdp_d_q[h] | mdp_arr_d[h]) & ~mdp_pub[h];
        end
    end

    // chain ends when the older store number is used again
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int i = 0; i < 64; i++) mdp_hp_d[h][i] = mdp_hp_q[h][i] && !mdp_pub[h][mdp_pv_q[h][i]];
            for (int p = 0; p < 2; p++)
                for (int u = 0; u < 4; u++)
                    if(pub_sta[p][u] && publish_bits_i[p].uops[u].id.arch.hart == 2'(h))
                        mdp_hp_d[h][publish_bits_i[p].uops[u].mdp_ssn] = publish_bits_i[p].uops[u].mdp_wait;
        end
    end

    // one step of the chain each cycle
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 64; i++)
                mdp_ach_d[h][i] = mdp_a_d[h][i] && !mdp_pub[h][i] &&
                    (!mdp_hp_d[h][i] || !mdp_live_d[h][mdp_pv_d[h][i]] || mdp_ach_q[h][mdp_pv_d[h][i]]);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            mdp_noa[h]   = mdp_live_q[h] & ~mdp_ach_q[h];
            mdp_noa_d[h] = mdp_live_d[h] & ~mdp_ach_d[h];
            mdp_nod_d[h] = mdp_live_d[h] & ~mdp_d_d[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                mdp_live_q[h] <= '0;
                mdp_a_q[h]    <= '0;
                mdp_d_q[h]    <= '0;
                mdp_hp_q[h]   <= '0;
                mdp_ach_q[h]  <= '0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                mdp_live_q[h] <= mdp_live_d[h];
                mdp_a_q[h]    <= mdp_a_d[h];
                mdp_d_q[h]    <= mdp_d_d[h];
                mdp_hp_q[h]   <= mdp_hp_d[h];
                mdp_ach_q[h]  <= mdp_ach_d[h];
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 64; i++) begin
                    mdp_seq_q[h][i] <= '0;
                    mdp_pv_q[h][i]  <= '0;
                end
        end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 64; i++) begin
                    mdp_seq_q[h][i] <= mdp_seq_d[h][i];
                    mdp_pv_q[h][i]  <= mdp_pv_d[h][i];
                end
    end

    // ========== Store Set : Training ==========
    // memory order replay of each hart
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            mv_v[h] = 0;
            mv_b[h] = '0;
            for (int l = 0; l < NEO_HARTS; l++)
                if(replay_valid_o[l] && replay_ready_i[l] && int'(replay_bits_o[l].id.hart) == h) begin
                    mv_v[h] = 1;
                    mv_b[h] = replay_bits_o[l];
                end
        end
    end

    // one each cycle : violation, then a load that waited for store data without prediction, then LS2 report.
    // Load units take turns
    always_comb begin
        logic [1:0] u;
        tr_vio  = 0;
        tr_fwd  = 0;
        tr_rep  = 0;
        tr_kind = 0;
        tr_unit = 0;
        tr_lpc  = '0;
        tr_spc  = '0;
        for (int h = NEO_HARTS - 1; h >= 0; h--)
            if(mv_v[h] && !lq_rmr[h]) begin
                tr_vio = 1;
                tr_lpc = mv_b[h].target;
                tr_spc = lq_spc[h];
            end
        for (int k = 0; k < 4; k++) begin
            u = mdp_rr_q + 2'(k);
            if(!tr_vio && !tr_fwd && lu_ft_v[u]) begin
                tr_fwd  = 1;
                tr_kind = 3'd6;
                tr_unit = u;
                tr_lpc  = lu_ft_lpc[u];
                tr_spc  = lu_ft_spc[u];
            end
        end
        for (int k = 0; k < 4; k++) begin
            u = mdp_rr_q + 2'(k);
            if(!tr_vio && !tr_fwd && !tr_rep && lu_mt_v[u]) begin
                tr_rep  = 1;
                tr_kind = lu_mt_k[u];
                tr_unit = u;
                tr_lpc  = lu_mt_pc[u];
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) mdp_train_valid_o <= 0;
        else        mdp_train_valid_o <= tr_vio || tr_fwd || tr_rep;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            mdp_train_kind_o    <= 0;
            mdp_train_load_pc_o <= '0;
        end
        else if(tr_vio || tr_fwd || tr_rep) begin
            mdp_train_kind_o    <= tr_kind;
            mdp_train_load_pc_o <= tr_lpc;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                   mdp_train_store_pc_o <= '0;
        else if(tr_vio || tr_fwd) mdp_train_store_pc_o <= tr_spc;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                   mdp_rr_q <= 0;
        else if(tr_fwd || tr_rep) mdp_rr_q <= tr_unit + 2'd1;
    end

    // ========== Load Units ==========
    for (genvar i = 0; i < 4; i++) begin : g_pipe
        neo_load_unit #(
            .CID (i),
            .RBN (LB_DEPTH)) u_pipe (
            .mdp_noa_i                (mdp_noa),
            .mdp_noa_next_i           (mdp_noa_d),
            .mdp_nod_next_i           (mdp_nod_d),
            .mdp_pub_i                (mdp_pub),
            .mdp_seq_i                (mdp_seq_q),
            .mdp_train_valid_o        (lu_mt_v[i]),
            .mdp_train_kind_o         (lu_mt_k[i]),
            .report_fail_o            (lu_fail[i]),
            .nuke_valid_o             (lu_nuke_v[i]),
            .nuke_bits_o              (lu_nuke_b[i]),
            .mdp_train_pc_o           (lu_mt_pc[i]),
            .clk_i,
            .rst_ni,
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o         (lp_quiet[i]),
            .init_done_o              (lp_init[i]),
            .ctrl_flush_i,
            .ctrl_flush_valid_i,
            .ctrl_flush_ack_o         (lp_ack[i]),
            .in_valid_i               (lu_in_v[i]),
            .in_bits_i                (lu_in_b[i]),
            .in_ready_o               (lu_in_r[i]),
            .free_o                   (load_free_o[i]),
            .in_l2l_i                 (lu_l2l[i]),
            .in_l2l_partner_i         (lu_l2lp[i]),
            .partner_base_i           (lu_base[i^1]),
            .partner_base_tag_i       (lu_base_tag[i^1]),
            .partner_base_valid_i     (lu_base_v[i^1]),
            .base_o                   (lu_base[i]),
            .base_tag_o               (lu_base_tag[i]),
            .base_valid_o             (lu_base_v[i]),
            .port_va_o                (lu_port_va[i]),
            .probe_valid_o            (tlb_probe_valid_o[i]),
            .probe_hart_o             (tlb_probe_hart_o[i]),
            .probe_va_o               (tlb_probe_va_o[i]),
            .probe_size_o             (tlb_probe_size_o[i]),
            .probe_hit_i              (tlb_probe_hit_i[i]),
            .probe_pa_i               (tlb_probe_pa_i[i]),
            .probe_pma_i              (tlb_probe_pma_i[i]),
            .load_valid_o             (lu_ld_v[i]),
            .load_set_o               (lu_ld_set[i]),
            .load_chunk_o             (lu_ld_chunk[i]),
            .load_hash_o              (lu_ld_hash[i]),
            .load_grant_i             (lu_ld_g[i]),
            .load_predicted_i         (lu_ld_p[i]),
            .load_pending_i           (lu_ld_pend[i]),
            .utag_train_i             (utag_train),
            .load_pending_mshr_i      (lu_ld_pm[i]),
            .mshr_release_i           (mshr_rel),
            .lalloc_valid_o           (la_v[i]),
            .lalloc_line_o            (la_line[i]),
            .lalloc_hash_o            (la_hash[i]),
            .lalloc_hart_o            (la_hart[i]),
            .lalloc_ack_i             (la_ack[i]),
            .lalloc_res_i             (la_res[i]),
            .lalloc_mshr_i            (la_mshr[i]),
            .load_line_o              (lu_ld_line[i]),
            .load_be_o                (lu_ld_be[i]),
            .load_hit_i               (lu_ld_hit[i]),
            .load_retry_i             (lu_ld_retry[i]),
            .load_pfhit_i             (lu_ld_pfhit[i]),
            .pft_valid_o              (pft_v[i]),
            .pft_present_o            (pft_present[i]),
            .pft_pfhit_o              (pft_pfhit[i]),
            .pft_hart_o               (pft_hart[i]),
            .pft_pch_o                (pft_pch[i]),
            .pft_va_o                 (pft_va[i]),
            .pft_ppn_o                (pft_ppn[i]),
            .pft_hash_o               (pft_hash[i]),
            .pft_vhi_o                (pft_vhi[i]),
            .xp_valid_i               (xp_v && xp_unit == 2'(i)),
            .xp_va_i                  (xp_va),
            .xp_hart_i                (xp_hart),
            .xp_take_o                (xp_take_u[i]),
            .xr_valid_o               (xr_v_u[i]),
            .xr_line_o                (xr_line_u[i]),
            .xr_hash_o                (xr_hash_u[i]),
            .xr_hart_o                (xr_hart_u[i]),
            .load_data_i              (lu_ld_data[i]),
            .translation_valid_o      (ptr_v[i]),
            .translation_bits_o       (ptr_b[i]),
            .translation_ready_i      (ptr_r[i]),
            .translated_valid_i       (ptl_v[i]),
            .translated_bits_i        (ptl_b[i]),
            .translated_ready_o       (ptl_r[i]),
            .read_valid_o             (rd_v[i]),
            .read_bits_o              (rd_b[i]),
            .read_ready_i             (rd_r[i]),
            .read_response_valid_i    (rp_v[i]),
            .read_response_bits_i     (rp_b[i]),
            .read_response_ready_o    (rp_r[i]),
            .forward_valid_o          (fw_v[i]),
            .forward_bits_o           (fw_b[i]),
            .forward_ready_i          (fw_r[i]),
            .forward_wait_i           (sq_wait[i]),
            .forward_waiter_valid_i   (sq_wtr_v[i]),
            .forward_waiter_pc_i      (sq_wtr_pc[i]),
            .fwd_train_valid_o        (lu_ft_v[i]),
            .fwd_train_load_pc_o      (lu_ft_lpc[i]),
            .fwd_train_store_pc_o     (lu_ft_spc[i]),
            .forwarded_valid_i        (fo_v[i]),
            .forwarded_bits_i         (fo_b[i]),
            .forwarded_ready_o        (fo_r[i]),
            .launched_valid_o         (l1a_v[i]),
            .launched_bits_o          (l1a_b[i]),
            .launched_ready_i         (l1a_r[i]),
            .report_valid_o           (l1p_v[i]),
            .report_bits_o            (l1p_b[i]),
            .device_candidate_valid_o (lu_dc_v[i]),
            .device_candidate_bits_o  (lu_dc_b[i]),
            .device_candidate_ready_i (lu_dc_r[i]),
            .fast_valid_o             (load_fast_valid_o[i]),
            .fast_bits_o              (load_fast_bits_o[i]),
            .lane_credit_i            (load_lane_credit_i[i]),
            .store_data_i             (sd_arrive),
            .slow_valid_o             (pres_v[i]),
            .slow_bits_o              (pres_b[i]),
            .slow_ready_i             (pres_r[i]),
            .prewake_valid_o          (load_prewake_valid_o[i]),
            .prewake_bits_o           (load_prewake_bits_o[i]),
            .backlog_o                (load_backlog_o[i]),
            .wake_valid_o             (load_wake_valid_o[i]),
            .wake_bits_o              (load_wake_bits_o[i]),
            .confirm_valid_o          (load_confirm_valid_o[i]),
            .confirm_bits_o           (load_confirm_bits_o[i])
        );

        neo_fwd_join u_join (
            .clk_i,
            .rst_ni,
            .req_valid_i    (fw_v[i]),
            .req_ready_o    (fw_r[i]),
            .req_bits_i     (fw_b[i]),
            .rsp_valid_o    (fo_v[i]),
            .rsp_ready_i    (fo_r[i]),
            .rsp_bits_o     (fo_b[i]),
            .sq_req_valid_o (sqf_v[i]),
            .sq_req_ready_i (sqf_r[i]),
            .sq_req_bits_o  (sqf_b[i]),
            .sq_rsp_valid_i (sqo_v[i]),
            .sq_rsp_ready_o (sqo_r[i]),
            .sq_rsp_bits_i  (sqo_b[i]),
            .cb_req_valid_o (cbf_v[i]),
            .cb_req_ready_i (cbf_r[i]),
            .cb_req_bits_o  (cbf_b[i]),
            .cb_rsp_valid_i (cbo_v[i]),
            .cb_rsp_ready_o (cbo_r[i]),
            .cb_rsp_bits_i  (cbo_b[i])
        );
    end

    // ========== Queues ==========
    neo_store_queue #(
        .DEPTH             (ST_DEPTH)) u_sq (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o         (sq_quiet),
        .init_done_o              (sq_init),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o         (sq_ack),
        .context_i,
        .dirty_request_valid_o    (dirty_v),
        .dirty_request_ready_i    (dirty_r),
        .dirty_request_bits_o     (dirty_b),
        .dirty_response_valid_i   (dirty_rsp_v),
        .dirty_response_ready_o   (dirty_rsp_r),
        .dirty_response_bits_i    (dirty_rsp_b),
        .address_valid_i          (sa_v),
        .address_bits_i           (sa_b),
        .address_ready_o          (sa_r),
        .data_valid_i             (sd_v),
        .data_bits_i              (sd_b),
        .data_ready_o             (sd_r),
        .forward_valid_i          (sqf_v),
        .forward_bits_i           (sqf_b),
        .forward_ready_o          (sqf_r),
        .forward_wait_o           (sq_wait),
        .forward_waiter_valid_o   (sq_wtr_v),
        .forward_waiter_pc_o      (sq_wtr_pc),
        .forwarded_valid_o        (sqo_v),
        .forwarded_bits_o         (sqo_b),
        .forwarded_ready_i        (sqo_r),
        .authorize_valid_i        (sqa_v),
        .authorize_bits_i         (head_bits_i),
        .authorize_ready_o        (sqa_r),
        .authorized_valid_o       (sqd_v),
        .authorized_bits_o        (sqd_b),
        .authorized_ready_i       (sqd_r),
        .committed_valid_o        (cm_v),
        .committed_bits_o         (cm_b),
        .committed_ready_i        (cm_r),
        .device_candidate_valid_o (sdv_v),
        .device_candidate_bits_o  (sdv_b),
        .device_candidate_ready_i (sdr),
        .complete_valid_o         (sqk_v),
        .complete_bits_o          (sqk_b),
        .complete_ready_i         (sqk_r),
        .free_o                   (sq_free),
        .empty_o                  (sq_empty),
        .retire_valid_i,
        .retire_bits_i,
        .retired_empty_o          (sq_ret_empty),
        .senior_o                 (store_senior_o)
    );

    neo_store_buffer u_cb (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o      (cb_quiet),
        .init_done_o           (cb_init),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o      (cb_ack),
        .machine_error_valid_o (machine_error_valid_o[0:1]),
        .machine_error_bits_o  (machine_error_bits_o[0:1]),
        .enqueue_valid_i       (cm_v),
        .enqueue_bits_i        (cm_b),
        .enqueue_ready_o       (cm_r),
        .write_valid_o         (w_v),
        .write_bits_o          (w_b),
        .write_ready_i         (w_r),
        .response_valid_i      (wr_v),
        .response_bits_i       (wr_b),
        .response_ready_o      (wr_r),
        .forward_valid_i       (cbf_v),
        .forward_bits_i        (cbf_b),
        .forward_ready_o       (cbf_r),
        .forwarded_valid_o     (cbo_v),
        .forwarded_bits_o      (cbo_b),
        .forwarded_ready_i     (cbo_r),
        .empty_o               (cb_empty),
        .hint_valid_o          (cbh_v),
        .hint_line_o           (cbh_line),
        .hint_hart_o           (cbh_hart)
    );

    neo_load_queue #(
        .DEPTH (LD_DEPTH)
    ) u_lq (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o       (lq_quiet),
        .init_done_o            (lq_init),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o       (lq_ack),
        .enqueue_valid_i        (l1a_v),
        .enqueue_bits_i         (l1a_b),
        .enqueue_ready_o        (l1a_r),
        .issue_valid_o          (),
        .issue_bits_o           (),
        .issue_ready_i          (always_ready_h),
        .response_valid_i       (l1p_v),
        .response_bits_i        (l1p_b),
        .response_ready_o       (l1p_r),
        .store_resolved_valid_i (sr_pend_q),
        .store_resolved_bits_i  (sr_hold_q),
        .store_resolved_ready_o (ls_r),
        .replay_valid_o         (replay_valid_o),
        .replay_bits_o          (replay_bits_o),
        .replay_ready_i         (replay_ready_i),
        .replay_store_pc_o      (lq_spc),
        .response_fail_i        (lu_fail),
        .replay_mr_o            (lq_rmr),
        .nuke_valid_i           (lu_nuke_v),
        .nuke_bits_i            (lu_nuke_b),
        .retire_valid_i         (retire_valid_i),
        .retire_bits_i          (retire_bits_i),
        .free_o                 (lq_free)
    );

    // ========== L1D ==========
    neo_l1d u_l1d (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o        (l1_quiet),
        .init_done_o             (l1_init),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o        (l1_ack),
        .vector_valid_i          (vc_v),
        .vector_bits_i           (vc_b),
        .vector_ready_o          (vc_r),
        .vector_response_valid_o (vcr_v),
        .vector_response_bits_o  (vcr_b),
        .vector_response_ready_i (vcr_r),
        .machine_error_valid_o   (machine_error_valid_o[6]),
        .machine_error_bits_o    (machine_error_bits_o[6]),
        .read_valid_i            (rd_v),
        .read_bits_i             (rd_b),
        .read_ready_o            (rd_r),
        .read_response_valid_o   (rp_v),
        .read_response_bits_o    (rp_b),
        .read_response_ready_i   (rp_r),
        .write_valid_i           (w_v),
        .write_bits_i            (w_b),
        .write_ready_o           (w_r),
        .write_response_valid_o  (wr_v),
        .write_response_bits_o   (wr_b),
        .write_response_ready_i  (wr_r),
        .line_valid_o            (dl_v),
        .line_bits_o             (dl_b),
        .line_ready_i            (dl_r),
        .line_response_valid_i   (dlrsp_v),
        .line_response_bits_i    (dlrsp_b),
        .line_response_ready_o   (dlrsp_r),
        .probe_valid_i,
        .probe_bits_i,
        .probe_ready_o,
        .probe_response_valid_o,
        .probe_response_bits_o,
        .probe_response_ready_i,
        .atomic_valid_i          (dl_at_v),
        .atomic_bits_i           (px_b),
        .atomic_ready_o          (dl_at_r),
        .atomic_response_valid_o (dl_ar_v),
        .atomic_response_bits_o  (dl_ar_b),
        .atomic_response_ready_i (dl_ar_r),
        .reservation_clear_i     (reservation_clear),
        .load_valid_i            (lu_ld_v),
        .load_set_i              (lu_ld_set),
        .load_chunk_i            (lu_ld_chunk),
        .load_hash_i             (lu_ld_hash),
        .load_grant_o            (lu_ld_g),
        .load_predicted_o        (lu_ld_p),
        .load_pending_o          (lu_ld_pend),
        .utag_train_o            (utag_train),
        .load_pending_mshr_o     (lu_ld_pm),
        .mshr_release_o          (mshr_rel),
        .lalloc_valid_i          (la_v),
        .lalloc_line_i           (la_line),
        .lalloc_hash_i           (la_hash),
        .lalloc_hart_i           (la_hart),
        .lalloc_ack_o            (la_ack),
        .lalloc_res_o            (la_res),
        .lalloc_mshr_o           (la_mshr),
        .load_line_i             (lu_ld_line),
        .load_be_i               (lu_ld_be),
        .load_hit_o              (lu_ld_hit),
        .load_retry_o            (lu_ld_retry),
        .load_data_o             (lu_ld_data),
        .load_pfhit_o            (lu_ld_pfhit),
        .pf_valid_i              (pf_v),
        .pf_line_i               (pf_line),
        .pf_hash_i               (pf_hash),
        .pf_hart_i               (pf_hart),
        .pf_hv_i                 (pf_hv),
        .pf_take_o               (pf_take)
    );

    // ========== L1D Prefetch ==========
    neo_l1d_prefetch u_l1pf (
        .clk_i,
        .rst_ni,
        .flush_i         (ctrl_flush_valid_i),
        .train_valid_i   (pft_v),
        .train_present_i (pft_present),
        .train_pfhit_i   (pft_pfhit),
        .train_hart_i    (pft_hart),
        .train_pch_i     (pft_pch),
        .train_va_i      (pft_va),
        .train_ppn_i     (pft_ppn),
        .train_hash_i    (pft_hash),
        .train_vhi_i     (pft_vhi),
        .pf_valid_o      (pf_v),
        .pf_line_o       (pf_line),
        .pf_hash_o       (pf_hash),
        .pf_hart_o       (pf_hart),
        .pf_hv_o         (pf_hv),
        .pf_take_i       (pf_take),
        .xp_valid_o      (xp_v),
        .xp_va_o         (xp_va),
        .xp_hart_o       (xp_hart),
        .xp_unit_o       (xp_unit),
        .xp_take_i       (xp_take_u[0] || xp_take_u[1] || xp_take_u[2] || xp_take_u[3]),
        .xl_valid_o      (pf_tlb_valid_o),
        .xl_va_o         (pf_tlb_va_o),
        .xl_hart_o       (pf_tlb_hart_o),
        .xl_tag_o        (pf_tlb_tag_o),
        .xl_ready_i      (pf_tlb_ready_i),
        .xr_valid_i      (xr_v),
        .xr_line_i       (xr_line),
        .xr_hash_i       (xr_hash),
        .xr_hart_i       (xr_hart),
        .st_valid_i      (sth_v),
        .st_line_i       (sth_line),
        .st_hart_i       (sth_hart)
    );

    // store hint : 0 store buffer will write it soon, 1 store enters the store buffer
    always_comb begin
        sth_v[0]    = cbh_v;
        sth_line[0] = cbh_line;
        sth_hart[0] = cbh_hart;
        sth_v[1]    = cm_v[0] && cm_r[0] && cm_b[0].attributes == 8'd0;
        sth_line[1] = cm_b[0].pa[55:6];
        sth_hart[1] = cm_b[0].id.arch.hart;
    end

    // cross page answer, from L2 TLB or from one load unit. Only one is valid
    always_comb begin
        xr_v    = pf_tlb_rsp_valid_i;
        xr_line = (pf_tlb_rsp_valid_i)? pf_tlb_rsp_line_i : '0;
        xr_hash = (pf_tlb_rsp_valid_i)? pf_tlb_rsp_tag_i[7:0] : '0;
        xr_hart = (pf_tlb_rsp_valid_i)? pf_tlb_rsp_hart_i : '0;
        for (int u = 0; u < 4; u++) begin
            xr_v    |= xr_v_u[u];
            xr_line |= (xr_v_u[u])? xr_line_u[u] : '0;
            xr_hash |= (xr_v_u[u])? xr_hash_u[u] : '0;
            xr_hart |= (xr_v_u[u])? xr_hart_u[u] : '0;
        end
    end

    // ========== Line Port ==========
    // port 0 : L1D miss. port 1 : L1D writeback, NC and NC atomic, tag[15:14] tells which
    assign line_valid_o[0]          = dl_v[0];
    assign line_bits_o[0]           = dl_b[0];
    assign dl_r[0]                  = line_ready_i[0];
    assign dlrsp_v[0]               = line_response_valid_i[0];
    assign dlrsp_b[0]               = line_response_bits_i[0];
    assign line_response_ready_o[0] = dlrsp_r[0];

    neo_rv_mux2 #(
        .T           (neo_line_req_t),
        .ROUND_ROBIN (1)
    ) u_nc_line_mux (
        .clk_i,
        .rst_ni,
        .a_valid_i (dl_v[1]),
        .a_ready_o (dl_r[1]),
        .a_bits_i  (dl_b[1]),
        .b_valid_i (ncm_v),
        .b_ready_o (ncm_r),
        .b_bits_i  (ncm_b),
        .valid_o   (line_valid_o[1]),
        .ready_i   (line_ready_i[1]),
        .bits_o    (line_bits_o[1])
    );

    neo_rv_mux2 #(
        .T           (neo_line_req_t),
        .ROUND_ROBIN (1)
    ) u_nc_kind_mux (
        .clk_i,
        .rst_ni,
        .a_valid_i (ncl_v),
        .a_ready_o (ncl_r),
        .a_bits_i  (ncl_b),
        .b_valid_i (al_v),
        .b_ready_o (al_r),
        .b_bits_i  (al_b),
        .valid_o   (ncm_v),
        .ready_i   (ncm_r),
        .bits_o    (ncm_b)
    );

    assign dlrsp_v[1]               = line_response_valid_i[1] && line_response_bits_i[1].tag[15];
    assign dlrsp_b[1]               = line_response_bits_i[1];
    assign nclr_v                   = line_response_valid_i[1] && line_response_bits_i[1].tag[15:14] == 0;
    assign alrsp_v                  = line_response_valid_i[1] && line_response_bits_i[1].tag[15:14] == 1;
    assign line_response_ready_o[1] = (line_response_bits_i[1].tag[15])? dlrsp_r[1] :
        (line_response_bits_i[1].tag[14])? alrsp_r : nclr_r;

    // ========== Translation : Store Request ==========
    // oldest one that needs translation. A request on hold must not change
    always_comb begin
        logic [SNW-1:0] k;
        for (int h = 0; h < NEO_HARTS; h++) begin
            rreq_v[h] = 0;
            rreq[h]   = '1;
            for (int j = SN - 1; j >= 0; j--) begin
                k = rhead_q[h] + SNW'(j);
                if((SNW + 1)'(j) < rcount_q[h] && rs_q[h][k] == T_REQ) begin
                    rreq_v[h] = 1;
                    rreq[h]   = k;
                end
            end
            if(sth_q[h] && !sth_ramo_q[h]) begin
                rreq_v[h] = 1;
                rreq[h]   = sth_slot_q[h];
            end
            ramo_sel[h] = (sth_q[h])? sth_ramo_q[h] : ts_q[h] == T_REQ;
        end
    end

    // ring slot, or atomic (tag 0x100). CBO asks for the whole line
    always_comb begin
        neo_mem_op_t o;
        for (int h = 0; h < NEO_HARTS; h++) begin
            o        = (!ramo_sel[h] && rreq_v[h])? rop_q[h][rreq[h]] : top_q[h];
            str_b[h] = '0;
            if(!ramo_sel[h] && rreq_v[h]) begin
                str_v[h]        = 1;
                str_b[h].tag    = 32'h110 | 32'(rreq[h]);
                str_b[h].access = 2'd2;
                str_b[h].size   = (int'(o.va[3:0]) + (1 << int'(o.op.mem_size)) > 16)? 3'd0 : o.op.mem_size;
            end
            else begin
                str_v[h]        = ts_q[h] == T_REQ;
                str_b[h].tag    = 32'h100;
                str_b[h].access = (tamo_q[h])? 2'd3 : 2'd2;
                str_b[h].size   = (!tamo_q[h] && int'(o.va[3:0]) + (1 << int'(o.op.mem_size)) > 16)? 3'd0 : o.op.mem_size;
            end
            str_b[h].id          = o.op.id;
            str_b[h].hart        = 2'(h);
            str_b[h].va          = o.va;
            str_b[h].hv          = is_hlsv(o.op.insn);
            str_b[h].ctx_version = (sth_q[h])? sth_ctx_q[h] : context_i[h].ctx_version;
            if((ramo_sel[h] || !rreq_v[h]) && tamo_q[h] && is_cbo(o)) begin
                str_b[h].va       = {o.va[63:6], 6'b0};
                str_b[h].size     = 6;
                str_b[h].cbo      = o.op.insn[31:20] != 12'h004;
                str_b[h].cbo_zero = o.op.insn[31:20] == 12'h004;
                str_b[h].access   = (o.op.insn[31:20] != 12'h004)? 2'd3 : 2'd2;
            end
            else if((ramo_sel[h] || !rreq_v[h]) && tamo_q[h] && o.op.insn[31:27] == 2) str_b[h].access = 1; // LR
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                sth_q[h]      <= 0;
                sth_ramo_q[h] <= 0;
                sth_slot_q[h] <= '0;
                sth_ctx_q[h]  <= '0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                sth_q[h]      <= str_v[h] && !str_r[h];
                sth_ramo_q[h] <= ramo_sel[h];
                sth_slot_q[h] <= rreq[h];
                sth_ctx_q[h]  <= str_b[h].ctx_version;
            end
    end

    // ========== Translation : Lane Mux ==========
    // hart side -> lane, a lane without hart gets 0
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            tl_sv[h]   = 0;
            tl_sb[h]   = '0;
            tl_vv[h]   = 0;
            tl_vb[h]   = '0;
            tl_hd_v[h] = 0;
            tl_hd_b[h] = '0;
        end
        for (int h = 0; h < NEO_HARTS; h++) begin
            tl_sv[h]   = str_v[h];
            tl_sb[h]   = str_b[h];
            tl_vv[h]   = vtr_v[h];
            tl_vb[h]   = vtr_b[h];
            tl_hd_v[h] = head_tr_v[h];
            tl_hd_b[h] = head_tr_b[h];
        end
    end

    // load slow path (0) and store (1) take turns. Request on hold keeps its first ctx version
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            if(mux_lock_q[h])                 mux_sel[h] = mux_sel_q[h];
            else if(tl_sv[h] && ptr_v[h]) mux_sel[h] = !mux_sel_q[h];
            else                               mux_sel[h] = tl_sv[h];
            lt_v[h] = (mux_sel[h])? tl_sv[h] : ptr_v[h];
            lt_b[h] = (mux_sel[h])? tl_sb[h] : ptr_b[h];
            if(!mux_sel[h]) lt_b[h].ctx_version = (mux_lock_q[h])? mux_ctx_q[h] : context_i[ptr_b[h].hart].ctx_version;
        end
    end

    // vector uses the lane when load and store do not
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            vsel[h]      = (vlock_q[h])? vsel_q[h] : (tl_vv[h] && !lt_v[h]);
            base_tr_v[h] = (vsel[h])? tl_vv[h] : lt_v[h];
            base_tr_b[h] = (vsel[h])? tl_vb[h] : lt_b[h];
        end
    end

    always_comb begin
        for (int h = 0; h < 4; h++) begin
            lt_r[h]  = !vsel[h] && base_tr_r[h];
            tl_vr[h] = vsel[h] && base_tr_r[h];
            ptr_r[h] = !mux_sel[h] && lt_r[h];
            tl_sr[h] = mux_sel[h] && lt_r[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            str_r[h]     = tl_sr[h];
            vtr_r[h]     = tl_vr[h];
            head_tr_r[h] = tl_hd_r[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < 4; h++) mux_lock_q[h] <= 0;
        else
            for (int h = 0; h < 4; h++) mux_lock_q[h] <= lt_v[h] && !lt_r[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < 4; h++) mux_sel_q[h] <= 0;
        else
            for (int h = 0; h < 4; h++) if(lt_v[h]) mux_sel_q[h] <= (lt_r[h])? !mux_sel[h] : mux_sel[h];
    end

    always_ff @(posedge clk_i) begin
        for (int h = 0; h < 4; h++) if(rst_ni && lt_v[h] && !lt_r[h] && !mux_lock_q[h]) mux_ctx_q[h] <= lt_b[h].ctx_version;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < 4; h++) begin
                vlock_q[h] <= 0;
                vsel_q[h]  <= 0;
            end
        else
            for (int h = 0; h < 4; h++) begin
                vlock_q[h] <= base_tr_v[h] && !base_tr_r[h];
                vsel_q[h]  <= vsel[h];
            end
    end

    // ----- request at ROB head : dirty bit -----
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            head_tr_v[h] = dirty_v[h] || as_q[h] == AS_DREQ;
            head_tr_b[h] = '0;
            if(dirty_v[h]) head_tr_b[h] = dirty_b[h];
            else begin
                head_tr_b[h].tag            = 32'h800;
                head_tr_b[h].id             = aop_q[h].op.id;
                head_tr_b[h].hart           = 2'(h);
                head_tr_b[h].va             = (is_cbo(aop_q[h]))? {aop_q[h].va[63:6], 6'b0} : aop_q[h].va;
                head_tr_b[h].size           = (is_cbo(aop_q[h]))? 3'd6 : aop_q[h].op.mem_size;
                head_tr_b[h].access         = (is_cbo(aop_q[h]))? 2'd2 : 2'd3;
                head_tr_b[h].cbo_zero       = is_cbo(aop_q[h]);
                head_tr_b[h].ctx_version    = context_i[h].ctx_version;
                head_tr_b[h].nonspeculative = 1;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) dirty_r[h] = head_tr_r[h] && dirty_v[h];
    end

    for (genvar h = 0; h < 4; h++) begin : g_head_translation
        neo_rv_mux2 #(
            .T (neo_tlb_req_t)
        ) u_mux (
            .clk_i,
            .rst_ni,
            .a_valid_i (base_tr_v[h]),
            .a_ready_o (base_tr_r[h]),
            .a_bits_i  (base_tr_b[h]),
            .b_valid_i (tl_hd_v[h]),
            .b_ready_o (tl_hd_r[h]),
            .b_bits_i  (tl_hd_b[h]),
            .valid_o   (translation_valid_o[h]),
            .ready_i   (translation_ready_i[h]),
            .bits_o    (translation_bits_o[h])
        );
    end

    // ========== Translation : Response ==========
    // tag : [10] dirty of store queue, [11] dirty of atomic, [8] store / atomic, [9] vector, others are loads
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            tl_dirty_r[h] = 0;
            tl_dwait[h]   = 0;
            tl_st_wait[h] = 0;
            tl_vec_r[h]   = 0;
        end
        for (int h = 0; h < NEO_HARTS; h++) begin
            tl_dirty_r[h] = dirty_rsp_r[h];
            tl_dwait[h]   = as_q[h] == AS_DWAIT;
            tl_st_wait[h] = (translated_bits_i[h].tag[4])? rs_q[h][translated_bits_i[h].tag[SNW-1:0]] == T_WAIT : ts_q[h] == T_WAIT;
            tl_vec_r[h]   = vtr_rsp_r[h];
        end
    end

    always_comb begin
        for (int h = 0; h < 4; h++) begin
            if(!translated_valid_i[h])                 translated_ready_o[h] = 1;
            else if(translated_bits_i[h].tag[10]) translated_ready_o[h] = tl_dirty_r[h];
            else if(translated_bits_i[h].tag[11]) translated_ready_o[h] = tl_dwait[h];
            else if(translated_bits_i[h].tag[8])  translated_ready_o[h] = tl_st_wait[h];
            else if(translated_bits_i[h].tag[9])  translated_ready_o[h] = tl_vec_r[h];
            else                                    translated_ready_o[h] = ptl_r[h];
        end
    end

    // load tag[13:12] is its hart
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            tl_dirty_v[h] = translated_valid_i[h] && translated_bits_i[h].tag[10];
            tl_vec_v[h]   = translated_valid_i[h] && translated_bits_i[h].tag[11:8] == 4'b0010;
            ptl_v[h]      = translated_valid_i[h] && translated_bits_i[h].tag[11:8] == 4'b0000;
            ptl_b[h]      = translated_bits_i[h];
            if(ptl_v[h] && translated_bits_i[h].status == NEO_STATUS_OK &&
               translated_bits_i[h].ctx_version != context_i[translated_bits_i[h].tag[13:12]].ctx_version)
                ptl_b[h].status = NEO_STATUS_STALE;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            dirty_rsp_v[h] = tl_dirty_v[h];
            dirty_rsp_b[h] = translated_bits_i[h];
            vtr_rsp_v[h]   = tl_vec_v[h];
            vtr_rsp_b[h]   = translated_bits_i[h];
            tr_retry[h]    = translated_bits_i[h].status == NEO_STATUS_RETRY || translated_bits_i[h].status == NEO_STATUS_STALE ||
                translated_bits_i[h].ctx_version != context_i[h].ctx_version;
        end
    end

    // ========== Atomic : Translation ==========
    // one atomic / CBO each hart
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            ts_dead[h]   = tdead_q[h] || dead(top_q[h], ctrl_flush_i[h], ctrl_flush_valid_i[h]);
            ts_done[h]   = ts_q[h] == T_WAIT && translated_valid_i[h] && translated_bits_i[h].tag[8] && translated_ready_o[h];
            amo_start[h] = ts_q[h] == T_READY && tamo_q[h] && !ts_dead[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) ts_q[h] <= T_IDLE;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                for (int p = 0; p < NOP; p++)
                    if(amo_go[p] && int'(op_hart[p]) == h) ts_q[h] <= (operation_bits_i[p].fault.valid)? T_READY : T_REQ;
                if(ts_q[h] == T_REQ && str_v[h] && str_r[h]) ts_q[h] <= T_WAIT;
                if(ts_done[h] && ts_dead[h])                   ts_q[h] <= T_IDLE;
                else if(ts_done[h] && tr_retry[h])             ts_q[h] <= T_REQ;
                else if(ts_done[h])                             ts_q[h] <= T_READY;
                if(ts_q[h] == T_READY && tamo_q[h])            ts_q[h] <= T_IDLE;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                tdead_q[h] <= 0;
                tamo_q[h]  <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                for (int p = 0; p < NOP; p++)
                    if(amo_go[p] && int'(op_hart[p]) == h) begin
                        tdead_q[h] <= 0;
                        tamo_q[h]  <= 1;
                    end
                if(ts_q[h] != T_IDLE && dead(top_q[h], ctrl_flush_i[h], ctrl_flush_valid_i[h])) tdead_q[h] <= 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) top_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                for (int p = 0; p < NOP; p++) if(amo_go[p] && int'(op_hart[p]) == h) top_q[h] <= operation_bits_i[p];
                if(ts_done[h] && !ts_dead[h] && !tr_retry[h]) begin
                    top_q[h].pa             <= translated_bits_i[h].pa;
                    top_q[h].attributes     <= translated_bits_i[h].pma;
                    top_q[h].byte_enable    <= store_mask(top_q[h], translated_bits_i[h].pa);
                    top_q[h].dirty_deferred <= translated_bits_i[h].dirty_deferred;
                    top_q[h].fault          <= atomic_fault(top_q[h], translated_bits_i[h], tamo_q[h], context_i[h]);
                end
            end
    end

    // ========== Atomic : Execute ==========
    // prepared -> ROB head -> older stores are done -> (dirty bit) -> L1D does it -> result
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            dw_v[h]    = as_q[h] == AS_DWAIT && translated_valid_i[h] && translated_ready_o[h] && translated_bits_i[h].tag[11] &&
                !tr_retry[h];
            dw_ok[h]   = dw_v[h] && translated_bits_i[h].status == NEO_STATUS_OK && !translated_bits_i[h].fault.valid &&
                (translated_bits_i[h].pma != 1 || is_cbo(aop_q[h])) && !translated_bits_i[h].dirty_deferred;
            dw_bad[h]  = dw_v[h] && !dw_ok[h];
            amo_rsp[h] = as_q[h] == AS_RSP && ar_v && int'(ar_b.id.arch.hart) == h;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) as_q[h] <= AS_IDLE;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(amo_start[h]) as_q[h] <= (top_q[h].fault.valid)? AS_OUT : AS_PREP;
                case (as_q[h])
                    AS_PREP:  if(!apv_q[h] || apr[h]) as_q[h] <= AS_AWAIT;
                    AS_AWAIT: begin
                        if(dead(aop_q[h], ctrl_flush_i[h], ctrl_flush_valid_i[h])) as_q[h] <= AS_IDLE;
                        else if(amo_head_ready[h])                                    as_q[h] <= AS_EMPTY;
                    end
                    AS_EMPTY: if(store_empty_o[h]) as_q[h] <= (aop_q[h].dirty_deferred)? AS_DREQ : AS_REQ;
                    AS_DREQ:  if(head_tr_v[h] && head_tr_r[h] && !dirty_v[h]) as_q[h] <= AS_DWAIT;
                    AS_DWAIT: begin
                        if(dw_ok[h])       as_q[h] <= AS_REQ;
                        else if(dw_bad[h]) as_q[h] <= AS_OUT;
                        else if(translated_valid_i[h] && translated_ready_o[h] && translated_bits_i[h].tag[11]) as_q[h] <= AS_DREQ;
                    end
                    AS_REQ:   if(at_v && at_r && int'(at_sel) == h) as_q[h] <= AS_RSP;
                    AS_RSP:   if(amo_rsp[h]) as_q[h] <= AS_OUT;
                    AS_OUT:   if(!amo_v_q[h] && !adv_q[h]) as_q[h] <= AS_IDLE;
                    default: ;
                endcase
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) aop_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(amo_start[h]) aop_q[h] <= top_q[h];
                if(dw_ok[h]) begin
                    aop_q[h].pa             <= translated_bits_i[h].pa;
                    aop_q[h].attributes     <= translated_bits_i[h].pma;
                    aop_q[h].dirty_deferred <= 0;
                end
            end
    end

    // ----- prepared -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) apv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(as_q[h] == AS_PREP)         apv_q[h] <= 1;
                else if(apv_q[h] && apr[h]) apv_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) apb_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(as_q[h] == AS_PREP && (!apv_q[h] || apr[h])) begin
                    apb_q[h]                <= '0;
                    apb_q[h].id             <= aop_q[h].op.id;
                    apb_q[h].id.part        <= 0;
                    apb_q[h].status         <= NEO_STATUS_OK;
                    apb_q[h].kind           <= NEO_COMPLETION_KIND_PREPARED;
                    apb_q[h].head_ready     <= 1;
                    apb_q[h].needs_head     <= 1;
                    apb_q[h].head_operation <= NEO_HEAD_OP_AMO;
                end
    end

    // ----- done -----
    // L1D error -> LR cause 5, others 7
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(as_q[h] == AS_RSP) begin
                end_fault[h] = ar_b.fault;
                if(ar_b.status != NEO_STATUS_OK) begin
                    end_fault[h].valid = 1;
                    end_fault[h].cause = (aop_q[h].op.insn[31:27] == 2 && !is_cbo(aop_q[h]))? 5 : 7;
                    end_fault[h].tval  = aop_q[h].va;
                end
            end
            else begin
                end_fault[h] = translated_bits_i[h].fault;
                if(is_cbo(aop_q[h])) end_fault[h].tval = aop_q[h].va;
                if(!translated_bits_i[h].fault.valid) begin
                    end_fault[h]       = '0;
                    end_fault[h].valid = 1;
                    end_fault[h].cause = 64'd7;
                    end_fault[h].tval  = aop_q[h].va;
                end
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) adv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(dw_bad[h] || amo_rsp[h])     adv_q[h] <= 1;
                else if(adv_q[h] && adr[h]) adv_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) adb_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(dw_bad[h] || amo_rsp[h]) begin
                    adb_q[h]        <= '0;
                    adb_q[h].id     <= aop_q[h].op.id.arch;
                    adb_q[h].status <= (amo_rsp[h])? ar_b.status : NEO_STATUS_FAULT;
                    adb_q[h].fault  <= end_fault[h];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) amo_v_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(amo_v_q[h] && rm_r[h])                                                      amo_v_q[h] <= 0;
                else if((amo_start[h] && top_q[h].fault.valid) || dw_bad[h] || amo_rsp[h]) amo_v_q[h] <= 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) amo_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(amo_rsp[h])                                    amo_q[h] <= amo_result(aop_q[h], ar_b.data[63:0], end_fault[h]);
                else if(dw_bad[h])                                amo_q[h] <= amo_result(aop_q[h], 64'b0, end_fault[h]);
                else if(amo_start[h] && top_q[h].fault.valid) amo_q[h] <= amo_result(top_q[h], 64'b0, top_q[h].fault);
            end
    end

    // ----- pick one hart -----
    always_comb begin
        at_v   = at_lock_q;
        at_sel = at_sel_q;
        for (int h = NEO_HARTS - 1; h >= 0; h--)
            if(!at_lock_q && as_q[h] == AS_REQ) begin
                at_v   = 1;
                at_sel = 2'(h);
            end
    end

    // op 29 CBO, 30 cbo.zero
    always_comb begin
        at_b = '0;
        if(at_v) begin
            at_b.tag        = 32'(at_sel);
            at_b.id         = aop_q[at_sel].op.id;
            at_b.pa         = aop_q[at_sel].pa;
            at_b.size       = aop_q[at_sel].op.mem_size[1:0];
            at_b.attributes = aop_q[at_sel].attributes;
            at_b.data       = aop_q[at_sel].data[63:0];
            if(!is_cbo(aop_q[at_sel]))                            at_b.op = aop_q[at_sel].op.insn[31:27];
            else if(aop_q[at_sel].op.insn[31:20] == 12'h004) at_b.op = 5'd30;
            else                                                   at_b.op = 5'd29;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            at_lock_q <= 0;
            at_sel_q  <= 0;
        end
        else begin
            at_lock_q <= at_v && !at_r;
            at_sel_q  <= at_sel;
        end
    end

    // ========== L1D Atomic Port ==========
    // 0 atomic, 1 page walker, 2 vector. Request on hold must not change
    always_comb begin
        if(pw_pend_q)         pw_sel = pw_sel_q;
        else if(at_v)         pw_sel = 2'd0;
        else if(ptw_valid_i) pw_sel = 2'd1;
        else if(vat_v)        pw_sel = 2'd2;
        else                   pw_sel = 2'd0;
    end

    always_comb begin
        case (pw_sel)
            2'd1: begin
                px_v = ptw_valid_i;
                px_b = ptw_bits_i;
            end
            2'd2: begin
                px_v = vat_v;
                px_b = vat_b;
            end
            default: begin
                px_v = at_v;
                px_b = at_b;
            end
        endcase
    end

    // NC and CBO go to neo_nc_atomic, others to L1D
    always_comb begin
        px_special = px_b.attributes == 2 || px_b.op == 5'd29 || px_b.op == 5'd30;
        dl_at_v    = px_v && !px_special;
        na_v       = px_v && px_special;
    end

    always_comb begin
        px_r        = (px_special)? na_r : dl_at_r;
        at_r        = pw_sel == 2'd0 && px_r;
        ptw_ready_o = pw_sel == 2'd1 && px_r;
        vat_r       = pw_sel == 2'd2 && px_r;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            pw_pend_q <= 0;
            pw_sel_q  <= 0;
        end
        else begin
            pw_pend_q <= px_v && !px_r;
            pw_sel_q  <= pw_sel;
        end
    end

    // LR / SC to L1D or a flush also ends the NC reservation
    always_comb begin
        na_boundary = ctrl_flush_valid_i;
        if(px_v && px_r && !px_special && (px_b.op == 5'd2 || px_b.op == 5'd3)) na_boundary[px_b.id.arch.hart] = 1;
    end

    neo_nc_atomic u_nc_atomic (
        .clk_i,
        .rst_ni,
        .request_valid_i       (na_v),
        .request_ready_o       (na_r),
        .request_bits_i        (px_b),
        .response_valid_o      (na_rsp_v),
        .response_ready_i      (na_rsp_r),
        .response_bits_o       (na_rsp_b),
        .boundary_i            (na_boundary),
        .reservation_clear_o   (reservation_clear),
        .line_valid_o          (al_v),
        .line_ready_i          (al_r),
        .line_bits_o           (al_b),
        .line_response_valid_i (alrsp_v),
        .line_response_ready_o (alrsp_r),
        .line_response_bits_i  (line_response_bits_i[1]),
        .busy_o                (na_busy)
    );

    neo_rv_mux2 #(
        .T           (neo_data_rsp_t),
        .ROUND_ROBIN (1)
    ) u_atomic_reply_mux (
        .clk_i,
        .rst_ni,
        .a_valid_i (dl_ar_v),
        .a_ready_o (dl_ar_r),
        .a_bits_i  (dl_ar_b),
        .b_valid_i (na_rsp_v),
        .b_ready_o (na_rsp_r),
        .b_bits_i  (na_rsp_b),
        .valid_o   (py_v),
        .ready_i   (py_r),
        .bits_o    (py_b)
    );

    // reply tag : [31] page walker, [30] vector
    always_comb begin
        ptw_response_valid_o = py_v && py_b.tag[31];
        ptw_response_bits_o  = (ptw_response_valid_o)? py_b : '0;
        vat_rsp_v            = py_v && py_b.tag[30] && !py_b.tag[31];
        ar_v                 = py_v && !py_b.tag[31] && !py_b.tag[30];
        ar_b                 = py_b;
        py_r                 = !py_b.tag[31] || ptw_response_ready_i;
    end

    // ========== Vector Memory ==========
    neo_vector_mem_port #(
        .ENABLE_CHUNKS (ENABLE_VEC_CHUNKS)
    ) u_vmem (
        .clk_i,
        .rst_ni,
        .flush_i                (ctrl_flush_i),
        .flush_valid_i          (ctrl_flush_valid_i),
        .context_i,
        .nc_valid_o             (vn_v),
        .nc_ready_i             (vn_r),
        .nc_bits_o              (vn_b),
        .nc_response_valid_i    (vns_v),
        .nc_response_ready_o    (vns_r),
        .nc_response_bits_i     (vns_b),
        .chunk_valid_i,
        .chunk_bits_i,
        .chunk_ready_o,
        .chunk_response_valid_o,
        .chunk_response_bits_o,
        .chunk_response_ready_i,
        .cache_valid_o          (vc_v),
        .cache_bits_o           (vc_b),
        .cache_ready_i          (vc_r),
        .cache_response_valid_i (vcr_v),
        .cache_response_bits_i  (vcr_b),
        .cache_response_ready_o (vcr_r),
        .sq_empty_i             (sq_empty),
        .cb_empty_i             (cb_empty),
        .req_valid_i            (vmem_valid_i),
        .req_bits_i             (vmem_bits_i),
        .req_ready_o            (vmem_ready_o),
        .res_valid_o            (vmem_result_valid_o),
        .res_bits_o             (vmem_result_bits_o),
        .res_ready_i            (vmem_result_ready_i),
        .tr_valid_o             (vtr_v),
        .tr_bits_o              (vtr_b),
        .tr_ready_i             (vtr_r),
        .tr_rsp_valid_i         (vtr_rsp_v),
        .tr_rsp_bits_i          (vtr_rsp_b),
        .tr_rsp_ready_o         (vtr_rsp_r),
        .at_valid_o             (vat_v),
        .at_bits_o              (vat_b),
        .at_ready_i             (vat_r),
        .at_rsp_valid_i         (vat_rsp_v),
        .at_rsp_bits_i          (py_b),
        .at_rsp_ready_o         (),
        .busy_o                 (vmem_busy)
    );

    // ========== Device : Candidate ==========
    // load of any unit first, then the 2 store lanes. A load on hold must not change
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            dfound[h] = dsel_lock_q[h];
            dpick[h]  = (dsel_lock_q[h])? dsel_q[h] : 2'd0;
            for (int c = 3; c >= 0; c--)
                if(!dsel_lock_q[h] && lu_dc_v[c] && int'(lu_dc_b[c].op.id.arch.hart) == h) begin
                    dfound[h] = 1;
                    dpick[h]  = 2'(c);
                end
            dc_v[h] = dfound[h] && lu_dc_v[dpick[h]];
            dc_b[h] = (dc_v[h])? lu_dc_b[dpick[h]] : '0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                dsel_lock_q[h] <= 0;
                dsel_q[h]      <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                dsel_lock_q[h] <= dc_v[h] && !dcr[h];
                dsel_q[h]      <= dpick[h];
            end
    end

    always_comb begin
        logic s0;
        logic s1;
        for (int h = 0; h < NEO_HARTS; h++) begin
            s0        = sdv_v[0] && sdv_b[0].op.id.arch.hart == 2'(h);
            s1        = sdv_v[1] && sdv_b[1].op.id.arch.hart == 2'(h);
            dc_u_v[h] = dc_v[h] || s0 || s1;
            if(dc_v[h]) dc_u_b[h] = dc_b[h];
            else if(s0) dc_u_b[h] = sdv_b[0];
            else        dc_u_b[h] = sdv_b[1];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) dcr[h] = dc_u_r[h] && dc_v[h];
        for (int c = 0; c < 4; c++) lu_dc_r[c] = 0;
        for (int h = 0; h < NEO_HARTS; h++) if(dc_v[h]) lu_dc_r[dpick[h]] = dcr[h];
    end

    always_comb begin
        logic [1:0] h;
        for (int k = 0; k < 2; k++) begin
            h      = sdv_b[k].op.id.arch.hart;
            sdr[k] = sdv_v[k] && dc_u_r[h] && !dc_v[h] && !(k == 1 && sdv_v[0] && sdv_b[0].op.id.arch.hart == h);
        end
    end

    neo_device_unit u_dev (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o      (dev_quiet),
        .init_done_o           (dev_init),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o      (dev_ack),
        .machine_error_valid_o (dev_me_v),
        .machine_error_bits_o  (dev_me_b),
        .store_drained_o       (device_store_drained),
        .candidate_valid_i     (dc_u_v),
        .candidate_bits_i      (dc_u_b),
        .candidate_ready_o     (dc_u_r),
        .prepared_valid_o      (dvp_v),
        .prepared_bits_o       (dvp_b),
        .prepared_ready_i      (dvp_r),
        .head_valid_i          (dvh_v),
        .head_bits_i           (head_bits_i),
        .head_ready_o          (dvh_r),
        .head_done_valid_o     (dvd_v),
        .head_done_bits_o      (dvd_b),
        .head_done_ready_i     (dvd_r),
        .request_valid_o       (dvq_v),
        .request_bits_o        (dvq_b),
        .request_ready_i       (dvq_r),
        .response_valid_i      (dvs_v),
        .response_bits_i       (dvs_b),
        .response_ready_o      (dvs_r),
        .result_valid_o        (dvr_v),
        .result_bits_o         (dvr_b),
        .result_ready_i        (dvr_r),
        .complete_valid_o      (dcomp_v),
        .complete_bits_o       (dcomp_b),
        .complete_ready_i      (always_ready_h),
        .store_empty_i         (cb_empty)
    );

    // machine error 2..5 : device unit of each hart
    for (genvar h = 0; h < 4; h++) begin : g_dev_me
        if(h < NEO_HARTS) begin : g_hart
            assign machine_error_valid_o[2+h] = dev_me_v[h];
            assign machine_error_bits_o[2+h]  = dev_me_b[h];
        end
        else begin : g_none
            assign machine_error_valid_o[2+h] = 0;
            assign machine_error_bits_o[2+h]  = '0;
        end
    end

    // ========== Device : NC or IO ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            dvq_nc[h] = (dvq_b[h].is_write ? dvq_b[h].write.attributes : dvq_b[h].read.attributes) == 8'd2;
            nq_v[h]   = dvq_v[h] && dvq_nc[h];
            iq_v[h]   = dvq_v[h] && !dvq_nc[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) dvq_r[h] = (dvq_nc[h])? nq_r[h] : iq_r[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) route_nc_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(dvq_v[h] && dvq_r[h]) route_nc_q[h] <= dvq_nc[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            dvs_v[h] = (route_nc_q[h])? ns_v[h] : is_v[h];
            dvs_b[h] = (route_nc_q[h])? ns_b[h] : is_b[h];
            ns_r[h]  = dvs_r[h] && route_nc_q[h];
            is_r[h]  = dvs_r[h] && !route_nc_q[h];
        end
    end

    // ----- NC : device unit or vector -----
    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_nc_route
        neo_rv_mux2 #(
            .T           (neo_device_req_t),
            .ROUND_ROBIN (1)
        ) u_owner (
            .clk_i,
            .rst_ni,
            .a_valid_i (nq_v[h]),
            .a_ready_o (nq_r[h]),
            .a_bits_i  (dvq_b[h]),
            .b_valid_i (vn_v[h]),
            .b_ready_o (vn_r[h]),
            .b_bits_i  (vn_b[h]),
            .valid_o   (an_v[h]),
            .ready_i   (an_r[h]),
            .bits_o    (an_b[h])
        );
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) nc_vector_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(an_v[h] && an_r[h]) nc_vector_q[h] <= vn_v[h] && vn_r[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            vns_v[h] = ans_v[h] && nc_vector_q[h];
            vns_b[h] = ans_b[h];
            ns_v[h]  = ans_v[h] && !nc_vector_q[h];
            ns_b[h]  = ans_b[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) ans_r[h] = (nc_vector_q[h])? vns_r[h] : ns_r[h];
    end

    neo_nc_access u_nc (
        .clk_i,
        .rst_ni,
        .request_valid_i       (an_v),
        .request_ready_o       (an_r),
        .request_bits_i        (an_b),
        .response_valid_o      (ans_v),
        .response_ready_i      (ans_r),
        .response_bits_o       (ans_b),
        .line_valid_o          (ncl_v),
        .line_ready_i          (ncl_r),
        .line_bits_o           (ncl_b),
        .line_response_valid_i (nclr_v),
        .line_response_ready_o (nclr_r),
        .line_response_bits_i  (line_response_bits_i[1]),
        .busy_o                (nc_busy)
    );

    // ----- IO : outside this module -----
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            device_valid_o[h]          = iq_v[h];
            device_bits_o[h]           = dvq_b[h];
            iq_r[h]                    = device_ready_i[h];
            is_v[h]                    = device_response_valid_i[h];
            is_b[h]                    = device_response_bits_i[h];
            device_response_ready_o[h] = is_r[h];
        end
    end

    // not used, tie off
    assign io_aw_valid_o = 0;
    assign io_aw_bits_o  = '0;
    assign io_w_valid_o  = 0;
    assign io_w_bits_o   = '0;
    assign io_b_ready_o  = 1;
    assign io_ar_valid_o = 0;
    assign io_ar_bits_o  = '0;
    assign io_r_ready_o  = 1;

    // ========== ROB Head ==========
    // store -> store queue, device -> device unit, atomic -> here
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            sqa_v[h]          = head_valid_i[h] && head_bits_i[h].operation == NEO_HEAD_OP_STORE;
            dvh_v[h]          = head_valid_i[h] && head_bits_i[h].operation == NEO_HEAD_OP_DEVICE;
            amo_head_ready[h] = as_q[h] == AS_AWAIT && !apv_q[h] && head_valid_i[h] && head_bits_i[h].operation == NEO_HEAD_OP_AMO &&
                head_bits_i[h].id == aop_q[h].op.id.arch;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(head_bits_i[h].operation == NEO_HEAD_OP_AMO) head_ready_o[h] = amo_head_ready[h];
            else                                              head_ready_o[h] = sqa_r[h] || (dvh_v[h] && dvh_r[h]);
        end
    end

    // ========== Completion : Store / Atomic / Device ==========
    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_amux
        neo_rv_mux2 #(
            .T (neo_completion_t)
        ) u_k (
            .clk_i,
            .rst_ni,
            .a_valid_i (sqk_v[h]),
            .a_ready_o (sqk_r[h]),
            .a_bits_i  (sqk_b[h]),
            .b_valid_i (apv_q[h]),
            .b_ready_o (apr[h]),
            .b_bits_i  (apb_q[h]),
            .valid_o   (pk_v[h]),
            .ready_i   (pk_r[h]),
            .bits_o    (pk_b[h])
        );

        neo_rv_mux2 #(
            .T (neo_completion_t)
        ) u_k2 (
            .clk_i,
            .rst_ni,
            .a_valid_i (pk_v[h]),
            .a_ready_o (pk_r[h]),
            .a_bits_i  (pk_b[h]),
            .b_valid_i (dvp_v[h]),
            .b_ready_o (dvp_r[h]),
            .b_bits_i  (dvp_b[h]),
            .valid_o   (prepared_valid_o[h]),
            .ready_i   (prepared_ready_i[h]),
            .bits_o    (prepared_bits_o[h])
        );

        neo_rv_mux2 #(
            .T (neo_head_rsp_t)
        ) u_d (
            .clk_i,
            .rst_ni,
            .a_valid_i (sqd_v[h]),
            .a_ready_o (sqd_r[h]),
            .a_bits_i  (sqd_b[h]),
            .b_valid_i (adv_q[h]),
            .b_ready_o (adr[h]),
            .b_bits_i  (adb_q[h]),
            .valid_o   (dk_v[h]),
            .ready_i   (dk_r[h]),
            .bits_o    (dk_b[h])
        );

        neo_rv_mux2 #(
            .T (neo_head_rsp_t)
        ) u_d2 (
            .clk_i,
            .rst_ni,
            .a_valid_i (dk_v[h]),
            .a_ready_o (dk_r[h]),
            .a_bits_i  (dk_b[h]),
            .b_valid_i (dvd_v[h]),
            .b_ready_o (dvd_r[h]),
            .b_bits_i  (dvd_b[h]),
            .valid_o   (done_valid_o[h]),
            .ready_i   (done_ready_i[h]),
            .bits_o    (done_bits_o[h])
        );
    end

    // ========== Result ==========
    // lane h : atomic of hart h, then slow load of unit h, then device of hart h
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            tl_amo_v[h] = 0;
            tl_amo_b[h] = '0;
            tl_dv_v[h]  = 0;
            tl_dv_b[h]  = '0;
        end
        for (int h = 0; h < NEO_HARTS; h++) begin
            tl_amo_v[h] = amo_v_q[h];
            tl_amo_b[h] = amo_q[h];
            tl_dv_v[h]  = dvr_v[h];
            tl_dv_b[h]  = dvr_b[h];
        end
    end

    always_comb begin
        for (int h = 0; h < 4; h++) begin
            rm_v[h] = tl_amo_v[h] || pres_v[h];
            if(tl_amo_v[h])     rm_b[h] = tl_amo_b[h];
            else if(pres_v[h]) rm_b[h] = pres_b[h];
            else                rm_b[h] = '0;
        end
    end

    always_comb begin
        for (int h = 0; h < 4; h++) pres_r[h] = !tl_amo_v[h] && rm_r[h];
    end

    for (genvar h = 0; h < 4; h++) begin : g_rmux
        neo_rv_mux2 #(
            .T (neo_result_t)
        ) u_r2 (
            .clk_i,
            .rst_ni,
            .a_valid_i (rm_v[h]),
            .a_ready_o (rm_r[h]),
            .a_bits_i  (rm_b[h]),
            .b_valid_i (tl_dv_v[h]),
            .b_ready_o (tl_dv_r[h]),
            .b_bits_i  (tl_dv_b[h]),
            .valid_o   (result_valid_o[h]),
            .ready_i   (result_ready_i[h]),
            .bits_o    (result_bits_o[h])
        );
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) dvr_r[h] = tl_dv_r[h];
    end

    // ========== Quiesce ==========
    always_comb begin
        blocked = '0;
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(ts_q[h] != T_IDLE && ts_dead[h])          blocked[h] = 1;
            if(amo_v_q[h] && ctrl_flush_valid_i[h]) blocked[h] = 1;
            if(as_q[h] >= AS_EMPTY)                       blocked[h] = 1;
            for (int k = 0; k < SN; k++) if(rs_q[h][k] != T_IDLE && rdead_now[h][k]) blocked[h] = 1;
        end
        for (int k = 0; k < 2; k++) if(sr_pend_q[k]) blocked[sr_hold_q[k].op.id.arch.hart] = 1;
    end

    always_comb begin
        ctrl_quiescent_o = ctrl_quiesce_req_i & sq_quiet & cb_quiet & lq_quiet & l1_quiet & dev_quiet & ~nc_busy & ~vmem_busy & ~na_busy;
        for (int i = 0; i < 4; i++) ctrl_quiescent_o &= lp_quiet[i];
        for (int h = 0; h < NEO_HARTS; h++)
            if(ts_q[h] != T_IDLE || rcount_q[h] != 0 || amo_v_q[h] || as_q[h] != AS_IDLE || apv_q[h] || adv_q[h]) ctrl_quiescent_o[h] = 0;
        for (int k = 0; k < 2; k++) if(sr_pend_q[k]) ctrl_quiescent_o[sr_hold_q[k].op.id.arch.hart] = 0;
    end
`ifndef SYNTHESIS
    // loads in flight per hart never exceed what rename publication reserved, so a bounced load always finds room
    // a held store translation request still names a waiting request
    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_check_sth
        assert property (@(posedge clk_i) disable iff (!rst_ni) sth_q[h] && sth_ramo_q[h] |-> ts_q[h] == T_REQ);
        assert property (@(posedge clk_i) disable iff (!rst_ni) sth_q[h] && !sth_ramo_q[h] |-> rs_q[h][sth_slot_q[h]] == T_REQ);
    end
    // loads use the load ports (an event: nothing may arrive before the LSU is up); the operation lanes carry the rest
    for (genvar p = 0; p < 8; p++) begin : g_check_ports
        assert property (@(posedge clk_i) disable iff (!rst_ni) load_op_valid_i[p] |-> init_done_o);
        assert property (@(posedge clk_i) disable iff (!rst_ni) load_op_valid_i[p] |-> load_op_bits_i[p].op.fu == NEO_FU_LOAD);
    end
    for (genvar p = 0; p < NOP; p++) begin : g_check_ops
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            operation_valid_i[p] |-> operation_bits_i[p].op.fu != NEO_FU_LOAD);
    end
    // the scalar FP unit's lane carries store data only
    if(NOP > 8) begin : g_check_fp_lane
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            operation_valid_i[8] |-> operation_bits_i[8].op.fu == NEO_FU_STD);
    end
`endif

endmodule
