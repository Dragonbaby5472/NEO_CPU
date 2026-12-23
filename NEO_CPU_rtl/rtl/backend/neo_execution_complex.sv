// =====================================================================
// File        : neo_execution_complex.sv
// Author      : Neo Tsai
// Description : Execution side, mostly wires.
//               issue stage -> 4 integer clusters (0+1 and 2+3 are pairs) and the
//               scalar FP cluster -> results / completions to ROB.
//               Also here: LSU with L1D, FENCE order unit, vector unit, GPR ready
//               table, read network (only the vector unit uses it).
//               Memory lane 0~7 = cluster c slot s (c*2+s), lane 8 = FP store data.
//               Address trigger and pointer mask are done here, before the LSU.
// Interface   : issue events and publish from rename; completions, branch updates
//               and redirects to ROB / commit; head requests. LSU takes STORE, AMO
//               and DEVICE, order unit takes FENCE / FENCE.I, vector unit takes
//               vector store. CSR operations go to neo_system and come back.
//               Line / probe / order / device go to the memory side.
// Note        : ENABLE_FP = 0 只剩 block TB 在用,產品都是 1
// =====================================================================
module neo_execution_complex #(
    parameter bit ENABLE_FP = 0
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control (Quiesce / Flush) ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== From / To Rename ==========
    // port q*2+e goes to integer queue q = cluster*2 + slot, e = 0 is older. No ready: rename counts the free entries
    input  logic                                         issue_valid_i[0:15],
    input  neo_contract_types_pkg::neo_uop_t             issue_bits_i[0:15],
    output logic [4:0]                                   issue_free_o[0:7],
    input  logic                                         fp_issue_valid_i[0:3],
    input  neo_contract_types_pkg::neo_uop_t             fp_issue_bits_i[0:3],
    output logic [5:0]                                   fp_issue_free_o,
    output logic [17:0]                                  fp_class_free_o,     //{store data, FADD/MISC/DIV, FMA}
    // ready but not issued uops, for steering
    output logic [4:0]                                   issue_ready_o[0:7],
    // load pressure per cluster, for FP load placement
    output logic [6:0]                                   load_press_o[0:3],
    input  logic                                         vector_descriptor_valid_i[0:3],
    input  neo_contract_types_pkg::neo_vec_descriptor_t  vector_descriptor_bits_i[0:3],
    output logic                                         vector_descriptor_ready_o[0:3],
    input  logic                                         publish_valid_i[0:1],
    input  neo_contract_types_pkg::neo_rename_publish_t  publish_bits_i[0:1],
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== To ROB / Commit ==========
    // 0~7 cluster slots, 8~11 cluster external results, 12~15 prepared / vector per hart, 16~17 FP direct
    output logic                                         complete_valid_o[0:17],
    output neo_contract_types_pkg::neo_completion_t      complete_bits_o[0:17],
    input  logic                                         complete_ready_i[0:17],
    output logic                                         branch_update_valid_o[0:3],
    output neo_contract_types_pkg::neo_branch_update_t   branch_update_bits_o[0:3],
    input  logic                                         branch_update_ready_i[0:3],
    // load order replay
    output logic                                         redirect_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_redirect_t        redirect_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // LSU asks the ROB to hold retire
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] mem_hold_valid_o,
    output neo_contract_types_pkg::neo_redirect_t        mem_hold_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         redirect_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // mispredict of cluster c slot s = port c*2+s, one cycle after EX
    output logic                                         branch_redirect_valid_o[0:7],
    output neo_contract_types_pkg::neo_redirect_t        branch_redirect_bits_o[0:7],
    // ========== Head Requests ==========
    input  logic                                         head_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_req_t        head_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_done_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t        head_done_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         head_done_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== CSR (neo_system) ==========
    output logic                                         csr_operation_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_scalar_exec_t     csr_operation_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         csr_operation_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         csr_result_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_result_t          csr_result_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         csr_result_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         csr_prepared_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_completion_t      csr_prepared_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         csr_prepared_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== MMU Translation ==========
    output logic                                         translation_valid_o[0:3],
    output neo_contract_types_pkg::neo_tlb_req_t         translation_bits_o[0:3],
    input  logic                                         translation_ready_i[0:3],
    input  logic                                         translated_valid_i[0:3],
    input  neo_contract_types_pkg::neo_tlb_rsp_t         translated_bits_i[0:3],
    output logic                                         translated_ready_o[0:3],
    // ========== Memory Side (Line / Probe / Order / Device) ==========
    output logic                                         line_valid_o[0:2],
    output neo_contract_types_pkg::neo_line_req_t        line_bits_o[0:2],
    input  logic                                         line_ready_i[0:2],
    input  logic                                         line_response_valid_i[0:2],
    input  neo_contract_types_pkg::neo_line_rsp_t        line_response_bits_i[0:2],
    output logic                                         line_response_ready_o[0:2],
    input  logic                                         probe_valid_i[0:1],
    input  neo_contract_types_pkg::neo_probe_req_t       probe_bits_i[0:1],
    output logic                                         probe_ready_o[0:1],
    output logic                                         probe_response_valid_o[0:1],
    output neo_contract_types_pkg::neo_probe_rsp_t       probe_response_bits_o[0:1],
    input  logic                                         probe_response_ready_i[0:1],
    output logic                                         order_valid_o[0:1],
    output neo_contract_types_pkg::neo_order_req_t       order_bits_o[0:1],
    input  logic                                         order_ready_i[0:1],
    input  logic                                         ordered_valid_i[0:1],
    input  neo_contract_types_pkg::neo_order_rsp_t       ordered_bits_i[0:1],
    output logic                                         ordered_ready_o[0:1],
    output logic                                         device_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_device_req_t      device_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         device_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         device_response_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_data_rsp_t        device_response_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         device_response_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== PTW Atomic ==========
    input  logic                                         ptw_atomic_valid_i,
    input  neo_contract_types_pkg::neo_mem_op_t          ptw_atomic_bits_i,
    output logic                                         ptw_atomic_ready_o,
    output logic                                         ptw_atomic_result_valid_o,
    output neo_contract_types_pkg::neo_result_t          ptw_atomic_result_bits_o,
    input  logic                                         ptw_atomic_result_ready_i,
    // ========== Misc ==========
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         machine_error_valid_o[0:6],
    output neo_contract_types_pkg::neo_machine_error_t   machine_error_bits_o[0:6],
    // ========== MMU Probes ==========
    // micro-TLB probe of the 4 load units
    output logic                                         tlb_probe_valid_o[0:3],
    output logic [1:0]                                   tlb_probe_hart_o[0:3],
    output logic [63:0]                                  tlb_probe_va_o[0:3],
    output logic [2:0]                                   tlb_probe_size_o[0:3],
    input  logic                                         tlb_probe_hit_i[0:3],
    input  logic [55:0]                                  tlb_probe_pa_i[0:3],
    input  logic [7:0]                                   tlb_probe_pma_i[0:3],
    // prefetch to another page
    output logic                                         pf_tlb_valid_o,
    output logic [1:0]                                   pf_tlb_hart_o,
    output logic [63:0]                                  pf_tlb_va_o,
    output logic [15:0]                                  pf_tlb_tag_o,
    input  logic                                         pf_tlb_ready_i,
    input  logic                                         pf_tlb_rsp_valid_i,
    input  logic [49:0]                                  pf_tlb_rsp_line_i,
    input  logic [1:0]                                   pf_tlb_rsp_hart_i,
    input  logic [15:0]                                  pf_tlb_rsp_tag_i,
    // ========== Back To Rename ==========
    // retired stores still in the store queue
    output logic [5:0]                                   store_senior_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [5:0]                                   load_stale_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // store-set training for rename
    output logic                                         mdp_train_valid_o,
    output logic [2:0]                                   mdp_train_kind_o,
    output logic [63:0]                                  mdp_train_load_pc_o,
    output logic [63:0]                                  mdp_train_store_pc_o,
    input  logic                                         cross_enable_i,
    // GPR ready bits for rename steering
    output logic [511:0]                                 gpr_ready_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // ========== Local Params ==========
    localparam int NOP = (ENABLE_FP)? 9 : 8;   //LSU operation lanes
    localparam int UXR = 6;                    //register read ports per cluster

    // ========== Flush ==========
    neo_flush_t           flush[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] fv;

    // ========== Read Network ==========
    logic               nreq_v[0:3][0:5];
    logic               nreq_r[0:3][0:5];
    logic               nrsp_v[0:3][0:5];
    logic               nrsp_r[0:3][0:5];
    logic               breq_v[0:3][0:5];
    logic               breq_r[0:3][0:5];
    logic               brsp_v[0:3][0:5];
    logic               brsp_r[0:3][0:5];
    neo_rf_read_req_t   nreq[0:3][0:5];
    neo_rf_read_req_t   breq[0:3][0:5];
    neo_rf_read_rsp_t   nrsp[0:3][0:5];
    neo_rf_read_rsp_t   brsp[0:3][0:5];
    //GPR read of the vector unit, port p uses cluster p % 4
    logic                 vg_req_v[0:5];
    logic                 vg_req_r[0:5];
    logic                 vg_rsp_v[0:5];
    logic                 vg_rsp_r[0:5];
    neo_rf_read_req_t     vg_req[0:5];
    neo_rf_read_rsp_t     vg_rsp[0:5];
    logic                 ext_part_v[0:3];
    logic                 ext_part_r[0:3];
    neo_completion_t      ext_part[0:3];

    // ========== Ready Table / Wake ==========
    neo_phys_ref_t        probes[0:3][0:15];
    logic                 probe_ready[0:3][0:15];
    logic                 wake_v[0:3][0:7];
    logic                 global_wake_v[0:31];
    neo_wakeup_t          wake[0:3][0:7];
    neo_wakeup_t          global_wake[0:31];
    logic                 init_network;
    logic [NEO_HARTS-1:0] network_ack;
    logic [NEO_HARTS-1:0] network_quiet;

    // ========== Issue / Clusters ==========
    logic                 issue_in_v[0:19];             //0~15 int, 16~19 FP
    neo_uop_t             issue_in_b[0:19];
    logic                 issue_v[0:19];
    neo_uop_t             issue_op[0:19];
    logic [NEO_HARTS-1:0] issue_occupied;
    //new GPR of this cycle
    logic                 alloc_valid[0:7];
    neo_phys_ref_t        alloc_ref[0:7];
    logic                 cluster_init[0:3];
    logic [NEO_HARTS-1:0] cluster_ack[0:3];
    logic [NEO_HARTS-1:0] cluster_quiet[0:3];
    logic                 cluster_valid[0:3][0:3];
    logic [4:0]           cluster_free[0:3][0:1];
    logic [4:0]           cluster_ready[0:3][0:1];
    neo_uop_t             cluster_op[0:3][0:3];
    logic                 cluster_complete_valid[0:3][0:15];
    logic                 cluster_complete_ready[0:3][0:15];
    neo_completion_t      cluster_complete[0:3][0:15];
    logic                 event_valid[0:3][0:1];
    neo_result_t          event_bits[0:3][0:1];
    logic                 external_valid[0:3][0:3];
    logic                 external_ready[0:3][0:3];
    neo_result_t          external_bits[0:3][0:3];
    logic                 update_valid[0:3];
    logic                 update_ready[0:3];
    neo_branch_update_t   update[0:3];
    logic                 branch_valid[0:7];
    neo_redirect_t        branch[0:7];

    // ========== System Operation ==========
    logic                 sys_valid[0:7];
    logic                 sys_ready[0:7];
    neo_scalar_exec_t     sys_bits[0:7];
    logic [1:0]           sys_hart[0:7];
    logic                 sys_kill[0:7];
    logic                 sys_to_fp[0:7];
    logic                 sys_to_fence[0:7];
    logic                 csr_sys_valid[0:7];
    logic                 csr_sys_ready[0:7];
    logic                 csr_go[0:7];                  //one per hart
    logic                 fpx_valid[0:7];
    logic                 fpx_ready[0:7];
    logic                 fnc_valid[0:7];
    logic                 fnc_ready[0:7];
    logic                 fnc_go[0:7];

    // ========== LSU Lanes ==========
    logic                 cmem_valid[0:7];
    logic                 cmem_ready[0:7];
    neo_mem_op_t          cmem_bits[0:7];
    logic                 mem_valid[0:NOP-1];
    logic                 mem_ready[0:NOP-1];
    neo_mem_op_t          mem_bits[0:NOP-1];
    logic [63:0]          mem_va[0:7];                  //after pointer mask
    logic                 mem_trig[0:7];
    logic                 mem_misalign[0:7];
    //load ports, no ready
    logic                 cld_valid[0:7];
    neo_mem_op_t          cld_bits[0:7];
    neo_mem_op_t          ld_bits[0:7];
    logic [63:0]          ld_va[0:7];
    logic                 ld_trig[0:7];
    logic                 ld_misalign[0:7];
    logic [1:0]           lbacklog[0:3];
    logic [4:0]           lfree[0:3];
    logic                 lpw_valid[0:3];
    neo_phys_ref_t        lpw_bits[0:3];

    // ========== FP Cluster ==========
    logic                 fp_init;
    logic                 fp_store_valid;
    logic                 fp_store_ready;
    logic [NEO_HARTS-1:0] fp_ack;
    logic [NEO_HARTS-1:0] fp_quiet;
    logic                 fp_load_valid[0:3];
    neo_result_t          fp_load_bits[0:3];
    logic                 fpr_load[0:3];                //load result goes to an FPR
    logic                 fp_res_valid[0:1];
    logic                 fp_res_ready[0:1];
    logic                 fp_load_ready[0:3];
    neo_result_t          fp_res[0:1];
    logic                 fp_cmp_valid[0:1];
    logic                 fp_cmp_ready[0:1];
    neo_completion_t      fp_cmp[0:1];
    neo_mem_op_t          fp_store;
    logic                 fp_valid[0:3];
    neo_uop_t             fp_op[0:3];

    // ========== Results ==========
    logic                 router_valid[0:5];            //0~3 memory / CSR / fence, 4 5 FP
    logic                 router_ready[0:5];
    neo_result_t          router_bits[0:5];
    logic                 routed_valid[0:3];
    logic                 routed_ready[0:3];
    //load hit path: result (credit, no ready), wake, confirm
    logic                 lf_valid[0:3];
    logic                 lf_credit[0:3];
    logic                 lw_valid[0:3];
    logic                 lc_valid[0:3];
    neo_result_t          lf_bits[0:3];
    neo_phys_ref_t        lw_bits[0:3];
    neo_phys_ref_t        lc_bits[0:3];
    neo_result_t          routed_bits[0:3];
    logic                 mem_result_valid[0:3];
    logic                 mem_result_ready[0:3];
    neo_result_t          mem_result[0:3];
    logic                 lsu_res_valid[0:3];
    logic                 lsu_res_ready[0:3];
    neo_result_t          lsu_res[0:3];
    logic                 lsu_prep_valid[0:NEO_HARTS-1];
    logic                 lsu_prep_ready[0:NEO_HARTS-1];
    neo_completion_t      lsu_prep[0:NEO_HARTS-1];
    logic                 prep_valid[0:NEO_HARTS-1];
    logic                 prep_ready[0:NEO_HARTS-1];
    neo_completion_t      prep[0:NEO_HARTS-1];
    logic                 res0_valid[0:3];
    logic                 res0_ready[0:3];
    neo_result_t          res0[0:3];
    logic                 prep0_valid[0:NEO_HARTS-1];
    logic                 prep0_ready[0:NEO_HARTS-1];
    neo_completion_t      prep0[0:NEO_HARTS-1];
    logic                 csr_v[0:3];                   //result lane h: LSU, CSR, fence of hart h
    logic                 csr_r[0:3];
    neo_result_t          csr_b[0:3];
    logic                 fnc_v[0:3];
    logic                 fnc_r[0:3];
    neo_result_t          fnc_b[0:3];
    logic                 fnc_res_valid[0:NEO_HARTS-1];
    logic                 fnc_res_ready[0:NEO_HARTS-1];
    neo_result_t          fnc_res[0:NEO_HARTS-1];
    logic                 fnc_prep_valid[0:NEO_HARTS-1];
    logic                 fnc_prep_ready[0:NEO_HARTS-1];
    neo_completion_t      fnc_prep[0:NEO_HARTS-1];

    // ========== Head / Control ==========
    logic                 lsu_op[0:NEO_HARTS-1];
    logic                 ord_op[0:NEO_HARTS-1];
    logic                 vec_op[0:NEO_HARTS-1];
    logic                 lsu_head_valid[0:NEO_HARTS-1];
    logic                 lsu_head_ready[0:NEO_HARTS-1];
    logic                 lsu_done_valid[0:NEO_HARTS-1];
    logic                 lsu_done_ready[0:NEO_HARTS-1];
    neo_head_rsp_t        lsu_done[0:NEO_HARTS-1];
    logic                 ord_head_valid[0:NEO_HARTS-1];
    logic                 ord_head_ready[0:NEO_HARTS-1];
    logic                 ord_done_valid[0:NEO_HARTS-1];
    logic                 ord_done_ready[0:NEO_HARTS-1];
    neo_head_rsp_t        ord_done[0:NEO_HARTS-1];
    logic                 replay_v[0:NEO_HARTS-1];
    logic                 replay_r[0:NEO_HARTS-1];
    neo_redirect_t        replay_b[0:NEO_HARTS-1];
    logic                 init_lsu;
    logic                 init_ord;
    logic [NEO_HARTS-1:0] lsu_ack;
    logic [NEO_HARTS-1:0] lsu_quiet;
    logic [NEO_HARTS-1:0] ord_ack;
    logic [NEO_HARTS-1:0] ord_quiet;
    logic [NEO_HARTS-1:0] store_empty;

    // ========== Vector Unit ==========
    logic                 v_comp_v[0:NEO_HARTS-1];
    logic                 v_comp_r[0:NEO_HARTS-1];
    logic                 v_head_ready[0:NEO_HARTS-1];
    logic                 v_hd_v[0:NEO_HARTS-1];
    logic                 v_hd_r[0:NEO_HARTS-1];
    logic                 v_scal_v[0:NEO_HARTS-1];
    logic                 v_scal_r[0:NEO_HARTS-1];
    logic                 v_ack_v[0:NEO_HARTS-1];
    logic                 v_ack_r[0:NEO_HARTS-1];
    neo_completion_t      v_comp[0:NEO_HARTS-1];
    neo_completion_t      v_ack[0:NEO_HARTS-1];
    neo_head_rsp_t        v_hd[0:NEO_HARTS-1];
    neo_result_t          v_scal[0:NEO_HARTS-1];
    logic                 v_init;
    logic [NEO_HARTS-1:0] v_quiet;
    logic [NEO_HARTS-1:0] v_flush_ack;
    logic                 v_mem_v[0:NEO_HARTS-1];
    logic                 v_mem_r[0:NEO_HARTS-1];
    logic                 v_mres_v[0:NEO_HARTS-1];
    logic                 v_mres_r[0:NEO_HARTS-1];
    neo_mem_op_t          v_mem[0:NEO_HARTS-1];
    neo_result_t          v_mres[0:NEO_HARTS-1];
    logic                 vc_v[0:NEO_HARTS-1];
    logic                 vc_r[0:NEO_HARTS-1];
    logic                 vcr_v[0:NEO_HARTS-1];
    logic                 vcr_r[0:NEO_HARTS-1];
    neo_vec_mem_req_t     vc_b[0:NEO_HARTS-1];
    neo_vec_mem_rsp_t     vcr_b[0:NEO_HARTS-1];
    //FPR read / write of the vector unit, done in the FP cluster
    logic             vf_rd_v[0:5];
    logic             vf_rd_r[0:5];
    logic             vf_rs_v[0:5];
    logic             vf_rs_r[0:5];
    neo_rf_read_req_t vf_rd[0:5];
    neo_rf_read_rsp_t vf_rs[0:5];
    logic             vf_wr_v[0:NEO_HARTS-1];
    logic             vf_wr_r[0:NEO_HARTS-1];
    logic             vf_ak_v[0:NEO_HARTS-1];
    logic             vf_ak_r[0:NEO_HARTS-1];
    neo_result_t      vf_wr[0:NEO_HARTS-1];
    neo_completion_t  vf_ak[0:NEO_HARTS-1];

    // ========== Cluster Links ==========
    //every cluster reads all 4 register banks
    neo_phys_ref_t ux_ref[0:3][0:UXR-1];
    neo_phys_ref_t ux_bank_ref[0:4*UXR-1];
    neo_phys_ref_t ux_wl_dst[0:3][0:3];
    neo_phys_ref_t ux_wl_dst_all[0:15];
    neo_phys_ref_t ux_ew[0:3][0:3];
    neo_phys_ref_t ux_ew_q[0:15];
    logic [63:0]   ux_data[0:3][0:4*UXR-1];
    logic [63:0]   ux_data_in[0:3][0:4*UXR-1];
    logic [63:0]   ux_wl_data[0:3][0:3];
    logic [63:0]   ux_wl_data_all[0:15];
    logic          ux_hit[0:3][0:4*UXR-1];
    logic          ux_hit_in[0:3][0:4*UXR-1];
    logic          ux_wl_v[0:3][0:3];
    logic          ux_wl_v_all[0:15];
    logic          ux_ew_v[0:3][0:3];
    logic          ux_ew_v_q[0:15];
    //pair links, cluster c -> c^1
    logic          px_wake_v[0:3][0:8];
    logic          px_avail_v[0:3][0:4];
    //L2L: load base comes from a load of the pair
    logic                 px_l2l_v[0:3];
    neo_phys_ref_t        px_l2l[0:3];
    logic                 cld_l2l[0:7];
    logic                 cld_l2lp[0:7];
    logic [NEO_HARTS-1:0] l2l_en;
    logic [NEO_HARTS-1:0] load_trig_on;                 //hart has a load address trigger
    neo_phys_ref_t        px_wake[0:3][0:8];
    neo_phys_ref_t        px_avail[0:3][0:4];
    logic [63:0]          px_data[0:3][0:4];

    // ========== L1D / PTW ==========
    logic            l1d_line_v[0:1];
    logic            l1d_line_r[0:1];
    logic            l1d_rsp_v[0:1];
    logic            l1d_rsp_r[0:1];
    neo_line_req_t   l1d_line_b[0:1];
    neo_line_rsp_t   l1d_rsp_b[0:1];
    logic            l1d_probe_v[0:1];
    logic            l1d_probe_r[0:1];
    logic            l1d_pr_v[0:1];
    logic            l1d_pr_r[0:1];
    neo_probe_req_t  l1d_probe_b[0:1];
    neo_probe_rsp_t  l1d_pr_b[0:1];
    neo_atomic_req_t ptw_at_b;
    neo_data_rsp_t   ptw_ar_b;
    logic            ptw_ar_v;
    logic            ptw_ar_r;
    logic            pa_v_q;                            //probe lane 1 answer
    neo_probe_rsp_t  pa_q;
    logic            pa_take;

    // ========== FENCE ==========
    logic [1:0]       fn_st_q[0:NEO_HARTS-1];           //0 idle, 1 report PREPARED, 2 wait order unit, 3 report done
    neo_scalar_exec_t fn_op_q[0:NEO_HARTS-1];
    neo_status_t      fn_status_q[0:NEO_HARTS-1];
    neo_fault_t       fn_fault_q[0:NEO_HARTS-1];
    logic             fn_new[0:NEO_HARTS-1];
    neo_scalar_exec_t fn_new_op[0:NEO_HARTS-1];
    logic             fn_kill[0:NEO_HARTS-1];
    logic             fn_done[0:NEO_HARTS-1];

    // ========== Control ==========
    assign fv = ctrl_flush_valid_i;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) flush[h] = ctrl_flush_i[h];
    end

    assign init_done_o = fp_init && init_network && init_lsu && init_ord && v_init &&
        cluster_init[0] && cluster_init[1] && cluster_init[2] && cluster_init[3];

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_flush_ack_o[h] = cluster_ack[0][h] && cluster_ack[1][h] && cluster_ack[2][h] && cluster_ack[3][h] &&
                lsu_ack[h] && network_ack[h] && fp_ack[h] && ord_ack[h] && v_flush_ack[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = cluster_quiet[0][h] && cluster_quiet[1][h] && cluster_quiet[2][h] && cluster_quiet[3][h] &&
                fp_quiet[h] && network_quiet[h] && lsu_quiet[h] && ord_quiet[h] && v_quiet[h] &&
                !issue_occupied[h] && fn_st_q[h] == 0;
    end

    // ========== Rename Alloc ==========
    // copy and renamed load reuse a register, nothing new
    always_comb begin
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                alloc_valid[p*4+n] = publish_valid_i[p] && n < int'(publish_bits_i[p].count) &&
                    !publish_bits_i[p].eliminated[n] && publish_bits_i[p].uops[n].mdp_mr != 2'd2 &&
                    publish_bits_i[p].new_dst[n*8].valid && publish_bits_i[p].new_dst[n*8].file == NEO_REGFILE_GPR;
                alloc_ref[p*4+n] = (alloc_valid[p*4+n])? publish_bits_i[p].new_dst[n*8] : '0;
            end
    end

    // ========== Issue Stage ==========
    for (genvar p = 0; p < 16; p++) begin : g_issue_int
        assign issue_in_v[p] = issue_valid_i[p];
        assign issue_in_b[p] = issue_bits_i[p];
    end
    for (genvar p = 0; p < 4; p++) begin : g_issue_fp
        assign issue_in_v[16+p] = fp_issue_valid_i[p];
        assign issue_in_b[16+p] = fp_issue_bits_i[p];
        assign fp_valid[p]      = issue_v[16+p];
        assign fp_op[p]         = issue_op[16+p];
    end
    neo_issue_stage #(
        .N (20)
    ) u_issue (
        .clk_i,
        .rst_ni,
        .flush_i       (flush),
        .flush_valid_i (fv),
        .issue_valid_i (issue_in_v),
        .issue_bits_i  (issue_in_b),
        .valid_o       (issue_v),
        .bits_o        (issue_op),
        .occupied_o    (issue_occupied)
    );

    // ========== Integer Clusters ==========
    for (genvar c = 0; c < 4; c++) begin : g_cluster
        //external result lane: 0 load hit, 1 vector result, 2 memory / CSR / FP, 3 not used
        assign external_valid[c][0] = lf_valid[c];
        assign external_bits[c][0]  = lf_bits[c];
        assign external_valid[c][2] = routed_valid[c];
        assign external_bits[c][2]  = routed_bits[c];
        assign external_valid[c][3] = 0;
        assign external_bits[c][3]  = '0;
        assign routed_ready[c]      = external_ready[c][2];
        neo_integer_cluster #(
            .CLUSTER_ID (c),
            .ENABLE_FP  (ENABLE_FP)
        ) u_cluster (
            .clk_i,
            .rst_ni,
            .cross_enable_i,
            .init_done_o             (cluster_init[c]),
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o        (cluster_quiet[c]),
            .ctrl_flush_i            (flush),
            .ctrl_flush_valid_i      (fv),
            .ctrl_flush_ack_o        (cluster_ack[c]),
            .dispatch_valid_i        (cluster_valid[c]),
            .dispatch_free_o         (cluster_free[c]),
            .queue_ready_o           (cluster_ready[c]),
            .load_press_o            (load_press_o[c]),
            .dispatch_bits_i         (cluster_op[c]),
            .allocate_valid_i        (alloc_valid),
            .allocate_bits_i         (alloc_ref),
            .external_result_valid_i (external_valid[c]),
            .external_result_ready_o (external_ready[c]),
            .external_result_bits_i  (external_bits[c]),
            .complete_valid_o        (cluster_complete_valid[c]),
            .complete_ready_i        (cluster_complete_ready[c]),
            .complete_bits_o         (cluster_complete[c]),
            .result_event_valid_o    (event_valid[c]),
            .result_event_bits_o     (event_bits[c]),
            .gread_ref_o             (ux_ref[c]),
            .gread_ref_i             (ux_bank_ref),
            .gread_data_o            (ux_data[c]),
            .gread_hit_o             (ux_hit[c]),
            .gread_data_i            (ux_data_in[c]),
            .gread_hit_i             (ux_hit_in[c]),
            .wlane_valid_o           (ux_wl_v[c]),
            .wlane_dst_o             (ux_wl_dst[c]),
            .wlane_data_o            (ux_wl_data[c]),
            .wlane_valid_i           (ux_wl_v_all),
            .wlane_dst_i             (ux_wl_dst_all),
            .wlane_data_i            (ux_wl_data_all),
            .early_wake_valid_o      (ux_ew_v[c]),
            .early_wake_o            (ux_ew[c]),
            .early_wake_valid_i      (ux_ew_v_q),
            .early_wake_i            (ux_ew_q),
            .pair_wake_valid_o       (px_wake_v[c]),
            .pair_wake_o             (px_wake[c]),
            .pair_avail_valid_o      (px_avail_v[c]),
            .pair_avail_o            (px_avail[c]),
            .pair_data_o             (px_data[c]),
            .pair_wake_valid_i       (px_wake_v[c^1]),
            .pair_wake_i             (px_wake[c^1]),
            .pair_avail_valid_i      (px_avail_v[c^1]),
            .pair_avail_i            (px_avail[c^1]),
            .pair_data_i             (px_data[c^1]),
            .pair_l2l_valid_o        (px_l2l_v[c]),
            .pair_l2l_o              (px_l2l[c]),
            .pair_l2l_valid_i        (px_l2l_v[c^1]),
            .pair_l2l_i              (px_l2l[c^1]),
            .l2l_enable_i            (l2l_en),
            .bank_request_valid_i    (breq_v[c]),
            .bank_request_ready_o    (breq_r[c]),
            .bank_request_bits_i     (breq[c]),
            .bank_response_valid_o   (brsp_v[c]),
            .bank_response_ready_i   (brsp_r[c]),
            .bank_response_bits_o    (brsp[c]),
            .network_probe_o         (probes[c]),
            .network_probe_ready_i   (probe_ready[c]),
            .network_wakeup_valid_o  (wake_v[c]),
            .network_wakeup_bits_o   (wake[c]),
            .global_wakeup_valid_i   (global_wake_v),
            .global_wakeup_bits_i    (global_wake),
            .memory_valid_o          (cmem_valid[c*2+:2]),
            .memory_ready_i          (cmem_ready[c*2+:2]),
            .memory_bits_o           (cmem_bits[c*2+:2]),
            .load_valid_o            (cld_valid[c*2+:2]),
            .load_bits_o             (cld_bits[c*2+:2]),
            .load_l2l_o              (cld_l2l[c*2+:2]),
            .load_l2l_partner_o      (cld_l2lp[c*2+:2]),
            .system_valid_o          (sys_valid[c*2+:2]),
            .system_ready_i          (sys_ready[c*2+:2]),
            .system_bits_o           (sys_bits[c*2+:2]),
            .update_valid_o          (update_valid[c]),
            .update_ready_i          (update_ready[c]),
            .update_bits_o           (update[c]),
            .redirect_valid_o        (branch_valid[c*2:c*2+1]),
            .redirect_bits_o         (branch[c*2:c*2+1]),
            .ext_part_valid_o        (ext_part_v[c]),
            .ext_part_bits_o         (ext_part[c]),
            .ext_part_ready_i        (ext_part_r[c]),
            .load_wake_valid_i       (lw_valid[c]),
            .load_wake_bits_i        (lw_bits[c]),
            .load_backlog_i          (lbacklog[c]),
            .load_free_i             (lfree[c]),
            .load_prewake_valid_i    (lpw_valid[c]),
            .load_prewake_bits_i     (lpw_bits[c]),
            .load_confirm_valid_i    (lc_valid[c]),
            .load_confirm_bits_i     (lc_bits[c]),
            .load_lane_credit_o      (lf_credit[c])
        );
        for (genvar p = 0; p < 4; p++) begin : g_in
            assign cluster_op[c][p]    = issue_op[c*4+p];
            assign cluster_valid[c][p] = issue_v[c*4+p];
        end
        for (genvar p = 0; p < 2; p++) begin : g_slot
            assign issue_free_o[c*2+p]            = cluster_free[c][p];
            assign issue_ready_o[c*2+p]           = cluster_ready[c][p];
            assign complete_valid_o[c*2+p]        = cluster_complete_valid[c][4+p];
            assign complete_bits_o[c*2+p]         = cluster_complete[c][4+p];
            assign cluster_complete_ready[c][4+p] = complete_ready_i[c*2+p];
        end
        assign complete_valid_o[8+c]        = cluster_complete_valid[c][0];
        assign complete_bits_o[8+c]         = cluster_complete[c][0];
        assign cluster_complete_ready[c][0] = complete_ready_i[8+c];
        //other completion ports are not used
        for (genvar p = 1; p < 16; p++) begin : g_unused
            if(p != 4 && p != 5) begin : g_tie
                assign cluster_complete_ready[c][p] = 1;
            end
        end
        assign branch_update_valid_o[c] = update_valid[c];
        assign branch_update_bits_o[c]  = update[c];
        assign update_ready[c]          = branch_update_ready_i[c];
    end

    for (genvar i = 0; i < 8; i++) begin : g_branch_redirect
        assign branch_redirect_valid_o[i] = branch_valid[i];
        assign branch_redirect_bits_o[i]  = branch[i];
    end

    // ========== Cluster Links ==========
    for (genvar c = 0; c < 4; c++) begin : g_ux
        for (genvar j = 0; j < UXR; j++) begin : g_ref
            assign ux_bank_ref[c*UXR+j] = ux_ref[c][j];
        end
        for (genvar j = 0; j < 4; j++) begin : g_wl
            assign ux_wl_v_all[c*4+j]    = ux_wl_v[c][j];
            assign ux_wl_dst_all[c*4+j]  = ux_wl_dst[c][j];
            assign ux_wl_data_all[c*4+j] = ux_wl_data[c][j];
        end
        //bank b answers port j of cluster c
        for (genvar b = 0; b < 4; b++) begin : g_bank
            for (genvar j = 0; j < UXR; j++) begin : g_port
                assign ux_data_in[c][b*UXR+j] = ux_data[b][c*UXR+j];
                assign ux_hit_in[c][b*UXR+j]  = ux_hit[b][c*UXR+j];
            end
        end
    end

    // wakes to another cluster take one register
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 16; i++) ux_ew_v_q[i] <= 0;
        else        for (int i = 0; i < 16; i++) ux_ew_v_q[i] <= ux_ew_v[i/4][i%4];
    end

    always_ff @(posedge clk_i) begin
        for (int i = 0; i < 16; i++) ux_ew_q[i] <= ux_ew[i/4][i%4];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 32; i++) global_wake_v[i] <= 0;
        else        for (int i = 0; i < 32; i++) global_wake_v[i] <= wake_v[i/8][i%8];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 32; i++) global_wake[i] <= '0;
        else        for (int i = 0; i < 32; i++) global_wake[i] <= wake[i/8][i%8];
    end

    neo_gpr_ready_table u_ready (
        .clk_i,
        .rst_ni,
        .allocate_valid_i (alloc_valid),
        .allocate_bits_i  (alloc_ref),
        .wake_valid_i     (global_wake_v),
        .wake_bits_i      (global_wake),
        .early_valid_i    (ux_ew_v_q),
        .early_i          (ux_ew_q),
        .flush_i          (flush),
        .flush_valid_i    (fv),
        .probe_i          (probes),
        .ready_o          (probe_ready),
        .ready_bits_o     (gpr_ready_o)
    );

    // ========== Read Network ==========
    neo_rf_network u_network (
        .clk_i,
        .rst_ni,
        .init_done_o           (init_network),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o      (network_quiet),
        .ctrl_flush_valid_i    (fv),
        .ctrl_flush_ack_o      (network_ack),
        .request_valid_i       (nreq_v),
        .request_ready_o       (nreq_r),
        .request_bits_i        (nreq),
        .response_valid_o      (nrsp_v),
        .response_ready_i      (nrsp_r),
        .response_bits_o       (nrsp),
        .bank_valid_o          (breq_v),
        .bank_ready_i          (breq_r),
        .bank_bits_o           (breq),
        .bank_response_valid_i (brsp_v),
        .bank_response_ready_o (brsp_r),
        .bank_response_bits_i  (brsp)
    );
    for (genvar c = 0; c < 4; c++) begin : g_netmerge_c
        for (genvar p = 0; p < 6; p++) begin : g_netmerge
            if((p % 4) == c) begin : g_use
                assign nreq_v[c][p] = vg_req_v[p];
                assign nreq[c][p]   = vg_req[p];
                assign vg_req_r[p]  = nreq_r[c][p];
                assign vg_rsp_v[p]  = nrsp_v[c][p];
                assign vg_rsp[p]    = nrsp[c][p];
                assign nrsp_r[c][p] = vg_rsp_r[p];
            end
            else begin : g_idle
                assign nreq_v[c][p] = 0;
                assign nreq[c][p]   = '0;
                assign nrsp_r[c][p] = 1;
            end
        end
    end

    // ========== Memory Lanes ==========
    // pointer mask, then address trigger (breakpoint cause 3). STA / LOAD / AMO only, store data has no address
    for (genvar p = 0; p < 8; p++) begin : g_lane
        assign mem_valid[p]  = cmem_valid[p];
        assign cmem_ready[p] = mem_ready[p];
        assign mem_va[p]     = neo_mmu_pkg::mask_pointer(
            context_i[cmem_bits[p].op.id.arch.hart],
            cmem_bits[p].va,
            cmem_bits[p].op.fu == NEO_FU_LOAD ? 2'd1 : 2'd2,
            is_hlsv(cmem_bits[p].op.insn),
            is_hlvx(cmem_bits[p].op.insn)
        );
        assign mem_trig[p] = !cmem_bits[p].fault.valid &&
            cmem_bits[p].op.fu inside {NEO_FU_LOAD, NEO_FU_STA, NEO_FU_AMO} && trig_match(
                context_i[cmem_bits[p].op.id.arch.hart],
                mem_va[p],
                1'b0,
                cmem_bits[p].op.fu != NEO_FU_STA,
                cmem_bits[p].op.fu != NEO_FU_LOAD
            );
        assign mem_misalign[p] = cmem_bits[p].fault.valid && cmem_bits[p].fault.cause inside {64'd4, 64'd6};
        always_comb begin
            mem_bits[p]    = cmem_bits[p];
            mem_bits[p].va = mem_va[p];
            if(mem_trig[p]) begin
                mem_bits[p].fault.valid = 1;
                mem_bits[p].fault.cause = 64'd3;
                mem_bits[p].fault.tval  = mem_va[p];
            end
            else if(mem_misalign[p]) mem_bits[p].fault.tval = mem_va[p];
        end
    end

    //FP store data
    if(NOP > 8) begin : g_fp_store_lane
        assign mem_valid[8]   = fp_store_valid;
        assign mem_bits[8]    = fp_store;
        assign fp_store_ready = mem_ready[8];
    end

    //load ports, same mask and trigger
    for (genvar p = 0; p < 8; p++) begin : g_load_lane
        assign ld_va[p] = neo_mmu_pkg::mask_pointer(
            context_i[cld_bits[p].op.id.arch.hart],
            cld_bits[p].va,
            2'd1,
            is_hlsv(cld_bits[p].op.insn),
            is_hlvx(cld_bits[p].op.insn)
        );
        assign ld_trig[p] = !cld_bits[p].fault.valid &&
            trig_match(context_i[cld_bits[p].op.id.arch.hart], ld_va[p], 1'b0, 1'b1, 1'b0);
        assign ld_misalign[p] = cld_bits[p].fault.valid && cld_bits[p].fault.cause inside {64'd4, 64'd6};
        always_comb begin
            ld_bits[p]    = cld_bits[p];
            ld_bits[p].va = ld_va[p];
            if(ld_trig[p]) begin
                ld_bits[p].fault.valid = 1;
                ld_bits[p].fault.cause = 64'd3;
                ld_bits[p].fault.tval  = ld_va[p];
            end
            else if(ld_misalign[p]) ld_bits[p].fault.tval = ld_va[p];
        end
    end

    // L2L makes the address inside the load unit, no mask and no trigger there. Use it only when both do nothing
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            load_trig_on[h] = 0;
            for (int i = 0; i < 4; i++)
                if(context_i[h].tdata1[i][63:60] == 4'd6 && context_i[h].tdata1[i][0]) load_trig_on[h] = 1;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            l2l_en[h] = !load_trig_on[h] && neo_mmu_pkg::mask_pointer(context_i[h], 64'h8000_0000_0000_0000, 2'd1, 1'b0, 1'b0) ==
                64'h8000_0000_0000_0000;
    end

    // ========== LSU ==========
    neo_lsu_complex #(
        .ENABLE_VEC_CHUNKS (ENABLE_FP),
        .NOP               (NOP)
    ) u_lsu (
        .mdp_train_valid_o,
        .mdp_train_kind_o,
        .mdp_train_load_pc_o,
        .mdp_train_store_pc_o,
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o       (lsu_quiet),
        .init_done_o            (init_lsu),
        .chunk_valid_i          (vc_v),
        .chunk_bits_i           (vc_b),
        .chunk_ready_o          (vc_r),
        .chunk_response_valid_o (vcr_v),
        .chunk_response_bits_o  (vcr_b),
        .chunk_response_ready_i (vcr_r),
        .tlb_probe_valid_o,
        .tlb_probe_hart_o,
        .tlb_probe_va_o,
        .tlb_probe_size_o,
        .tlb_probe_hit_i,
        .tlb_probe_pa_i,
        .tlb_probe_pma_i,
        .pf_tlb_valid_o,
        .pf_tlb_hart_o,
        .pf_tlb_va_o,
        .pf_tlb_tag_o,
        .pf_tlb_ready_i,
        .pf_tlb_rsp_valid_i,
        .pf_tlb_rsp_line_i,
        .pf_tlb_rsp_hart_i,
        .pf_tlb_rsp_tag_i,
        .load_fast_valid_o      (lf_valid),
        .load_fast_bits_o       (lf_bits),
        .load_lane_credit_i     (lf_credit),
        .load_backlog_o         (lbacklog),
        .load_free_o            (lfree),
        .load_prewake_valid_o   (lpw_valid),
        .load_prewake_bits_o    (lpw_bits),
        .load_wake_valid_o      (lw_valid),
        .load_wake_bits_o       (lw_bits),
        .load_confirm_valid_o   (lc_valid),
        .load_confirm_bits_o    (lc_bits),
        .machine_error_valid_o,
        .machine_error_bits_o,
        .ctrl_flush_i           (flush),
        .ctrl_flush_valid_i     (fv),
        .ctrl_flush_ack_o       (lsu_ack),
        .publish_valid_i,
        .publish_bits_i,
        .operation_valid_i      (mem_valid),
        .operation_ready_o      (mem_ready),
        .operation_bits_i       (mem_bits),
        .load_op_valid_i        (cld_valid),
        .load_op_bits_i         (ld_bits),
        .load_op_l2l_i          (cld_l2l),
        .load_op_l2l_partner_i  (cld_l2lp),
        .context_i,
        .translation_valid_o,
        .translation_ready_i,
        .translation_bits_o,
        .translated_valid_i,
        .translated_ready_o,
        .translated_bits_i,
        .line_valid_o           (l1d_line_v),
        .line_ready_i           (l1d_line_r),
        .line_bits_o            (l1d_line_b),
        .line_response_valid_i  (l1d_rsp_v),
        .line_response_ready_o  (l1d_rsp_r),
        .line_response_bits_i   (l1d_rsp_b),
        .probe_valid_i          (l1d_probe_v),
        .probe_ready_o          (l1d_probe_r),
        .probe_bits_i           (l1d_probe_b),
        .probe_response_valid_o (l1d_pr_v),
        .probe_response_ready_i (l1d_pr_r),
        .probe_response_bits_o  (l1d_pr_b),
        .prepared_valid_o       (lsu_prep_valid),
        .prepared_ready_i       (lsu_prep_ready),
        .prepared_bits_o        (lsu_prep),
        .head_valid_i           (lsu_head_valid),
        .head_ready_o           (lsu_head_ready),
        .head_bits_i,
        .done_valid_o           (lsu_done_valid),
        .done_ready_i           (lsu_done_ready),
        .done_bits_o            (lsu_done),
        .result_valid_o         (lsu_res_valid),
        .result_ready_i         (lsu_res_ready),
        .result_bits_o          (lsu_res),
        .retire_valid_i,
        .retire_bits_i,
        .replay_valid_o         (replay_v),
        .replay_ready_i         (replay_r),
        .replay_bits_o          (replay_b),
        .mem_hold_valid_o,
        .mem_hold_o,
        .store_empty_o          (store_empty),
        .store_senior_o,
        .load_stale_o,
        .vmem_valid_i           (v_mem_v),
        .vmem_bits_i            (v_mem),
        .vmem_ready_o           (v_mem_r),
        .vmem_result_valid_o    (v_mres_v),
        .vmem_result_bits_o     (v_mres),
        .vmem_result_ready_i    (v_mres_r),
        .ptw_valid_i            (ptw_atomic_valid_i),
        .ptw_ready_o            (ptw_atomic_ready_o),
        .ptw_bits_i             (ptw_at_b),
        .ptw_response_valid_o   (ptw_ar_v),
        .ptw_response_ready_i   (ptw_ar_r),
        .ptw_response_bits_o    (ptw_ar_b),
        .io_aw_valid_o          (),
        .io_aw_ready_i          (1'b0),
        .io_aw_bits_o           (),
        .io_w_valid_o           (),
        .io_w_ready_i           (1'b0),
        .io_w_bits_o            (),
        .io_b_valid_i           (1'b0),
        .io_b_ready_o           (),
        .io_b_bits_i            ('0),
        .io_ar_valid_o          (),
        .io_ar_ready_i          (1'b0),
        .io_ar_bits_o           (),
        .io_r_valid_i           (1'b0),
        .io_r_ready_o           (),
        .io_r_bits_i            ('0),
        .device_valid_o,
        .device_ready_i,
        .device_bits_o,
        .device_response_valid_i,
        .device_response_ready_o,
        .device_response_bits_i
    );
    for (genvar l = 0; l < 2; l++) begin : g_line
        assign line_valid_o[l]          = l1d_line_v[l];
        assign line_bits_o[l]           = l1d_line_b[l];
        assign l1d_line_r[l]            = line_ready_i[l];
        assign l1d_rsp_v[l]             = line_response_valid_i[l];
        assign l1d_rsp_b[l]             = line_response_bits_i[l];
        assign line_response_ready_o[l] = l1d_rsp_r[l];
    end
    //line port 2 is not used
    assign line_valid_o[2]          = 0;
    assign line_bits_o[2]           = '0;
    assign line_response_ready_o[2] = 1;

    // ========== Probe ==========
    //lane 0 -> L1D
    assign l1d_probe_v[0]            = probe_valid_i[0];
    assign l1d_probe_b[0]            = probe_bits_i[0];
    assign probe_ready_o[0]          = l1d_probe_r[0];
    assign probe_response_valid_o[0] = l1d_pr_v[0];
    assign probe_response_bits_o[0]  = l1d_pr_b[0];
    assign l1d_pr_r[0]               = probe_response_ready_i[0];
    assign l1d_probe_v[1]            = 0;
    assign l1d_probe_b[1]            = '0;
    assign l1d_pr_r[1]               = 1;

    //lane 1 : always answer "not present"
    assign pa_take                   = probe_valid_i[1] && probe_ready_o[1];
    assign probe_ready_o[1]          = !pa_v_q || probe_response_ready_i[1];
    assign probe_response_valid_o[1] = pa_v_q;
    assign probe_response_bits_o[1]  = (pa_v_q)? pa_q : '0;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                        pa_v_q <= 0;
        else if(pa_take)                   pa_v_q <= 1;
        else if(probe_response_ready_i[1]) pa_v_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) pa_q <= '0;
        else if(pa_take) begin
            pa_q        <= '0;
            pa_q.tag    <= probe_bits_i[1].tag;
            pa_q.status <= NEO_STATUS_OK;
        end
    end

    // ========== Order Unit ==========
    neo_mem_order u_order (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o   (ord_quiet),
        .init_done_o        (init_ord),
        .ctrl_flush_i       (flush),
        .ctrl_flush_valid_i (fv),
        .ctrl_flush_ack_o   (ord_ack),
        .head_valid_i       (ord_head_valid),
        .head_bits_i,
        .head_ready_o       (ord_head_ready),
        .done_valid_o       (ord_done_valid),
        .done_bits_o        (ord_done),
        .done_ready_i       (ord_done_ready),
        .order_valid_o,
        .order_bits_o,
        .order_ready_i,
        .ordered_valid_i,
        .ordered_bits_i,
        .ordered_ready_o,
        .store_empty_i      (store_empty)
    );

    // ========== PTW Atomic ==========
    // walker sets the A / D bits by compare and swap in the L1D, op 31, tag[31] = 1
    always_comb begin
        ptw_at_b            = '0;
        ptw_at_b.tag        = 32'h8000_0000;
        ptw_at_b.id         = ptw_atomic_bits_i.op.id;
        ptw_at_b.pa         = ptw_atomic_bits_i.pa;
        ptw_at_b.size       = ptw_atomic_bits_i.op.mem_size[1:0];
        ptw_at_b.attributes = ptw_atomic_bits_i.attributes;
        ptw_at_b.op         = 5'd31;
        ptw_at_b.data       = ptw_atomic_bits_i.data[63:0];
        ptw_at_b.expected   = ptw_atomic_bits_i.data[127:64];
    end

    assign ptw_atomic_result_valid_o = ptw_ar_v;
    assign ptw_ar_r                  = ptw_atomic_result_ready_i;

    always_comb begin
        ptw_atomic_result_bits_o = '0;
        if(ptw_ar_v) begin
            ptw_atomic_result_bits_o.id         = ptw_ar_b.id;
            ptw_atomic_result_bits_o.status     = ptw_ar_b.status;
            ptw_atomic_result_bits_o.data[63:0] = ptw_ar_b.data[63:0];
            ptw_atomic_result_bits_o.fault      = ptw_ar_b.fault;
        end
    end

    // ========== System Operation ==========
    //FP -> FP cluster, FENCE -> below, other -> neo_system
    for (genvar p = 0; p < 8; p++) begin : g_sys_demux
        assign sys_hart[p]      = sys_bits[p].op.id.arch.hart;
        assign sys_kill[p]      = killed(sys_bits[p].op.id.arch, flush[sys_hart[p]], fv[sys_hart[p]]);
        assign sys_to_fp[p]     = ENABLE_FP && sys_bits[p].op.fu == NEO_FU_FP;
        assign sys_to_fence[p]  = sys_bits[p].op.fu == NEO_FU_FENCE;
        assign csr_sys_valid[p] = sys_valid[p] && !sys_to_fp[p] && !sys_to_fence[p];
        assign fpx_valid[p]     = sys_valid[p] && sys_to_fp[p];
        assign fnc_valid[p]     = sys_valid[p] && sys_to_fence[p];
        assign sys_ready[p]     = (sys_to_fp[p])? fpx_ready[p] : (sys_to_fence[p] ? fnc_ready[p] : csr_sys_ready[p]);
    end

    //CSR : first one of each hart. A killed one is dropped
    always_comb begin
        bit taken[0:NEO_HARTS-1];
        for (int h = 0; h < NEO_HARTS; h++) taken[h] = 0;
        for (int p = 0; p < 8; p++) begin
            csr_go[p] = csr_sys_valid[p] && !sys_kill[p] && !taken[sys_hart[p]];
            if(csr_go[p]) taken[sys_hart[p]] = 1;
        end
    end

    always_comb begin
        for (int p = 0; p < 8; p++)
            csr_sys_ready[p] = (csr_sys_valid[p] && sys_kill[p]) || (csr_go[p] && csr_operation_ready_i[sys_hart[p]]);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            csr_operation_valid_o[h] = 0;
            csr_operation_bits_o[h]  = '0;
            for (int p = 0; p < 8; p++)
                if(csr_go[p] && sys_hart[p] == 2'(h)) begin
                    csr_operation_valid_o[h] = 1;
                    csr_operation_bits_o[h]  = sys_bits[p];
                end
        end
    end

    // ========== FENCE / FENCE.I ==========
    // report PREPARED -> ROB head asks the order unit -> report done
    always_comb begin
        bit taken[0:NEO_HARTS-1];
        for (int h = 0; h < NEO_HARTS; h++) taken[h] = 0;
        for (int p = 0; p < 8; p++) begin
            fnc_go[p] = fnc_valid[p] && !sys_kill[p] && !taken[sys_hart[p]] && fn_st_q[sys_hart[p]] == 2'd0;
            if(fnc_go[p]) taken[sys_hart[p]] = 1;
        end
    end

    always_comb begin
        for (int p = 0; p < 8; p++) fnc_ready[p] = fnc_go[p] || (fnc_valid[p] && sys_kill[p]);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            fn_new[h]    = 0;
            fn_new_op[h] = '0;
            for (int p = 0; p < 8; p++)
                if(fnc_go[p] && sys_hart[p] == 2'(h)) begin
                    fn_new[h]    = 1;
                    fn_new_op[h] = sys_bits[p];
                end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            fn_kill[h] = (fn_st_q[h] == 2'd1 || fn_st_q[h] == 2'd2) && killed(fn_op_q[h].op.id.arch, flush[h], fv[h]);
            fn_done[h] = fn_st_q[h] == 2'd2 && !fn_kill[h] && ord_done_valid[h] && ord_done_ready[h] &&
                ord_done[h].id == fn_op_q[h].op.id.arch;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) fn_st_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(fn_kill[h])                                  fn_st_q[h] <= 2'd0;
                else if(fn_new[h])                              fn_st_q[h] <= 2'd1;
                else if(fn_st_q[h] == 2'd1 && fnc_prep_ready[h]) fn_st_q[h] <= 2'd2;
                else if(fn_done[h])                             fn_st_q[h] <= 2'd3;
                else if(fn_st_q[h] == 2'd3 && fnc_res_ready[h]) fn_st_q[h] <= 2'd0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) fn_op_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) if(fn_new[h]) fn_op_q[h] <= fn_new_op[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                fn_status_q[h] <= NEO_STATUS_OK;
                fn_fault_q[h]  <= '0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(fn_done[h]) begin
                    fn_status_q[h] <= ord_done[h].status;
                    fn_fault_q[h]  <= ord_done[h].fault;
                end
    end

    //1. PREPARED
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            fnc_prep_valid[h] = fn_st_q[h] == 2'd1;
            fnc_prep[h]       = '0;
            if(fnc_prep_valid[h]) begin
                fnc_prep[h].id             = fn_op_q[h].op.id;
                fnc_prep[h].id.part        = 0;
                fnc_prep[h].status         = NEO_STATUS_OK;
                fnc_prep[h].kind           = NEO_COMPLETION_KIND_PREPARED;
                fnc_prep[h].head_ready     = 1;
                fnc_prep[h].needs_head     = 1;
                fnc_prep[h].head_operation = (fn_op_q[h].op.insn[14:12] == 3'd1)? NEO_HEAD_OP_FENCE_I : NEO_HEAD_OP_FENCE;
            end
        end
    end

    //3. done
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            fnc_res_valid[h] = fn_st_q[h] == 2'd3;
            fnc_res[h]       = '0;
            if(fnc_res_valid[h]) begin
                fnc_res[h].id                     = fn_op_q[h].op.id;
                fnc_res[h].id.part                = 0;
                fnc_res[h].status                 = fn_status_q[h];
                fnc_res[h].fault                  = fn_fault_q[h];
                fnc_res[h].last_part              = 1;
                fnc_res[h].architectural_terminal = 1;
                fnc_res[h].next_pc_valid          = 1;
                fnc_res[h].next_pc                = fn_op_q[h].op.pc + 64'(fn_op_q[h].op.length_bytes);
            end
        end
    end

    // ========== Head Requests ==========
    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_head
        assign lsu_op[h] = head_bits_i[h].operation == NEO_HEAD_OP_STORE ||
                           head_bits_i[h].operation == NEO_HEAD_OP_AMO ||
                           head_bits_i[h].operation == NEO_HEAD_OP_DEVICE;
        assign ord_op[h] = head_bits_i[h].operation == NEO_HEAD_OP_FENCE || head_bits_i[h].operation == NEO_HEAD_OP_FENCE_I;
        assign vec_op[h] = head_bits_i[h].operation == NEO_HEAD_OP_VECTOR_STORE;
        assign lsu_head_valid[h] = head_valid_i[h] && lsu_op[h];
        assign ord_head_valid[h] = head_valid_i[h] && ord_op[h];
        assign head_ready_o[h]   = (lsu_op[h])? lsu_head_ready[h] : (ord_op[h] ? ord_head_ready[h] : (vec_op[h] && v_head_ready[h]));
        //done : lsu > ord > vec
        assign head_done_valid_o[h] = lsu_done_valid[h] || ord_done_valid[h] || v_hd_v[h];
        assign head_done_bits_o[h]  = (lsu_done_valid[h])? lsu_done[h] : (ord_done_valid[h] ? ord_done[h] : v_hd[h]);
        assign lsu_done_ready[h]    = head_done_ready_i[h];
        assign ord_done_ready[h]    = head_done_ready_i[h] && !lsu_done_valid[h];
        assign v_hd_r[h]            = head_done_ready_i[h] && !lsu_done_valid[h] && !ord_done_valid[h];
    end

    // ========== Memory / CSR / FENCE Results ==========
    //result lane h : LSU lane h, then CSR and FENCE of hart h
    for (genvar h = 0; h < 4; h++) begin : g_merge
        if(h < NEO_HARTS) begin : g_hart
            assign csr_v[h]              = csr_result_valid_i[h];
            assign csr_b[h]              = csr_result_bits_i[h];
            assign csr_result_ready_o[h] = csr_r[h];
            assign fnc_v[h]              = fnc_res_valid[h];
            assign fnc_b[h]              = fnc_res[h];
            assign fnc_res_ready[h]      = fnc_r[h];
        end
        else begin : g_no_hart
            assign csr_v[h] = 0;
            assign csr_b[h] = '0;
            assign fnc_v[h] = 0;
            assign fnc_b[h] = '0;
        end
        neo_rv_mux2 #(
            .T (neo_result_t)
        ) u_res0 (
            .clk_i,
            .rst_ni,
            .a_valid_i (lsu_res_valid[h]),
            .a_ready_o (lsu_res_ready[h]),
            .a_bits_i  (lsu_res[h]),
            .b_valid_i (csr_v[h]),
            .b_ready_o (csr_r[h]),
            .b_bits_i  (csr_b[h]),
            .valid_o   (res0_valid[h]),
            .ready_i   (res0_ready[h]),
            .bits_o    (res0[h])
        );
        neo_rv_mux2 #(
            .T (neo_result_t)
        ) u_res (
            .clk_i,
            .rst_ni,
            .a_valid_i (res0_valid[h]),
            .a_ready_o (res0_ready[h]),
            .a_bits_i  (res0[h]),
            .b_valid_i (fnc_v[h]),
            .b_ready_o (fnc_r[h]),
            .b_bits_i  (fnc_b[h]),
            .valid_o   (mem_result_valid[h]),
            .ready_i   (mem_result_ready[h]),
            .bits_o    (mem_result[h])
        );
        //FPR load : data to the FP cluster, the integer side only completes it (no dst). Both take it together
        assign fpr_load[h]         = ENABLE_FP && mem_result[h].dst.valid && mem_result[h].dst.file == NEO_REGFILE_FPR;
        assign router_valid[h]     = mem_result_valid[h] && (!fpr_load[h] || fp_load_ready[h]);
        assign mem_result_ready[h] = router_ready[h] && (!fpr_load[h] || fp_load_ready[h]);
        assign fp_load_valid[h]    = mem_result_valid[h] && router_ready[h] && fpr_load[h];
        assign fp_load_bits[h]     = mem_result[h];
        always_comb begin
            router_bits[h] = mem_result[h];
            if(fpr_load[h]) router_bits[h].dst = '0;
        end
    end

    neo_memory_result_router #(
        .NSRC (6)
    ) u_results (
        .clk_i,
        .rst_ni,
        .valid_i (router_valid),
        .ready_o (router_ready),
        .bits_i  (router_bits),
        .valid_o (routed_valid),
        .ready_i (routed_ready),
        .bits_o  (routed_bits)
    );

    // ========== Prepared Completions ==========
    //LSU, CSR, FENCE, then vector
    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_prep
        neo_rv_mux2 #(
            .T (neo_completion_t)
        ) u_prep0 (
            .clk_i,
            .rst_ni,
            .a_valid_i (lsu_prep_valid[h]),
            .a_ready_o (lsu_prep_ready[h]),
            .a_bits_i  (lsu_prep[h]),
            .b_valid_i (csr_prepared_valid_i[h]),
            .b_ready_o (csr_prepared_ready_o[h]),
            .b_bits_i  (csr_prepared_bits_i[h]),
            .valid_o   (prep0_valid[h]),
            .ready_i   (prep0_ready[h]),
            .bits_o    (prep0[h])
        );
        neo_rv_mux2 #(
            .T (neo_completion_t)
        ) u_prep (
            .clk_i,
            .rst_ni,
            .a_valid_i (prep0_valid[h]),
            .a_ready_o (prep0_ready[h]),
            .a_bits_i  (prep0[h]),
            .b_valid_i (fnc_prep_valid[h]),
            .b_ready_o (fnc_prep_ready[h]),
            .b_bits_i  (fnc_prep[h]),
            .valid_o   (prep_valid[h]),
            .ready_i   (prep_ready[h]),
            .bits_o    (prep[h])
        );
    end
    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_redirect
        assign redirect_valid_o[h] = replay_v[h];
        assign redirect_bits_o[h]  = replay_b[h];
        assign replay_r[h]         = redirect_ready_i[h];
        neo_rv_mux2 #(
            .T (neo_completion_t)
        ) u_cmp (
            .clk_i,
            .rst_ni,
            .a_valid_i (prep_valid[h]),
            .a_ready_o (prep_ready[h]),
            .a_bits_i  (prep[h]),
            .b_valid_i (v_comp_v[h]),
            .b_ready_o (v_comp_r[h]),
            .b_bits_i  (v_comp[h]),
            .valid_o   (complete_valid_o[12+h]),
            .ready_i   (complete_ready_i[12+h]),
            .bits_o    (complete_bits_o[12+h])
        );
    end
    for (genvar h = NEO_HARTS; h < 4; h++) begin : g_no_redirect
        assign complete_valid_o[12+h] = 0;
        assign complete_bits_o[12+h]  = '0;
    end

    // ========== Scalar FP ==========
    if(ENABLE_FP) begin : g_fp
        neo_fp_cluster u_fp (
            .clk_i,
            .rst_ni,
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o   (fp_quiet),
            .init_done_o        (fp_init),
            .ctrl_flush_i       (flush),
            .ctrl_flush_valid_i (fv),
            .ctrl_flush_ack_o   (fp_ack),
            .publish_valid_i,
            .publish_bits_i,
            .dispatch_valid_i   (fp_valid),
            .dispatch_bits_i    (fp_op),
            .dispatch_free_o    (fp_issue_free_o),
            .fp_class_free_o    (fp_class_free_o),
            .inject_valid_i     (fpx_valid),
            .inject_ready_o     (fpx_ready),
            .inject_bits_i      (sys_bits),
            .load_valid_i       (fp_load_valid),
            .load_ready_o       (fp_load_ready),
            .load_bits_i        (fp_load_bits),
            .result_valid_o     (fp_res_valid),
            .result_ready_i     (fp_res_ready),
            .result_bits_o      (fp_res),
            .store_valid_o      (fp_store_valid),
            .store_ready_i      (fp_store_ready),
            .store_bits_o       (fp_store),
            .vread_valid_i      (vf_rd_v),
            .vread_bits_i       (vf_rd),
            .vread_ready_o      (vf_rd_r),
            .vresp_valid_o      (vf_rs_v),
            .vresp_bits_o       (vf_rs),
            .vresp_ready_i      (vf_rs_r),
            .vwrite_valid_i     (vf_wr_v),
            .vwrite_bits_i      (vf_wr),
            .vwrite_ready_o     (vf_wr_r),
            .vack_valid_o       (vf_ak_v),
            .vack_bits_o        (vf_ak),
            .vack_ready_i       (vf_ak_r)
        );
        // GPR result (move / convert / compare) goes through an integer cluster. Other results are already written,
        // complete them directly on ROB input 16 17
        for (genvar p = 0; p < 2; p++) begin : g_fp_out
            assign router_valid[4+p] = fp_res_valid[p] && fp_res[p].dst.valid;
            assign router_bits[4+p]  = fp_res[p];
            assign fp_cmp_valid[p]   = fp_res_valid[p] && !fp_res[p].dst.valid;
            assign fp_res_ready[p]   = (fp_res[p].dst.valid)? router_ready[4+p] : fp_cmp_ready[p];
            //no flush change here: held bits must stay the same, the ROB drops a killed one
            always_comb begin
                fp_cmp[p]               = '0;
                fp_cmp[p].id            = fp_res[p].id;
                fp_cmp[p].status        = fp_res[p].status;
                fp_cmp[p].fault         = fp_res[p].fault;
                fp_cmp[p].last_part     = fp_res[p].last_part;
                fp_cmp[p].fflags        = fp_res[p].fflags;
                fp_cmp[p].next_pc_valid = fp_res[p].next_pc_valid;
                fp_cmp[p].next_pc       = fp_res[p].next_pc;
                fp_cmp[p].branch_taken  = fp_res[p].branch_taken;
                fp_cmp[p].kind          = (fp_res[p].architectural_terminal)? NEO_COMPLETION_KIND_TERMINAL : NEO_COMPLETION_KIND_PART;
                if(fp_res[p].status == NEO_STATUS_CANCELED || fp_res[p].status == NEO_STATUS_STALE) begin
                    fp_cmp[p].fault  = '0;
                    fp_cmp[p].fflags = '0;
                end
            end
        end
    end
    else begin : g_no_fp
        assign fp_init         = 1;
        assign fp_quiet        = ctrl_quiesce_req_i;
        assign fp_ack          = fv;
        assign fp_issue_free_o = 0;
        assign fp_class_free_o = 0;
        assign fp_store_ready  = 0;
        for (genvar p = 0; p < 8; p++) begin : g_tie_inject
            assign fpx_ready[p] = 1;
        end
        for (genvar p = 0; p < 2; p++) begin : g_tie_result
            assign router_valid[4+p] = 0;
            assign router_bits[4+p]  = '0;
            assign fp_res_ready[p]   = 0;
            assign fp_cmp_valid[p]   = 0;
            assign fp_cmp[p]         = '0;
        end
        for (genvar h = 0; h < 4; h++) begin : g_tie_load
            assign fp_load_ready[h] = 1;
        end
        for (genvar r = 0; r < 6; r++) begin : g_tie_read
            assign vf_rd_r[r] = 1;
            assign vf_rs_v[r] = 0;
            assign vf_rs[r]   = '0;
        end
        for (genvar h = 0; h < NEO_HARTS; h++) begin : g_tie_write
            assign vf_wr_r[h] = 1;
            assign vf_ak_v[h] = 0;
            assign vf_ak[h]   = '0;
        end
    end

    for (genvar p = 0; p < 2; p++) begin : g_fp_complete
        assign complete_valid_o[16+p] = fp_cmp_valid[p];
        assign complete_bits_o[16+p]  = fp_cmp[p];
        assign fp_cmp_ready[p]        = complete_ready_i[16+p];
    end

    // ========== Vector Unit ==========
    if(ENABLE_FP) begin : g_vector
        logic             v_gpr_v[0:5];
        logic             v_gpr_r[0:5];
        logic             v_gprs_v[0:5];
        logic             v_gprs_r[0:5];
        neo_rf_read_req_t v_gpr[0:5];
        neo_rf_read_rsp_t v_gprs[0:5];
        logic [1:0]       sr_rr_q[0:3];
        logic             scal_gpr[0:NEO_HARTS-1];
        logic             scal_taken[0:NEO_HARTS-1];
        int               sel_c[0:NEO_HARTS-1];              //cluster of the ack, -1 none
        neo_vector_subsystem u_vec (
            .clk_i,
            .rst_ni,
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o       (v_quiet),
            .init_done_o            (v_init),
            .chunk_valid_o          (vc_v),
            .chunk_bits_o           (vc_b),
            .chunk_ready_i          (vc_r),
            .chunk_response_valid_i (vcr_v),
            .chunk_response_bits_i  (vcr_b),
            .chunk_response_ready_o (vcr_r),
            .ctrl_flush_i           (flush),
            .ctrl_flush_valid_i     (fv),
            .ctrl_flush_ack_o       (v_flush_ack),
            .descriptor_valid_i     (vector_descriptor_valid_i),
            .descriptor_bits_i      (vector_descriptor_bits_i),
            .descriptor_ready_o     (vector_descriptor_ready_o),
            .publish_valid_i,
            .publish_bits_i,
            .head_valid_i,
            .head_bits_i,
            .head_ready_o           (v_head_ready),
            .head_done_valid_o      (v_hd_v),
            .head_done_bits_o       (v_hd),
            .head_done_ready_i      (v_hd_r),
            .complete_valid_o       (v_comp_v),
            .complete_bits_o        (v_comp),
            .complete_ready_i       (v_comp_r),
            .gpr_read_valid_o       (v_gpr_v),
            .gpr_read_bits_o        (v_gpr),
            .gpr_read_ready_i       (v_gpr_r),
            .gpr_response_valid_i   (v_gprs_v),
            .gpr_response_bits_i    (v_gprs),
            .gpr_response_ready_o   (v_gprs_r),
            .fpr_read_valid_o       (vf_rd_v),
            .fpr_read_bits_o        (vf_rd),
            .fpr_read_ready_i       (vf_rd_r),
            .fpr_response_valid_i   (vf_rs_v),
            .fpr_response_bits_i    (vf_rs),
            .fpr_response_ready_o   (vf_rs_r),
            .scalar_valid_o         (v_scal_v),
            .scalar_bits_o          (v_scal),
            .scalar_ready_i         (v_scal_r),
            .scalar_ack_valid_i     (v_ack_v),
            .scalar_ack_bits_i      (v_ack),
            .scalar_ack_ready_o     (v_ack_r),
            .memory_valid_o         (v_mem_v),
            .memory_bits_o          (v_mem),
            .memory_ready_i         (v_mem_r),
            .memory_result_valid_i  (v_mres_v),
            .memory_result_bits_i   (v_mres),
            .memory_result_ready_o  (v_mres_r)
        );
        neo_vector_gpr_port u_gport (
            .clk_i,
            .rst_ni,
            .s_valid_i     (v_gpr_v),
            .s_bits_i      (v_gpr),
            .s_ready_o     (v_gpr_r),
            .s_rsp_valid_o (v_gprs_v),
            .s_rsp_bits_o  (v_gprs),
            .s_rsp_ready_i (v_gprs_r),
            .n_valid_o     (vg_req_v),
            .n_bits_o      (vg_req),
            .n_ready_i     (vg_req_r),
            .n_rsp_valid_i (vg_rsp_v),
            .n_rsp_bits_i  (vg_rsp),
            .n_rsp_ready_o (vg_rsp_r)
        );
        // scalar result : GPR -> external lane 1 of the cluster that owns the register, FPR -> FP cluster
        for (genvar h = 0; h < NEO_HARTS; h++) begin : g_scalar_dst
            assign scal_gpr[h] = v_scal[h].dst.valid && v_scal[h].dst.file == NEO_REGFILE_GPR;
            assign vf_wr_v[h]  = v_scal_v[h] && !scal_gpr[h];
            assign vf_wr[h]    = v_scal[h];
        end

        //each cluster picks one hart, round robin
        for (genvar c = 0; c < 4; c++) begin : g_scalar
            int chosen;
            always_comb begin
                int h;
                h      = 0;
                chosen = -1;
                for (int off = 0; off < NEO_HARTS; off++) begin
                    h = (int'(sr_rr_q[c]) + off) % NEO_HARTS;
                    if(chosen < 0 && v_scal_v[h[1:0]] && scal_gpr[h[1:0]] && int'(v_scal[h[1:0]].dst.index[8:7]) == c) chosen = h;
                end
            end
            assign external_valid[c][1] = chosen >= 0;
            assign external_bits[c][1]  = (chosen >= 0)? v_scal[chosen[1:0]] : '0;
            always_ff @(posedge clk_i or negedge rst_ni) begin
                if(!rst_ni) sr_rr_q[c] <= 0;
                else if(chosen >= 0 && external_ready[c][1]) sr_rr_q[c] <= neo_hart_next(2'(chosen));
            end
        end

        always_comb begin
            for (int h = 0; h < NEO_HARTS; h++) begin
                scal_taken[h] = 0;
                for (int c = 0; c < 4; c++)
                    if(int'(v_scal[h].dst.index[8:7]) == c && external_valid[c][1] && external_ready[c][1] &&
                       external_bits[c][1].id == v_scal[h].id)
                        scal_taken[h] = 1;
                v_scal_r[h] = v_scal_v[h] && (scal_gpr[h] ? scal_taken[h] : vf_wr_r[h]);
            end
        end

        // write ack : from the cluster (GPR) first, then the FP cluster
        always_comb begin
            for (int h = 0; h < NEO_HARTS; h++) begin
                sel_c[h] = -1;
                for (int c = 0; c < 4; c++)
                    if(sel_c[h] < 0 && ext_part_v[c] && int'(ext_part[c].id.arch.hart) == h) sel_c[h] = c;
            end
        end

        always_comb begin
            for (int h = 0; h < NEO_HARTS; h++) begin
                v_ack_v[h] = sel_c[h] >= 0 || vf_ak_v[h];
                v_ack[h]   = (sel_c[h] >= 0)? ext_part[sel_c[h][1:0]] : vf_ak[h];
                vf_ak_r[h] = sel_c[h] < 0 && v_ack_r[h];
            end
        end

        always_comb begin
            for (int c = 0; c < 4; c++) begin
                ext_part_r[c] = 0;
                for (int h = 0; h < NEO_HARTS; h++) if(sel_c[h] == c && v_ack_r[h]) ext_part_r[c] = 1;
            end
        end
    end
    else begin : g_no_vector
        for (genvar p = 0; p < 4; p++) begin : g_tie_desc
            assign vector_descriptor_ready_o[p] = 0;
        end
        for (genvar h = 0; h < NEO_HARTS; h++) begin : g_tie_hart
            assign vc_v[h]         = 0;
            assign vc_b[h]         = '0;
            assign vcr_r[h]        = 1;
            assign v_comp_v[h]     = 0;
            assign v_comp[h]       = '0;
            assign v_head_ready[h] = 0;
            assign v_hd_v[h]       = 0;
            assign v_hd[h]         = '0;
            assign v_scal_r[h]     = 1;
            assign v_ack_v[h]      = 0;
            assign v_ack[h]        = '0;
            assign v_mem_v[h]      = 0;
            assign v_mem[h]        = '0;
            assign v_mres_r[h]     = 1;
            assign vf_wr_v[h]      = 0;
            assign vf_wr[h]        = '0;
            assign vf_ak_r[h]      = 1;
        end
        for (genvar c = 0; c < 4; c++) begin : g_tie_cluster
            assign external_valid[c][1] = 0;
            assign external_bits[c][1]  = '0;
            assign ext_part_r[c]        = 1;
        end
        for (genvar r = 0; r < 6; r++) begin : g_tie_fpr
            assign vf_rd_v[r] = 0;
            assign vf_rd[r]   = '0;
            assign vf_rs_r[r] = 1;
        end
        for (genvar p = 0; p < 6; p++) begin : g_tie_gpr
            assign vg_req_v[p] = 0;
            assign vg_req[p]   = '0;
            assign vg_rsp_r[p] = 1;
        end
        assign v_init      = 1;
        assign v_quiet     = ctrl_quiesce_req_i;
        assign v_flush_ack = fv;
    end

endmodule
