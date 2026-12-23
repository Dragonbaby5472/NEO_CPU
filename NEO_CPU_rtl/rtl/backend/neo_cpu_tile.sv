// =====================================================================
// File        : neo_cpu_tile.sv
// Author      : Neo Tsai
// Description : One SMT2 core with private L1 / L2, 2 ACE memory ports and one
//               AXI device port. Mostly wiring, the logic here is only:
//               * WFI sleep per hart
//               * quiesce order : frontend -> rename -> backend
//               * retire hold (oldest redirect on the way)
//               * event lanes for PMU, lane mapping to MMU and L2
// Interface   : configuration_i (boot PC, hart ID) must be stable before reset release
// Note        : FP = 1 turns on scalar FP and vector together
//               fatal error 也會讓全部 hart quiesce
// =====================================================================
module neo_cpu_tile #(
    parameter bit FP                    = 0,
    parameter bit PREDICT               = 1,
    parameter logic [63:0] RESET_PC     = 64'h80000000,
    parameter logic [55:0] PMA_LO[0:3]  = neo_mmu_pkg::DEFAULT_PMA_LO,
    parameter logic [55:0] PMA_HI[0:3]  = neo_mmu_pkg::DEFAULT_PMA_HI,
    parameter logic [7:0] PMA_ATTR[0:3] = neo_mmu_pkg::DEFAULT_PMA_ATTR,
    parameter logic [3:0] PMA_PERM[0:3] = neo_mmu_pkg::DEFAULT_PMA_PERM
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== ACE Memory Ports, One Per L2 Slice ==========
    output logic                                         mem_aw_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_aw_t          mem_aw_bits_o[0:1],
    input  logic                                         mem_aw_ready_i[0:1],
    output logic                                         mem_w_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_w_t           mem_w_bits_o[0:1],
    input  logic                                         mem_w_ready_i[0:1],
    input  logic                                         mem_b_valid_i[0:1],
    input  neo_contract_types_pkg::neo_ace_b_t           mem_b_bits_i[0:1],
    output logic                                         mem_b_ready_o[0:1],
    output logic                                         mem_ar_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_ar_t          mem_ar_bits_o[0:1],
    input  logic                                         mem_ar_ready_i[0:1],
    input  logic                                         mem_r_valid_i[0:1],
    input  neo_contract_types_pkg::neo_ace_r_t           mem_r_bits_i[0:1],
    output logic                                         mem_r_ready_o[0:1],
    input  logic                                         mem_ac_valid_i[0:1],
    input  neo_contract_types_pkg::neo_ace_ac_t          mem_ac_bits_i[0:1],
    output logic                                         mem_ac_ready_o[0:1],
    output logic                                         mem_cr_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_cr_t          mem_cr_bits_o[0:1],
    input  logic                                         mem_cr_ready_i[0:1],
    output logic                                         mem_cd_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_cd_t          mem_cd_bits_o[0:1],
    input  logic                                         mem_cd_ready_i[0:1],
    output logic                                         mem_rack_o[0:1],
    output logic                                         mem_wack_o[0:1],

    // ========== AXI Device Port ==========
    output logic                                         io_aw_valid_o,
    output neo_contract_types_pkg::neo_axi_io_aw_t       io_aw_bits_o,
    input  logic                                         io_aw_ready_i,
    output logic                                         io_w_valid_o,
    output neo_contract_types_pkg::neo_axi_io_w_t        io_w_bits_o,
    input  logic                                         io_w_ready_i,
    input  logic                                         io_b_valid_i,
    input  neo_contract_types_pkg::neo_axi_io_b_t        io_b_bits_i,
    output logic                                         io_b_ready_o,
    output logic                                         io_ar_valid_o,
    output neo_contract_types_pkg::neo_axi_io_ar_t       io_ar_bits_o,
    input  logic                                         io_ar_ready_i,
    input  logic                                         io_r_valid_i,
    input  neo_contract_types_pkg::neo_axi_io_r_t        io_r_bits_i,
    output logic                                         io_r_ready_o,

    // ========== Config / IRQ / Time ==========
    input  neo_contract_types_pkg::neo_control_t         configuration_i,                              // boot pc, hart id, run_mask
    input  neo_contract_types_pkg::neo_irq_t             irq_i[0:neo_contract_types_pkg::NEO_HARTS-1], // per hart
    input  logic [63:0]                                  time_value_i,

    // ========== Debug ==========
    input  logic                                         debug_command_valid_i,
    input  neo_contract_types_pkg::neo_debug_cmd_t       debug_command_bits_i,
    output logic                                         debug_command_ready_o,
    output logic                                         debug_response_valid_o,
    output neo_contract_types_pkg::neo_debug_rsp_t       debug_response_bits_o,
    input  logic                                         debug_response_ready_i,

    // ========== Quiesce / Error ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] quiesce_req_i,                                // per hart
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] quiescent_o,                                  // from u_system
    output neo_contract_types_pkg::neo_machine_error_t   fatal_error_o,
    output logic [15:0]                                  fatal_count_o
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // ========== Control ==========
    logic [NEO_HARTS-1:0]        run_mask;
    logic [NEO_HARTS-1:0]        wfi_sleep_q;                     //1 = sleep after WFI, no fetch
    logic [NEO_HARTS-1:0]        wfi_retire;
    logic [NEO_HARTS-1:0]        wfi_wake;
    logic [NEO_HARTS-1:0]        fetch_run;                       //hart can fetch and rename
    neo_flush_t                  flush[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]        fv;
    logic [63:0]                 recovery_ack[0:NEO_HARTS-1];
    neo_flush_t                  no_flush[0:NEO_HARTS-1];         //zero, only .hart is set
    logic [NEO_HARTS-1:0]        prefetch_clear;
    logic                        me_v[0:10];                      //0~6 exec, 7~10 cache
    neo_machine_error_t          me_b[0:10];

    // ========== Init / Quiesce / Flush Ack ==========
    // fe frontend, rn rename, rt retire, hr head router, ex exec, sy system,
    // mm MMU, ca cache, io device, rt2 redirect router, rc recovery
    logic [NEO_HARTS-1:0]        sub_qreq;                        //step 1 : frontend, MMU, cache, IO
    logic [NEO_HARTS-1:0]        rn_qreq;                         //step 2 : rename, after frontend is empty
    logic [NEO_HARTS-1:0]        dn_qreq;                         //step 3 : backend, after rename is empty
    logic                        fe_init;
    logic                        rn_init;
    logic                        rt_init;
    logic                        hr_init;
    logic                        ex_init;
    logic                        sy_init;
    logic                        mm_init;
    logic                        ca_init;
    logic                        io_init;
    logic                        rt2_init;
    logic                        rc_init;
    logic                        tile_init;                       //only for TB
    logic [NEO_HARTS-1:0]        fe_quiet;
    logic [NEO_HARTS-1:0]        rn_quiet;
    logic [NEO_HARTS-1:0]        rt_quiet;
    logic [NEO_HARTS-1:0]        hr_quiet;
    logic [NEO_HARTS-1:0]        ex_quiet;
    logic [NEO_HARTS-1:0]        sy_quiet;                        //not used
    logic [NEO_HARTS-1:0]        mm_quiet;
    logic [NEO_HARTS-1:0]        ca_quiet;
    logic [NEO_HARTS-1:0]        io_quiet;
    logic [NEO_HARTS-1:0]        rt2_quiet;                       //not used
    logic [NEO_HARTS-1:0]        rc_quiet;
    logic [NEO_HARTS-1:0]        subsys_quiet;
    logic [NEO_HARTS-1:0]        fe_ack;
    logic [NEO_HARTS-1:0]        rn_ack;
    logic [NEO_HARTS-1:0]        rt_ack;
    logic [NEO_HARTS-1:0]        ex_ack;
    logic [NEO_HARTS-1:0]        sy_ack;
    logic [NEO_HARTS-1:0]        mm_ack;                          //not used
    logic [NEO_HARTS-1:0]        ca_ack;                          //not used

    // ========== Frontend ==========
    // decode group
    logic                        dec_v[0:1];
    logic                        dec_r[0:1];
    neo_decode_group_t           dec_b[0:1];
    logic                        dec_old[0:1];
    // branch update from exec
    logic                        bu_v[0:3];
    logic                        bu_r[0:3];
    neo_branch_update_t          bu_b[0:3];
    // ITLB : fast lookup, and the slow request / response
    logic                        fe_fast_v[0:1];
    neo_tlb_req_t                fe_fast_b[0:1];
    neo_tlb_fast_t               fe_fast_result[0:1];
    logic                        fetr_v[0:1];
    logic                        fetr_r[0:1];
    neo_tlb_req_t                fetr_b[0:1];
    logic                        fetd_v[0:1];
    logic                        fetd_r[0:1];
    neo_tlb_rsp_t                fetd_b[0:1];
    // L1I line request / response
    logic                        fl_v;
    logic                        fl_r;
    neo_line_req_t               fl_b;
    logic                        flr_v;
    logic                        flr_r;
    neo_line_rsp_t               flr_b;
    // L1I probe / response
    logic                        fp_v;
    logic                        fp_r;
    neo_probe_req_t              fp_b;
    logic                        fpr_v;
    logic                        fpr_r;
    neo_probe_rsp_t              fpr_b;
    // FENCE.I
    logic                        fm_v;
    logic                        fm_r;
    neo_head_req_t               fm_b;
    logic                        fmd_v;
    logic                        fmd_r;
    neo_head_rsp_t               fmd_b;

    // ========== Rename / Issue ==========
    logic [NEO_HARTS-1:0]        rename_open;
    logic [15:0]                 rename_transaction[0:NEO_HARTS-1];
    logic                        pub_v[0:1];
    neo_rename_publish_t         pub_b[0:1];
    // integer issue 16 ports, credit back
    logic                        iss_v[0:15];
    neo_uop_t                    iss_b[0:15];
    logic [4:0]                  iss_free[0:7];
    logic [4:0]                  iss_ready[0:7];
    logic [6:0]                  ld_press[0:3];
    logic [511:0]                gpr_ready;
    // FP issue
    logic                        fiss_v[0:3];
    neo_uop_t                    fiss_b[0:3];
    logic [5:0]                  fiss_free;
    logic [17:0]                 fiss_cfree;
    // vector descriptor
    logic                        vd_v[0:3];
    logic                        vd_r[0:3];
    neo_vec_descriptor_t         vd_b[0:3];
    // LSU -> rename : store / load release, store set training
    logic [5:0]                  store_senior[0:NEO_HARTS-1];
    logic [5:0]                  load_stale[0:NEO_HARTS-1];
    logic                        mdp_train_v;
    logic [2:0]                  mdp_train_kind;
    logic [63:0]                 mdp_train_lpc;
    logic [63:0]                 mdp_train_spc;

    // ========== Retire ==========
    neo_rob_slot_t               rob_window[0:31];
    logic [31:0]                 next_seq[0:NEO_HARTS-1];
    logic                        ret_v[0:NEO_HARTS-1];
    neo_retire_t                 ret_b[0:NEO_HARTS-1];
    logic                        cm_v[0:17];                      //16 17 : FP result with no integer dst
    logic                        cm_r[0:17];
    neo_completion_t             cm_b[0:17];
    // interrupt / trap / trap done
    logic [63:0]                 interrupt_live[0:NEO_HARTS-1];
    logic                        ir_v[0:NEO_HARTS-1];
    logic                        ir_r[0:NEO_HARTS-1];
    neo_interrupt_t              ir_b[0:NEO_HARTS-1];
    logic                        tp_v[0:NEO_HARTS-1];
    logic                        tp_r[0:NEO_HARTS-1];
    neo_trap_t                   tp_b[0:NEO_HARTS-1];
    logic                        td_v[0:NEO_HARTS-1];
    logic                        td_r[0:NEO_HARTS-1];
    neo_head_rsp_t               td_b[0:NEO_HARTS-1];

    // ========== Head Service ==========
    // from retire
    logic                        hq_v[0:NEO_HARTS-1];
    logic                        hq_r[0:NEO_HARTS-1];
    neo_head_req_t               hq_b[0:NEO_HARTS-1];
    logic                        hs_v[0:NEO_HARTS-1];
    logic                        hs_r[0:NEO_HARTS-1];
    neo_head_rsp_t               hs_b[0:NEO_HARTS-1];
    // to exec
    logic                        he_v[0:NEO_HARTS-1];
    logic                        he_r[0:NEO_HARTS-1];
    neo_head_req_t               he_b[0:NEO_HARTS-1];
    logic                        hed_v[0:NEO_HARTS-1];
    logic                        hed_r[0:NEO_HARTS-1];
    neo_head_rsp_t               hed_b[0:NEO_HARTS-1];
    // to system
    logic                        hy_v[0:NEO_HARTS-1];
    logic                        hy_r[0:NEO_HARTS-1];
    neo_head_req_t               hy_b[0:NEO_HARTS-1];
    logic                        hyd_v[0:NEO_HARTS-1];
    logic                        hyd_r[0:NEO_HARTS-1];
    neo_head_rsp_t               hyd_b[0:NEO_HARTS-1];

    // ========== CSR ==========
    logic                        co_v[0:NEO_HARTS-1];             //operation
    logic                        co_r[0:NEO_HARTS-1];
    neo_scalar_exec_t            co_b[0:NEO_HARTS-1];
    logic                        cr_v[0:NEO_HARTS-1];             //result
    logic                        cr_r[0:NEO_HARTS-1];
    neo_result_t                 cr_b[0:NEO_HARTS-1];
    logic                        cp_v[0:NEO_HARTS-1];             //prepared
    logic                        cp_r[0:NEO_HARTS-1];
    neo_completion_t             cp_b[0:NEO_HARTS-1];
    neo_context_t                ctx[0:NEO_HARTS-1];
    logic [63:0]                 pmp[0:NEO_HARTS*80-1];
    logic                        ev_v[0:31];                      //event to PMU
    neo_perf_event_t             ev_b[0:31];

    // ========== Data Memory ==========
    // DTLB slow request / response, lane p = store / AMO of hart p and slow load of unit p
    logic                        xt_v[0:3];
    logic                        xt_r[0:3];
    neo_tlb_req_t                xt_b[0:3];
    logic                        xd_v[0:3];
    logic                        xd_r[0:3];
    neo_tlb_rsp_t                xd_b[0:3];
    // DTLB probe of the 4 load units
    logic                        tlbp_v[0:3];
    logic [1:0]                  tlbp_h[0:3];
    logic [63:0]                 tlbp_va[0:3];
    logic [2:0]                  tlbp_sz[0:3];
    logic                        tlbp_hit[0:3];
    logic [55:0]                 tlbp_pa[0:3];
    logic [7:0]                  tlbp_pma[0:3];
    // L1D prefetch to the next page
    logic                        pft_tlb_v;
    logic                        pft_tlb_r;
    logic [1:0]                  pft_tlb_h;
    logic [63:0]                 pft_tlb_va;
    logic [15:0]                 pft_tlb_t;
    logic                        pft_tlb_rv;
    logic [1:0]                  pft_tlb_rh;
    logic [15:0]                 pft_tlb_rt;
    logic [49:0]                 pft_tlb_rl;
    // L1D line request / response
    logic                        xl_v[0:2];
    logic                        xl_r[0:2];
    neo_line_req_t               xl_b[0:2];
    logic                        xlr_v[0:2];
    logic                        xlr_r[0:2];
    neo_line_rsp_t               xlr_b[0:2];
    // L1D probe / response
    logic                        xp_v[0:1];
    logic                        xp_r[0:1];
    neo_probe_req_t              xp_b[0:1];
    logic                        xpr_v[0:1];
    logic                        xpr_r[0:1];
    neo_probe_rsp_t              xpr_b[0:1];
    // fence order
    logic                        xo_v[0:1];
    logic                        xo_r[0:1];
    neo_order_req_t              xo_b[0:1];
    logic                        xod_v[0:1];
    logic                        xod_r[0:1];
    neo_order_rsp_t              xod_b[0:1];
    // device
    logic                        dq_v[0:NEO_HARTS-1];
    logic                        dq_r[0:NEO_HARTS-1];
    neo_device_req_t             dq_b[0:NEO_HARTS-1];
    logic                        ds_v[0:NEO_HARTS-1];
    logic                        ds_r[0:NEO_HARTS-1];
    neo_data_rsp_t               ds_b[0:NEO_HARTS-1];

    // ========== MMU ==========
    // 0 1 fetch, 2~5 data
    logic                        m_rv[0:5];
    logic                        m_rr[0:5];
    neo_tlb_req_t                m_rb[0:5];
    logic                        m_sv[0:5];
    logic                        m_sr[0:5];
    neo_tlb_rsp_t                m_sb[0:5];
    // page walker : line request, and A / D bit update by AMO
    logic                        m_lv[0:1];
    logic                        m_lr[0:1];
    neo_line_req_t               m_lb[0:1];
    logic                        m_lrv[0:1];
    logic                        m_lrr[0:1];
    neo_line_rsp_t               m_lrb[0:1];
    logic                        pa_v;
    logic                        pa_r;
    neo_mem_op_t                 pa_b;
    logic                        par_v;
    logic                        par_r;
    neo_result_t                 par_b;
    // SFENCE
    logic                        inv_v;
    logic                        inv_r;
    neo_translation_invalidate_t inv_b;
    logic                        invd_v;
    logic                        invd_r;
    neo_order_rsp_t              invd_b;

    // ========== Cache Hierarchy ==========
    // client 0 fetch, 1~3 exec, 4 5 walker
    logic                        h_cv[0:5];
    logic                        h_cr[0:5];
    neo_line_req_t               h_cb[0:5];
    logic                        h_rv[0:5];
    logic                        h_rr[0:5];
    neo_line_rsp_t               h_rb[0:5];
    // probe 0 fetch, 1 2 exec
    logic                        h_pv[0:2];
    logic                        h_pr[0:2];
    neo_probe_req_t              h_pb[0:2];
    logic                        h_prv[0:2];
    logic                        h_prr[0:2];
    neo_probe_rsp_t              h_prb[0:2];

    // ========== Redirect ==========
    // exec (memory order), retire, system
    logic                        ex_rv[0:NEO_HARTS-1];
    logic                        ex_rr[0:NEO_HARTS-1];
    neo_redirect_t               ex_rb[0:NEO_HARTS-1];
    logic                        rr_v[0:NEO_HARTS-1];
    logic                        rr_r[0:NEO_HARTS-1];
    neo_redirect_t               rr_b[0:NEO_HARTS-1];
    logic                        sy_rv;
    logic                        sy_rr;
    neo_redirect_t               sy_rb;
    // router in : exec, retire, system. out : 2 per hart
    logic                        rq_v[0:2*NEO_HARTS];
    logic                        rq_r[0:2*NEO_HARTS];
    neo_redirect_t               rq_b[0:2*NEO_HARTS];
    logic                        rs_v[0:2*NEO_HARTS-1];
    logic                        rs_r[0:2*NEO_HARTS-1];
    neo_redirect_t               rs_b[0:2*NEO_HARTS-1];
    // branch goes to recovery directly
    logic                        br_rv[0:7];
    neo_redirect_t               br_rb[0:7];
    logic [NEO_HARTS-1:0]        recovery_notice_valid;
    neo_flush_t                  recovery_notice[0:NEO_HARTS-1];
    // hold retire : recovery, LSU, result
    logic [NEO_HARTS-1:0]        rc_hold_v;
    neo_redirect_t               rc_hold[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]        mh_v;
    neo_redirect_t               mh[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]        rt_hold_v;
    neo_redirect_t               rt_hold[0:NEO_HARTS-1];

    // ========== TB Hooks ==========
    logic                        obs_retire_valid[0:NEO_HARTS-1];
    neo_retire_t                 obs_retire_bits[0:NEO_HARTS-1];

    // ========== WFI Sleep ==========
    //only a retired WFI sleeps. Any enabled interrupt wakes it, also quiesce (need to drain)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) wfi_sleep_q <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(sub_qreq[h] || wfi_wake[h]) wfi_sleep_q[h] <= 0;
                else if(wfi_retire[h])         wfi_sleep_q[h] <= 1;
            end
    end

    assign fetch_run = run_mask & ~wfi_sleep_q;

    // ========== Quiesce / Init ==========
    //quiesce, fatal error, or hart is turned off
    assign sub_qreq = quiesce_req_i | {NEO_HARTS{fatal_error_o.valid}} |
                      (configuration_i.run_mask[NEO_HARTS-1:0] & ~run_mask);
    assign rn_qreq  = sub_qreq & fe_quiet;
    assign dn_qreq  = rn_qreq & rn_quiet;

    assign subsys_quiet = fe_quiet & rn_quiet & rt_quiet & ex_quiet & mm_quiet & ca_quiet & io_quiet &
                          rc_quiet & hr_quiet;
    assign tile_init    = fe_init & rn_init & rt_init & ex_init & sy_init & mm_init & ca_init & io_init &
                          rc_init & hr_init & rt2_init;

    // ========== Flush ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            no_flush[h]      = '0;
            no_flush[h].hart = 2'(h);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            recovery_ack[h] = {63'b0, fe_ack[h] & rn_ack[h] & rt_ack[h] & ex_ack[h] & sy_ack[h]};
    end

    //flush, FENCE.I, SFENCE
    always_comb begin
        prefetch_clear = fv;
        if(fm_v && fm_r && fm_b.operation == NEO_HEAD_OP_FENCE_I) prefetch_clear[fm_b.id.hart] = 1;
        if(inv_v && inv_r)                                        prefetch_clear[inv_b.hart]   = 1;
    end

    // ========== Error ==========
    neo_error_latch #(
        .LANES (11)
    ) u_errors (
        .clk_i,
        .rst_ni,
        .event_valid_i (me_v),
        .event_bits_i  (me_b),
        .fatal_error_o,
        .fatal_count_o
    );

    // ========== Frontend ==========
    neo_frontend #(
        .PREDICT            (PREDICT),
        .RESET_PC           (RESET_PC)
    ) u_frontend (
        .notice_valid_i         (recovery_notice_valid),
        .notice_i               (recovery_notice),
        .fast_lookup_valid_o    (fe_fast_v),
        .fast_lookup_bits_o     (fe_fast_b),
        .fast_result_i          (fe_fast_result),
        .decoded_old_o          (dec_old),
        .rename_open_i          (rename_open),
        .rename_transaction_i   (rename_transaction),
        .retire_valid_i         (ret_v),
        .retire_bits_i          (ret_b),
        .configuration_i,
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i     (sub_qreq),
        .ctrl_quiescent_o       (fe_quiet),
        .init_done_o            (fe_init),
        .ctrl_flush_i           (flush),
        .ctrl_flush_valid_i     (fv),
        .ctrl_flush_ack_o       (fe_ack),
        .decoded_valid_o        (dec_v),
        .decoded_bits_o         (dec_b),
        .decoded_ready_i        (dec_r),
        .branch_update_valid_i  (bu_v),
        .branch_update_bits_i   (bu_b),
        .branch_update_ready_o  (bu_r),
        .translation_valid_o    (fetr_v),
        .translation_bits_o     (fetr_b),
        .translation_ready_i    (fetr_r),
        .translated_valid_i     (fetd_v),
        .translated_bits_i      (fetd_b),
        .translated_ready_o     (fetd_r),
        .line_valid_o           (fl_v),
        .line_bits_o            (fl_b),
        .line_ready_i           (fl_r),
        .line_response_valid_i  (flr_v),
        .line_response_bits_i   (flr_b),
        .line_response_ready_o  (flr_r),
        .probe_valid_i          (fp_v),
        .probe_bits_i           (fp_b),
        .probe_ready_o          (fp_r),
        .probe_response_valid_o (fpr_v),
        .probe_response_bits_o  (fpr_b),
        .probe_response_ready_i (fpr_r),
        .maintenance_valid_i    (fm_v),
        .maintenance_bits_i     (fm_b),
        .maintenance_ready_o    (fm_r),
        .maintained_valid_o     (fmd_v),
        .maintained_bits_o      (fmd_b),
        .maintained_ready_i     (fmd_r),
        .context_i              (ctx),
        .run_mask_i             (fetch_run)
    );

    // ========== Rename and Dispatch ==========
    neo_rename_dispatch u_rename (
        .mdp_train_valid_i         (mdp_train_v),
        .mdp_train_kind_i          (mdp_train_kind),
        .mdp_train_load_pc_i       (mdp_train_lpc),
        .mdp_train_store_pc_i      (mdp_train_spc),
        .hart_active_i             (fetch_run),
        .gpr_ready_i               (gpr_ready),
        .notice_valid_i            (recovery_notice_valid),
        .notice_i                  (recovery_notice),
        .decoded_old_i             (dec_old),
        .admission_open_o          (rename_open),
        .admission_transaction_o   (rename_transaction),
        .store_senior_i            (store_senior),
        .load_stale_i              (load_stale),
        .clk_i,
        .rst_ni,
        .init_done_o               (rn_init),
        .ctrl_flush_i              (flush),
        .ctrl_flush_valid_i        (fv),
        .ctrl_flush_ack_o          (rn_ack),
        .ctrl_quiesce_req_i        (rn_qreq),
        .ctrl_quiescent_o          (rn_quiet),
        .decoded_valid_i           (dec_v),
        .decoded_ready_o           (dec_r),
        .decoded_bits_i            (dec_b),
        .rob_window_i              (rob_window),
        .next_seq_o                (next_seq),
        .publish_valid_o           (pub_v),
        .publish_bits_o            (pub_b),
        .retire_valid_i            (ret_v),
        .retire_bits_i             (ret_b),
        .issue_valid_o             (iss_v),
        .issue_bits_o              (iss_b),
        .issue_free_i              (iss_free),
        .fp_issue_valid_o          (fiss_v),
        .fp_issue_bits_o           (fiss_b),
        .fp_issue_free_i           (fiss_free),
        .fp_class_free_i           (fiss_cfree),
        .issue_ready_i             (iss_ready),
        .load_press_i              (ld_press),
        .vector_descriptor_valid_o (vd_v),
        .vector_descriptor_ready_i (vd_r),
        .vector_descriptor_bits_o  (vd_b),
        .context_i                 (ctx)
    );

    // ========== Retirement ==========
    neo_retirement #(
        .NCP (18)
    ) u_retire (
        .clk_i,
        .rst_ni,
        .init_done_o         (rt_init),
        .ctrl_flush_i        (flush),
        .ctrl_flush_valid_i  (fv),
        .ctrl_flush_ack_o    (rt_ack),
        .ctrl_quiesce_req_i  (dn_qreq),
        .ctrl_quiescent_o    (rt_quiet),
        .configuration_i,
        .window_o            (rob_window),
        .publish_valid_i     (pub_v),
        .publish_bits_i      (pub_b),
        .complete_valid_i    (cm_v),
        .complete_ready_o    (cm_r),
        .complete_bits_i     (cm_b),
        .wfi_retire_o        (wfi_retire),
        .retire_valid_o      (ret_v),
        .retire_bits_o       (ret_b),
        .head_valid_o        (hq_v),
        .head_ready_i        (hq_r),
        .head_bits_o         (hq_b),
        .head_done_valid_i   (hs_v),
        .head_done_ready_o   (hs_r),
        .head_done_bits_i    (hs_b),
        .interrupt_pending_i (interrupt_live),
        .interrupt_valid_i   (ir_v),
        .interrupt_ready_o   (ir_r),
        .interrupt_bits_i    (ir_b),
        .trap_valid_o        (tp_v),
        .trap_ready_i        (tp_r),
        .trap_bits_o         (tp_b),
        .trap_done_valid_i   (td_v),
        .trap_done_ready_o   (td_r),
        .trap_done_bits_i    (td_b),
        .redirect_valid_o    (rr_v),
        .redirect_ready_i    (rr_r),
        .redirect_bits_o     (rr_b),
        .hold_valid_i        (rt_hold_v),
        .hold_i              (rt_hold)
    );

    // ========== Head Services ==========
    neo_head_router u_heads (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i    (dn_qreq),
        .ctrl_quiescent_o      (hr_quiet),
        .init_done_o           (hr_init),
        .request_valid_i       (hq_v),
        .request_bits_i        (hq_b),
        .request_ready_o       (hq_r),
        .response_valid_o      (hs_v),
        .response_bits_o       (hs_b),
        .response_ready_i      (hs_r),
        .execute_valid_o       (he_v),
        .execute_bits_o        (he_b),
        .execute_ready_i       (he_r),
        .executed_valid_i      (hed_v),
        .executed_bits_i       (hed_b),
        .executed_ready_o      (hed_r),
        .system_valid_o        (hy_v),
        .system_bits_o         (hy_b),
        .system_ready_i        (hy_r),
        .system_done_valid_i   (hyd_v),
        .system_done_bits_i    (hyd_b),
        .system_done_ready_o   (hyd_r),
        .frontend_valid_o      (fm_v),
        .frontend_bits_o       (fm_b),
        .frontend_ready_i      (fm_r),
        .frontend_done_valid_i (fmd_v),
        .frontend_done_bits_i  (fmd_b),
        .frontend_done_ready_o (fmd_r)
    );

    // ========== Execution ==========
    neo_execution_complex #(
        .ENABLE_FP (FP)
    ) u_exec (
        .mem_hold_valid_o          (mh_v),
        .mem_hold_o                (mh),
        .mdp_train_valid_o         (mdp_train_v),
        .mdp_train_kind_o          (mdp_train_kind),
        .mdp_train_load_pc_o       (mdp_train_lpc),
        .mdp_train_store_pc_o      (mdp_train_spc),
        .store_senior_o            (store_senior),
        .load_stale_o              (load_stale),
        .clk_i,
        .rst_ni,
        .cross_enable_i            (1'b1),
        .ctrl_quiesce_req_i        (dn_qreq),
        .ctrl_quiescent_o          (ex_quiet),
        .init_done_o               (ex_init),
        .machine_error_valid_o     (me_v[0:6]),
        .machine_error_bits_o      (me_b[0:6]),
        .ctrl_flush_i              (flush),
        .ctrl_flush_valid_i        (fv),
        .ctrl_flush_ack_o          (ex_ack),
        .issue_valid_i             (iss_v),
        .issue_bits_i              (iss_b),
        .issue_free_o              (iss_free),
        .gpr_ready_o               (gpr_ready),
        .fp_issue_valid_i          (fiss_v),
        .fp_issue_bits_i           (fiss_b),
        .fp_issue_free_o           (fiss_free),
        .fp_class_free_o           (fiss_cfree),
        .issue_ready_o             (iss_ready),
        .load_press_o              (ld_press),
        .vector_descriptor_valid_i (vd_v),
        .vector_descriptor_bits_i  (vd_b),
        .vector_descriptor_ready_o (vd_r),
        .publish_valid_i           (pub_v),
        .publish_bits_i            (pub_b),
        .retire_valid_i            (ret_v),
        .retire_bits_i             (ret_b),
        .complete_valid_o          (cm_v),
        .complete_bits_o           (cm_b),
        .complete_ready_i          (cm_r),
        .branch_update_valid_o     (bu_v),
        .branch_update_bits_o      (bu_b),
        .branch_update_ready_i     (bu_r),
        .redirect_valid_o          (ex_rv),
        .redirect_bits_o           (ex_rb),
        .redirect_ready_i          (ex_rr),
        .branch_redirect_valid_o   (br_rv),
        .branch_redirect_bits_o    (br_rb),
        .head_valid_i              (he_v),
        .head_bits_i               (he_b),
        .head_ready_o              (he_r),
        .head_done_valid_o         (hed_v),
        .head_done_bits_o          (hed_b),
        .head_done_ready_i         (hed_r),
        .csr_operation_valid_o     (co_v),
        .csr_operation_bits_o      (co_b),
        .csr_operation_ready_i     (co_r),
        .csr_result_valid_i        (cr_v),
        .csr_result_bits_i         (cr_b),
        .csr_result_ready_o        (cr_r),
        .csr_prepared_valid_i      (cp_v),
        .csr_prepared_bits_i       (cp_b),
        .csr_prepared_ready_o      (cp_r),
        .tlb_probe_valid_o         (tlbp_v),
        .tlb_probe_hart_o          (tlbp_h),
        .tlb_probe_va_o            (tlbp_va),
        .tlb_probe_size_o          (tlbp_sz),
        .tlb_probe_hit_i           (tlbp_hit),
        .tlb_probe_pa_i            (tlbp_pa),
        .tlb_probe_pma_i           (tlbp_pma),
        .pf_tlb_valid_o            (pft_tlb_v),
        .pf_tlb_hart_o             (pft_tlb_h),
        .pf_tlb_va_o               (pft_tlb_va),
        .pf_tlb_tag_o              (pft_tlb_t),
        .pf_tlb_ready_i            (pft_tlb_r),
        .pf_tlb_rsp_valid_i        (pft_tlb_rv),
        .pf_tlb_rsp_line_i         (pft_tlb_rl),
        .pf_tlb_rsp_hart_i         (pft_tlb_rh),
        .pf_tlb_rsp_tag_i          (pft_tlb_rt),
        .translation_valid_o       (xt_v),
        .translation_bits_o        (xt_b),
        .translation_ready_i       (xt_r),
        .translated_valid_i        (xd_v),
        .translated_bits_i         (xd_b),
        .translated_ready_o        (xd_r),
        .line_valid_o              (xl_v),
        .line_bits_o               (xl_b),
        .line_ready_i              (xl_r),
        .line_response_valid_i     (xlr_v),
        .line_response_bits_i      (xlr_b),
        .line_response_ready_o     (xlr_r),
        .probe_valid_i             (xp_v),
        .probe_bits_i              (xp_b),
        .probe_ready_o             (xp_r),
        .probe_response_valid_o    (xpr_v),
        .probe_response_bits_o     (xpr_b),
        .probe_response_ready_i    (xpr_r),
        .order_valid_o             (xo_v),
        .order_bits_o              (xo_b),
        .order_ready_i             (xo_r),
        .ordered_valid_i           (xod_v),
        .ordered_bits_i            (xod_b),
        .ordered_ready_o           (xod_r),
        .device_valid_o            (dq_v),
        .device_bits_o             (dq_b),
        .device_ready_i            (dq_r),
        .device_response_valid_i   (ds_v),
        .device_response_bits_i    (ds_b),
        .device_response_ready_o   (ds_r),
        .ptw_atomic_valid_i        (pa_v),
        .ptw_atomic_bits_i         (pa_b),
        .ptw_atomic_ready_o        (pa_r),
        .ptw_atomic_result_valid_o (par_v),
        .ptw_atomic_result_bits_o  (par_b),
        .ptw_atomic_result_ready_i (par_r),
        .context_i                 (ctx)
    );

    // ========== PMU Events ==========
    // lane = h*7 + k, event ID = 4 + k. Lane 28~31 are used by neo_system
    // k 0: load 1: sta 2: amo 3: branch 4: mispredict 5: dtlb req 6: decoded
    always_comb begin
        int counts[0:6];
        for (int k = 0; k < 7; k++) counts[k] = 0;
        for (int e = 0; e < 32; e++) begin
            ev_v[e] = 0;
            ev_b[e] = '0;
        end
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int k = 0; k < 7; k++) counts[k] = 0;
            for (int p = 0; p < 16; p++) begin
                if(iss_v[p] && iss_b[p].id.arch.hart == 2'(h) && iss_b[p].fu == NEO_FU_LOAD) counts[0]++;
                if(iss_v[p] && iss_b[p].id.arch.hart == 2'(h) && iss_b[p].fu == NEO_FU_STA)  counts[1]++;
                if(iss_v[p] && iss_b[p].id.arch.hart == 2'(h) && iss_b[p].fu == NEO_FU_AMO)  counts[2]++;
            end
            for (int p = 0; p < 4; p++) begin
                if(bu_v[p] && bu_r[p] && bu_b[p].id.hart == 2'(h))                       counts[3]++;
                if(bu_v[p] && bu_r[p] && bu_b[p].id.hart == 2'(h) && bu_b[p].mispredict) counts[4]++;
                if(xt_v[p] && xt_r[p] && xt_b[p].hart == 2'(h))                          counts[5]++;
            end
            // 這個加的是 decode 數量不是 1
            for (int p = 0; p < 2; p++)
                if(dec_v[p] && dec_r[p] && dec_b[p].hart == 2'(h)) counts[6] += int'(dec_b[p].count);
            for (int k = 0; k < 7; k++) begin
                ev_v[h*7+k]           = counts[k] != 0;
                ev_b[h*7+k].hart      = 2'(h);
                ev_b[h*7+k].event_id  = 12'(4 + k);
                ev_b[h*7+k].increment = 8'(counts[k]);
            end
        end
    end

    // ========== System Registers, Interrupts and PMU ==========
    neo_system #(
        .ENABLE_FP (FP)
    ) u_system (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i    ('0),             //use quiesce_req_i below
        .ctrl_quiescent_o      (sy_quiet),
        .init_done_o           (sy_init),
        .ctrl_flush_i          (flush),
        .ctrl_flush_valid_i    (fv),
        .ctrl_flush_ack_o      (sy_ack),
        .head_valid_i          (hy_v),
        .head_bits_i           (hy_b),
        .head_ready_o          (hy_r),
        .head_done_valid_o     (hyd_v),
        .head_done_bits_o      (hyd_b),
        .head_done_ready_i     (hyd_r),
        .csr_operation_valid_i (co_v),
        .csr_operation_bits_i  (co_b),
        .csr_operation_ready_o (co_r),
        .csr_result_valid_o    (cr_v),
        .csr_result_bits_o     (cr_b),
        .csr_result_ready_i    (cr_r),
        .csr_prepared_valid_o  (cp_v),
        .csr_prepared_bits_o   (cp_b),
        .csr_prepared_ready_i  (cp_r),
        .trap_valid_i          (tp_v),
        .trap_bits_i           (tp_b),
        .trap_ready_o          (tp_r),
        .interrupt_pending_o   (interrupt_live),
        .wfi_wake_o            (wfi_wake),
        .interrupt_valid_o     (ir_v),
        .interrupt_bits_o      (ir_b),
        .interrupt_ready_i     (ir_r),
        .trap_done_valid_o     (td_v),
        .trap_done_bits_o      (td_b),
        .trap_done_ready_i     (td_r),
        .redirect_valid_o      (sy_rv),
        .redirect_bits_o       (sy_rb),
        .redirect_ready_i      (sy_rr),
        .retire_valid_i        (ret_v),
        .retire_bits_i         (ret_b),
        .context_o             (ctx),
        .pmp_config_o          (pmp),
        .run_mask_o            (run_mask),
        .invalidate_valid_o    (inv_v),
        .invalidate_bits_o     (inv_b),
        .invalidate_ready_i    (inv_r),
        .invalidated_valid_i   (invd_v),
        .invalidated_bits_i    (invd_b),
        .invalidated_ready_o   (invd_r),
        .configuration_i,
        .irq_i,
        .time_value_i,
        .debug_command_valid_i,
        .debug_command_bits_i,
        .debug_command_ready_o,
        .debug_response_valid_o,
        .debug_response_bits_o,
        .debug_response_ready_i,
        .quiesce_req_i         (quiesce_req_i | {NEO_HARTS{fatal_error_o.valid}}),
        .quiescent_o,
        .event_valid_i         (ev_v),
        .event_bits_i          (ev_b),
        .subsystem_quiescent_i (subsys_quiet),
        .publish_valid_i       (pub_v),
        .publish_bits_i        (pub_b)
    );

    // ========== Address Translation ==========
    //lane 0 1 : fetch, 2~5 : data
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            m_rv[p] = fetr_v[p];
            m_rb[p] = fetr_b[p];
            m_sr[p] = fetd_r[p];
        end
        for (int p = 0; p < 4; p++) begin
            m_rv[2+p] = xt_v[p];
            m_rb[2+p] = xt_b[p];
            m_sr[2+p] = xd_r[p];
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            fetr_r[p] = m_rr[p];
            fetd_v[p] = m_sv[p];
            fetd_b[p] = m_sb[p];
        end
    end

    always_comb begin
        for (int p = 0; p < 4; p++) begin
            xt_r[p] = m_rr[2+p];
            xd_v[p] = m_sv[2+p];
            xd_b[p] = m_sb[2+p];
        end
    end

    neo_mmu #(
        .PMA_LO   (PMA_LO),
        .PMA_HI   (PMA_HI),
        .PMA_ATTR (PMA_ATTR),
        .PMA_PERM (PMA_PERM)
    ) u_mmu (
        .fetch_lookup_valid_i  (fe_fast_v),
        .fetch_lookup_bits_i   (fe_fast_b),
        .fetch_result_o        (fe_fast_result),
        .clk_i,
        .rst_ni,
        .init_done_o           (mm_init),
        .ctrl_quiesce_req_i    (sub_qreq),
        .ctrl_quiescent_o      (mm_quiet),
        .ctrl_flush_i          (no_flush),
        .ctrl_flush_valid_i    ('0),         // never flushed
        .ctrl_flush_ack_o      (mm_ack),
        .request_valid_i       (m_rv),
        .request_bits_i        (m_rb),
        .request_ready_o       (m_rr),
        .response_valid_o      (m_sv),
        .response_bits_o       (m_sb),
        .response_ready_i      (m_sr),
        .line_valid_o          (m_lv),
        .line_bits_o           (m_lb),
        .line_ready_i          (m_lr),
        .line_response_valid_i (m_lrv),
        .line_response_bits_i  (m_lrb),
        .line_response_ready_o (m_lrr),
        .atomic_valid_o        (pa_v),
        .atomic_bits_o         (pa_b),
        .atomic_ready_i        (pa_r),
        .atomic_result_valid_i (par_v),
        .atomic_result_bits_i  (par_b),
        .atomic_result_ready_o (par_r),
        .invalidate_valid_i    (inv_v),
        .invalidate_bits_i     (inv_b),
        .invalidate_ready_o    (inv_r),
        .invalidated_valid_o   (invd_v),
        .invalidated_bits_o    (invd_b),
        .invalidated_ready_i   (invd_r),
        .context_i             (ctx),
        .pmp_config_i          (pmp),
        .probe_valid_i         (tlbp_v),
        .probe_hart_i          (tlbp_h),
        .probe_va_i            (tlbp_va),
        .probe_size_i          (tlbp_sz),
        .probe_hit_o           (tlbp_hit),
        .probe_pa_o            (tlbp_pa),
        .probe_pma_o           (tlbp_pma),
        .pf_valid_i            (pft_tlb_v),
        .pf_hart_i             (pft_tlb_h),
        .pf_va_i               (pft_tlb_va),
        .pf_tag_i              (pft_tlb_t),
        .pf_ready_o            (pft_tlb_r),
        .pf_rsp_valid_o        (pft_tlb_rv),
        .pf_rsp_line_o         (pft_tlb_rl),
        .pf_rsp_hart_o         (pft_tlb_rh),
        .pf_rsp_tag_o          (pft_tlb_rt)
    );

    // ========== Cache Hierarchy and ACE Agents ==========
    //client request, 0 fetch, 1~3 exec, 4 5 walker
    always_comb begin
        h_cv[0] = fl_v;
        h_cb[0] = fl_b;
        h_rr[0] = flr_r;
        for (int l = 0; l < 3; l++) begin
            h_cv[1+l] = xl_v[l];
            h_cb[1+l] = xl_b[l];
            h_rr[1+l] = xlr_r[l];
        end
        for (int l = 0; l < 2; l++) begin
            h_cv[4+l] = m_lv[l];
            h_cb[4+l] = m_lb[l];
            h_rr[4+l] = m_lrr[l];
        end
    end

    assign fl_r  = h_cr[0];
    assign flr_v = h_rv[0];
    assign flr_b = h_rb[0];

    always_comb begin
        for (int l = 0; l < 3; l++) begin
            xl_r[l]  = h_cr[1+l];
            xlr_v[l] = h_rv[1+l];
            xlr_b[l] = h_rb[1+l];
        end
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            m_lr[l]  = h_cr[4+l];
            m_lrv[l] = h_rv[4+l];
            m_lrb[l] = h_rb[4+l];
        end
    end

    //probe, 0 fetch, 1 2 exec
    always_comb begin
        h_pr[0]  = fp_r;
        h_prv[0] = fpr_v;
        h_prb[0] = fpr_b;
        for (int l = 0; l < 2; l++) begin
            h_pr[1+l]  = xp_r[l];
            h_prv[1+l] = xpr_v[l];
            h_prb[1+l] = xpr_b[l];
        end
    end

    assign fp_v  = h_pv[0];
    assign fp_b  = h_pb[0];
    assign fpr_r = h_prr[0];

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            xp_v[l]  = h_pv[1+l];
            xp_b[l]  = h_pb[1+l];
            xpr_r[l] = h_prr[1+l];
        end
    end

    neo_cache_hierarchy #(
        .PMA_LO   (PMA_LO),
        .PMA_HI   (PMA_HI),
        .PMA_ATTR (PMA_ATTR),
        .PMA_PERM (PMA_PERM)
    ) u_hier (
        .context_i              (ctx),
        .pmp_config_i           (pmp),
        .prefetch_clear_i       (prefetch_clear),
        .clk_i,
        .rst_ni,
        .init_done_o            (ca_init),
        .ctrl_quiesce_req_i     (sub_qreq),
        .ctrl_quiescent_o       (ca_quiet),
        .ctrl_flush_i           (no_flush),
        .ctrl_flush_valid_i     ('0),             // never flushed
        .ctrl_flush_ack_o       (ca_ack),
        .machine_error_valid_o  (me_v[7:10]),
        .machine_error_bits_o   (me_b[7:10]),
        .client_valid_i         (h_cv),
        .client_bits_i          (h_cb),
        .client_ready_o         (h_cr),
        .response_valid_o       (h_rv),
        .response_bits_o        (h_rb),
        .response_ready_i       (h_rr),
        .probe_valid_o          (h_pv),
        .probe_bits_o           (h_pb),
        .probe_ready_i          (h_pr),
        .probe_response_valid_i (h_prv),
        .probe_response_bits_i  (h_prb),
        .probe_response_ready_o (h_prr),
        .order_valid_i          (xo_v),
        .order_bits_i           (xo_b),
        .order_ready_o          (xo_r),
        .ordered_valid_o        (xod_v),
        .ordered_bits_o         (xod_b),
        .ordered_ready_i        (xod_r),
        .aw_valid_o             (mem_aw_valid_o),
        .aw_bits_o              (mem_aw_bits_o),
        .aw_ready_i             (mem_aw_ready_i),
        .w_valid_o              (mem_w_valid_o),
        .w_bits_o               (mem_w_bits_o),
        .w_ready_i              (mem_w_ready_i),
        .b_valid_i              (mem_b_valid_i),
        .b_bits_i               (mem_b_bits_i),
        .b_ready_o              (mem_b_ready_o),
        .ar_valid_o             (mem_ar_valid_o),
        .ar_bits_o              (mem_ar_bits_o),
        .ar_ready_i             (mem_ar_ready_i),
        .r_valid_i              (mem_r_valid_i),
        .r_bits_i               (mem_r_bits_i),
        .r_ready_o              (mem_r_ready_o),
        .ac_valid_i             (mem_ac_valid_i),
        .ac_bits_i              (mem_ac_bits_i),
        .ac_ready_o             (mem_ac_ready_o),
        .cr_valid_o             (mem_cr_valid_o),
        .cr_bits_o              (mem_cr_bits_o),
        .cr_ready_i             (mem_cr_ready_i),
        .cd_valid_o             (mem_cd_valid_o),
        .cd_bits_o              (mem_cd_bits_o),
        .cd_ready_i             (mem_cd_ready_i),
        .rack_o                 (mem_rack_o),
        .wack_o                 (mem_wack_o)
    );

    // ========== Device Master ==========
    neo_axi_io_master u_io (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i (sub_qreq),
        .ctrl_quiescent_o   (io_quiet),
        .init_done_o        (io_init),
        .request_valid_i    (dq_v),
        .request_bits_i     (dq_b),
        .request_ready_o    (dq_r),
        .response_valid_o   (ds_v),
        .response_bits_o    (ds_b),
        .response_ready_i   (ds_r),
        .aw_valid_o         (io_aw_valid_o),
        .aw_bits_o          (io_aw_bits_o),
        .aw_ready_i         (io_aw_ready_i),
        .w_valid_o          (io_w_valid_o),
        .w_bits_o           (io_w_bits_o),
        .w_ready_i          (io_w_ready_i),
        .b_valid_i          (io_b_valid_i),
        .b_bits_i           (io_b_bits_i),
        .b_ready_o          (io_b_ready_o),
        .ar_valid_o         (io_ar_valid_o),
        .ar_bits_o          (io_ar_bits_o),
        .ar_ready_i         (io_ar_ready_i),
        .r_valid_i          (io_r_valid_i),
        .r_bits_i           (io_r_bits_i),
        .r_ready_o          (io_r_ready_o)
    );

    // ========== Redirect ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            rq_v[h]           = ex_rv[h];
            rq_b[h]           = ex_rb[h];
            rq_v[NEO_HARTS+h] = rr_v[h];
            rq_b[NEO_HARTS+h] = rr_b[h];
        end
        rq_v[2*NEO_HARTS] = sy_rv;
        rq_b[2*NEO_HARTS] = sy_rb;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            ex_rr[h] = rq_r[h];
            rr_r[h]  = rq_r[NEO_HARTS+h];
        end
    end

    assign sy_rr = rq_r[2*NEO_HARTS];

    neo_redirect_router u_redirects (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i (dn_qreq),
        .ctrl_quiescent_o   (rt2_quiet),
        .init_done_o        (rt2_init),
        .request_valid_i    (rq_v),
        .request_bits_i     (rq_b),
        .request_ready_o    (rq_r),
        .response_valid_o   (rs_v),
        .response_bits_o    (rs_b),
        .response_ready_i   (rs_r)
    );

    // ========== Recovery ==========
    neo_recovery #(
        .ACK_MASK (64'h1) // only bit 0 used
    ) u_recovery (
        .notice_valid_o     (recovery_notice_valid),
        .notice_o           (recovery_notice),
        .clk_i,
        .rst_ni,
        .init_done_o        (rc_init),
        .ctrl_quiesce_req_i (dn_qreq),
        .ctrl_quiescent_o   (rc_quiet),
        .redirect_valid_i   (rs_v),
        .redirect_ready_o   (rs_r),
        .redirect_bits_i    (rs_b),
        .branch_valid_i     (br_rv),
        .branch_bits_i      (br_rb),
        .flush_o            (flush),
        .flush_valid_o      (fv),
        .flush_ack_i        (recovery_ack),
        .next_seq_i         (next_seq),
        .hold_valid_o       (rc_hold_v),
        .hold_o             (rc_hold)
    );

    // ========== Retire Hold ==========
    function automatic logic cuts_older(input neo_redirect_t a, input neo_redirect_t b);
        return seq_younger(b.id.seq, a.id.seq) || (a.id.seq == b.id.seq && a.kill_equal && !b.kill_equal);
    endfunction

    //oldest one of : recovery, LSU memory order, router output (recovery takes it next cycle)
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            rt_hold_v[h] = rc_hold_v[h];
            rt_hold[h]   = rc_hold[h];
            if(mh_v[h] && (!rt_hold_v[h] || cuts_older(mh[h], rt_hold[h]))) begin
                rt_hold_v[h] = 1;
                rt_hold[h]   = mh[h];
            end
            for (int l = 0; l < 2*NEO_HARTS; l++)
                if(rs_v[l] && int'(rs_b[l].id.hart) == h && (!rt_hold_v[h] || cuts_older(rs_b[l], rt_hold[h]))) begin
                    rt_hold_v[h] = 1;
                    rt_hold[h]   = rs_b[l];
                end
        end
    end

    // ========== TB Hooks ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            obs_retire_valid[h] = ret_v[h];
            obs_retire_bits[h]  = ret_b[h];
        end
    end

endmodule
