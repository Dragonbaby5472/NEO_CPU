// =====================================================================
// File        : neo_frontend.sv
// Author      : Neo Tsai
// Description : Frontend subsystem: SMT scheduler, BPU, FTQ, instruction fetch, L1
//               instruction cache and the eight-way decoder. Branch updates enter
//               through branch_update (accepted by the BPU, mirrored to the scheduler
//               and the FTQ); the translation requests of the two fetch lanes leave on
//               translation/translated; the L1I talks to the L2 through
//               line/line_response/probe/probe_response; a FENCE.I maintenance request
//               invalidates the L1I and is answered on maintained. run_mask gates
//               fetch after initialization.
//               Flush overlap: the global flush stays asserted until every subsystem
//               has acknowledged, so the backend's restore time used to be added in
//               front of the frontend's own refill. The children see the flush for one
//               cycle (longer only while a branch update or a correction is in
//               flight); every child clears the hart in that cycle, and the scheduler
//               writes request_q for the first lookup at the redirect target on that
//               edge. Work the children still offer from before the flush (held
//               requests, predictions, fetches, fragments) is not waited for: it
//               carries an older epoch and is dropped by its consumer. That needs
//               epochs that are never reused, so the frontend issues them itself
//               (fe_flush): each flush takes one past the newest epoch handed out so
//               far, including the ones repairs created. Rules that keep the overlap
//               safe: (1) old decoded groups retain their immutable payload and drain
//               with a separate old-path sideband; (2) recovery admission holds new
//               groups until rename opens the matching transaction after complete RAT
//               undo, even if global flush remains valid; (3) killed branch updates
//               drain once the children no longer see the flush.
//               Fetch credit: the scheduler only picks a hart with room in its FTQ
//               queue after the lookups it already has in the BPU (and offered to it),
//               so a hart whose queue is full does not occupy BPU lanes in front of
//               the other harts' lookups. The fork copies each registered lookup
//               to BPU and ifetch, reserves FTQ identity once and retains independent
//               completion obligations through stalls. q capacity limits new plans; s3
//               metadata updates the local decode queue without inserting a prediction
//               wait before every cache request.
// Interface   : decoded groups out; branch update / retire in; translation, L1I line /
//               probe and FENCE.I maintenance on the memory side.
// Note        : run_mask_i gates fetch after initialization.
//               The global flush stays asserted until every subsystem has
//               acknowledged.
// =====================================================================
module neo_frontend #(
    parameter bit PREDICT                = 1,
    parameter int FETCH_CREDITS          = 32,
    parameter logic [63:0] RESET_PC      = 64'h80000000,
    parameter logic [63:0] HART_STRIDE   = 64'h10000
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

    // ========== Decoded Out ==========
    output logic                                         decoded_valid_o[0:1],
    output neo_contract_types_pkg::neo_decode_group_t    decoded_bits_o[0:1],
    input  logic                                         decoded_ready_i[0:1],

    // ========== Branch Update / Retire ==========
    input  logic                                         branch_update_valid_i[0:3],
    input  neo_contract_types_pkg::neo_branch_update_t   branch_update_bits_i[0:3],
    output logic                                         branch_update_ready_o[0:3],
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Translation ==========
    output logic                                         translation_valid_o[0:1],
    output neo_contract_types_pkg::neo_tlb_req_t         translation_bits_o[0:1],
    input  logic                                         translation_ready_i[0:1],
    input  logic                                         translated_valid_i[0:1],
    input  neo_contract_types_pkg::neo_tlb_rsp_t         translated_bits_i[0:1],
    output logic                                         translated_ready_o[0:1],

    // ========== L1I Line / Probe ==========
    output logic                                         line_valid_o,
    output neo_contract_types_pkg::neo_line_req_t        line_bits_o,
    input  logic                                         line_ready_i,
    input  logic                                         line_response_valid_i,
    input  neo_contract_types_pkg::neo_line_rsp_t        line_response_bits_i,
    output logic                                         line_response_ready_o,
    input  logic                                         probe_valid_i,
    input  neo_contract_types_pkg::neo_probe_req_t       probe_bits_i,
    output logic                                         probe_ready_o,
    output logic                                         probe_response_valid_o,
    output neo_contract_types_pkg::neo_probe_rsp_t       probe_response_bits_o,
    input  logic                                         probe_response_ready_i,

    // ========== FENCE.I Maintenance ==========
    input  logic                                         maintenance_valid_i,
    input  neo_contract_types_pkg::neo_head_req_t        maintenance_bits_i,
    output logic                                         maintenance_ready_o,
    output logic                                         maintained_valid_o,
    output neo_contract_types_pkg::neo_head_rsp_t        maintained_bits_o,
    input  logic                                         maintained_ready_i,

    // ========== Context / Rename ==========
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] run_mask_i,
    input  neo_contract_types_pkg::neo_control_t         configuration_i,
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] rename_open_i,
    input  logic [15:0]                                  rename_transaction_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         decoded_old_o[0:1],

    // ========== Fast Lookup / Notice ==========
    output logic                                         fast_lookup_valid_o[0:1],
    output neo_contract_types_pkg::neo_tlb_req_t         fast_lookup_bits_o[0:1],
    input  neo_contract_types_pkg::neo_tlb_fast_t        fast_result_i[0:1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] notice_valid_i,
    input  neo_contract_types_pkg::neo_flush_t           notice_i[0:neo_contract_types_pkg::NEO_HARTS-1]
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // ========== Flush Overlap ==========
    // children see fe_flush (own epoch) for a short time only, they restart before the backend is ready
    logic [NEO_HARTS-1:0]      restart_new;
    neo_flush_t                restart_source[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]      fe_flush_valid;
    neo_flush_t                fe_flush[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]      fe_restart;
    logic [NEO_HARTS-1:0]      fe_ack_q;
    logic [15:0]               fe_transaction_q[0:NEO_HARTS-1];
    neo_flush_t                recovery_context_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]      context_have_q;
    logic [15:0]               ep_top[0:NEO_HARTS-1];          // newest epoch given out
    logic [15:0]               ep_top_q[0:NEO_HARTS-1];
    logic [15:0]               ep_new_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]      early_valid;
    neo_fetch_req_t            early[0:NEO_HARTS-1];
    // ========== Scheduler ==========
    logic [63:0]               soc_boot_pc[0:NEO_HARTS-1];
    logic [7:0]                credit[0:NEO_HARTS-1];
    logic [7:0]                progress[0:NEO_HARTS-1];
    logic                      sfetch_valid[0:1];
    logic                      sfetch_ready[0:1];
    neo_fetch_req_t            sfetch[0:1];
    logic                      sched_stale[0:1];
    // ========== Fork ==========
    // one sched offer goes to BPU and ifetch, each side takes it on its own
    logic                      forked_q[0:1];
    logic                      bpu_done_q[0:1];
    logic                      fetch_done_q[0:1];
    neo_fetch_req_t            held_q[0:1];
    neo_fetch_req_t            normal[0:1];
    logic                      selected[0:1];
    logic                      final_selected[0:1];
    logic                      drop[0:1];
    logic                      reserve_valid[0:1];
    neo_fetch_req_t            reserve_bits[0:1];
    logic                      bpu_lookup_valid[0:1];
    logic                      bpu_lookup_ready[0:1];
    neo_fetch_req_t            bpu_lookup[0:1];
    logic                      fetch_valid[0:1];
    logic                      fetch_ready[0:1];
    neo_fetch_req_t            fetch[0:1];
    logic [1:0]                ftq_unreserved[0:NEO_HARTS-1];
    logic [1:0]                fetch_unaccepted[0:NEO_HARTS-1];
    // ========== BPU ==========
    logic                      pred_valid[0:1];
    logic                      pred_ready[0:1];
    neo_prediction_t           pred[0:1];
    logic                      pred_train[0:1];                // right path only, S1 learns from it
    logic [3:0]                s1_ras_ssp[0:NEO_HARTS-1];
    logic                      s3_act_valid[0:1];
    logic [1:0]                s3_act_hart[0:1];
    logic [5:0]                s3_act_tag[0:1];
    logic [3:0]                s3_act_kind[0:1];
    logic [3:0]                s3_act_push_pos[0:1];
    logic [63:0]               s3_act_ra[0:1];
    // ========== FTQ ==========
    logic [5:0]                ftq_free[0:NEO_HARTS-1];
    logic [20:0]               ftq_ticket[0:NEO_HARTS-1];
    logic [15:0]               ftq_epoch[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]      lookup_blocked;
    logic                      final_valid[0:1];               // s3 refetch
    logic                      final_ready[0:1];
    neo_fetch_req_t            final_bits[0:1];
    neo_fetch_cut_t            block_cut;
    neo_fetch_block_t          verdict_query[0:3];
    neo_fetch_verdict_t        verdict[0:3];
    logic                      verdict_update_valid[0:1];
    neo_fetch_verdict_update_t verdict_update_bits[0:1];
    // ========== Corrections ==========
    logic                      cr_valid;                       // from the FTQ
    logic                      cr_ready;
    neo_frontend_repair_t      cr_bits;
    logic [NEO_HARTS-1:0]      cr_hot;
    logic                      repair_out_valid[0:1];          // 0 scheduler, 1 BPU
    logic                      repair_out_ready[0:1];
    neo_frontend_repair_t      repair_out_bits[0:1];
    logic [NEO_HARTS-1:0]      repair_busy;
    logic                      repair_direct;
    logic                      repair_valid;
    logic                      repair_ready;
    neo_frontend_repair_t      repair;
    logic                      drepair_valid;                  // from decode
    logic                      drepair_ready;
    neo_frontend_repair_t      drepair;
    // ========== Ifetch / L1I ==========
    logic [3:0]                ifetch_free[0:NEO_HARTS-1];
    neo_fetch_verdict_t        fetch_verdict[0:1];
    logic                      cq_v[0:1];
    logic                      cq_r[0:1];
    neo_ifetch_cache_req_t     cq_b[0:1];
    logic                      cs_v[0:1];
    logic                      cs_r[0:1];
    neo_fetch_rsp_t            cs_b[0:1];
    logic                      cs_bypass[0:1];
    neo_fetch_req_t            cs_owner[0:1];
    logic                      fragment_valid[0:1];
    logic                      fragment_ready[0:1];
    neo_fetch_rsp_t            fragment[0:1];
    logic [2:0]                fragment_capacity[0:NEO_HARTS-1];
    // ========== Decode ==========
    neo_fetch_block_t          decode_query[0:1];
    neo_fetch_verdict_t        decode_verdict[0:1];
    logic                      block_done_valid[0:7];
    neo_fetch_block_t          block_done[0:7];
    logic                      empty_block_valid[0:1];
    neo_fetch_empty_t          empty_block[0:1];
    logic                      patch_fail_valid;
    logic                      patch_fail_ready;
    neo_fetch_block_t          patch_fail_bits;
    logic                      cbmw_v[0:1];                    // branch mask of a line
    logic [1:0]                cbmw_h[0:1];
    logic [63:0]               cbmw_va[0:1];
    logic [15:0]               cbmw_cover[0:1];
    logic [15:0]               cbmw_mask[0:1];
    logic                      decode_valid[0:1];
    logic                      decode_ready[0:1];
    neo_decode_group_t         decode_bits[0:1];
    logic                      decode_hold[0:1];
    logic                      old_q[0:1];                     // group from the old path
    logic                      old_out[0:1];
    logic [NEO_HARTS-1:0]      old_pending;
    // ========== Branch Update ==========
    logic                      update_cut[0:3];
    logic                      update_dead[0:3];
    logic                      update_valid[0:3];
    logic                      update_accept[0:3];
    logic                      bpu_update_ready[0:3];
    logic [NEO_HARTS-1:0]      cut_pending;
    // ========== Init / Quiet ==========
    logic                      init_sched;
    logic                      init_bpu;
    logic                      init_ftq;
    logic                      init_fetch;
    logic                      init_decode;
    logic                      init_l1i;
    logic [NEO_HARTS-1:0]      sched_quiet;
    logic [NEO_HARTS-1:0]      bpu_quiet;
    logic [NEO_HARTS-1:0]      ftq_quiet;
    logic [NEO_HARTS-1:0]      fetch_quiet;
    logic [NEO_HARTS-1:0]      decode_quiet;
    logic [NEO_HARTS-1:0]      l1i_quiet;

    function automatic logic [15:0] newest(input logic [15:0] a, input logic [15:0] b); //ticket比大小
        return ($signed(b - a) > 0)? b : a;
    endfunction

    // ========== Init / Quiesce / Flush Ack ==========
    assign init_done_o      = init_sched & init_bpu & init_ftq & init_fetch & init_decode & init_l1i;
    assign ctrl_quiescent_o = sched_quiet & bpu_quiet & ftq_quiet & fetch_quiet & decode_quiet & l1i_quiet & ~repair_busy;
    // no need to wait for the child acks, old things are dropped by epoch
    assign ctrl_flush_ack_o = ctrl_flush_valid_i & context_have_q & fe_ack_q & ~fe_flush_valid & ~old_pending;

    // ========== New Flush ==========
    // from the flush bus or the early notice, take the newer transaction
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            restart_source[h] = ctrl_flush_i[h];
            restart_new[h]    = ctrl_flush_valid_i[h] &&
                (!context_have_q[h] || $signed(ctrl_flush_i[h].transaction - fe_transaction_q[h]) > 0);
            if(notice_valid_i[h] && (!context_have_q[h] || $signed(notice_i[h].transaction - fe_transaction_q[h]) > 0) &&
               (!restart_new[h] || $signed(notice_i[h].transaction - restart_source[h].transaction) >= 0)) begin
                restart_source[h] = notice_i[h];
                restart_new[h]    = 1;
            end
        end
    end

    // flush epoch = newest one + 1, so nothing in flight has it
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            ep_top[h] = ep_top_q[h];
            if(cr_valid && cr_bits.hart == 2'(h))      ep_top[h] = newest(ep_top[h], cr_bits.new_epoch);
            if(drepair_valid && drepair.hart == 2'(h)) ep_top[h] = newest(ep_top[h], drepair.new_epoch);
            fe_flush[h]             = (restart_new[h])? restart_source[h] : recovery_context_q[h];
            fe_flush[h].fetch_epoch = (restart_new[h])? ep_top[h] + 16'd1 : ep_new_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) ep_top_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) ep_top_q[h] <= (restart_new[h])? fe_flush[h].fetch_epoch : ep_top[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                ep_new_q[h]           <= 0;
                fe_transaction_q[h]   <= 0;
                context_have_q[h]     <= 0;
                recovery_context_q[h] <= '0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(restart_new[h]) begin
                    ep_new_q[h]           <= fe_flush[h].fetch_epoch;
                    fe_transaction_q[h]   <= fe_flush[h].transaction;
                    context_have_q[h]     <= 1;
                    recovery_context_q[h] <= fe_flush[h];
                end
    end

    // child flush is one cycle, longer only if a repair or a cut branch update is in flight
    assign fe_flush_valid = restart_new | (context_have_q & ~fe_ack_q);
    assign fe_restart     = ~repair_busy & ~cut_pending;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) fe_ack_q <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                fe_ack_q[h] <= (restart_new[h])? fe_restart[h] : (fe_ack_q[h] || (context_have_q[h] && fe_restart[h]));
    end

    // early fetch : read the target block now, same time as the predictor
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            early_valid[h]                = fe_flush_valid[h] && restart_new[h];
            early[h]                      = '0;
            early[h].hart                 = 2'(h);
            early[h].va                   = fe_flush[h].new_pc;
            early[h].bytes                = 6'd32 - {1'b0, fe_flush[h].new_pc[4:0]};
            early[h].epoch                = fe_flush[h].fetch_epoch;
            early[h].recovery_transaction = fe_flush[h].transaction;
        end
    end

    // ========== Branch Update ==========
    // killed update : children still in flush -> BPU takes it, flush ended -> drop it here
    always_comb begin
        logic [1:0] h;
        for (int c = 0; c < 4; c++) begin
            h                        = branch_update_bits_i[c].id.hart;
            update_cut[c]            = killed(branch_update_bits_i[c].id, fe_flush[h], context_have_q[h] || restart_new[h]);
            update_dead[c]           = fe_ack_q[h] && !fe_flush_valid[h] && update_cut[c];
            update_valid[c]          = branch_update_valid_i[c] && !update_dead[c];
            branch_update_ready_o[c] = bpu_update_ready[c] || (branch_update_valid_i[c] && update_dead[c]);
            update_accept[c]         = update_valid[c] && bpu_update_ready[c];
        end
    end

    // BPU saw it but did not take it yet, keep the flush so it can not go dead
    always_comb begin
        cut_pending = '0;
        for (int c = 0; c < 4; c++)
            if(update_valid[c] && !bpu_update_ready[c] && update_cut[c]) cut_pending[branch_update_bits_i[c].id.hart] = 1;
    end

`ifndef SYNTHESIS
    for (genvar h = 0; h < NEO_HARTS; h++)
        assert property (@(posedge clk_i) disable iff (!rst_ni) fe_flush_valid[h] |-> !cut_pending[h])
            else $fatal(1, "the BPU held an update the children's flush kills");
`endif

    // ========== Fetch Credit ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            soc_boot_pc[h] = configuration_i.boot_pc[h];
            progress[h]    = 8'd0;
        end
    end

    // sched offers that are not in the FTQ / ifetch yet
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            ftq_unreserved[h]   = 0;
            fetch_unaccepted[h] = 0;
            for (int p = 0; p < 2; p++)
                if(sfetch_valid[p] && sfetch[p].hart == 2'(h)) begin
                    if(!forked_q[p])     ftq_unreserved[h]++;
                    if(!fetch_done_q[p]) fetch_unaccepted[h]++;
                end
        end
    end

    // blocked hart can still plan, but keep one place for the final refetch
    always_comb begin
        int cache_room;
        int queue_room;
        for (int h = 0; h < NEO_HARTS; h++) begin
            cache_room = int'(ifetch_free[h]) - int'(fetch_unaccepted[h]) - int'(lookup_blocked[h]);
            queue_room = int'(ftq_free[h]) - int'(ftq_unreserved[h]) - int'(lookup_blocked[h]);
            if(cache_room <= 0 || queue_room <= 0) credit[h] = 8'd0;
            else                                   credit[h] = 8'(cache_room < queue_room ? cache_room : queue_room);
        end
    end

    // ========== Scheduler ==========
    neo_smt_sched #(
        .FAST_PREDICT       (PREDICT),
        .S1_RAS             (PREDICT),
        .S1_LOOP            (PREDICT),
        .RESET_PC           (RESET_PC),
        .HART_STRIDE        (HART_STRIDE)
    ) u_sched (
        .clk_i,
        .rst_ni,
        .init_done_o           (init_sched),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o      (sched_quiet),
        .ctrl_flush_i          (fe_flush),
        .ctrl_flush_valid_i    (fe_flush_valid),
        .ctrl_flush_ack_o      (),
        .boot_pc_i             (soc_boot_pc),
        .run_mask_i            (run_mask_i & {NEO_HARTS{init_done_o}}),
        .branch_update_valid_i (update_accept),
        .branch_update_bits_i  (branch_update_bits_i),
        .bpu_train_valid_i     (pred_train),
        .bpu_train_bits_i      (pred),
        .s3_ras_ssp_i          (s1_ras_ssp),
        .s3_action_valid_i     (s3_act_valid),
        .s3_action_hart_i      (s3_act_hart),
        .s3_action_tag_i       (s3_act_tag),
        .s3_action_kind_i      (s3_act_kind),
        .s3_action_push_pos_i  (s3_act_push_pos),
        .s3_action_ra_i        (s3_act_ra),
        .cbm_write_valid_i     (cbmw_v),
        .cbm_write_hart_i      (cbmw_h),
        .cbm_write_va_i        (cbmw_va),
        .cbm_write_cover_i     (cbmw_cover),
        .cbm_write_mask_i      (cbmw_mask),
        .fetch_credit_i        (credit),
        .commit_progress_i     (progress),
        .flush_restart_i       (~repair_busy),
        .reserved_lookup_o     (),
        .lookup_stale_o        (sched_stale),
        .fetch_valid_o         (sfetch_valid),
        .fetch_ready_i         (sfetch_ready),
        .fetch_bits_o          (sfetch),
        .repair_valid_i        (repair_valid),
        .repair_ready_o        (repair_ready),
        .repair_bits_i         (repair),
        .repair_hot_i          (cr_hot & {NEO_HARTS{repair_direct}}),
        .repair_pc_i           (cr_bits.new_pc)
    );

    // ========== Fork ==========
    // stale offer that nobody saw -> just take it away
    always_comb begin
        logic older_fetch;
        for (int p = 0; p < 2; p++) begin
            older_fetch = 0;
            for (int q = 0; q < 2; q++)
                if(q != p && forked_q[q] && !fetch_done_q[q] && held_q[q].hart == final_bits[p].hart) older_fetch = 1;
            final_selected[p] = !forked_q[p] && final_valid[p] && !older_fetch;
            drop[p]           = !forked_q[p] && sched_stale[p];
        end
    end

    // same hart : lane 1 can not go before lane 0
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            selected[p] = forked_q[p] || (!drop[p] && !final_valid[p] && !lookup_blocked[sfetch[p].hart]);
            if(p == 1 && !forked_q[p] && sfetch_valid[0] && sfetch[0].hart == sfetch[p].hart && !selected[0] && !drop[0])
                selected[p] = 0;
        end
    end

    // take the FTQ ticket at the first cycle, then hold the same bits
    always_comb begin
        logic [20:0] ticket;
        for (int p = 0; p < 2; p++) begin
            ticket = ftq_ticket[sfetch[p].hart];
            if(p == 1 && reserve_valid[0] && reserve_bits[0].hart == sfetch[p].hart) ticket++;
            normal[p] = (forked_q[p])? held_q[p] : sfetch[p];
            if(!forked_q[p]) begin
                normal[p].ftq_valid            = 1;
                normal[p].ftq_idx              = ticket[4:0];
                normal[p].ftq_gen              = ticket[20:5];
                normal[p].history_token        = 0;
                normal[p].recovery_transaction = fe_transaction_q[sfetch[p].hart];
            end
            reserve_valid[p] = sfetch_valid[p] && selected[p] && !forked_q[p];
            reserve_bits[p]  = normal[p];
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            bpu_lookup_valid[p] = sfetch_valid[p] && selected[p] && !bpu_done_q[p];
            bpu_lookup[p]       = normal[p];
            fetch_valid[p]      = (final_selected[p])? final_valid[p] : sfetch_valid[p] && selected[p] && !fetch_done_q[p];
            fetch[p]            = (final_selected[p])? final_bits[p] : normal[p];
            final_ready[p]      = final_selected[p] && fetch_ready[p];
            sfetch_ready[p]     = drop[p] ||
                (selected[p] && (bpu_done_q[p] || bpu_lookup_ready[p]) && (fetch_done_q[p] || fetch_ready[p]));
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                forked_q[p]     <= 0;
                bpu_done_q[p]   <= 0;
                fetch_done_q[p] <= 0;
            end
        else
            for (int p = 0; p < 2; p++)
                if(sfetch_valid[p] && selected[p]) begin
                    forked_q[p]     <= !sfetch_ready[p];
                    bpu_done_q[p]   <= !sfetch_ready[p] && (bpu_done_q[p] || (bpu_lookup_valid[p] && bpu_lookup_ready[p]));
                    fetch_done_q[p] <= !sfetch_ready[p] && (fetch_done_q[p] || (fetch_valid[p] && fetch_ready[p]));
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) held_q[p] <= '0;
        else
            for (int p = 0; p < 2; p++) if(sfetch_valid[p] && selected[p] && !forked_q[p]) held_q[p] <= normal[p];
    end

    // ========== BPU ==========
    neo_bpu u_bpu (
        .clk_i,
        .rst_ni,
        .init_done_o        (init_bpu),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o   (bpu_quiet),
        .ctrl_flush_i       (fe_flush),
        .ctrl_flush_valid_i (fe_flush_valid),
        .ctrl_flush_ack_o   (),
        .lookup_valid_i     (bpu_lookup_valid),
        .lookup_bits_i      (bpu_lookup),
        .lookup_ready_o     (bpu_lookup_ready),
        .prediction_valid_o (pred_valid),
        .prediction_bits_o  (pred),
        .prediction_ready_i (pred_ready),
        .retire_valid_i     (retire_valid_i),
        .retire_bits_i      (retire_bits_i),
        .repair_valid_i     (repair_out_valid[1]),
        .repair_ready_o     (repair_out_ready[1]),
        .repair_bits_i      (repair_out_bits[1]),
        .update_valid_i     (update_valid),
        .update_bits_i      (branch_update_bits_i),
        .update_ready_o     (bpu_update_ready),
        .s1_ras_ssp_o       (s1_ras_ssp),
        .action_valid_o     (s3_act_valid),
        .action_hart_o      (s3_act_hart),
        .action_tag_o       (s3_act_tag),
        .action_kind_o      (s3_act_kind),
        .action_push_pos_o  (s3_act_push_pos),
        .action_ra_o        (s3_act_ra)
    );

    // ========== FTQ ==========
    // query 0 / 1 = decode, 2 / 3 = held fetch
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            verdict_query[p]   = decode_query[p];
            verdict_query[2+p] = {fetch[p].hart, fetch[p].ftq_idx, fetch[p].ftq_gen};
            decode_verdict[p]  = verdict[p];
            fetch_verdict[p]   = verdict[2+p];
        end
    end

    neo_ftq u_ftq (
        .clk_i,
        .rst_ni,
        .init_done_o            (init_ftq),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o       (ftq_quiet),
        .ctrl_flush_i           (fe_flush),
        .ctrl_flush_valid_i     (fe_flush_valid),
        .ctrl_flush_ack_o       (),
        .patch_fail_valid_i     (patch_fail_valid),
        .patch_fail_bits_i      (patch_fail_bits),
        .patch_fail_ready_o     (patch_fail_ready),
        .lookup_valid_i         (reserve_valid),
        .lookup_bits_i          (reserve_bits),
        .next_ticket_o          (ftq_ticket),
        .epoch_o                (ftq_epoch),
        .verdict_query_i        (verdict_query),
        .verdict_o              (verdict),
        .verdict_update_valid_o (verdict_update_valid),
        .verdict_update_bits_o  (verdict_update_bits),
        .block_done_valid_i     (block_done_valid),
        .block_done_bits_i      (block_done),
        .empty_block_valid_i    (empty_block_valid),
        .empty_block_bits_i     (empty_block),
        .block_cut_o            (block_cut),
        .lookup_blocked_o       (lookup_blocked),
        .prediction_valid_i     (pred_valid),
        .prediction_bits_i      (pred),
        .prediction_ready_o     (pred_ready),
        .prediction_live_o      (pred_train),
        .fetch_valid_o          (final_valid),
        .fetch_bits_o           (final_bits),
        .fetch_ready_i          (final_ready),
        .resolved_valid_i       (update_accept),
        .resolved_bits_i        (branch_update_bits_i),
        .resolved_ready_o       (),
        .repair_valid_i         (drepair_valid),
        .repair_bits_i          (drepair),
        .repair_ready_o         (drepair_ready),
        .correct_valid_o        (cr_valid),
        .correct_bits_o         (cr_bits),
        .correct_hot_o          (cr_hot),
        .correct_ready_i        (cr_ready),
        .free_o                 (ftq_free)
    );

    // ========== Repair Router ==========
    neo_frontend_repair_router u_repair (
        .clk_i,
        .rst_ni,
        .valid_i  (cr_valid),
        .ready_o  (cr_ready),
        .bits_i   (cr_bits),
        .valid_o  (repair_out_valid),
        .ready_i  (repair_out_ready),
        .bits_o   (repair_out_bits),
        .busy_o   (repair_busy),
        .direct_o (repair_direct)
    );

    assign repair_valid        = repair_out_valid[0];
    assign repair              = repair_out_bits[0];
    assign repair_out_ready[0] = repair_ready;

    // ========== Ifetch / L1I ==========
    neo_ifetch #(
        .CACHE_CREDITS (FETCH_CREDITS)
    ) u_fetch (
        .clk_i,
        .rst_ni,
        .init_done_o             (init_fetch),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o        (fetch_quiet),
        .ctrl_flush_i            (fe_flush),
        .ctrl_flush_valid_i      (fe_flush_valid),
        .ctrl_flush_ack_o        (),
        .block_cut_i             (block_cut),
        .ftq_epoch_i             (ftq_epoch),
        .lookup_verdict_i        (fetch_verdict),
        .free_o                  (ifetch_free),
        .fast_lookup_valid_o,
        .fast_lookup_bits_o,
        .fast_result_i,
        .cache_response_bypass_i (cs_bypass),
        .cache_response_owner_i  (cs_owner),
        .fragment_capacity_i     (fragment_capacity),
        .fetch_valid_i           (fetch_valid),
        .fetch_ready_o           (fetch_ready),
        .fetch_bits_i            (fetch),
        .context_i,
        .early_valid_i           (early_valid),
        .early_bits_i            (early),
        .translation_valid_o,
        .translation_ready_i,
        .translation_bits_o,
        .translated_valid_i,
        .translated_ready_o,
        .translated_bits_i,
        .cache_request_valid_o   (cq_v),
        .cache_request_ready_i   (cq_r),
        .cache_request_bits_o    (cq_b),
        .cache_response_valid_i  (cs_v),
        .cache_response_ready_o  (cs_r),
        .cache_response_bits_i   (cs_b),
        .fragment_valid_o        (fragment_valid),
        .fragment_ready_i        (fragment_ready),
        .fragment_bits_o         (fragment)
    );

    neo_l1i #(
        .NS (FETCH_CREDITS)
    ) u_l1i (
        .clk_i,
        .rst_ni,
        .init_done_o          (init_l1i),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o     (l1i_quiet),
        .ctrl_flush_i         (fe_flush),
        .ctrl_flush_valid_i   (fe_flush_valid),
        .ctrl_flush_ack_o     (),
        .block_cut_i          (block_cut),
        .fast_result_i,
        .context_i,
        .response_bypass_o    (cs_bypass),
        .response_owner_o     (cs_owner),
        .request_valid_i      (cq_v),
        .request_bits_i       (cq_b),
        .request_ready_o      (cq_r),
        .response_valid_o     (cs_v),
        .response_bits_o      (cs_b),
        .response_ready_i     (cs_r),
        .line_request_valid_o (line_valid_o),
        .line_request_bits_o  (line_bits_o),
        .line_request_ready_i (line_ready_i),
        .line_response_valid_i,
        .line_response_bits_i,
        .line_response_ready_o,
        .probe_valid_i,
        .probe_bits_i,
        .probe_ready_o,
        .probe_response_valid_o,
        .probe_response_bits_o,
        .probe_response_ready_i,
        .maintenance_valid_i,
        .maintenance_bits_i,
        .maintenance_ready_o,
        .maintained_valid_o,
        .maintained_bits_o,
        .maintained_ready_i
    );

    // ========== Decode ==========
    neo_decode8 u_decode (
        .clk_i,
        .rst_ni,
        .init_done_o            (init_decode),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o       (decode_quiet),
        .ctrl_flush_i           (fe_flush),
        .ctrl_flush_valid_i     (fe_flush_valid),
        .ctrl_flush_ack_o       (),
        .patch_fail_valid_o     (patch_fail_valid),
        .patch_fail_bits_o      (patch_fail_bits),
        .patch_fail_ready_i     (patch_fail_ready),
        .block_cut_i            (block_cut),
        .verdict_query_o        (decode_query),
        .verdict_i              (decode_verdict),
        .verdict_update_valid_i (verdict_update_valid),
        .verdict_update_bits_i  (verdict_update_bits),
        .block_done_valid_o     (block_done_valid),
        .block_done_bits_o      (block_done),
        .empty_block_valid_o    (empty_block_valid),
        .empty_block_bits_o     (empty_block),
        .cbm_write_valid_o      (cbmw_v),
        .cbm_write_hart_o       (cbmw_h),
        .cbm_write_va_o         (cbmw_va),
        .cbm_write_cover_o      (cbmw_cover),
        .cbm_write_mask_o       (cbmw_mask),
        .fragment_capacity_o    (fragment_capacity),
        .fragment_valid_i       (fragment_valid),
        .fragment_ready_o       (fragment_ready),
        .fragment_bits_i        (fragment),
        .decoded_valid_o        (decode_valid),
        .decoded_ready_i        (decode_ready),
        .decoded_bits_o         (decode_bits),
        .repair_valid_o         (drepair_valid),
        .repair_ready_i         (drepair_ready),
        .repair_bits_o          (drepair)
    );

    // group offered when the flush starts is old : let it go, rename drops it
    always_comb begin
        old_pending = '0;
        for (int p = 0; p < 2; p++) begin
            old_out[p] = decode_valid[p] && (old_q[p] || fe_flush_valid[decode_bits[p].hart]);
            if(old_out[p]) old_pending[decode_bits[p].hart] = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) old_q[p] <= 0;
        else
            for (int p = 0; p < 2; p++) old_q[p] <= old_out[p] && !decode_ready[p];
    end

    // new path group waits until rename is recovered for this flush
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            decode_hold[p]     = !old_out[p] && (!rename_open_i[decode_bits[p].hart] ||
                rename_transaction_i[decode_bits[p].hart] != decode_bits[p].recovery_transaction);
            decoded_old_o[p]   = old_out[p];
            decoded_valid_o[p] = decode_valid[p] && !decode_hold[p];
            decoded_bits_o[p]  = (decoded_valid_o[p])? decode_bits[p] : '0;
            decode_ready[p]    = decoded_ready_i[p] && !decode_hold[p];
        end
    end

endmodule
