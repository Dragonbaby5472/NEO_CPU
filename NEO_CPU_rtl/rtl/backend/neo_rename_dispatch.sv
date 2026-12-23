// =====================================================================
// File        : neo_rename_dispatch.sv
// Author      : Neo Tsai
// Description : Rename / dispatch block: neo_rename (R1/R2 steering and publish) with
//               its resource owners, the physical pool, the RAT (neo_rename_map), RAT
//               checkpoints (neo_rename_snapshot) and the rename history. Also keeps
//               the per-hart recovery admission (OPEN / DRAIN / WAIT_RESTORE) so
//               decode is stopped while a flush drains and the history undo finishes.
// Interface   : decode groups x2, ROB window, publish x2, retire, integer / FP issue,
//               vector descriptors, flush / early notice, MDP training.
// Note        : history_release_hart 有接 history 的 release_hart_o 但沒人讀(not
//               use)
// =====================================================================
module neo_rename_dispatch (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Decode / ROB / Retire ==========
    input  logic                                         decoded_valid_i[0:1],
    input  neo_contract_types_pkg::neo_decode_group_t    decoded_bits_i[0:1],
    output logic                                         decoded_ready_o[0:1],
    input  neo_contract_types_pkg::neo_rob_slot_t        rob_window_i[0:31],
    // next sequence number of each hart including this cycle's rename (recovery's flush fence is this minus one)
    output logic [31:0]                                  next_seq_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         publish_valid_o[0:1],
    output neo_contract_types_pkg::neo_rename_publish_t  publish_bits_o[0:1],
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== Issue ==========
    // issue events to the integer queues (port q*2+e for queue q = c*2+s) and FP lanes, against their free counts (see neo_rename)
    output logic                                         issue_valid_o[0:15],
    output neo_contract_types_pkg::neo_uop_t             issue_bits_o[0:15],
    input  logic [4:0]                                   issue_free_i[0:7],
    output logic                                         fp_issue_valid_o[0:3],
    output neo_contract_types_pkg::neo_uop_t             fp_issue_bits_o[0:3],
    input  logic [5:0]                                   fp_issue_free_i,
    input  logic [17:0]                                  fp_class_free_i
`ifndef SYNTHESIS
        = '1
`endif
    ,
    input  logic [4:0]                                  issue_ready_i[0:7],
    input  logic [6:0]                                  load_press_i[0:3]
`ifndef SYNTHESIS
        = '{default: 7'd0}
`endif
    ,
    // ========== Vector / Context / LSU ==========
    output logic                                         vector_descriptor_valid_o[0:3],
    output neo_contract_types_pkg::neo_vec_descriptor_t  vector_descriptor_bits_o[0:3],
    input  logic                                         vector_descriptor_ready_i[0:3],
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // retired stores still in the store queue (see neo_rename)
    input  logic [5:0]                                   store_senior_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [5:0]                                   load_stale_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         decoded_old_i[0:1],
    // ========== Admission / Notice ==========
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] admission_open_o,
    output logic [15:0]                                  admission_transaction_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] notice_valid_i,
    input  neo_contract_types_pkg::neo_flush_t           notice_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // harts that run (configured and not asleep), for the cluster steering
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] hart_active_i,
    // GPR ready bits from the execution complex (steering)
    input  logic [511:0]                                 gpr_ready_i,
    // store-set training from the LSU (see neo_rename)
    input  logic                                         mdp_train_valid_i,
    input  logic [2:0]                                   mdp_train_kind_i,
    input  logic [63:0]                                  mdp_train_load_pc_i,
    input  logic [63:0]                                  mdp_train_store_pc_i
);

    import neo_contract_types_pkg::*;

    typedef enum logic [1:0] {OPEN, DRAIN, WAIT_RESTORE} admission_t;

    // ========== Signals ==========
    logic                 child_init[0:4];               //0 rename,1 pool,2 map,3 snapshot,4 history
    logic [NEO_HARTS-1:0] child_ack[0:4];
    logic [NEO_HARTS-1:0] child_quiet[0:4];
    logic [NEO_HARTS-1:0] blocked;
    logic [NEO_HARTS-1:0] resource_quiesce;
    logic                 decoded_valid[0:1];
    logic                 decoded_ready[0:1];
    //rat
    neo_rat_image_t       rat_image[0:NEO_HARTS-1];
    neo_rat_checkpoint_t  checkpoint[0:NEO_HARTS-1];
    logic                 snapshot_valid;
    logic                 snapshot_ready;
    neo_rat_restore_t     snapshot;
    logic [NEO_HARTS-1:0] checkpoint_installing;
    logic                 map_commit_valid[0:1];
    neo_map_delta_t       map_commit_bits[0:1];
    //pool
    neo_phys_ref_t        pool_window[0:143];
    neo_phys_ref_t        pool_take_bits[0:143];
    logic                 pool_take_valid[0:143];
    logic                 pool_alias[0:7];               //move or renamed load, one more owner
    logic                 pool_retain_valid[0:7];
    neo_phys_ref_t        pool_retain_bits[0:7];
    //history
    logic [31:0]          history_cursor[0:NEO_HARTS-1];
    logic                 history_release_valid[0:7];
    logic                 history_release_ready[0:7];
    neo_phys_ref_t        history_release_bits[0:7];
    logic [1:0]           history_release_hart[0:7];     //not use
    logic                 history_restore_valid[0:7];
    neo_history_t         history_restore_bits[0:7];
    logic                 history_restore_ready[0:7];
    logic [15:0]          history_restore_owner_transaction[0:7];
    neo_history_credit_t  history_credit[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] history_restore_done;
    logic [15:0]          history_restore_transaction[0:NEO_HARTS-1];
    //recovery admission
    admission_t           admission_q[0:NEO_HARTS-1];
    admission_t           admission_d[0:NEO_HARTS-1];
    logic [15:0]          admission_txn_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] old_pending;                   //old decode group still there
    logic [NEO_HARTS-1:0] formal_new;                    //flush not seen before
    logic [NEO_HARTS-1:0] notice_new;                    //same, from early notice
    logic [NEO_HARTS-1:0] notice_wins;
    logic [NEO_HARTS-1:0] new_recovery;
    logic [NEO_HARTS-1:0] restored;
    neo_flush_t           incoming[0:NEO_HARTS-1];
    neo_flush_t           cancel_q[0:NEO_HARTS-1];
    neo_flush_t           cancel[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] cancel_have_q;
    logic [NEO_HARTS-1:0] cancel_valid;

    // Stop decode first. Resource owners continue until rename has published what it took.
    assign resource_quiesce = ctrl_quiesce_req_i & child_quiet[0];

    for (genvar p = 0; p < 2; p++) begin
        assign decoded_valid[p]   = init_done_o && decoded_valid_i[p];
        assign decoded_ready_o[p] = init_done_o && decoded_ready[p];
    end

    // ========== Pool Retain ==========
    for (genvar p = 0; p < 2; p++)
        for (genvar n = 0; n < 4; n++) begin : g_move_retain
            assign pool_alias[p*4+n]        = publish_bits_o[p].eliminated[n] || publish_bits_o[p].uops[n].mdp_mr == 2'd2;
            assign pool_retain_valid[p*4+n] = publish_valid_o[p] && n < int'(publish_bits_o[p].count) && pool_alias[p*4+n] &&
                !neo_rtl_pkg::is_zero(publish_bits_o[p].new_dst[n*8]);
            assign pool_retain_bits[p*4+n] = publish_bits_o[p].new_dst[n*8];
        end

    // ========== New Recovery ==========
    //transaction is newer than the last one
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            formal_new[h] = ctrl_flush_valid_i[h] &&
                (!cancel_have_q[h] || $signed(ctrl_flush_i[h].transaction - admission_txn_q[h]) > 0);
            notice_new[h] = notice_valid_i[h] &&
                (!cancel_have_q[h] || $signed(notice_i[h].transaction - admission_txn_q[h]) > 0);
        end
    end

    //both come: take the newer one
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            notice_wins[h]  = notice_new[h] &&
                (!formal_new[h] || $signed(notice_i[h].transaction - ctrl_flush_i[h].transaction) >= 0);
            new_recovery[h] = formal_new[h] || notice_wins[h];
            incoming[h]     = (notice_wins[h])? notice_i[h] : ctrl_flush_i[h];
        end
    end

    // Identity remains remembered for deduplication; cancellation is a
    // live recovery interval, not a permanent flush after the first notice.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            cancel[h]       = (new_recovery[h])? incoming[h] : cancel_q[h];
            cancel_valid[h] = new_recovery[h] || admission_q[h] != OPEN || ctrl_flush_valid_i[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) cancel_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) if(new_recovery[h]) cancel_q[h] <= incoming[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) cancel_have_q <= 0;
        else        cancel_have_q <= cancel_have_q | new_recovery;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) admission_txn_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) if(new_recovery[h]) admission_txn_q[h] <= incoming[h].transaction;
    end

    // ========== Admission ==========
    //old groups in decode must drain first
    always_comb begin
        old_pending = 0;
        for (int p = 0; p < 2; p++)
            if(decoded_valid_i[p] && decoded_old_i[p]) old_pending[decoded_bits_i[p].hart] = 1;
    end

    //history finished the undo of this flush
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            restored[h] = ctrl_flush_valid_i[h] && ctrl_flush_i[h].transaction == admission_txn_q[h] &&
                history_restore_transaction[h] == admission_txn_q[h] && history_restore_done[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(new_recovery[h])                                       admission_d[h] = DRAIN;
            else if(admission_q[h] == DRAIN && !old_pending[h])       admission_d[h] = (restored[h])? OPEN : WAIT_RESTORE;
            else if(admission_q[h] == WAIT_RESTORE && restored[h])    admission_d[h] = OPEN;
            else                                                      admission_d[h] = admission_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) admission_q[h] <= OPEN;
        else        for (int h = 0; h < NEO_HARTS; h++) admission_q[h] <= admission_d[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            admission_open_o[h]        = admission_q[h] == OPEN && !new_recovery[h];
            admission_transaction_o[h] = admission_txn_q[h];
        end
    end

    // ========== Rename ==========
    neo_rename u_rename (
        .mdp_train_valid_i,
        .mdp_train_kind_i,
        .mdp_train_load_pc_i,
        .mdp_train_store_pc_i,
        .decoded_old_i,
        .admission_open_i          (admission_open_o),
        .hart_active_i,
        .gpr_ready_i,
        .store_senior_i,
        .load_stale_i,
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o          (child_quiet[0]),
        .init_done_o               (child_init[0]),
        .ctrl_flush_i              (cancel),
        .ctrl_flush_valid_i        (cancel_valid),
        .ctrl_flush_ack_o          (child_ack[0]),
        .decoded_valid_i           (decoded_valid),
        .decoded_bits_i            (decoded_bits_i),
        .decoded_ready_o           (decoded_ready),
        .rob_window_i,
        .pool_window_i             (pool_window),
        .pool_take_valid_o         (pool_take_valid),
        .pool_take_bits_o          (pool_take_bits),
        .image_i                   (rat_image),
        .publish_valid_o           (publish_valid_o),
        .publish_bits_o            (publish_bits_o),
        .map_commit_valid_o        (map_commit_valid),
        .map_commit_bits_o         (map_commit_bits),
        .vector_descriptor_valid_o (vector_descriptor_valid_o),
        .vector_descriptor_bits_o  (vector_descriptor_bits_o),
        .vector_descriptor_ready_i (vector_descriptor_ready_i),
        .context_i                 (context_i),
        .history_credit_i          (history_credit),
        .issue_valid_o,
        .issue_bits_o,
        .issue_free_i,
        .fp_issue_valid_o,
        .fp_issue_bits_o,
        .fp_issue_free_i,
        .fp_class_free_i,
        .issue_ready_i,
        .load_press_i,
        .retire_valid_i            (retire_valid_i),
        .retire_bits_i             (retire_bits_i),
        .next_seq_o
    );

    // ========== Physical Pool ==========
    neo_phys_pool u_pool (
        .retain_valid_i     (pool_retain_valid),
        .retain_bits_i      (pool_retain_bits),
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i (resource_quiesce),
        .ctrl_quiescent_o   (child_quiet[1]),
        .init_done_o        (child_init[1]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o   (child_ack[1]),
        .window_o           (pool_window),
        .take_valid_i       (pool_take_valid),
        .take_bits_i        (pool_take_bits),
        .release_valid_i    (history_release_valid),
        .release_bits_i     (history_release_bits),
        .release_ready_o    (history_release_ready)
    );

    // ========== RAT ==========
    neo_rename_map u_map (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i          (resource_quiesce),
        .ctrl_quiescent_o            (child_quiet[2]),
        .init_done_o                 (child_init[2]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o            (child_ack[2]),
        .update_valid_i              (map_commit_valid),
        .update_bits_i               (map_commit_bits),
        .restore_owner_transaction_i (history_restore_owner_transaction),
        .restore_valid_i             (history_restore_valid),
        .restore_bits_i              (history_restore_bits),
        .restore_ready_o             (history_restore_ready),
        .restore_done_i              (history_restore_done),
        .image_o                     (rat_image),
        .snapshot_valid_i            (snapshot_valid),
        .snapshot_ready_o            (snapshot_ready),
        .snapshot_bits_i             (snapshot)
    );

    // ========== Checkpoint ==========
    neo_rename_snapshot u_snapshot (
        .clk_i,
        .rst_ni,
        .publish_valid_i (publish_valid_o),
        .publish_i       (publish_bits_o),
        .image_i         (rat_image),
        .cursor_i        (history_cursor),
        .retire_valid_i  (retire_valid_i),
        .retire_i        (retire_bits_i),
        .flush_valid_i   (ctrl_flush_valid_i),
        .flush_i         (ctrl_flush_i),
        .checkpoint_o    (checkpoint),
        .restore_valid_o (snapshot_valid),
        .restore_ready_i (snapshot_ready),
        .restore_o       (snapshot),
        .init_done_o     (child_init[4]),
        .flush_ack_o     (child_ack[4]),
        .quiescent_o     (child_quiet[4])
    );

    for (genvar h = 0; h < NEO_HARTS; h++)
        assign checkpoint_installing[h] = snapshot_valid && snapshot_ready && snapshot.hart == 2'(h) &&
            snapshot.transaction == ctrl_flush_i[h].transaction;

    // ========== History ==========
    neo_rename_history u_history (
        .checkpoint_installing_i     (checkpoint_installing),
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i          (resource_quiesce),
        .ctrl_quiescent_o            (child_quiet[3]),
        .init_done_o                 (child_init[3]),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o            (child_ack[3]),
        .update_valid_i              (map_commit_valid),
        .update_bits_i               (map_commit_bits),
        .retire_valid_i              (retire_valid_i),
        .retire_bits_i               (retire_bits_i),
        .restore_owner_transaction_o (history_restore_owner_transaction),
        .restore_valid_o             (history_restore_valid),
        .restore_bits_o              (history_restore_bits),
        .restore_ready_i             (history_restore_ready),
        .release_valid_o             (history_release_valid),
        .release_bits_o              (history_release_bits),
        .release_ready_i             (history_release_ready),
        .release_hart_o              (history_release_hart),
        .available_o                 (history_credit),
        .restore_done_o              (history_restore_done),
        .restore_transaction_o       (history_restore_transaction),
        .checkpoint_i                (checkpoint),
        .cursor_o                    (history_cursor)
    );

    // ========== Init / Quiesce / Flush Ack ==========
    always_comb begin
        init_done_o = 1;
        for (int c = 0; c < 5; c++) init_done_o &= child_init[c];
    end

    // History releases go straight to the pool, which always accepts them; quiescence waits for them in history, the
    // flush ACK does not.
    always_comb begin
        ctrl_quiescent_o = '1;
        for (int c = 0; c < 5; c++) ctrl_quiescent_o &= child_quiet[c];
    end

    always_comb begin
        blocked = '0;
        for (int c = 0; c < 5; c++) blocked |= ~child_ack[c];
    end

    neo_flush_ack #(
        .TRACK_TRANSACTION (1)
    ) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i       (ctrl_flush_valid_i),
        .transaction_i (neo_rtl_pkg::flush_transactions(ctrl_flush_i)),
        .blocked_i     (blocked),
        .ack_o         (ctrl_flush_ack_o)
    );
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_rename_dispatch_checks.svh"
`endif
`endif

endmodule
