// =====================================================================
// File        : neo_system.sv
// Author      : Neo Tsai
// Description : System subsystem: CSR file, interrupt controller, debug controller,
//               PMU and tile control.
//               * tile_ctrl turns the configuration into run_mask / boot PC and runs
//               the staged quiesce handshake. Its local quiescent vector is the AND of
//               the children and the other subsystems (subsystem_quiescent).
//               * A debug halt is a per-hart quiesce: halt_request is OR-ed into the
//               quiesce request that every child (and, through run_mask / the top
//               level, every other subsystem) sees; the hart counts as halted when
//               tile_ctrl reports it quiescent. Resume sends the DEBUG redirect (when
//               a restart PC was written) and releases the request.
//               * The PMU counts: instructions (retire), cycles, and the events
//               generated here: 1 trap taken, 2 interrupt taken, 3 CSR/system
//               operation prepared, 4 SFENCE.VMA issued, 5 debug halt. Events of other
//               subsystems enter on `event`. The CSR file reads and writes
//               mcycle/minstret/mhpmcounter through the PMU and keeps the mhpmevent
//               selectors.
// Interface   : head service / CSR ops / trap / interrupt / redirect, retire, PMP +
//               context out, debug command, quiesce, perf events, rename publish (FS
//               dirty).
// Note        : irqv, irqb 宣告了沒用(not use); boot_pc 接了 tile 的 boot_pc_o 但沒往外送
//               PMU event 4 (SFENCE.VMA), 5 (debug halt) 這邊還沒產生, halt 那個
//               else if 有 && 1'b0 等於關掉
// =====================================================================
module neo_system #(
    parameter bit ENABLE_FP = 0
) (
    // ========== Clock / Reset ==========
    input  logic                                                clk_i,
    input  logic                                                rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_quiescent_o,
    output logic                                                init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t                  ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_flush_ack_o,

    // ========== Head Service / CSR Ops ==========
    input  logic                                                head_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_req_t               head_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                head_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                head_done_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t               head_done_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                head_done_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                csr_operation_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_scalar_exec_t            csr_operation_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                csr_operation_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                csr_result_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_result_t                 csr_result_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                csr_result_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                csr_prepared_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_completion_t             csr_prepared_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                csr_prepared_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== Trap / Interrupt / Redirect ==========
    input  logic                                                trap_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_trap_t                   trap_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                trap_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                interrupt_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_interrupt_t              interrupt_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                interrupt_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                trap_done_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t               trap_done_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                                trap_done_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                                redirect_valid_o,
    output neo_contract_types_pkg::neo_redirect_t               redirect_bits_o,
    input  logic                                                redirect_ready_i,
    // ========== Retire / Context / PMP ==========
    input  logic                                                retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t                 retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_context_t                context_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [63:0]                                         pmp_config_o[0:neo_contract_types_pkg::NEO_HARTS*80-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        run_mask_o,
    // ========== SFENCE Invalidate ==========
    output logic                                                invalidate_valid_o,
    output neo_contract_types_pkg::neo_translation_invalidate_t invalidate_bits_o,
    input  logic                                                invalidate_ready_i,
    input  logic                                                invalidated_valid_i,
    input  neo_contract_types_pkg::neo_order_rsp_t              invalidated_bits_i,
    output logic                                                invalidated_ready_o,
    // ========== Config / IRQ / Debug ==========
    input  neo_contract_types_pkg::neo_control_t                configuration_i,
    input  neo_contract_types_pkg::neo_irq_t                    irq_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [63:0]                                         time_value_i,
    input  logic                                                debug_command_valid_i,
    input  neo_contract_types_pkg::neo_debug_cmd_t              debug_command_bits_i,
    output logic                                                debug_command_ready_o,
    output logic                                                debug_response_valid_o,
    output neo_contract_types_pkg::neo_debug_rsp_t              debug_response_bits_o,
    input  logic                                                debug_response_ready_i,
    // ========== Quiesce / Perf / Publish ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        quiescent_o,
    input  logic                                                event_valid_i[0:31],
    input  neo_contract_types_pkg::neo_perf_event_t             event_bits_i[0:31],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        subsystem_quiescent_i,                                        //other subsystems
    input  logic                                                publish_valid_i[0:1],
    input  neo_contract_types_pkg::neo_rename_publish_t         publish_bits_i[0:1],
    output logic [63:0]                                         interrupt_pending_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        wfi_wake_o
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // ========== Signals ==========
    logic [NEO_HARTS-1:0] halt_request;
    logic [NEO_HARTS-1:0] halted;
    logic [NEO_HARTS-1:0] eff_quiesce;                //ctrl | quiesce | halt
    logic                 csr_init;
    logic                 irq_init;
    logic                 dbg_init;
    logic                 pmu_init;
    logic                 tile_init;
    logic [NEO_HARTS-1:0] csr_quiet;
    logic [NEO_HARTS-1:0] irq_quiet;
    logic [NEO_HARTS-1:0] dbg_quiet;
    logic [NEO_HARTS-1:0] pmu_quiet;
    logic [NEO_HARTS-1:0] tile_quiet;
    logic [NEO_HARTS-1:0] csr_ack;
    neo_context_t         csr_ctx[0:NEO_HARTS-1];
    neo_irq_control_t     irq_ctl[0:NEO_HARTS-1];
    neo_perf_control_t    perf[0:NEO_HARTS-1];
    logic [63:0]          soc_hart_id[0:NEO_HARTS-1];

    logic [63:0]          counters[0:NEO_HARTS*32-1];
    logic [31:0]          counter_overflow[0:NEO_HARTS-1];
    logic                 cw_v;
    logic                 cw_r;
    logic                 cwd_v;
    logic                 cwd_r;
    neo_counter_req_t     cw_b;
    neo_counter_rsp_t     cwd_b;
    logic [63:0]          local_q[0:NEO_HARTS-1];          //bit0才有用,其他tie 1
    logic [63:0]          boot_pc[0:NEO_HARTS-1];          //tile出來沒用到
    logic                 pmu_ev_v[0:31];
    neo_perf_event_t      pmu_ev_b[0:31];
    logic                 trap_event[0:NEO_HARTS-1];
    logic                 prepared_event[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] quiet_agg;
    logic                 fp_write[0:1][0:3];         //uop writes fpr
    logic                 vec_fp[0:1][0:3];           //vector fp op
    logic [NEO_HARTS-1:0] fp_dirty;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) soc_hart_id[h] = configuration_i.hart_id[h];
    end

    assign eff_quiesce = ctrl_quiesce_req_i | quiesce_req_i | halt_request;

    // ========== FS Dirty ==========
    // mstatus.FS goes Dirty when a hart renames an instruction that writes an FP register
    always_comb begin
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                fp_write[p][n] = publish_bits_i[p].new_dst[n*8].valid && publish_bits_i[p].new_dst[n*8].file == NEO_REGFILE_FPR;
                vec_fp[p][n]   = publish_bits_i[p].uops[n].fu == NEO_FU_VEC && publish_bits_i[p].uops[n].insn[6:0] == 7'h57 &&
                    publish_bits_i[p].uops[n].insn[14:12] inside {3'd1, 3'd5};
            end
    end

    always_comb begin
        fp_dirty = '0;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                if(publish_valid_i[p] && n < int'(publish_bits_i[p].count) && !publish_bits_i[p].fault[n].valid &&
                   (fp_write[p][n] || vec_fp[p][n])) fp_dirty[publish_bits_i[p].uops[n].id.arch.hart] = 1;
    end

    // ========== CSR File ==========
    neo_csr_file #(
        .ENABLE_FP (ENABLE_FP)
    ) u_csr (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i      (eff_quiesce),
        .ctrl_quiescent_o        (csr_quiet),
        .init_done_o             (csr_init),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o        (csr_ack),
        .head_valid_i,
        .head_bits_i,
        .head_ready_o,
        .operation_valid_i       (csr_operation_valid_i),
        .operation_bits_i        (csr_operation_bits_i),
        .operation_ready_o       (csr_operation_ready_o),
        .done_valid_o            (head_done_valid_o),
        .done_bits_o             (head_done_bits_o),
        .done_ready_i            (head_done_ready_i),
        .trap_valid_i,
        .trap_bits_i,
        .trap_ready_o,
        .context_o               (csr_ctx),
        .retire_valid_i,
        .retire_bits_i,
        .invalidate_valid_o,
        .invalidate_bits_o,
        .invalidate_ready_i,
        .invalidated_valid_i,
        .invalidated_bits_i,
        .invalidated_ready_o,
        .fence_i_valid_o         (),
        .fence_i_bits_o          (),
        .fence_i_ready_i         (1'b1),
        .fence_i_done_valid_i    (1'b0),
        .fence_i_done_bits_i     ('0),
        .fence_i_done_ready_o    (),
        .result_valid_o          (csr_result_valid_o),
        .result_bits_o           (csr_result_bits_o),
        .result_ready_i          (csr_result_ready_i),
        .pmp_config_o,
        .trap_done_valid_o,
        .trap_done_bits_o,
        .trap_done_ready_i,
        .irq_control_o           (irq_ctl),
        .perf_control_o          (perf),
        .counter_i               (counters),
        .counter_write_valid_o   (cw_v),
        .counter_write_bits_o    (cw_b),
        .counter_write_ready_i   (cw_r),
        .counter_written_valid_i (cwd_v),
        .counter_written_bits_i  (cwd_b),
        .counter_written_ready_o (cwd_r),
        .hart_id_i               (soc_hart_id),
        .counter_overflow_i      (counter_overflow),
        .time_value_i,
        .store_empty_i    ('1),                   //先寫死
        .fp_dirty_i       (fp_dirty),
        .prepared_valid_o (csr_prepared_valid_o),
        .prepared_bits_o  (csr_prepared_bits_o),
        .prepared_ready_i (csr_prepared_ready_i),
        .irq_i
    );

    // ========== Interrupt ==========
    neo_interrupt_ctrl u_irq (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i (eff_quiesce),
        .ctrl_quiescent_o   (irq_quiet),
        .init_done_o        (irq_init),
        .interrupt_pending_o,
        .wfi_wake_o,
        .irq_i,
        .context_i          (csr_ctx),
        .interrupt_valid_o  (interrupt_valid_o),
        .interrupt_bits_o   (interrupt_bits_o),
        .interrupt_ready_i  (interrupt_ready_i),
        .irq_control_i      (irq_ctl)
    );

    // ========== Debug ==========
    neo_debug_ctrl u_dbg (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i (ctrl_quiesce_req_i), //debug不吃halt
        .ctrl_quiescent_o   (dbg_quiet),
        .init_done_o        (dbg_init),
        .command_valid_i    (debug_command_valid_i),
        .command_bits_i     (debug_command_bits_i),
        .command_ready_o    (debug_command_ready_o),
        .response_valid_o   (debug_response_valid_o),
        .response_bits_o    (debug_response_bits_o),
        .response_ready_i   (debug_response_ready_i),
        .redirect_valid_o,
        .redirect_bits_o,
        .redirect_ready_i,
        .halt_request_o     (halt_request),
        .halted_i           (halted)
    );

    // ========== PMU Events ==========
    // events generated inside the subsystem (cycle and retire counting is built into the PMU)
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            trap_event[h]     = trap_valid_i[h] && trap_ready_o[h];
            prepared_event[h] = csr_prepared_valid_o[h] && csr_prepared_ready_i[h];
        end
    end

    // lane 28+h: per-hart internal events, one event id per cycle in priority order
    always_comb begin
        for (int e = 0; e < 32; e++) pmu_ev_v[e] = event_valid_i[e];
        for (int h = 0; h < NEO_HARTS; h++) pmu_ev_v[28+h] = trap_event[h] || prepared_event[h];
    end

    //1 trap, 2 interrupt, 3 csr prepared. event 5 還沒做
    always_comb begin
        for (int e = 0; e < 32; e++) pmu_ev_b[e] = event_bits_i[e];
        for (int h = 0; h < NEO_HARTS; h++) begin
            pmu_ev_b[28+h]           = '0;
            pmu_ev_b[28+h].hart      = 2'(h);
            pmu_ev_b[28+h].increment = 8'd1;
            if(trap_event[h])          pmu_ev_b[28+h].event_id = (trap_bits_i[h].is_interrupt)? 12'd2 : 12'd1;
            else if(prepared_event[h]) pmu_ev_b[28+h].event_id = 12'd3;
        end
    end

    // ========== PMU ==========
    neo_pmu u_pmu (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i      (eff_quiesce),
        .ctrl_quiescent_o        (pmu_quiet),
        .init_done_o             (pmu_init),
        .event_valid_i           (pmu_ev_v),
        .event_bits_i            (pmu_ev_b),
        .retire_valid_i,
        .retire_bits_i,
        .counter_o               (counters),
        .configuration_i         (perf),
        .counter_write_valid_i   (cw_v),
        .counter_write_bits_i    (cw_b),
        .counter_write_ready_o   (cw_r),
        .counter_written_valid_o (cwd_v),
        .counter_written_bits_o  (cwd_b),
        .counter_written_ready_i (cwd_r),
        .context_i               (csr_ctx),
        .overflow_o              (counter_overflow)
    );

    assign quiet_agg = csr_quiet & irq_quiet & pmu_quiet & subsystem_quiescent_i;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            local_q[h]    = '1;
            local_q[h][0] = quiet_agg[h];
        end
    end

    // ========== Tile Ctrl ==========
    neo_tile_ctrl u_tile (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o  (tile_quiet),
        .init_done_o       (tile_init),
        .configuration_i,
        .quiesce_req_i     (quiesce_req_i | halt_request),
        .local_quiescent_i (local_q),
        .quiescent_o,
        .run_mask_o,
        .boot_pc_o         (boot_pc)
    );

    // ========== Outputs ==========
    assign halted = halt_request & quiescent_o; //quiesce到了才算halted
    for (genvar h = 0; h < NEO_HARTS; h++) assign context_o[h] = csr_ctx[h];
    assign init_done_o      = csr_init & irq_init & dbg_init & pmu_init & tile_init;
    assign ctrl_quiescent_o = csr_quiet & irq_quiet & dbg_quiet & pmu_quiet & tile_quiet;
    assign ctrl_flush_ack_o = csr_ack;

endmodule
