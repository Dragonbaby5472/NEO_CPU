// =====================================================================
// File        : neo_retirement.sv
// Author      : Neo Tsai
// Description : Retirement wrapper: ROB (neo_rob) plus commit (neo_commit). The ROB
//               tracks publish / completion and hands the head windows to commit,
//               commit decides what retires and talks to the head service, traps,
//               interrupts and redirects. Init / flush ack / quiescent are the AND of
//               both.
// Interface   : rename publish, completion lanes (NCP), head service, interrupt, trap,
//               redirect, CSR configuration.
// =====================================================================
module neo_retirement #(parameter int NCP = 16) (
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

    // ========== ROB Side (publish / complete) ==========
    output neo_contract_types_pkg::neo_rob_slot_t        window_o[0:31],
    input  logic                                         publish_valid_i[0:1],
    input  neo_contract_types_pkg::neo_rename_publish_t  publish_bits_i[0:1],
    input  logic                                         complete_valid_i[0:NCP-1],
    input  neo_contract_types_pkg::neo_completion_t      complete_bits_i[0:NCP-1],
    output logic                                         complete_ready_o[0:NCP-1],
    // ========== Commit Side ==========
    output logic                                         retire_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_retire_t          retire_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_req_t        head_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         head_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         head_done_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_rsp_t        head_done_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_done_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         interrupt_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_interrupt_t       interrupt_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         interrupt_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         trap_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_trap_t            trap_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         trap_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         trap_done_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_rsp_t        trap_done_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         trap_done_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         redirect_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_redirect_t        redirect_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         redirect_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_control_t         configuration_i,                                            //csr
    input  logic [63:0]                                  interrupt_pending_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] wfi_retire_o,
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] hold_valid_i,                                               //hold redirect per hart
    input  neo_contract_types_pkg::neo_redirect_t        hold_i[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;

    // ========== Signals ==========
    neo_head_window_t     heads[0:NEO_HARTS-1]; //rob->commit
    logic                 init_rob;
    logic                 init_commit;
    logic [NEO_HARTS-1:0] rob_ack;
    logic [NEO_HARTS-1:0] commit_ack;
    logic [NEO_HARTS-1:0] rob_quiet;
    logic [NEO_HARTS-1:0] commit_quiet;

    // ========== ROB ==========
    neo_rob #(
        .NCP (NCP)
    ) u_rob (
        .clk_i,
        .rst_ni,
        .init_done_o      (init_rob),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o (rob_ack),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o (rob_quiet),
        .window_o,
        .publish_valid_i,
        .publish_bits_i,
        .complete_valid_i,
        .complete_ready_o,
        .complete_bits_i,
        .heads_o          (heads),
        .retire_valid_i   (retire_valid_o),
        .retire_bits_i    (retire_bits_o)
    );

    // ========== Commit ==========
    neo_commit u_commit (
        .clk_i,
        .rst_ni,
        .init_done_o          (init_commit),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o     (commit_ack),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o     (commit_quiet),
        .configuration_i,
        .heads_i              (heads),
        .wfi_retire_o,
        .retire_valid_o,
        .retire_bits_o,
        .head_service_valid_o (head_valid_o),
        .head_service_ready_i (head_ready_i),
        .head_service_bits_o  (head_bits_o),
        .interrupt_pending_i,
        .head_done_valid_i,
        .head_done_ready_o,
        .head_done_bits_i,
        .interrupt_valid_i,
        .interrupt_ready_o,
        .interrupt_bits_i,
        .trap_valid_o,
        .trap_ready_i,
        .trap_bits_o,
        .trap_done_valid_i,
        .trap_done_ready_o,
        .trap_done_bits_i,
        .redirect_valid_o,
        .redirect_ready_i,
        .redirect_bits_o,
        .hold_valid_i,
        .hold_i
    );
    //兩個都好才算
    assign init_done_o      = init_rob && init_commit;
    assign ctrl_flush_ack_o = rob_ack & commit_ack;
    assign ctrl_quiescent_o = rob_quiet & commit_quiet;
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_retirement_checks.svh"
`endif
`endif

endmodule
