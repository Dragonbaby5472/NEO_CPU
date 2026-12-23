// =====================================================================
// File        : neo_tile_ctrl.sv
// Author      : Neo Tsai
// Description : Tile start-up and quiesce control. A hart runs (run_mask_o) only after
//               initialization, when it is enabled in the configuration and no quiesce
//               is requested for it; dropping run_mask_o stops upstream admission
//               first, and only then, once every local quiescent vector reads
//               all-ones, is the quiesce acknowledged (quiescent_o). Unused bits of
//               local_quiescent_i must be tied to 1. The hart resumes by itself when
//               the request is released and the hart is still enabled. boot_pc_o
//               follows the configuration; reset release is synchronized by the shared
//               initialization guard.
// Interface   : configuration (run mask / boot PC), per-hart quiesce request, local
//               quiescent vectors -> run_mask / quiescent / boot PC.
// Note        : local_quiescent_i 沒用到的bit要綁1
// =====================================================================
module neo_tile_ctrl (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Run / Quiesce ==========
    input  neo_contract_types_pkg::neo_control_t         configuration_i,
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] quiesce_req_i,
    input  logic [63:0]                                  local_quiescent_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] quiescent_o,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] run_mask_o,
    output logic [63:0]                                  boot_pc_o[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    logic [NEO_HARTS-1:0] run_q;                 //hart is running
    logic [NEO_HARTS-1:0] quiet_q;               //acked
    logic [63:0]          boot_q[0:NEO_HARTS-1]; //boot pc

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    // ========== Outputs ==========
    assign ctrl_quiescent_o = ctrl_quiesce_req_i; //nothing to wait here
    assign run_mask_o       = run_q;
    assign quiescent_o      = quiet_q;
    for (genvar h = 0; h < NEO_HARTS; h++) assign boot_pc_o[h] = boot_q[h];

    // ========== Run ==========
    //enabled and nobody ask it to stop
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) run_q <= 0;
        else        run_q <= configuration_i.run_mask[NEO_HARTS-1:0] & ~quiesce_req_i & ~ctrl_quiesce_req_i &
                             {NEO_HARTS{init_done_o}};
    end

    // ========== Quiescent Ack ==========
    //stop run first, then wait all blocks quiet
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) quiet_q <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                quiet_q[h] <= quiesce_req_i[h] && !run_q[h] && (&local_quiescent_i[h]);
    end

    // ========== Boot PC ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) boot_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) boot_q[h] <= configuration_i.boot_pc[h]; //照抄config
    end

endmodule
