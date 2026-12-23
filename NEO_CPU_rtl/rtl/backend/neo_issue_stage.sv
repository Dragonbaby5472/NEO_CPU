// =====================================================================
// File        : neo_issue_stage.sv
// Author      : Neo Tsai
// Description : Issue stage (D) between rename and the issue queues: one register per
//               issue-queue port, eight integer queues (two per cluster) and four FP
//               lanes. Rename routed every uop and took its issue-queue entry from the
//               queue's credit, so there is no ready: this stage only gives the long
//               wires from rename to the clusters a cycle. A uop of a flush cancels
//               here and never enters its queue (the queue's credit returns with its
//               next count).
// =====================================================================
module neo_issue_stage #(
    parameter int N = 12
) (
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,
    input  logic                                         issue_valid_i[0:N-1],
    input  neo_contract_types_pkg::neo_uop_t             issue_bits_i[0:N-1],
    output logic                                         valid_o[0:N-1],
    output neo_contract_types_pkg::neo_uop_t             bits_o[0:N-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] occupied_o                                      //per hart, for quiesce
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    logic     valid_q[0:N-1];
    neo_uop_t data_q[0:N-1];

    // ========== Output (flush filter) ==========
    always_comb begin
        occupied_o = 0;
        for (int p = 0; p < N; p++) begin
            valid_o[p] = valid_q[p] &&
                !killed_harts(data_q[p].id.arch, flush_i, flush_valid_i);
            bits_o[p] = data_q[p];
            if(valid_q[p]) occupied_o[data_q[p].id.arch.hart] = 1; // killed one still counts
        end
    end

    // ========== Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int p = 0; p < N; p++) valid_q[p] <= 0;
        else for (int p = 0; p < N; p++) valid_q[p] <= issue_valid_i[p];
    end
    always_ff @(posedge clk_i) for (int p = 0; p < N; p++) if(issue_valid_i[p]) data_q[p] <= issue_bits_i[p]; //data no reset

endmodule
