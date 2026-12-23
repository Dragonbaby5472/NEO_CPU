// =====================================================================
// File        : neo_memory_result_router.sv
// Author      : Neo Tsai
// Description : Per-hart memory/CSR results plus (source 4) the FP cluster, into
//               writeback source 0 of each physical cluster. Held offers remain owned
//               by this router across flush and are killed at the WB boundary. An
//               empty lane passes the chosen result through on the same edge
//               (cut-through) and registers it only when writeback does not take it.
// Interface   : NSRC result sources (0..3 per hart, 4 FP cluster) in, one writeback
//               source per cluster out (cut-through).
// Note        : The target cluster is dst.index[8:7], else rob_slot[1:0]
//               (DSTLESS_SLOT) or the hart.
// =====================================================================
module neo_memory_result_router #(
    parameter int NSRC = 5
) (
    // ========== Clock / Reset ==========
    input  logic                                     clk_i,
    input  logic                                     rst_ni,

    // ========== Sources ==========
    input  logic                                     valid_i[0:NSRC-1],
    output logic                                     ready_o[0:NSRC-1],
    input  neo_contract_types_pkg::neo_result_t      bits_i[0:NSRC-1],

    // ========== Cluster Outputs ==========
    output wire                                      valid_o[0:3],
    input  logic                                     ready_i[0:3],
    output wire neo_contract_types_pkg::neo_result_t bits_o[0:3]
);
    // DSTLESS_SLOT (2026-12-11): result without int dst (FP load, store) goes to cluster rob_slot[1:0], same as FP result.
    // Before this, all FP loads of hart 0 used only cluster 0 writeback, and the load unit had no FP credit 40% of cycles.

    import neo_contract_types_pkg::*;

    localparam int SOURCE_IDX_W = (NSRC > 1)? $clog2(NSRC) : 1;

    logic        v_q[0:3];
    neo_result_t q[0:3];
    logic [2:0]  rr_q[0:3];
    logic        open_[0:3];        // lane can take a new one
    logic [1:0]  target[0:NSRC-1];
    int          chosen[0:3];       // -1 = none

    // ========== Pick ==========
    always_comb begin
        for (int p = 0; p < NSRC; p++)
            target[p] = (bits_i[p].dst.valid)? bits_i[p].dst.index[8:7] : bits_i[p].id.arch.rob_slot[1:0];
    end

    always_comb begin
        for (int c = 0; c < 4; c++) open_[c] = !v_q[c] || ready_i[c];
    end

    //from the last offset to the first, so small offset wins
    always_comb begin
        int p;
        p = 0;
        for (int c = 0; c < 4; c++) begin
            chosen[c] = -1;
            for (int off = NSRC - 1; off >= 0; off--) begin
                p = (int'(rr_q[c]) + off) % NSRC;
                if(open_[c] && valid_i[p[SOURCE_IDX_W-1:0]] && target[p[SOURCE_IDX_W-1:0]] == 2'(c)) chosen[c] = p;
            end
        end
    end

    always_comb begin
        for (int p = 0; p < NSRC; p++) begin
            ready_o[p] = 0;
            for (int c = 0; c < 4; c++) if(chosen[c] == p) ready_o[p] = 1;
        end
    end

    // ========== Output ==========
    // lane empty : pass through in the same cycle
    for (genvar c = 0; c < 4; c++) begin
        assign valid_o[c] = v_q[c] || chosen[c] >= 0;
        assign bits_o[c]  = (v_q[c])? q[c] : chosen[c] >= 0 ? bits_i[chosen[c][SOURCE_IDX_W-1:0]] : '0;
    end

    //save it only when writeback does not take it
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < 4; c++) v_q[c] <= 0;
        else
            for (int c = 0; c < 4; c++) if(open_[c]) v_q[c] <= chosen[c] >= 0 && (v_q[c] || !ready_i[c]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < 4; c++) q[c] <= '0;
        else
            for (int c = 0; c < 4; c++)
                if(open_[c] && chosen[c] >= 0) q[c] <= bits_i[chosen[c][SOURCE_IDX_W-1:0]];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int c = 0; c < 4; c++) rr_q[c] <= 0;
        else
            for (int c = 0; c < 4; c++) if(open_[c] && chosen[c] >= 0) rr_q[c] <= 3'(chosen[c] + 1);
    end

endmodule
