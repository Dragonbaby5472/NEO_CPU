// =====================================================================
// File        : neo_gpr_ready_table.sv
// Author      : Neo Tsai
// Description : GPR ready table of all 512 integer registers. Readiness metadata only;
//               scalar data remain in the four owning PRFs.
// Interface   : allocate (rename publish), wakeup / early wakeup from the clusters,
//               probe per cluster (dispatch).
// =====================================================================
module neo_gpr_ready_table #(
    parameter logic [3:0] EARLY_LANES = 4'b0111 //lane 3 not used
) (
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Allocate / Wakeup ==========
    input  logic                                         allocate_valid_i[0:7],
    input  neo_contract_types_pkg::neo_phys_ref_t        allocate_bits_i[0:7],
    input  logic                                         wake_valid_i[0:31],
    input  neo_contract_types_pkg::neo_wakeup_t          wake_bits_i[0:31],
    input  logic                                         early_valid_i[0:15],
    input  neo_contract_types_pkg::neo_phys_ref_t        early_i[0:15],
    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,
    // ========== Probe / Ready Out ==========
    input  neo_contract_types_pkg::neo_phys_ref_t        probe_i[0:3][0:15],
    output logic                                         ready_o[0:3][0:15],
    // every GPR's registered ready bit, for rename steering (a bit is cleared at publication, set by its wakeup)
    output logic [511:0]                                 ready_bits_o
);
    // 2026-12-01: the clusters' early wakeups (grant / multiplier lanes, one register after the cluster) also set a
    // register's ready bit, and a probe in the same cycle matches them, so a consumer that reaches its queue one to three
    // cycles after its producer's grant is ready on arrival instead of at the producer's writeback. A producer canceled
    // at its register read leaves a ready bit early: its consumer's register read finds the register not written,
    // cancels and waits for the writeback wakeup (which comes after that cancel), as for any speculative wakeup.

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    logic [511:0] ready_q;
    logic [15:0]  version_q[0:511]; //version 對不上就不算
    logic         wake_hit[0:31];   //wakeup is really used
    logic         early_hit[0:15];
    logic         alloc_hit[0:7];   //gpr allocated this cycle

    assign ready_bits_o = ready_q;

    // ========== Wakeup Check ==========
    //no cancel, no flush, version match
    always_comb begin
        for (int w = 0; w < 32; w++)
            wake_hit[w] = wake_valid_i[w] && !wake_bits_i[w].cancel &&
                !killed(wake_bits_i[w].producer.arch, flush_i[wake_bits_i[w].producer.arch.hart],
                        flush_valid_i[wake_bits_i[w].producer.arch.hart]) &&
                wake_bits_i[w].physical.valid && wake_bits_i[w].physical.file == NEO_REGFILE_GPR &&
                version_q[wake_bits_i[w].physical.index] == wake_bits_i[w].physical.version;
    end

    always_comb begin
        for (int e = 0; e < 16; e++)
            early_hit[e] = EARLY_LANES[e%4] && early_valid_i[e] && early_i[e].valid &&
                early_i[e].file == NEO_REGFILE_GPR && version_q[early_i[e].index] == early_i[e].version;
    end

    always_comb begin
        for (int a = 0; a < 8; a++)
            alloc_hit[a] = allocate_valid_i[a] && allocate_bits_i[a].valid && allocate_bits_i[a].file == NEO_REGFILE_GPR;
    end

    // ========== Ready Bits ==========
    //allocate must be last, it wins over wakeup 順序不能換
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < 512; i++) ready_q[i] <= i % 128 < 32; //0~31 of each cluster = boot mapping
        else begin
            for (int w = 0; w < 32; w++) if(wake_hit[w]) ready_q[wake_bits_i[w].physical.index] <= 1;
            for (int e = 0; e < 16; e++) if(early_hit[e]) ready_q[early_i[e].index] <= 1;
            for (int a = 0; a < 8; a++) if(alloc_hit[a]) ready_q[allocate_bits_i[a].index] <= 0;
        end
    end

    // ========== Version ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 512; i++) version_q[i] <= 16'd1;
        else
            for (int a = 0; a < 8; a++) if(alloc_hit[a]) version_q[allocate_bits_i[a].index] <= allocate_bits_i[a].version;
    end

    // ========== Probe ==========
    always_comb begin
        for (int c = 0; c < 4; c++)
            for (int p = 0; p < 16; p++) begin
                ready_o[c][p] = is_zero(probe_i[c][p]) ||
                    (probe_i[c][p].file == NEO_REGFILE_GPR && ready_q[probe_i[c][p].index] &&
                     version_q[probe_i[c][p].index] == probe_i[c][p].version);
                // early wakeup in same cycle also ok
                for (int e = 0; e < 16; e++)
                    if(EARLY_LANES[e%4] && early_valid_i[e] && early_i[e].file == NEO_REGFILE_GPR &&
                       same_phys(early_i[e], probe_i[c][p])) ready_o[c][p] = 1;
                // allocated this cycle, not ready yet
                for (int a = 0; a < 8; a++)
                    if(allocate_valid_i[a] && same_phys(allocate_bits_i[a], probe_i[c][p])) ready_o[c][p] = 0;
            end
    end

endmodule
