// =====================================================================
// File        : neo_result_pipe.sv
// Author      : Neo Tsai
// Description : Result pipeline of STAGES registers with valid / ready per stage;
//               marks results killed by a flush as CANCELED and reports per-hart
//               occupancy.
// Interface   : one result in, one result out after STAGES register stages; per-hart
//               occupied / flush-blocked.
// Note        : Only valid_q is reset.
//               A killed result is marked CANCELED between stages, never
//               dropped.
// =====================================================================
module neo_result_pipe #(
    parameter int STAGES = 1
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,

    // ========== In ==========
    input  logic                                         valid_i,
    output logic                                         ready_o,
    input  neo_contract_types_pkg::neo_result_t          bits_i,

    // ========== Out ==========
    output logic                                         valid_o,
    input  logic                                         ready_i,
    output neo_contract_types_pkg::neo_result_t          bits_o,

    // ========== Occupied / Blocked ==========
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] occupied_o,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_blocked_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    logic [STAGES-1:0] valid_q;
    logic [STAGES-1:0] ready;
    logic [STAGES-1:0] dead;
    neo_result_t       data_q[0:STAGES-1];

    // stage moves when it is empty or the next one moves
    always_comb begin
        ready[STAGES-1] = !valid_q[STAGES-1] || ready_i;
        for (int s = STAGES - 2; s >= 0; s--) ready[s] = !valid_q[s] || ready[s+1];
    end

    always_comb begin
        for (int s = 0; s < STAGES; s++)
            dead[s] = killed(data_q[s].id.arch, flush_i[data_q[s].id.arch.hart], flush_valid_i[data_q[s].id.arch.hart]);
    end

    assign ready_o = ready[0];
    assign valid_o = valid_q[STAGES-1];
    assign bits_o  = (valid_o)? data_q[STAGES-1] : '0;

    always_comb begin
        occupied_o = '0;
        for (int s = 0; s < STAGES; s++) if(valid_q[s]) occupied_o[data_q[s].id.arch.hart] = 1'b1;
    end

    always_comb begin
        flush_blocked_o = '0;
        for (int s = 0; s < STAGES; s++)
            if(valid_q[s] && data_q[s].status != NEO_STATUS_CANCELED && dead[s])
                flush_blocked_o[data_q[s].id.arch.hart] = 1'b1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) valid_q <= '0;
        else begin
            if(ready[0]) valid_q[0] <= valid_i;
            for (int s = 1; s < STAGES; s++) if(ready[s]) valid_q[s] <= valid_q[s-1];
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && ready[0] && valid_i) data_q[0] <= bits_i;
        for (int s = 1; s < STAGES; s++) begin
            if(rst_ni && ready[s] && valid_q[s-1]) data_q[s] <= data_q[s-1];
            if(rst_ni && ready[s] && valid_q[s-1] && dead[s-1]) begin
                data_q[s].status      <= NEO_STATUS_CANCELED;
                data_q[s].byte_enable <= '0;
            end
        end
    end
`ifndef SYNTHESIS
    initial assert (STAGES > 0);
    assert
        property (@(posedge clk_i) disable iff (!rst_ni) valid_o && !ready_i |=> valid_o && $stable(bits_o));
`endif

endmodule
