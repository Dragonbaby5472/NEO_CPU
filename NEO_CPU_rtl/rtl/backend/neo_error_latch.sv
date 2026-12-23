// =====================================================================
// File        : neo_error_latch.sv
// Author      : Neo Tsai
// Description : Reset-only first-error record. Every event is counted,
//               including simultaneous sources.
// Interface   : fatal_error_o keeps the first error until reset (lowest
//               lane wins in the same cycle). It is a level output, so it
//               cannot be lost when the SoC is temporarily busy.
//               fatal_count_o saturates at 16'hffff.
// =====================================================================
module neo_error_latch #(
    parameter int LANES = 9
) (
    input  logic                                       clk_i,
    input  logic                                       rst_ni,

    input  logic                                       event_valid_i[0:LANES-1],
    input  neo_contract_types_pkg::neo_machine_error_t event_bits_i[0:LANES-1],
    output neo_contract_types_pkg::neo_machine_error_t fatal_error_o,
    output logic [15:0]                                fatal_count_o
);

    import neo_contract_types_pkg::*;

    localparam int LANE_W = (LANES > 1)? $clog2(LANES) : 1; // lane index width

    int count; //errors this cycle
    int first; //first lane with error, -1 = none
    int total;

    // ========== Find ==========
    always_comb begin
        count = 0;
        for (int p = 0; p < LANES; p++) if(event_valid_i[p]) count++;
    end

    always_comb begin
        first = -1;
        for (int p = LANES-1; p >= 0; p--) if(event_valid_i[p]) first = p;
    end

    assign total = int'(fatal_count_o) + count;

    // ========== Error Record ==========
    // latched, ignore the rest until reset
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) fatal_error_o <= '0;
        else if(first >= 0 && !fatal_error_o.valid) begin
            fatal_error_o       <= event_bits_i[first[LANE_W-1:0]];
            fatal_error_o.valid <= 1;
        end
    end

    // stop at ffff 數到就停住
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)         fatal_count_o <= 0;
        else if(count != 0) fatal_count_o <= (total >= 65535)? 16'hffff : 16'(total);
    end

endmodule
