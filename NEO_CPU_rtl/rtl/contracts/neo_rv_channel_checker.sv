// =====================================================================
// File        : neo_rv_channel_checker.sv
// Author      : Neo Tsai
// Description : Reusable safety checker. Requires an SVA-capable simulator/formal
//               tool. This workspace has not compiled or simulated this file.
// Interface   : valid / ready / bits of one channel (inputs only).
// Note        : Simulation / formal only; the instances sit under ifndef
//               SYNTHESIS.
// =====================================================================
module neo_rv_channel_checker #(
    parameter int WIDTH = 1
) (
    // ========== Clock / Reset ==========
    input logic             clk_i,
    input logic             rst_ni,

    // ========== Channel ==========
    input logic             valid_i,
    input logic             ready_i,
    input logic [WIDTH-1:0] bits_i
);

    // Flush is deliberately not a disable condition: drain stalled tokens.
    assert
        property (@(posedge clk_i) disable iff (!rst_ni) valid_i && !ready_i |=> valid_i && $stable(bits_i));
    assert property (@(posedge clk_i) disable iff (!rst_ni) !$isunknown({valid_i, ready_i}));
    assert property (@(posedge clk_i) disable iff (!rst_ni) valid_i |-> !$isunknown(bits_i));

endmodule
