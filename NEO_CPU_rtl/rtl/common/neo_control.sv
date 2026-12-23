// =====================================================================
// File        : neo_control.sv
// Author      : Neo Tsai
// Description : All RTL blocks use these helpers; reset deassertion is synchronized
//               upstream.
//               Two modules: neo_init_guard (two-flop release after reset) and
//               neo_flush_ack (registered flush acknowledgment per hart).
// Interface   : neo_init_guard: clock / reset in, init_done out. neo_flush_ack: flush
//               valid / blocked / transaction per hart in, ack per hart out.
// Note        : With TRACK_TRANSACTION = 0 the transaction inputs are
//               ignored; most instances leave them unconnected.
// =====================================================================

// =====================================================================
// Module: neo_init_guard
// init_done_o rises two cycles after reset is released.
// =====================================================================
module neo_init_guard (
    input  logic clk_i,
    input  logic rst_ni,

    output logic init_done_o
);

    logic [1:0] release_q;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) release_q <= '0;
        else release_q <= {release_q[0], 1'b1}; //2 cycle
    end
    assign init_done_o = release_q[1];
endmodule

// =====================================================================
// Module: neo_flush_ack
// ack_o goes high one cycle after a flush is valid and not blocked, and drops when the flush goes away.

// N = number of flush channels: the core's harts by default; the vector unit's leaves keep 4 hart slots (N=4).
// =====================================================================
module neo_flush_ack #(parameter bit TRACK_TRANSACTION = 0, parameter int N = neo_contract_types_pkg::NEO_HARTS) (
    input  logic               clk_i,
    input  logic               rst_ni,

    input  logic [N-1:0]       valid_i,
    input  logic [N-1:0]       blocked_i,
    input  logic [N-1:0][15:0] transaction_i,
    output logic [N-1:0]       ack_o
);

    logic [N-1:0] ack_q;
    logic [15:0]  transaction_q[0:N-1];
    for (genvar h = 0; h < N; h++)
        assign ack_o[h] = (TRACK_TRANSACTION)?
            (ack_q[h] && valid_i[h] && transaction_q[h] == transaction_i[h]) : ack_q[h];
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            ack_q <= '0;
            for (int h = 0; h < N; h++) transaction_q[h] <= 0;
        end
        else
            for (int h = 0; h < N; h++) begin
                if(!valid_i[h]) ack_q[h] <= 1'b0;
                else if(TRACK_TRANSACTION && transaction_q[h] != transaction_i[h]) begin
                    transaction_q[h] <= transaction_i[h];
                    ack_q[h]         <= !blocked_i[h];
                end
                else if(!blocked_i[h]) ack_q[h] <= 1'b1;
            end
    end

endmodule
