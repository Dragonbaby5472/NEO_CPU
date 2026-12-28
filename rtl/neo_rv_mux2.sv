// =====================================================================
// File        : neo_rv_mux2.sv
// Author      : Neo Tsai
// Description : Two-input valid/ready merge. Input A wins when both offer, but a
//               stalled selection stays locked until it is accepted so the output
//               payload never changes under a pending valid.
// Interface   : two RV inputs (A, B), one RV output.
// Note        : With ROUND_ROBIN = 0, A has fixed priority.
// =====================================================================
module neo_rv_mux2 #(
    parameter type T          = logic,
    parameter bit ROUND_ROBIN = 0
) (
    // ========== Clock / Reset ==========
    input  logic clk_i,
    input  logic rst_ni,

    // ========== Input A ==========
    input  logic a_valid_i,
    output logic a_ready_o,
    input  T     a_bits_i,

    // ========== Input B ==========
    input  logic b_valid_i,
    output logic b_ready_o,
    input  T     b_bits_i,

    // ========== Output ==========
    output logic valid_o,
    input  logic ready_i,
    output T     bits_o
);

    logic lock_q;
    logic sel_q;
    logic rr_q;
    wire sel = lock_q ? sel_q : (b_valid_i && (!a_valid_i || (ROUND_ROBIN && rr_q)));

    always_comb begin
        valid_o   = (sel)? b_valid_i : a_valid_i;
        bits_o    = (sel)? b_bits_i : a_bits_i;
        a_ready_o = !sel && ready_i;
        b_ready_o = sel && ready_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            lock_q <= 0;
            sel_q  <= 0;
            rr_q   <= 0;
        end
        else begin
            lock_q <= valid_o && !ready_i; //沒收走就鎖住
            sel_q  <= sel;
            if(valid_o && ready_i) rr_q <= !sel;
        end
    end

endmodule
