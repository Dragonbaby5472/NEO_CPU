// =====================================================================
// File        : neo_rv_fifo.sv
// Author      : Neo Tsai
// Description : Registered storage, no combinational downstream-ready path.
//               FALL_THROUGH = 0: no fall-through. FALL_THROUGH = 1: an entry pushed
//               into an empty FIFO is offered on the pop side in the same cycle
//               (push_valid_i -> pop_valid_o path).
// Interface   : one push port, one pop port, count.
// Note        : data_q is not reset.
//               count_o is left unconnected by many instances.
// =====================================================================
module neo_rv_fifo #(
    parameter int WIDTH        = 1,
    parameter int DEPTH        = 2,
    parameter bit FALL_THROUGH = 0,
    localparam int PTR_W = (DEPTH > 1)? $clog2(DEPTH) : 1,
    localparam int COUNT_W = $clog2(DEPTH + 1) //0~DEPTH
) (
    // ========== Clock / Reset ==========
    input  logic               clk_i,
    input  logic               rst_ni,

    // ========== Push ==========
    input  logic               push_valid_i,
    output logic               push_ready_o,
    input  logic [WIDTH-1:0]   push_bits_i,

    // ========== Pop ==========
    output logic               pop_valid_o,
    input  logic               pop_ready_i,
    output logic [WIDTH-1:0]   pop_bits_o,

    // ========== Count ==========
    output logic [COUNT_W-1:0] count_o
);
    logic [WIDTH-1:0]   data_q[0:DEPTH-1];
    logic [PTR_W-1:0]   read_q;
    logic [PTR_W-1:0]   write_q;
    logic [COUNT_W-1:0] count_q;
    logic               push;
    logic               pop;

    assign push_ready_o = count_q < DEPTH;
    assign pop_valid_o  = count_q != 0 || (FALL_THROUGH && push_valid_i);
    assign count_o      = count_q;
    assign push         = push_valid_i && push_ready_o;
    assign pop          = pop_valid_o && pop_ready_i;

    // FALL_THROUGH : empty fifo gives the input directly, it is still written
    assign pop_bits_o = (count_q != 0)? data_q[read_q] : (FALL_THROUGH && push_valid_i ? push_bits_i : '0);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   write_q <= '0;
        else if(push) write_q <= (write_q == DEPTH - 1)? '0 : write_q + 1'b1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)  read_q <= '0;
        else if(pop) read_q <= (read_q == DEPTH - 1)? '0 : read_q + 1'b1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)           count_q <= '0;
        else if(push && !pop) count_q <= count_q + 1'b1;
        else if(!push && pop) count_q <= count_q - 1'b1;
    end

    // data不用reset
    always_ff @(posedge clk_i) begin
        if(rst_ni && push) data_q[write_q] <= push_bits_i;
    end
`ifndef SYNTHESIS
    initial
        assert (WIDTH > 0 && DEPTH > 0)
        else $fatal(1, "invalid FIFO geometry");
    assert property (@(posedge clk_i) disable iff (!rst_ni) count_q <= DEPTH);
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        pop_valid_o && !pop_ready_i |=> pop_valid_o && $stable(pop_bits_o));
`endif

endmodule
