// =====================================================================
// File        : neo_vector_prf_array.sv
// Author      : Neo Tsai
// Description : Synchronous one-read/one-write bank. FPR instantiates two coherent
//               copies.
// Interface   : one read port, one byte-masked write port.
// Note        : 只支援 64x64 (FPR) 跟 32x256 (VR) 兩種
// =====================================================================
module neo_vector_prf_array #(
    parameter  int WORDS = 32,
                   WIDTH = 256,
        localparam int AW    = $clog2(WORDS)
) (
    // ========== Clock / Reset ==========
    input  logic               clk_i,
    input  logic               rst_ni,

    // ========== Read / Write ==========
    input  logic               read_i,
    input  logic               write_i,
    input  logic [AW-1:0]      raddr_i,
    input  logic [AW-1:0]      waddr_i,
    input  logic [WIDTH-1:0]   data_i,
    input  logic [WIDTH/8-1:0] mask_i,
    output logic [WIDTH-1:0]   data_o
);
    logic [WIDTH-1:0] data_q[0:WORDS-1];

    //behavior model
    always_ff @(posedge clk_i) begin
        if(read_i) data_o <= data_q[raddr_i];
        if(write_i)
            for (int b = 0; b < WIDTH / 8; b++) if(mask_i[b]) data_q[waddr_i][b*8+:8] <= data_i[b*8+:8];
    end
`ifndef SYNTHESIS
    initial
        assert ((WORDS == 32 && WIDTH == 256) || (WORDS == 64 && WIDTH == 64))
        else $fatal(1, "PRF array shape");
    assert
        property (@(posedge clk_i) disable iff (!rst_ni) !(read_i && write_i && raddr_i == waddr_i));
`endif

endmodule
