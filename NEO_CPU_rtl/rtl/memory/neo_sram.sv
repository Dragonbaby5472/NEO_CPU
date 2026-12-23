// =====================================================================
// File        : neo_sram.sv
// Author      : Neo Tsai
// Description : Behavioral SRAM models. Two modules: neo_sram_sp (single port)
//               and neo_sram_1r1w (one read port, one write port).
//               Clocked read: data comes one cycle after the address and holds
//               until the next read. Contents are not reset.
// Interface   : neo_sram_sp: enable / write / addr / data / byte enable, data out.
//               neo_sram_1r1w: read / write enables with separate addresses.
// Note        : Replace these two modules with your own memories for
//               implementation.
//               Do not read and write the same word in one cycle.
// =====================================================================

// =====================================================================
// Module: neo_sram_sp
// Single-port SRAM: one read or one write per cycle, read data one cycle later.
// =====================================================================
module neo_sram_sp #(
    parameter int WORDS    = 512,
    parameter int DATA_W   = 64,
    parameter int WE_GRAIN = 8,  // data bits per write-enable bit (1: per-bit enables)
    localparam int AW = $clog2(WORDS),
    localparam int BE_W = (DATA_W + WE_GRAIN - 1) / WE_GRAIN  // last enable may cover a partial group
) (
    input  logic              clk_i,
    input  logic              enable_i,
    input  logic              write_i,
    input  logic [AW-1:0]     addr_i,
    input  logic [DATA_W-1:0] data_i,
    input  logic [BE_W-1:0]   byte_enable_i,
    output logic [DATA_W-1:0] data_o
);

    logic [DATA_W-1:0] memory[0:WORDS-1];

    always_ff @(posedge clk_i) begin
        if(enable_i && !write_i) data_o <= memory[addr_i];
    end

    always_ff @(posedge clk_i) begin
        if(enable_i && write_i)
            for (int i = 0; i < DATA_W; i++)
                if(byte_enable_i[i/WE_GRAIN]) memory[addr_i][i] <= data_i[i];
    end

endmodule

// =====================================================================
// Module: neo_sram_1r1w
// One read and one write per cycle, same clock.
// =====================================================================
module neo_sram_1r1w #(
    parameter int WORDS    = 32,
    parameter int DATA_W   = 256,
    parameter int WE_GRAIN = 8,  // data bits per write-enable bit (1: per-bit enables)
    localparam int AW = $clog2(WORDS),
    localparam int BE_W = (DATA_W + WE_GRAIN - 1) / WE_GRAIN  // last enable may cover a partial group
) (
    input  logic              clk_i,
    input  logic              read_i,
    input  logic              write_i,
    input  logic [AW-1:0]     read_addr_i,
    input  logic [AW-1:0]     write_addr_i,
    input  logic [DATA_W-1:0] data_i,
    input  logic [BE_W-1:0]   byte_enable_i,
    output logic [DATA_W-1:0] data_o
);

    logic [DATA_W-1:0] memory[0:WORDS-1];

    always_ff @(posedge clk_i) begin
        if(read_i) data_o <= memory[read_addr_i];
    end

    always_ff @(posedge clk_i) begin
        if(write_i)
            for (int i = 0; i < DATA_W; i++)
                if(byte_enable_i[i/WE_GRAIN]) memory[write_addr_i][i] <= data_i[i];
    end

endmodule
