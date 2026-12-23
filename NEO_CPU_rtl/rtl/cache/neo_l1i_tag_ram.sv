// =====================================================================
// File        : neo_l1i_tag_ram.sv
// Author      : Neo Tsai
// Description : L1I tag RAM: SETS rows of WAYS tags, COPIES identical copies (one read
//               port each), one shared write of a single way.
//               Each copy is a row of 1R1W tiles with per-bit write enables
//               (SETS=64, WAYS=16, TAG_W=44: three 64x236 tiles per copy).
//               read_row_o[c] is the whole set named by read_set_i[c] in the cycle
//               after read_i[c]; it is not held across later reads. Valid bits are not
//               stored here (the cache flash-clears them in flops), contents are not
//               reset. The caller never reads a set in the cycle it is written
//               (checked in simulation).
// Interface   : COPIES read ports (set in, whole row out next cycle), one tag write
//               (set, way).
// =====================================================================
module neo_l1i_tag_ram #(
    parameter int SETS   = 64,
    parameter int WAYS   = 16,
    parameter int TAG_W  = 44,
    parameter int TILE_W = 236,
    parameter int COPIES = 2,
    localparam int SW = $clog2(SETS),
    localparam int WW = $clog2(WAYS)
) (
    // ========== Clock ==========
    input  logic                  clk_i,
    // ========== Read ==========
    input  logic                  read_i[0:COPIES-1],
    input  logic [SW-1:0]         read_set_i[0:COPIES-1],
    output logic [WAYS*TAG_W-1:0] read_row_o[0:COPIES-1],
    // ========== Write ==========
    input  logic                  write_i,
    input  logic [SW-1:0]         write_set_i,
    input  logic [WW-1:0]         write_way_i,
    input  logic [TAG_W-1:0]      write_tag_i
);

    localparam int ROW_W = WAYS * TAG_W;
    localparam int NT = (ROW_W + TILE_W - 1) / TILE_W; //tiles per copy

    logic [NT*TILE_W-1:0] wrow;
    logic [NT*TILE_W-1:0] wbit;

    // ========== Write Row / Bit Mask ==========
    always_comb begin
        wrow = '0;
        wbit = '0;
        for (int w = 0; w < WAYS; w++) begin
            wrow[w*TAG_W+:TAG_W] = write_tag_i;
            if(WW'(w) == write_way_i) wbit[w*TAG_W+:TAG_W] = '1;
        end
    end

    // ========== Copies ==========
    for (genvar c = 0; c < COPIES; c++) begin : g_copy
        logic [NT*TILE_W-1:0] q;
        for (genvar t = 0; t < NT; t++) begin : g_tile
            neo_sram_1r1w #(
                .WORDS    (SETS),
                .DATA_W   (TILE_W),
                .WE_GRAIN (1)
            ) u_ram (
                .clk_i,
                .read_i        (read_i[c]),
                .write_i,
                .read_addr_i   (read_set_i[c]),
                .write_addr_i  (write_set_i),
                .data_i        (wrow[t*TILE_W+:TILE_W]),
                .byte_enable_i (wbit[t*TILE_W+:TILE_W]),
                .data_o        (q[t*TILE_W+:TILE_W])
            );
        end
        assign read_row_o[c] = q[ROW_W-1:0];
`ifndef SYNTHESIS
        always @(posedge clk_i)
            if(read_i[c] && write_i && read_set_i[c] == write_set_i)
                $fatal(1, "neo_l1i_tag_ram: copy %0d reads set %0d while it is written", c, write_set_i);
`endif
    end

endmodule
