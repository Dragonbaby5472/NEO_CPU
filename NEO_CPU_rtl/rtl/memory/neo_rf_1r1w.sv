// =====================================================================
// File        : neo_rf_1r1w.sv
// Author      : Neo Tsai
// Description : Generic 1R1W register-file RAM built from TILE_W-bit tiles
//               (neo_sram_1r1w).
//               Clocked read: read_data_o is the word named by read_addr_i in the
//               cycle after read_i, and it holds while no read is issued. Contents are
//               not reset.
//               BYPASS = 1: a read and a write of the same word in one cycle return
//               the NEW data; the array read is suppressed for that cycle.
//               BYPASS = 0: the caller guarantees that a read and a write never name
//               the same word in one cycle (checked in simulation); no bypass register
//               is built.
// Interface   : one clocked read port, one write port (no byte enables, every tile
//               writes the whole word).
// Note        : WIDTH is split into NT tiles of TILE_W bits; the last tile
//               may be partly unused.
//               No reset: hit_q / data_q in g_bypass start as X until the
//               first read.
// =====================================================================
module neo_rf_1r1w #(
    parameter int DEPTH     = 64,
    parameter int WIDTH     = 64,
    parameter int TILE_W    = WIDTH,
    parameter bit BYPASS    = 1,
    localparam int AW = (DEPTH > 1)? $clog2(DEPTH) : 1
) (
    // ========== Clock ==========
    input  logic             clk_i,

    // ========== Read ==========
    input  logic             read_i,
    input  logic [AW-1:0]    read_addr_i,
    output logic [WIDTH-1:0] read_data_o,

    // ========== Write ==========
    input  logic             write_i,
    input  logic [AW-1:0]    write_addr_i,
    input  logic [WIDTH-1:0] write_data_i
);

    localparam int NT = (WIDTH + TILE_W - 1) / TILE_W; //tile數
    localparam int BE_W = (TILE_W + 7) / 8;

    logic [NT*TILE_W-1:0] wdata;
    logic [NT*TILE_W-1:0] q;
    logic                 collide;

    assign wdata   = (NT * TILE_W)'(write_data_i);
    assign collide = BYPASS && read_i && write_i && read_addr_i == write_addr_i;

    // ========== Tiles ==========
    for (genvar t = 0; t < NT; t++) begin : g_tile
        neo_sram_1r1w #(
            .WORDS  (DEPTH),
            .DATA_W (TILE_W)
        ) u_ram (
            .clk_i,
            .read_i        (read_i && !collide), //同一拍同一格就不讀
            .write_i,
            .read_addr_i   (read_addr_i),
            .write_addr_i  (write_addr_i),
            .data_i        (wdata[t*TILE_W+:TILE_W]),
            .byte_enable_i ({BE_W{1'b1}}),
            .data_o        (q[t*TILE_W+:TILE_W])
        );
    end

    // ========== Bypass / Direct ==========
    if(BYPASS) begin : g_bypass
        logic             hit_q;
        logic [WIDTH-1:0] data_q;
        always_ff @(posedge clk_i)
            if(read_i) begin
                hit_q <= collide;
                if(collide) data_q <= write_data_i; //新的data
            end
        assign read_data_o = (hit_q)? data_q : q[WIDTH-1:0];
    end
    else begin : g_direct
        assign read_data_o = q[WIDTH-1:0];
`ifndef SYNTHESIS
        always @(posedge clk_i)
            if(read_i && write_i && read_addr_i == write_addr_i)
                $fatal(1, "neo_rf_1r1w: read and write of word %0d in one cycle without BYPASS", read_addr_i);
`endif
    end

endmodule
