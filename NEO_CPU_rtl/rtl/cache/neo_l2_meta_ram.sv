// =====================================================================
// File        : neo_l2_meta_ram.sv
// Author      : Neo Tsai
// Description : L2 tag/state RAM: SETS rows of WAYS lanes (one lane per way), one read
//               and one write per cycle, clocked read.
//               Each way's META_W bits sit in a byte-aligned lane (45 -> 48 bits), so
//               a write updates single ways through the byte enables. A row is
//               built from TILE_W-bit 1R1W tiles; sets above 512 are split into banks
//               of 512 rows (SETS=2048, WAYS=8, META_W=45: 4 banks x 3 tiles of
//               512x128). Bank = set / ROWS.
//               Contract for the caller (neo_l2_slice):
//               - read_data_o is valid in the cycle after read_i and is not held
//               stable across later reads;
//               - a read and a write never name the same set in one cycle; the slice
//               defers the write instead;
//               - contents are not reset: clear_i writes zero to row clear_row_i of
//               every bank, so the slice sweeps ROWS cycles after reset before it
//               accepts work.
// Interface   : clear sweep, one read (set -> row next cycle), one write (set, way
//               mask, row).
// =====================================================================
module neo_l2_meta_ram #(
    parameter int SETS   = 2048,
    parameter int WAYS   = 8,
    parameter int META_W = 45,
    parameter int TILE_W = 128,
    localparam int SW = $clog2(SETS),
    localparam int ROWS = SETS > 512 ? 512 : SETS,
    localparam int RW = $clog2(ROWS)
) (
    // ========== Clock / Clear ==========
    input  logic                   clk_i,
    input  logic                   clear_i,
    input  logic [RW-1:0]          clear_row_i,
    // ========== Read ==========
    input  logic                   read_i,
    input  logic [SW-1:0]          read_set_i,
    output logic [WAYS*META_W-1:0] read_data_o,
    // ========== Write ==========
    input  logic                   write_i,
    input  logic [SW-1:0]          write_set_i,
    input  logic [WAYS-1:0]        write_ways_i,
    input  logic [WAYS*META_W-1:0] write_data_i
);

    localparam int LANE_B = (META_W + 7) / 8; //45 bit -> 6 byte
    localparam int LANE_W = LANE_B * 8;
    localparam int ROW_W = WAYS * LANE_W;
    localparam int NT = (ROW_W + TILE_W - 1) / TILE_W;
    localparam int NB = SETS / ROWS;
    localparam int BW = (NB > 1)? $clog2(NB) : 1;

    logic [NT*TILE_W-1:0]   wrow;
    logic [NT*TILE_W-1:0]   q[0:NB-1];
    logic [NT*TILE_W/8-1:0] wbe;
    logic [BW-1:0]          rbank;
    logic [BW-1:0]          wbank;
    logic [BW-1:0]          rbank_q;

    assign rbank = (NB > 1)? BW'(read_set_i >> RW) : '0;
    assign wbank = (NB > 1)? BW'(write_set_i >> RW) : '0;

    // ========== Write Row / Byte Enable ==========
    always_comb begin
        wrow = '0;
        wbe  = '0;
        for (int w = 0; w < WAYS; w++) begin
            wrow[w*LANE_W+:META_W] = (clear_i)? '0 : write_data_i[w*META_W+:META_W];
            wbe[w*LANE_B+:LANE_B]  = {LANE_B{clear_i || write_ways_i[w]}};
        end
    end

    // ========== Banks ==========
    for (genvar b = 0; b < NB; b++) begin : g_bank
        logic          rd;
        logic          wr;
        logic [RW-1:0] waddr;
        assign rd    = read_i && !clear_i && rbank == BW'(b);
        assign wr    = clear_i || (write_i && wbank == BW'(b));
        assign waddr = (clear_i)? clear_row_i : RW'(write_set_i);
        for (genvar t = 0; t < NT; t++) begin : g_tile
            neo_sram_1r1w #(
                .WORDS  (ROWS),
                .DATA_W (TILE_W)
            ) u_ram (
                .clk_i,
                .read_i        (rd),
                .write_i       (wr),
                .read_addr_i   (RW'(read_set_i)),
                .write_addr_i  (waddr),
                .data_i        (wrow[t*TILE_W+:TILE_W]),
                .byte_enable_i (wbe[t*TILE_W/8+:TILE_W/8]),
                .data_o        (q[b][t*TILE_W+:TILE_W])
            );
        end
    end

    // ========== Read Out ==========
    always_ff @(posedge clk_i) if(read_i) rbank_q <= rbank;

    always_comb
        for (int w = 0; w < WAYS; w++) read_data_o[w*META_W+:META_W] = q[rbank_q][w*LANE_W+:META_W];

`ifndef SYNTHESIS
    initial assert (SETS % ROWS == 0 && TILE_W % 8 == 0)
    else $fatal(1, "neo_l2_meta_ram: SETS must be a multiple of %0d rows", ROWS);
    always @(posedge clk_i)
        if(read_i && !clear_i && write_i && write_set_i == read_set_i)
            $fatal(1, "neo_l2_meta_ram: read and write of set %0d in one cycle", read_set_i);
`endif

endmodule
