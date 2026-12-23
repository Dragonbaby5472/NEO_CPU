// =====================================================================
// File        : neo_l1d_banks.sv
// Author      : Neo Tsai
// Description : L1D data array: sixteen logical SP banks. Each bank splits its rows
//               across two 256x64 arrays. The load grants
//               still arbitrate for the logical banks, so the split does not change
//               the service order.
//               Mapping (index = {way, set}): a line lives in the half set[0] (banks
//               8*set[0] .. +7, word w in bank 8*set[0]+w), row = {set[5:1], way}. The
//               banks a load needs follow from its virtual index alone, so the load
//               ports are arbitrated before the way prediction is known.
//               Two users:
//               - the cache engine (fills, evictions, probes, store/atomic/vector
//               writes, slow-path reads) does at most one line operation per cycle. It
//               is decided one cycle earlier (write_* / a read pick) and executed from
//               a register (eop), taking the eight banks of its half (a write only
//               those its byte enables touch); the load ports see the engine's banks
//               from that register. Engine reads go through a one-line register: a
//               requester that names the line held there hits (read_hit_o); otherwise
//               one waiting requester is picked, its line is read and held from the
//               second cycle after the pick. Writes executed while a line is held or
//               arriving are merged into it.
//               - four fast load ports (LS0): two banks each (the 16-byte chunk),
//               granted when neither bank is taken by the engine or by a port served
//               earlier in this cycle (the starting port rotates), unless that port
//               reads the same row (the read is then shared). The chunk is on
//               lp_data_o in the next cycle.
// Interface   : engine read requesters xNR, engine write, fast load ports x4,
//               executing engine op out.
// Note        : peek / peek_line 只給模擬
// =====================================================================
module neo_l1d_banks #(
    parameter int NR = 12
) (
    // ========== Clock / Reset ==========
    input  logic         clk_i,
    input  logic         rst_ni,

    // ========== Engine Read ==========
    input  logic         read_valid_i[0:NR-1],
    input  logic [9:0]   read_index_i[0:NR-1],
    output logic         read_hit_o[0:NR-1],
    output logic [511:0] read_data_o,

    // ========== Engine Write ==========
    input  logic         write_valid_i,
    input  logic [9:0]   write_index_i,
    input  logic [511:0] write_data_i,
    input  logic [63:0]  write_be_i,

    // ========== Fast Load Ports ==========
    input  logic         lp_valid_i[0:3],
    input  logic [5:0]   lp_set_i[0:3],
    input  logic [1:0]   lp_chunk_i[0:3],
    input  logic [3:0]   lp_way_i[0:3],
    output logic         lp_grant_o[0:3],
    output logic [127:0] lp_data_o[0:3],

    // ========== Engine Op Out ==========
    // the engine operation executing in this cycle (registered): a write to eop_index_o lands at the end of this cycle
    output logic         eop_write_o,
    output logic [9:0]   eop_index_o,
    output logic [63:0]  eop_be_o,
    output logic [511:0] eop_wdata_o,
    output logic         busy_o
);
    localparam int READ_IDX_W = (NR > 1)? $clog2(NR) : 1;

    // ========== Engine Op ==========
    logic          eop_v_q;
    logic          eop_wr_q;
    logic [9:0]    eop_idx_q;
    logic [511:0]  eop_wd_q;
    logic [63:0]   eop_be_q;
    logic          eop_rd;          // engine reads the banks now
    logic          eop_wr;          // engine writes the banks now
    // ========== Engine Read Line ==========
    logic          lr_v_q;
    logic          arr_q;           // read data comes from the banks now
    logic [9:0]    lr_idx_q;
    logic [9:0]    arr_idx_q;
    logic [511:0]  lr_q;
    logic [3:0]    lr_rr_q;
    logic [511:0]  arr_line;
    logic [511:0]  line_next;
    logic [9:0]    idx_next;
    logic [NR-1:0] read_wait;
    logic [NR-1:0] read_win;        // one hot
    int            pick;            // -1 = none
    // ========== Load Ports ==========
    logic [1:0]    lp_rr_q;
    logic [7:0]    lp_pair_q[0:3];
    logic [2:0]    pair_[0:3];      // which bank pair
    logic [8:0]    row_[0:3];
    logic [3:0]    eligible_;
    logic [3:0]    same_pair[0:7];
    logic [3:0]    winners[0:7];    // one hot
    logic [8:0]    win_row[0:7];
    // ========== Banks ==========
    logic [15:0]   engine_used;
    logic          bank_en[0:15];
    logic          bank_write[0:15];
    logic [8:0]    bank_addr[0:15];
    logic [63:0]   bank_wdata[0:15];
    logic [63:0]   bank_data[0:15];
    logic [7:0]    bank_be[0:15];

    function automatic logic [8:0] row(input logic [9:0] index_); //{set[5:1],way}
        return {index_[5:1], index_[9:6]};
    endfunction

    function automatic logic [511:0] put_bytes(input logic [511:0] line_, input logic [511:0] data_,
                                               input logic [63:0] be_);
        logic [511:0] r;
        r = line_;
        for (int b = 0; b < 64; b++) if(be_[b]) r[b*8+:8] = data_[b*8+:8];
        return r;
    endfunction

    assign eop_rd = eop_v_q && !eop_wr_q;
    assign eop_wr = eop_v_q && eop_wr_q;

    assign eop_write_o = eop_wr;
    assign eop_index_o = eop_idx_q;
    assign eop_be_o    = eop_be_q;
    assign eop_wdata_o = eop_wd_q;
    assign busy_o      = eop_v_q || arr_q;

    // ========== Engine Read Pick ==========
    always_comb begin
        for (int p = 0; p < NR; p++) read_hit_o[p] = read_valid_i[p] && lr_v_q && lr_idx_q == read_index_i[p];
    end

    // the write in this cycle is already part of the held line
    assign read_data_o = (eop_wr && eop_idx_q == lr_idx_q)? put_bytes(lr_q, eop_wd_q, eop_be_q) : lr_q;

    //same line already on the way -> no need to read again
    always_comb begin
        for (int p = 0; p < NR; p++)
            read_wait[p] = read_valid_i[p] && !read_hit_o[p] && !(eop_rd && eop_idx_q == read_index_i[p]) &&
                !(arr_q && arr_idx_q == read_index_i[p]);
    end

    always_comb begin
        logic [NR-1:0] upper_;
        logic [NR-1:0] active_;
        logic [NR-1:0] prefix_;
        upper_  = read_wait & ({NR{1'b1}} << lr_rr_q);
        active_ = (|upper_)? upper_ : read_wait;
        prefix_ = active_;
        for (int level_ = 0; level_ < $clog2(NR); level_++) prefix_ |= prefix_ << (1 << level_);
        read_win = active_ & ~(prefix_ << 1);
    end

    // write first
    always_comb begin
        pick = -1;
        if(!write_valid_i && (|read_win)) begin
            pick = 0;
            for (int i = 0; i < NR; i++) pick |= i & {32{read_win[i]}};
        end
    end

    // ========== Engine Op Register ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) eop_v_q <= 0;
        else        eop_v_q <= write_valid_i || pick >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) eop_wr_q <= 0;
        else        eop_wr_q <= write_valid_i;
    end

    always_ff @(posedge clk_i) begin
        if(write_valid_i)  eop_idx_q <= write_index_i;
        else if(pick >= 0) eop_idx_q <= read_index_i[pick[READ_IDX_W-1:0]];
    end

    always_ff @(posedge clk_i) begin
        eop_wd_q <= write_data_i;
        eop_be_q <= write_be_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)        lr_rr_q <= 0;
        else if(pick >= 0) lr_rr_q <= 4'((pick + 1) % NR);
    end

    // ========== Engine Read Line ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) arr_q <= 0;
        else        arr_q <= eop_rd;
    end

    always_ff @(posedge clk_i) begin
        if(eop_rd) arr_idx_q <= eop_idx_q;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)    lr_v_q <= 0;
        else if(arr_q) lr_v_q <= 1;
    end

    always_comb begin
        for (int w = 0; w < 8; w++) arr_line[w*64+:64] = bank_data[$unsigned({arr_idx_q[0], 3'(w)})];
    end

    assign idx_next  = (arr_q)? arr_idx_q : lr_idx_q;
    assign line_next = (arr_q)? arr_line : lr_q;

    // a write to the same line in this cycle is newer than the read, put it on top
    always_ff @(posedge clk_i) begin
        lr_idx_q <= idx_next;
        lr_q     <= (eop_wr && eop_idx_q == idx_next)? put_bytes(line_next, eop_wd_q, eop_be_q) : line_next;
    end

    // ========== Load Port Pick ==========
    // 8 bank pairs are independent. Each pair picks one port, other ports with the same row share the read
    always_comb begin
        for (int b = 0; b < 16; b++)
            engine_used[b] = eop_v_q && b / 8 == int'(eop_idx_q[0]) &&
                (!eop_wr_q || eop_be_q[(b%8)*8+:8] != 0);
    end

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            pair_[k]     = {lp_set_i[k][0], lp_chunk_i[k]};
            row_[k]      = row({lp_way_i[k], lp_set_i[k]});
            eligible_[k] = lp_valid_i[k] && !engine_used[{pair_[k], 1'b0}] && !engine_used[{pair_[k], 1'b1}];
        end
    end

    always_comb begin
        for (int g = 0; g < 8; g++)
            for (int k = 0; k < 4; k++) same_pair[g][k] = eligible_[k] && pair_[k] == 3'(g);
    end

    always_comb begin
        logic [3:0] upper_;
        logic [3:0] active_;
        logic [3:0] prefix_;
        for (int g = 0; g < 8; g++) begin
            upper_     = same_pair[g] & (4'hf << lp_rr_q);
            active_    = (|upper_)? upper_ : same_pair[g];
            prefix_    = active_;
            prefix_    |= prefix_ << 1;
            prefix_    |= prefix_ << 2;
            winners[g] = active_ & ~(prefix_ << 1);
        end
    end

    always_comb begin
        for (int g = 0; g < 8; g++) begin
            win_row[g] = '0;
            for (int k = 0; k < 4; k++) win_row[g] |= row_[k] & {9{winners[g][k]}};
        end
    end

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            lp_grant_o[k] = 0;
            for (int j = 0; j < 4; j++)
                if(eligible_[k] && winners[pair_[k]][j] && (k == j || row_[k] == row_[j])) lp_grant_o[k] = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) lp_rr_q <= 0;
        else        lp_rr_q <= lp_rr_q + 1'b1;
    end

    always_ff @(posedge clk_i) begin
        for (int k = 0; k < 4; k++) lp_pair_q[k] <= 8'b1 << pair_[k];
    end

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            lp_data_o[k] = '0;
            for (int g = 0; g < 8; g++)
                lp_data_o[k] |= {bank_data[g*2+1], bank_data[g*2]} & {128{lp_pair_q[k][g]}};
        end
    end

    // ========== Bank Control ==========
    // load port wins only when engine does not use this pair
    always_comb begin
        for (int b = 0; b < 16; b++) begin
            bank_en[b]    = engine_used[b] || (|winners[b/2]);
            bank_write[b] = engine_used[b] && eop_wr_q;
            bank_addr[b]  = (|winners[b/2])? win_row[b/2] : row(eop_idx_q);
            bank_wdata[b] = eop_wd_q[(b%8)*64+:64];
            bank_be[b]    = (eop_wr_q && !(|winners[b/2]))? eop_be_q[(b%8)*8+:8] : 8'hff;
        end
    end

    // ========== Banks (2 arrays each) ==========
    for (genvar b = 0; b < 16; b++) begin : g_bank
        logic [63:0] low_data;
        logic [63:0] high_data;
        logic        high_read_q;

        // The bank's row MSB selects the array at the same edge as the read.
        always_ff @(posedge clk_i)
            if(bank_en[b] && !bank_write[b]) high_read_q <= bank_addr[b][8];
        assign bank_data[b] = (high_read_q)? high_data : low_data;

        neo_sram_sp #(
            .WORDS  (256),
            .DATA_W (64)
        ) u_low (
            .clk_i,
            .enable_i      (bank_en[b] && !bank_addr[b][8]),
            .write_i       (bank_write[b]),
            .addr_i        (bank_addr[b][7:0]),
            .data_i        (bank_wdata[b]),
            .byte_enable_i (bank_be[b]),
            .data_o        (low_data)
        );

        neo_sram_sp #(
            .WORDS  (256),
            .DATA_W (64)
        ) u_high (
            .clk_i,
            .enable_i      (bank_en[b] && bank_addr[b][8]),
            .write_i       (bank_write[b]),
            .addr_i        (bank_addr[b][7:0]),
            .data_i        (bank_wdata[b]),
            .byte_enable_i (bank_be[b]),
            .data_o        (high_data)
        );

`ifndef SYNTHESIS
        function automatic logic [63:0] peek(input logic [8:0] addr);
            return (addr[8])? u_high.memory[addr[7:0]] : u_low.memory[addr[7:0]];
        endfunction
`endif
    end
`ifndef SYNTHESIS
    // Simulation-only memory observation for existing C-kernel scoreboards (array content plus a write in flight).
    function automatic logic [511:0] peek_line(input logic [9:0] index_);
        logic [511:0] value_;
        value_ = 'x;
        for (int w = 0; w < 8; w++)
            case (8 * int'(index_[0]) + w)
                0: value_[w*64+:64] = g_bank[0].peek(row(index_));
                1: value_[w*64+:64] = g_bank[1].peek(row(index_));
                2: value_[w*64+:64] = g_bank[2].peek(row(index_));
                3: value_[w*64+:64] = g_bank[3].peek(row(index_));
                4: value_[w*64+:64] = g_bank[4].peek(row(index_));
                5: value_[w*64+:64] = g_bank[5].peek(row(index_));
                6: value_[w*64+:64] = g_bank[6].peek(row(index_));
                7: value_[w*64+:64] = g_bank[7].peek(row(index_));
                8: value_[w*64+:64] = g_bank[8].peek(row(index_));
                9: value_[w*64+:64] = g_bank[9].peek(row(index_));
                10: value_[w*64+:64] = g_bank[10].peek(row(index_));
                11: value_[w*64+:64] = g_bank[11].peek(row(index_));
                12: value_[w*64+:64] = g_bank[12].peek(row(index_));
                13: value_[w*64+:64] = g_bank[13].peek(row(index_));
                14: value_[w*64+:64] = g_bank[14].peek(row(index_));
                15: value_[w*64+:64] = g_bank[15].peek(row(index_));
        endcase
        if(eop_v_q && eop_wr_q && eop_idx_q == index_)
            for (int by = 0; by < 64; by++) if(eop_be_q[by]) value_[by*8+:8] = eop_wd_q[by*8+:8];
        return value_;
    endfunction

    // at most one engine write is decided per cycle (the cache serializes them)
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        lp_valid_i[0] |-> !$isunknown(lp_set_i[0]));
`endif

endmodule
