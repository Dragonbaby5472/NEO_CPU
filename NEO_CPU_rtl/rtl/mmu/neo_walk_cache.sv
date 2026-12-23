// =====================================================================
// File        : neo_walk_cache.sv
// Author      : Neo Tsai
// Description : Per-hart, registered non-leaf PTE cache and G-stage leaf translation
//               cache. Two query/response lanes; each of two hart banks accepts one
//               query and one best-effort refill per cycle. Refills never backpressure
//               the walker. Only validated non-leaves and accessed G leaves are
//               supplied by the PTW.
// Interface   : 2 query / answer lanes, 2 fill lanes (no ready), invalidate strobe
//               from the PTW fence.
// Note        : Index [guest][hart][entry]: guest 0 holds non-leaf PTEs,
//               guest 1 holds G-stage leaves.
//               A fence bumps the hart generation, so an in-flight fill from
//               before the fence is dropped.
// =====================================================================
module neo_walk_cache #(
    parameter int ENTRIES = 16
) (
    // ========== Clock / Reset ==========
    input  logic                                                clk_i,
    input  logic                                                rst_ni,

    // ========== Query / Answer ==========
    input  logic                                                query_valid_i[0:1],
    input  neo_walk_cache_pkg::walk_query_t                     query_i[0:1],
    output logic                                                query_ready_o[0:1],
    output logic                                                answer_valid_o[0:1],
    output neo_walk_cache_pkg::walk_answer_t                    answer_o[0:1],
    input  logic                                                answer_ready_i[0:1],
    // ========== Fill ==========
    input  logic                                                fill_valid_i[0:1],
    input  neo_walk_cache_pkg::walk_fill_t                      fill_i[0:1],
    // ========== Invalidate ==========
    input  logic                                                invalidate_i,
    input  neo_contract_types_pkg::neo_translation_invalidate_t invalidate_bits_i
);
    import neo_contract_types_pkg::*;
    import neo_walk_cache_pkg::*;

    localparam int EW = $clog2(ENTRIES);

    // ========== Entries ==========
    // [guest][hart][entry].  guest 0 : non-leaf PTE, guest 1 : G-stage leaf
    logic          valid_q[0:1][0:NEO_HARTS-1][0:ENTRIES-1];
    walk_key_t     key_q[0:1][0:NEO_HARTS-1][0:ENTRIES-1];
    walk_value_t   value_q[0:1][0:NEO_HARTS-1][0:ENTRIES-1];
    logic [EW-1:0] replace_q[0:1][0:NEO_HARTS-1];
    logic [15:0]   generation_q[0:NEO_HARTS-1];              //per hart, +1 every fence
    // ========== Query ==========
    logic          answer_v_q[0:1];
    walk_answer_t  answer_q[0:1];
    logic          query_turn_q;
    logic          query_open[0:1];
    logic          accept_[0:1];
    logic          query_g[0:1];
    logic [1:0]    query_h[0:1];
    logic          query_ok[0:1];
    walk_answer_t  lookup[0:1];
    // ========== Fill ==========
    logic          fill_turn_q;
    logic          fill_ok[0:1];
    logic          fill_[0:1];
    logic          fill_g[0:1];
    logic [1:0]    fill_h[0:1];
    int            fill_pick[0:1];
    logic [EW-1:0] fill_e[0:1];

    function automatic logic same_key(input walk_key_t a, b);
        if(a.hart != b.hart || a.guest != b.guest || a.stage != b.stage || a.root != b.root ||
           a.root2 != b.root2 || a.policy != b.policy)
            return 0;
        return a.guest || (a.level == b.level && a.address == b.address);
    endfunction

    // same page, page size = shift
    function automatic logic same_page(input logic [55:0] a, b, input logic [55:0] mask);
        return (a & ~mask) == (b & ~mask);
    endfunction

    function automatic logic drop_entry(input walk_key_t k, input walk_value_t d,
                                        input neo_translation_invalidate_t f);
        logic vm;
        logic asid;
        vm   = f.all_vmid || (k.stage == 1 ? k.root2[57:44] : k.root[57:44]) == f.vmid;
        asid = f.all_asid || k.root[59:44] == f.asid;
        if(k.hart != f.hart) return 0;
        if(f.kind == 0) return !k.guest && k.stage == 0 && asid;
        if(f.kind == 1) return !k.guest && k.stage == 1 && vm && asid;
        // G leaf can check the address. Non-leaf does not keep the full GPA, so drop all of this VMID
        return f.kind == 2 && k.stage != 0 && vm &&
            (!k.guest || f.all_va || same_page(k.address, f.va[55:0], page_mask(d.shift)));
    endfunction

    // ========== Query Accept ==========
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            query_open[p] = !answer_v_q[p] || answer_ready_i[p];
            query_g[p]    = query_i[p].key.guest;
            query_h[p]    = query_i[p].key.hart;
            query_ok[p]   = query_i[p].generation == generation_q[query_h[p]] &&
                !(invalidate_i && invalidate_bits_i.hart == query_h[p]);
        end
    end

    //一個hart一拍只吃一個query, turn決定誰先
    always_comb begin
        logic a;
        logic b;
        a = query_turn_q;
        b = !query_turn_q;
        for (int p = 0; p < 2; p++) begin
            query_ready_o[p] = 0;
            accept_[p]       = 0;
        end
        query_ready_o[a] = query_open[a];
        accept_[a]       = query_valid_i[a] && query_ready_o[a];
        query_ready_o[b] = query_open[b] && !(accept_[a] && query_h[a] == query_h[b]);
        accept_[b]       = query_valid_i[b] && query_ready_o[b];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                       query_turn_q <= 0;
        else if(accept_[0] || accept_[1]) query_turn_q <= ~query_turn_q;
    end

    // ========== Lookup ==========
    // first hit entry wins
    always_comb begin
        walk_key_t   k;
        walk_value_t d;
        logic [55:0] mask;
        for (int p = 0; p < 2; p++) begin
            k             = '0;
            d             = '0;
            mask          = '0;
            lookup[p]     = '0;
            lookup[p].tag = query_i[p].tag;
            for (int e = ENTRIES - 1; e >= 0; e--) begin
                k    = key_q[query_g[p]][query_h[p]][e];
                d    = value_q[query_g[p]][query_h[p]][e];
                mask = page_mask(d.shift);
                if(accept_[p] && query_ok[p] && valid_q[query_g[p]][query_h[p]][e] && same_key(k, query_i[p].key) &&
                   (!query_g[p] || same_page(k.address, query_i[p].key.address, mask))) begin
                    lookup[p].hit   = 1;
                    lookup[p].value = d;
                    if(query_g[p]) lookup[p].value.pa = (d.pa & ~mask) | (query_i[p].key.address & mask);
                end
            end
        end
    end

    // ========== Answer ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) answer_v_q[p] <= 0;
        else
            for (int p = 0; p < 2; p++) begin
                if(accept_[p])             answer_v_q[p] <= 1;
                else if(answer_ready_i[p]) answer_v_q[p] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) answer_q[p] <= '0;
        else
            for (int p = 0; p < 2; p++) if(accept_[p]) answer_q[p] <= lookup[p];
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            answer_valid_o[p] = answer_v_q[p];
            answer_o[p]       = (answer_v_q[p])? answer_q[p] : '0;
        end
    end

    // ========== Fill ==========
    // old generation = walked before the fence, drop it
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            fill_g[p]  = fill_i[p].query.key.guest;
            fill_h[p]  = fill_i[p].query.key.hart;
            fill_ok[p] = fill_valid_i[p] && fill_i[p].query.generation == generation_q[fill_h[p]] &&
                !(invalidate_i && invalidate_bits_i.hart == fill_h[p]);
        end
    end

    //fill也是一個hart一拍一個, 沒吃到就丟掉
    always_comb begin
        logic a;
        logic b;
        a = fill_turn_q;
        b = !fill_turn_q;
        for (int p = 0; p < 2; p++) fill_[p] = 0;
        fill_[a] = fill_ok[a];
        fill_[b] = fill_ok[b] && !(fill_ok[a] && fill_h[a] == fill_h[b]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                   fill_turn_q <= 0;
        else if(fill_[0] || fill_[1]) fill_turn_q <= ~fill_turn_q;
    end

    // slot : same entry > free one > rr
    always_comb begin
        walk_key_t   k;
        walk_value_t d;
        logic        same;
        for (int p = 0; p < 2; p++) begin
            k            = '0;
            d            = '0;
            same         = 0;
            fill_pick[p] = int'(replace_q[fill_g[p]][fill_h[p]]);
            for (int e = ENTRIES - 1; e >= 0; e--)
                if(fill_[p] && !valid_q[fill_g[p]][fill_h[p]][e]) fill_pick[p] = e;
            for (int e = ENTRIES - 1; e >= 0; e--) begin
                k    = key_q[fill_g[p]][fill_h[p]][e];
                d    = value_q[fill_g[p]][fill_h[p]][e];
                same = same_key(k, fill_i[p].query.key) && (!fill_g[p] || (d.shift == fill_i[p].value.shift &&
                        same_page(k.address, fill_i[p].query.key.address, page_mask(fill_i[p].value.shift))));
                if(fill_[p] && valid_q[fill_g[p]][fill_h[p]][e] && same) fill_pick[p] = e;
            end
            fill_e[p] = fill_pick[p][EW-1:0];
        end
    end

    // ========== Entry Registers ==========
    // invalidate is last, it wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int g = 0; g < 2; g++)
                for (int h = 0; h < NEO_HARTS; h++)
                    for (int e = 0; e < ENTRIES; e++) valid_q[g][h][e] <= 0;
        else begin
            for (int p = 0; p < 2; p++) if(fill_[p]) valid_q[fill_g[p]][fill_h[p]][fill_e[p]] <= 1;
            for (int g = 0; g < 2; g++)
                for (int h = 0; h < NEO_HARTS; h++)
                    for (int e = 0; e < ENTRIES; e++)
                        if(invalidate_i && valid_q[g][h][e] &&
                           drop_entry(key_q[g][h][e], value_q[g][h][e], invalidate_bits_i))
                            valid_q[g][h][e] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int g = 0; g < 2; g++)
                for (int h = 0; h < NEO_HARTS; h++)
                    for (int e = 0; e < ENTRIES; e++) begin
                        key_q[g][h][e]   <= '0;
                        value_q[g][h][e] <= '0;
                    end
        else
            for (int p = 0; p < 2; p++)
                if(fill_[p]) begin
                    key_q[fill_g[p]][fill_h[p]][fill_e[p]]   <= fill_i[p].query.key;
                    value_q[fill_g[p]][fill_h[p]][fill_e[p]] <= fill_i[p].value;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int g = 0; g < 2; g++)
                for (int h = 0; h < NEO_HARTS; h++) replace_q[g][h] <= 0;
        else
            for (int p = 0; p < 2; p++) if(fill_[p]) replace_q[fill_g[p]][fill_h[p]] <= fill_e[p] + EW'(1);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) generation_q[h] <= 0;
        else if(invalidate_i) generation_q[invalidate_bits_i.hart] <= generation_q[invalidate_bits_i.hart] + 16'd1;
    end
`ifndef SYNTHESIS
    initial
        assert (ENTRIES >= 2 && (ENTRIES & (ENTRIES - 1)) == 0)
        else $fatal(1, "walk cache entries must be power of two");
`ifdef NEO_RTL_ASSERTIONS
    for (genvar p = 0; p < 2; p++) begin
        neo_rv_channel_checker #(
            .WIDTH ($bits(walk_query_t))
        ) qcheck (
            .clk_i,
            .rst_ni,
            .valid_i (query_valid_i[p]),
            .ready_i (query_ready_o[p]),
            .bits_i  (query_i[p])
        );
        neo_rv_channel_checker #(
            .WIDTH ($bits(walk_answer_t))
        ) acheck (
            .clk_i,
            .rst_ni,
            .valid_i (answer_valid_o[p]),
            .ready_i (answer_ready_i[p]),
            .bits_i  (answer_o[p])
        );
    end
`endif
`endif

endmodule
