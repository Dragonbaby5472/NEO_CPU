// =====================================================================
// File        : neo_phys_pool.sv
// Author      : Neo Tsai
// Description : Physical register pool. There is no allocation request: the pool
//               offers a registered window of free tags and rename takes from it
//               locally. Window index (GPR at 0, FPR at 64, VR at 128): GPR/FPR: k*32
//               + cluster*8 + bank, the k-th (0 or 1) free row of rows
//               cluster*16..cluster*16+15 of the bank (index = row*8 + bank, so the
//               cluster is index[8:7]); VR:      128 + k*8 + bank, the k-th free row
//               of the bank's 32 rows. Each candidate carries the next version. A take
//               event (one per window position, from the publication that carries the
//               tag) removes the tag and records its version; the window of the next
//               cycle excludes this cycle's takes, and rename skips what it took in
//               the previous cycle. A tag whose version would wrap is never offered.
// Interface   : release x8 (history), retain x8 (copies), free window x144 out, take
//               x144 in.
// =====================================================================
module neo_phys_pool (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Release / Window / Take ==========
    input  logic                                         release_valid_i[0:7],
    input  neo_contract_types_pkg::neo_phys_ref_t        release_bits_i[0:7],
    output logic                                         release_ready_o[0:7],
    output neo_contract_types_pkg::neo_phys_ref_t        window_o[0:143],
    input  logic                                         take_valid_i[0:143],
    input  neo_contract_types_pkg::neo_phys_ref_t        take_bits_i[0:143],
    input  logic                                         retain_valid_i[0:7],
    input  neo_contract_types_pkg::neo_phys_ref_t        retain_bits_i[0:7]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    logic [63:0]   free_q[0:2][0:7];          //[file][bank] row bits
    logic [63:0]   free_d[0:2][0:7];
    logic [63:0]   taken[0:2][0:7];           //taken this cycle
    logic [63:0]   usable[0:2][0:7];          //can go to window
    logic [15:0]   version_q[0:2][0:7][0:63]; //next version
    neo_phys_ref_t window_q[0:143];
    neo_phys_ref_t window_d[0:143];
    // One ownership per current/overwritten mapping. History releases old_ref
    // on retirement and new_ref on squash, so checkpoint installs/undo never
    // change this count. A copy adds ownership even when its producer is not ready.
    logic [9:0]    references_q[0:511];
    logic [9:0]    references_d[0:511];
    logic [7:0]    adds[0:511];               //retain lanes hit this gpr
    logic [7:0]    drops[0:511];              //release lanes hit this gpr
    logic [10:0]   balance[0:511];
    logic          release_ok[0:7];           //fpr / vr release
    logic [7:0]    retain_bad;                //for assert
    logic [511:0]  reference_bad;             //for assert

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i ('0),
        .ack_o     (ctrl_flush_ack_o)
    );

    function automatic int file_of(input int k); //0 gpr,1 fpr,2 vr
        return (k < 64)? 0 : (k < 128 ? 1 : 2);
    endfunction

    //boot mapping, not free after reset
    function automatic logic boot_reserved(input int f, input int index);
        neo_phys_ref_t initial_ref;
        if(f == 0 && index == 0) return 1; //x0
        for (int h = 0; h < NEO_PRF_RESERVE_SLOTS; h++)
            for (int l = 0; l < 32; l++) begin
                initial_ref = reserved_phys(neo_regfile_t'(f), h, l);
                if(initial_ref.valid && initial_ref.index == 9'(index)) return 1;
            end
        return 0;
    endfunction

    // ========== Take ==========
    always_comb begin
        for (int f = 0; f < 3; f++) for (int b = 0; b < 8; b++) taken[f][b] = 0;
        for (int k = 0; k < 144; k++)
            if(take_valid_i[k] && init_done_o)
                taken[file_of(k)][take_bits_i[k].index[2:0]][take_bits_i[k].index[8:3]] = 1;
    end

    // ========== Release ==========
    always_comb begin
        for (int p = 0; p < 8; p++) release_ready_o[p] = init_done_o;
    end

    //gpr is counted by reference below, not here
    always_comb begin
        for (int p = 0; p < 8; p++)
            release_ok[p] = release_valid_i[p] && init_done_o && release_bits_i[p].valid &&
                (release_bits_i[p].file inside {NEO_REGFILE_FPR, NEO_REGFILE_VR}) &&
                !(release_bits_i[p].file == NEO_REGFILE_VR && release_bits_i[p].index[8:3] >= 32) &&
                !free_q[release_bits_i[p].file][release_bits_i[p].index[2:0]][release_bits_i[p].index[8:3]] &&
                version_q[release_bits_i[p].file][release_bits_i[p].index[2:0]][release_bits_i[p].index[8:3]] ==
                    release_bits_i[p].version;
    end

    // ========== GPR References ==========
    // Fresh producer + copies may publish together. Retains precede releases
    // so replacing the final old name while creating an alias cannot free it.
    // Independent per-register deltas: do not synthesize a serial chain of
    // sixteen variable-index read/modify/write operations across the array.
    always_comb begin
        for (int i = 0; i < 512; i++)
            for (int p = 0; p < 8; p++)
                adds[i][p] = init_done_o && i != 0 && retain_valid_i[p] && retain_bits_i[p].valid &&
                    retain_bits_i[p].file == NEO_REGFILE_GPR && retain_bits_i[p].index == 9'(i);
    end

    always_comb begin
        for (int i = 0; i < 512; i++)
            for (int p = 0; p < 8; p++)
                drops[i][p] = init_done_o && i != 0 && release_valid_i[p] && release_bits_i[p].valid &&
                    release_bits_i[p].file == NEO_REGFILE_GPR && release_bits_i[p].index == 9'(i) &&
                    !free_q[0][i%8][i/8] && release_bits_i[p].version == version_q[0][i%8][i/8];
    end

    //new producer starts from 1
    always_comb begin
        for (int i = 0; i < 512; i++)
            balance[i] = (taken[0][i%8][i/8] ? 11'd1 : {1'b0, references_q[i]}) +
                11'($countones(adds[i])) - 11'($countones(drops[i]));
    end

    always_comb begin
        for (int i = 0; i < 512; i++) references_d[i] = balance[i][9:0];
    end

    // ========== Free Bits ==========
    // Released values enter the window of the cycle after next.
    always_comb begin
        for (int f = 0; f < 3; f++) for (int b = 0; b < 8; b++) free_d[f][b] = free_q[f][b] & ~taken[f][b];
        for (int p = 0; p < 8; p++)
            if(release_ok[p]) free_d[release_bits_i[p].file][release_bits_i[p].index[2:0]][release_bits_i[p].index[8:3]] = 1;
        for (int i = 0; i < 512; i++)
            if(drops[i] != 0) free_d[0][i%8][i/8] = balance[i] == 0; //last owner gone
    end

    // ========== Window ==========
    always_comb begin
        for (int f = 0; f < 3; f++)
            for (int b = 0; b < 8; b++)
                for (int r = 0; r < 64; r++)
                    usable[f][b][r] = free_q[f][b][r] && !taken[f][b][r] && version_q[f][b][r] != 16'hffff;
    end

    //gpr / fpr: 4 clusters x 8 banks x 2, 16 rows each
    //vr: 1 cluster over its 32 rows
    always_comb begin
        for (int k = 0; k < 144; k++) window_d[k] = '0;
        for (int f = 0; f < 3; f++)
            for (int c = 0; c < ((f == 2)? 1 : 4); c++)
                for (int b = 0; b < 8; b++) begin
                    int first, second, w;
                    first  = -1;
                    second = -1;
                    w      = (f == 2)? 128 + b : f * 64 + c * 8 + b;
                    for (int r = c * 16; r < ((f == 2)? 32 : c * 16 + 16); r++) begin
                        if(usable[f][b][r] && first >= 0 && second < 0) second = r;
                        if(usable[f][b][r] && first < 0)                first  = r;
                    end
                    if(first >= 0)
                        window_d[w] = '{valid: 1, file: neo_regfile_t'(f), index: 9'(first * 8 + b),
                                        version: version_q[f][b][first[5:0]] + 1'b1, default: '0};
                    if(second >= 0)
                        window_d[w + ((f == 2)? 8 : 32)] = '{valid: 1, file: neo_regfile_t'(f), index: 9'(second * 8 + b),
                                        version: version_q[f][b][second[5:0]] + 1'b1, default: '0};
                end
    end

    // ========== Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < 3; f++)
                for (int b = 0; b < 8; b++)
                    for (int r = 0; r < 64; r++) free_q[f][b][r] <= !boot_reserved(f, r * 8 + b) && !(f == 2 && r >= 32);
        else
            for (int f = 0; f < 3; f++) for (int b = 0; b < 8; b++) free_q[f][b] <= free_d[f][b];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < 3; f++)
                for (int b = 0; b < 8; b++)
                    for (int r = 0; r < 64; r++) version_q[f][b][r] <= (boot_reserved(f, r * 8 + b))? 16'd1 : 16'd0;
        else
            for (int k = 0; k < 144; k++)
                if(take_valid_i[k] && init_done_o)
                    version_q[file_of(k)][take_bits_i[k].index[2:0]][take_bits_i[k].index[8:3]] <= take_bits_i[k].version;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 512; i++) references_q[i] <= (boot_reserved(0, i) && i != 0)? 10'd1 : 10'd0;
        else        for (int i = 0; i < 512; i++) references_q[i] <= references_d[i];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int k = 0; k < 144; k++) window_q[k] <= '0;
        else        for (int k = 0; k < 144; k++) window_q[k] <= window_d[k];
    end

    // ========== Outputs ==========
    assign ctrl_quiescent_o = ctrl_quiesce_req_i;
    for (genvar k = 0; k < 144; k++) assign window_o[k] = (init_done_o)? window_q[k] : '0;

    // ========== For Assert ==========
    always_comb begin
        for (int i = 0; i < 512; i++) reference_bad[i] = balance[i][10];
    end

    always_comb begin
        retain_bad = 0;
        for (int p = 0; p < 8; p++) begin
            int b, r;
            b = int'(retain_bits_i[p].index[2:0]);
            r = int'(retain_bits_i[p].index[8:3]);
            if(retain_valid_i[p] && init_done_o && !is_zero(retain_bits_i[p]))
                retain_bad[p] = retain_bits_i[p].file != NEO_REGFILE_GPR ||
                    (free_q[0][b][r] && !taken[0][b][r]) ||
                    (references_q[retain_bits_i[p].index] == 0 && !taken[0][b][r]) ||
                    retain_bits_i[p].version != version_q[0][b][r] + 16'(taken[0][b][r]);
        end
    end
`ifndef SYNTHESIS
    // ========== Checks ==========
    // A take names a tag the pool offered: free, of the window's file, with the next version, at most once per cycle.
    for (genvar k = 0; k < 144; k++) begin
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            take_valid_i[k] |-> init_done_o && take_bits_i[k].valid && int'(take_bits_i[k].file) == file_of(k) &&
            free_q[file_of(k)][take_bits_i[k].index[2:0]][take_bits_i[k].index[8:3]] &&
            take_bits_i[k].version == version_q[file_of(k)][take_bits_i[k].index[2:0]][take_bits_i[k].index[8:3]] + 1'b1)
        else $fatal(1, "pool: take of a tag that is not free with the next version (window position %0d)", k);
    end
    // no tag is taken twice in a cycle, or released in the cycle it is taken
    always @(posedge clk_i)
        if(rst_ni) begin
            automatic neo_phys_ref_t seen[$] = {};
            assert (retain_bad == 0 && reference_bad == 0)
                else $fatal(1, "pool ownership invalid retain=%h balance=%h", retain_bad, reference_bad);
            for (int k = 0; k < 144; k++)
                if(take_valid_i[k]) begin
                    foreach (seen[i]) assert (!same_phys(seen[i], take_bits_i[k])) else $fatal(1, "pool: tag taken twice");
                    seen.push_back(take_bits_i[k]);
                end
            for (int p = 0; p < 8; p++)
                if(release_valid_i[p] && release_bits_i[p].valid)
                    foreach (seen[i])
                        assert (!same_phys(seen[i], release_bits_i[p]))
                        else $fatal(1, "pool: tag f%0d i%0d v%0d released while taken (pool version %0d)", release_bits_i[p].file,
                                    release_bits_i[p].index, release_bits_i[p].version,
                                                version_q[release_bits_i[p].file][release_bits_i[p].index[2:0]][release_bits_i[p].index[8:3]]);
        end
    for (genvar p = 0; p < 8; p++) begin
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            release_valid_i[p] && release_ready_o[p] && release_bits_i[p].valid |->
            release_bits_i[p].file != NEO_REGFILE_SPECIAL &&
            !(release_bits_i[p].file == NEO_REGFILE_GPR && release_bits_i[p].index == 0) &&
            !free_q[release_bits_i[p].file][release_bits_i[p].index[2:0]][release_bits_i[p].index[8:3]] &&
            version_q[release_bits_i[p].file]
                              [release_bits_i[p].index[2:0]]
                              [release_bits_i[p].index[8:3]] == release_bits_i[p].version);
        for (genvar q = p + 1; q < 8; q++) begin
            assert property(@(posedge clk_i) disable iff(!rst_ni)
                !(release_valid_i[p] && release_valid_i[q] && release_bits_i[p].file != NEO_REGFILE_GPR && release_bits_i[p].valid && same_phys(
                        release_bits_i[p], release_bits_i[q]
                    )));
        end
    end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_phys_pool_checks.svh"
`endif
`endif

endmodule
