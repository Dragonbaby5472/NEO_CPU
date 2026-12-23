// =====================================================================
// File        : neo_rename_map.sv
// Author      : Neo Tsai
// Description : Rename map table (RAT) for 2 harts x 3 register files (GPR / FPR / VR)
//               x 32 logical regs. Boot mapping is written one row per cycle after
//               reset (32 cycles). Updates come from the two rename lanes in program
//               order, undo (restore) lanes walk history newest -> oldest, and a
//               checkpoint snapshot reloads a whole hart image in one edge. GPR x0 and
//               the special file are never written.
// Interface   : map delta (rename), history restore x8, snapshot restore, RAT image
//               out (per hart), flush ack.
// Note        : restore 只吃目前 flush transaction 的
//               row
// =====================================================================
module neo_rename_map (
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

    // ========== Update / Restore / Image ==========
    input  logic                                         update_valid_i[0:1],
    input  neo_contract_types_pkg::neo_map_delta_t       update_bits_i[0:1],
    input  logic                                         restore_valid_i[0:7],
    input  neo_contract_types_pkg::neo_history_t         restore_bits_i[0:7],
    output logic                                         restore_ready_o[0:7],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] restore_done_i,
    output neo_contract_types_pkg::neo_rat_image_t       image_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         snapshot_valid_i,
    input  neo_contract_types_pkg::neo_rat_restore_t     snapshot_bits_i,
    output logic                                         snapshot_ready_o,
    input  logic [15:0]                                  restore_owner_transaction_i[0:7]                     //per restore lane
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    neo_phys_ref_t        map_q[0:NEO_HARTS-1][0:2][0:31]; //[hart][file][logical]
    logic [5:0]           init_row_q;                      //boot fill row, 32=done
    logic                 guard_done;
    logic [NEO_HARTS-1:0] blocked;
    logic                 restore_current[0:7];            //restore belongs to the flush running now
    logic                 update_hit[0:1][0:31];           //really write the map
    logic                 restore_hit[0:7];
    logic                 snapshot_hit;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o (guard_done)
    );
    assign init_done_o = guard_done && init_row_q == 32;
    assign blocked     = ~restore_done_i;

    neo_flush_ack #(
        .TRACK_TRANSACTION (1)
    ) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i       (ctrl_flush_valid_i),
        .transaction_i (neo_rtl_pkg::flush_transactions(ctrl_flush_i)),
        .blocked_i     (blocked),
        .ack_o         (ctrl_flush_ack_o)
    );

    // ========== Boot Fill ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)              init_row_q <= 0;
        else if(init_row_q < 32) init_row_q <= init_row_q + 1'b1;
    end

    // ========== Restore Check ==========
    always_comb begin
        for (int p = 0; p < 8; p++)
            restore_current[p] = ctrl_flush_valid_i[restore_bits_i[p].id.hart] &&
                restore_owner_transaction_i[p] == ctrl_flush_i[restore_bits_i[p].id.hart].transaction;
    end

    //old one: always take and drop. Current one: take until flush ack
    always_comb begin
        for (int p = 0; p < 8; p++)
            restore_ready_o[p] = init_done_o && (!restore_current[p] || !ctrl_flush_ack_o[restore_bits_i[p].id.hart]);
    end

    // An offered row is a responsibility even if its transaction became stale.
    assign snapshot_ready_o = init_done_o;

    // ========== Write Check ==========
    //x0 and special file never change
    always_comb begin
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 32; n++)
                update_hit[p][n] = update_valid_i[p] && init_done_o && n < int'(update_bits_i[p].count) &&
                    !killed(update_bits_i[p].entry[n].id, ctrl_flush_i[update_bits_i[p].entry[n].id.hart],
                            ctrl_flush_valid_i[update_bits_i[p].entry[n].id.hart]) &&
                    update_bits_i[p].entry[n].file != NEO_REGFILE_SPECIAL &&
                    !(update_bits_i[p].entry[n].file == NEO_REGFILE_GPR && update_bits_i[p].entry[n].logical == 0);
    end

    always_comb begin
        for (int p = 0; p < 8; p++)
            restore_hit[p] = restore_valid_i[p] && restore_ready_o[p] && restore_current[p] &&
                restore_bits_i[p].file != NEO_REGFILE_SPECIAL &&
                !(restore_bits_i[p].file == NEO_REGFILE_GPR && restore_bits_i[p].logical == 0);
    end

    assign snapshot_hit = snapshot_valid_i && snapshot_ready_o && ctrl_flush_valid_i[snapshot_bits_i.hart] &&
                          snapshot_bits_i.transaction == ctrl_flush_i[snapshot_bits_i.hart].transaction;

    // ========== Map ==========
    //no reset on map, boot fill 慢慢填. Later one in this block wins
    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int f = 0; f < 3; f++)
                    if(init_row_q < 32) map_q[h][f][init_row_q[4:0]] <= boot_phys(neo_regfile_t'(f), h, int'(init_row_q));
            // Ordered event lanes: later entries/lane1 are younger and win WAW.
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 32; n++)
                    if(update_hit[p][n])
                        map_q[update_bits_i[p].entry[n].id.hart][update_bits_i[p].entry[n].file][update_bits_i[p].entry[n].logical] <=
                            update_bits_i[p].entry[n].new_ref;
            // Restore lanes are newest -> oldest; the oldest matching update wins.
            for (int p = 0; p < 8; p++)
                if(restore_hit[p])
                    map_q[restore_bits_i[p].id.hart][restore_bits_i[p].file][restore_bits_i[p].logical] <= restore_bits_i[p].old_ref;
            // a checkpoint installs the whole image in one edge (GPR x0 stays fixed)
            for (int r = 1; r < 96; r++)
                if(snapshot_hit)
                    map_q[snapshot_bits_i.hart][$unsigned(2'(r/32))][$unsigned(5'(r%32))] <= snapshot_bits_i.refs[r];
        end
    end

    // ========== Outputs ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int f = 0; f < 3; f++)
                for (int r = 0; r < 32; r++) image_o[h].refs[f*32+r] = map_q[h][f][r];
    end

    always_comb begin
        ctrl_quiescent_o = ctrl_quiesce_req_i;
        if(snapshot_valid_i) ctrl_quiescent_o[snapshot_bits_i.hart] = 0;
        for (int p = 0; p < 8; p++) if(restore_valid_i[p]) ctrl_quiescent_o[restore_bits_i[p].id.hart] = 0;
    end
`ifndef SYNTHESIS

    // ========== Checks ==========
    always @(posedge clk_i)
        if(rst_ni && snapshot_valid_i && snapshot_ready_o) begin
            for (int p = 0; p < 8; p++)
                assert (!(restore_valid_i[p] && restore_ready_o[p] &&
                          restore_bits_i[p].id.hart == snapshot_bits_i.hart &&
                                    restore_owner_transaction_i[p]==snapshot_bits_i.transaction))
                else $fatal(1, "simultaneous snapshot and undo for the same hart");
        end
    for (genvar p = 0; p < 2; p++) begin
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            update_valid_i[p] |-> init_done_o && update_bits_i[p].count <= 32);
    end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_rename_map_checks.svh"
`endif
`endif

endmodule
