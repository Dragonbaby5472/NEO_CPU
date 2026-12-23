// =====================================================================
// File        : neo_rename_snapshot.sv
// Author      : Neo Tsai
// Description : Register RAT checkpoints: 8/hart by default, each a whole
//               pre-publication image (GPR, FPR and VR, 96 refs) captured in one edge.
//               A checkpoint is taken at the publication that follows a group with a
//               control transfer, so its boundary (the group's first seq - 1) lies
//               just after that branch, with the history cursor of that edge; when all
//               checkpoint slots are live the one with the youngest boundary is
//               replaced. A checkpoint is dropped once retirement passes its boundary
//               or a flush kills it. In the first cycle of a flush the closest
//               checkpoint at or after the surviving cut is selected and offered to
//               the RAT as one packet; the history then undoes only the few killed
//               records between the cut and the image, walking back from the cursor.
//               Without one the history undoes every killed record. The free list is
//               never checkpointed: the history releases each killed record after the
//               undo.
// Interface   : rename publish + RAT image + history cursor in, retire / flush,
//               checkpoint per hart and restore packet to the RAT.
// Note        : CHECKPOINTS 預設8,改的話SW跟著變
// =====================================================================
module neo_rename_snapshot #(
    parameter int CHECKPOINTS = 8
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Publish / Image ==========
    input  logic                                         publish_valid_i[0:1],
    input  neo_contract_types_pkg::neo_rename_publish_t  publish_i[0:1],
    input  neo_contract_types_pkg::neo_rat_image_t       image_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [31:0]                                  cursor_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== Retire / Flush ==========
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,
    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== Checkpoint / Restore Out ==========
    output neo_contract_types_pkg::neo_rat_checkpoint_t  checkpoint_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         restore_valid_o,
    input  logic                                         restore_ready_i,
    output neo_contract_types_pkg::neo_rat_restore_t     restore_o,
    // ========== Control ==========
    output logic                                         init_done_o,

    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_ack_o,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] quiescent_o
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int N = CHECKPOINTS, SW = $clog2(N);

    logic                 valid_q[0:NEO_HARTS-1][0:N-1];
    logic [31:0]          boundary_q[0:NEO_HARTS-1][0:N-1]; //first seq-1
    logic [31:0]          cursor_q[0:NEO_HARTS-1][0:N-1];   //history pos
    neo_rat_image_t       image_q[0:NEO_HARTS-1][0:N-1];
    neo_rat_checkpoint_t  selected_q[0:NEO_HARTS-1];        //the one used by this flush
    logic [SW-1:0]        selected_slot_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] seen_q;                           //flush seen last cycle
    logic [NEO_HARTS-1:0] branch_q;                         //armed by branch group
    logic [NEO_HARTS-1:0] branch_d;
    logic                 held_valid_q;                     //restore not taken yet, hold it
    neo_rat_restore_t     held_q;
    logic [1:0]           offer_rr_q;                       //hart rr
    logic                 retired_v[0:NEO_HARTS-1];
    logic [31:0]          retired[0:NEO_HARTS-1];           //youngest retired seq
    logic [31:0]          surviving[0:NEO_HARTS-1];         //youngest seq not killed
    logic                 new_flush[0:NEO_HARTS-1];
    logic                 past[0:NEO_HARTS-1][0:N-1];       //retired over the boundary, image not safe now
    logic                 publish_hit[0:NEO_HARTS-1][0:1];  //lane p publishes for hart h
    logic                 capture[0:NEO_HARTS-1];
    int                   capture_lane[0:NEO_HARTS-1];      //-1 = none
    int                   capture_slot[0:NEO_HARTS-1];
    logic [31:0]          capture_seq[0:NEO_HARTS-1];       //boundary of new image
    int                   winner[0:NEO_HARTS-1];            //-1 = no image to use
    int                   pick;                             //hart to restore, -1 = none
    int                   offer;                            //same, but held one first
    logic                 restore_fire;
    logic [NEO_HARTS-1:0] busy;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack #(
        .TRACK_TRANSACTION (1)
    ) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i       (flush_valid_i),
        .transaction_i (neo_rtl_pkg::flush_transactions(flush_i)),
        .blocked_i     (busy),
        .ack_o         (flush_ack_o)
    );

    // a group containing a control transfer arms the next publication of its hart
    function automatic logic has_branch(input neo_rename_publish_t pub);
        for (int n = 0; n < 4; n++) if(n < int'(pub.count) && pub.uops[n].fu == NEO_FU_BR) return 1;
        return 0;
    endfunction

    // ========== Retire / Flush Check ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            retired_v[h] = retire_valid_i[h] && retire_i[h].count != 0;
            retired[h]   = retire_i[h].id[$unsigned(3'(retire_i[h].count - 1'b1))].seq;
            surviving[h] = flush_i[h].cut_seq - 32'(flush_i[h].kill_equal);
            new_flush[h] = flush_valid_i[h] && (!seen_q[h] || selected_q[h].transaction != flush_i[h].transaction);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int n = 0; n < N; n++) past[h][n] = retired_v[h] && seq_younger(retired[h], boundary_q[h][n]);
    end

    // ========== Winner ==========
    // the closest live checkpoint at or after the surviving cut
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            winner[h] = -1;
            for (int n = 0; n < N; n++)
                if(valid_q[h][n] && !past[h][n] && !seq_younger(surviving[h], boundary_q[h][n]) &&
                   (winner[h] < 0 || seq_younger(boundary_q[h][winner[h]], boundary_q[h][n]))) winner[h] = n;
        end
    end

    // ========== Capture ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 2; p++)
                publish_hit[h][p] = publish_valid_i[p] && publish_i[p].count != 0 &&
                    publish_i[p].uops[0].id.arch.hart == 2'(h);
    end

    // lane0 of the hart, or lane1 when lane0 is another hart's (its image would omit lane0's definitions)
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(!branch_q[h] || flush_valid_i[h]) capture_lane[h] = -1;
            else if(publish_hit[h][0])           capture_lane[h] = 0;
            else if(publish_hit[h][1])           capture_lane[h] = 1;
            else                                 capture_lane[h] = -1;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            capture[h]     = capture_lane[h] >= 0 && init_done_o;
            capture_seq[h] = publish_i[(capture_lane[h] == 1)? 1 : 0].uops[0].id.arch.seq - 32'd1;
        end
    end

    // empty one first. All live: replace the one with the youngest boundary. The oldest unresolved branches resolve
    // (and mispredict) first, so they keep their images; a younger branch then walks back from the new, nearby image.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            capture_slot[h] = 0;
            for (int n = 1; n < N; n++) if(seq_younger(boundary_q[h][n], boundary_q[h][capture_slot[h]])) capture_slot[h] = n;
            for (int n = N-1; n >= 0; n--) if(!valid_q[h][n]) capture_slot[h] = n;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            branch_d[h] = branch_q[h] && capture_lane[h] < 0;
            for (int p = 0; p < 2; p++) begin
                if(publish_hit[h][p] && has_branch(publish_i[p]))            branch_d[h] = 1;
                else if(publish_hit[h][p] && capture_lane[h] >= 0)           branch_d[h] = 0;
            end
            if(flush_valid_i[h]) branch_d[h] = 0;
        end
    end

    // ========== Restore Offer ==========
    // one restore offer at a time, the harts in turn
    always_comb begin
        pick = -1;
        for (int off = NEO_HARTS-1; off >= 0; off--)
            if(flush_valid_i[(int'(offer_rr_q) + off) % NEO_HARTS] && selected_q[(int'(offer_rr_q) + off) % NEO_HARTS].valid &&
               !selected_q[(int'(offer_rr_q) + off) % NEO_HARTS].installed) pick = (int'(offer_rr_q) + off) % NEO_HARTS;
    end

    assign offer           = (held_valid_q)? int'(held_q.hart) : pick;
    assign restore_valid_o = held_valid_q || pick >= 0;
    assign restore_fire    = restore_valid_o && restore_ready_i;

    always_comb begin
        restore_o = '0;
        if(held_valid_q) restore_o = held_q;
        else if(pick >= 0) begin
            restore_o.hart        = 2'(pick);
            restore_o.transaction = selected_q[pick].transaction;
            restore_o.refs        = image_q[pick][selected_slot_q[pick]].refs;
        end
    end

    // ========== Busy ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            busy[h] = (selected_q[h].valid && !selected_q[h].installed) || (new_flush[h] && winner[h] >= 0) ||
                      (held_valid_q && held_q.hart == 2'(h));
    end

    assign quiescent_o = ~busy;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) checkpoint_o[h] = selected_q[h];
    end

    // ========== Held Restore ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) held_valid_q <= 0;
        else        held_valid_q <= restore_valid_o && !restore_ready_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                                     held_q <= '0;
        else if(!held_valid_q && restore_valid_o && !restore_ready_i) held_q <= restore_o;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)           offer_rr_q <= 0;
        else if(restore_fire) offer_rr_q <= neo_hart_next(2'(offer));
    end

    // ========== Seen / Branch ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) seen_q <= 0;
        else        seen_q <= flush_valid_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) branch_q <= 0;
        else        branch_q <= branch_d;
    end

    // ========== Selected ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) selected_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(!flush_valid_i[h]) selected_q[h] <= '0;
                else if(new_flush[h]) begin
                    selected_q[h].valid       <= winner[h] >= 0;
                    selected_q[h].installed   <= 0;
                    selected_q[h].boundary    <= (winner[h] >= 0)? boundary_q[h][winner[h]] : 32'd0;
                    selected_q[h].transaction <= flush_i[h].transaction;
                    selected_q[h].cursor      <= (winner[h] >= 0)? cursor_q[h][winner[h]] : 32'd0;
                end
                else if(restore_fire && offer == h && selected_q[h].transaction == restore_o.transaction)
                    selected_q[h].installed <= 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) selected_slot_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(new_flush[h]) selected_slot_q[h] <= SW'(winner[h] >= 0 ? winner[h] : 0);
    end

    // ========== Images ==========
    // retirement past a boundary: the image may hold refs released since
    // images past the surviving cut hold killed mappings; the selected one is read before any recapture
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int n = 0; n < N; n++) valid_q[h][n] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int n = 0; n < N; n++) begin
                    if(capture[h] && capture_slot[h] == n)
                        valid_q[h][n] <= !retired_v[h] || !seq_younger(retired[h], capture_seq[h]);
                    else if(past[h][n] || (new_flush[h] && seq_younger(boundary_q[h][n], surviving[h])))
                        valid_q[h][n] <= 0;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int n = 0; n < N; n++) boundary_q[h][n] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) if(capture[h]) boundary_q[h][capture_slot[h]] <= capture_seq[h];
    end

    // the history position of this group's first record, right after the boundary record
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int n = 0; n < N; n++) cursor_q[h][n] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) if(capture[h]) cursor_q[h][capture_slot[h]] <= cursor_i[h];
    end

    //image no reset, valid is enough
    always_ff @(posedge clk_i) begin
        for (int h = 0; h < NEO_HARTS; h++) if(rst_ni && capture[h]) image_q[h][capture_slot[h]] <= image_i[h];
    end
`ifndef SYNTHESIS
    initial assert (CHECKPOINTS == 4 || CHECKPOINTS == 8);
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        restore_valid_o && !restore_ready_i |=> restore_valid_o && $stable(restore_o));
`endif

endmodule
