// =====================================================================
// File        : neo_rename_history.sv
// Author      : Neo Tsai
// Description : Two ordered publication FIFOs per hart merge into eight adjacent
//               log-bank writes per cycle. Undo leaves through held offers with independent
//               backpressure. Undo
//               completion is tagged by transaction and follows every actual RAT
//               update, including a stalled final batch.
//               Per hart 384 records in 8 banks x 48 rows (1R1W RAM). Retire and the
//               post-flush tail retreat release mappings to the pool, flush undo walks
//               back newest first (from the checkpoint cursor when there is one) and
//               restores the RAT.
// Interface   : map delta x2 (rename), retire, restore x8 to the RAT, release x8 to
//               the pool, checkpoint cursor, credits.
// Note        : peek_q 有assign但只剩註解提到,實際沒讀(not use)
//               log_q 只給assert
// =====================================================================
module neo_rename_history (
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

    // ========== Update / Retire ==========
    input  logic                                         update_valid_i[0:1],
    input  neo_contract_types_pkg::neo_map_delta_t       update_bits_i[0:1],
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== Restore (RAT) / Release (pool) ==========
    output logic                                         restore_valid_o[0:7],
    output neo_contract_types_pkg::neo_history_t         restore_bits_o[0:7],
    input  logic                                         restore_ready_i[0:7],
    output logic                                         release_valid_o[0:7],
    output neo_contract_types_pkg::neo_phys_ref_t        release_bits_o[0:7],
    input  logic                                         release_ready_i[0:7],
    output neo_contract_types_pkg::neo_history_credit_t  available_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] restore_done_o,
    output logic [1:0]                                   release_hart_o[0:7],
    // ========== Checkpoint ==========
    input  neo_contract_types_pkg::neo_rat_checkpoint_t  checkpoint_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [31:0]                                  cursor_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [15:0]                                  restore_transaction_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] checkpoint_installing_i,
    output logic [15:0]                                  restore_owner_transaction_o[0:7]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int DW = $bits(neo_map_delta_t);
    localparam int LPH = 8 / NEO_HARTS; //output lanes per hart

    // ========== Log Storage / Pointers ==========
    // Per hart: 384 records in eight 48-row banks, 1R1W per bank.
    // Payload RAM has no reset. Head/tail reads are adjacent and use distinct
    // banks. A registered lookahead cache separates RAM access from recovery.
    // Each [hart][bank] is a 48x122 1R1W RAM (neo_rf_1r1w, clocked read, write-first bypass). The lookahead
    // addresses below are issued one cycle early, so the RAM output lines up with peek_q.
    logic [5:0]           bank_raddr[0:NEO_HARTS-1][0:7];
    neo_history_t         bank_rdata[0:NEO_HARTS-1][0:7];
    logic                 write_valid[0:NEO_HARTS-1][0:7];
    logic [5:0]           write_row[0:NEO_HARTS-1][0:7];
    neo_history_t         write_value[0:NEO_HARTS-1][0:7];
    logic [8:0]           head_q[0:NEO_HARTS-1];
    logic [8:0]           head_d[0:NEO_HARTS-1];
    logic [8:0]           tail_q[0:NEO_HARTS-1];
    logic [8:0]           tail_d[0:NEO_HARTS-1];
    logic [8:0]           count_q[0:NEO_HARTS-1];
    logic [8:0]           count_d[0:NEO_HARTS-1];
    // Positions are logical record counts; tail_log_q is the logical position of tail_q.
    logic [31:0]          published_cursor_q[0:NEO_HARTS-1];
    logic [31:0]          cursor_next[0:NEO_HARTS-1];
    logic [31:0]          tail_log_q[0:NEO_HARTS-1];
    logic [31:0]          tail_log_d[0:NEO_HARTS-1];

    // ========== Credit ==========
    logic [9:0]           scalar_q[0:NEO_HARTS-1];
    logic [9:0]           scalar_d[0:NEO_HARTS-1];
    logic [9:0]           vector_q[0:NEO_HARTS-1];
    logic [9:0]           vector_d[0:NEO_HARTS-1];
    logic [63:0]          add_scalar[0:NEO_HARTS-1];       //new records
    logic [63:0]          add_vector[0:NEO_HARTS-1];
    logic [7:0]           ack_scalar[0:NEO_HARTS-1];       //pool took it
    logic [7:0]           ack_vector[0:NEO_HARTS-1];
    logic [7:0]           zero_scalar[0:NEO_HARTS-1];      //nothing to release, just gone
    logic [7:0]           zero_vector[0:NEO_HARTS-1];

    // ========== Flush State ==========
    logic                 retired_valid_q[0:NEO_HARTS-1];
    logic [31:0]          retired_seq_q[0:NEO_HARTS-1];
    logic [15:0]          restore_txn_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] transaction_start;               //new flush txn
    // cycles since the flush began; the checkpoint selection is registered one cycle in
    logic [1:0]           delay_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] blocked;
    logic [NEO_HARTS-1:0] fast;                            //checkpoint is usable
    int                   first_flush;                     //lowest flushing hart, -1 = none

    // ========== Ingress ==========
    logic                 update_hit[0:NEO_HARTS-1][0:1];  //lane p is for hart h
    logic [NEO_HARTS-1:0] incoming;
    logic                 ingress_valid[0:NEO_HARTS-1][0:1];
    logic                 ingress_ready[0:NEO_HARTS-1][0:1];
    logic                 ingress_pop[0:NEO_HARTS-1][0:1];
    logic [2:0]           ingress_count[0:NEO_HARTS-1][0:1];
    logic [DW-1:0]        ingress_data[0:NEO_HARTS-1][0:1];
    neo_map_delta_t       packet[0:NEO_HARTS-1][0:1];
    logic                 input_empty[0:NEO_HARTS-1];
    // A head can only be followed by the other lane when no hidden packet in
    // its own FIFO is older. Store just the first sequence of each packet;
    // these pointers advance on exactly the same pushes/pops as the payload.
    logic [31:0]          first_seq_q[0:NEO_HARTS-1][0:1][0:5];
    logic [2:0]           seq_read_q[0:NEO_HARTS-1][0:1];
    logic [2:0]           seq_write_q[0:NEO_HARTS-1][0:1];
    logic [2:0]           next_packet[0:NEO_HARTS-1];
    logic                 merge_second_safe[0:NEO_HARTS-1];
    logic [5:0]           cursor_q[0:NEO_HARTS-1][0:1];    //position in the head packet
    logic [5:0]           cursor_d[0:NEO_HARTS-1][0:1];
    logic [31:0]          lane_seq[0:NEO_HARTS-1][0:1];    //seq at cursor
    int                   selected[0:NEO_HARTS-1];         //older fifo, -1 = none
    logic                 merge_go[0:NEO_HARTS-1];
    int                   primary_left[0:NEO_HARTS-1];
    int                   merge_lane[0:NEO_HARTS-1][0:7];  //record n comes from this fifo
    int                   merge_pos[0:NEO_HARTS-1][0:7];
    logic [7:0]           accepted_lanes[0:NEO_HARTS-1];
    logic [7:0]           consumed_lanes[0:NEO_HARTS-1][0:1];
    int                   accepted[0:NEO_HARTS-1];
    int                   consumed[0:NEO_HARTS-1][0:1];

    // ========== Peek ==========
    // Compare in physical bank order before rotating only the one-bit predicates.
    // The 122-bit payload is selected once, after allocation is known.
    logic [7:0]           bank_vr[0:NEO_HARTS-1];
    logic [7:0]           bank_dead[0:NEO_HARTS-1];
    logic [7:0]           bank_retired[0:NEO_HARTS-1];
    logic [7:0]           bank_zero[0:NEO_HARTS-1];
    logic [7:0]           peek_vr[0:NEO_HARTS-1];
    logic [7:0]           peek_dead[0:NEO_HARTS-1];
    logic [7:0]           peek_retired[0:NEO_HARTS-1];
    logic [7:0]           peek_zero[0:NEO_HARTS-1];
    logic                 peek_valid_q[0:NEO_HARTS-1][0:7];
    logic                 peek_valid_d[0:NEO_HARTS-1][0:7];
    logic                 peek_tail_q[0:NEO_HARTS-1];      //reads from the tail side
    logic                 peek_tail_d[0:NEO_HARTS-1];
    logic [8:0]           peek_pointer_q[0:NEO_HARTS-1][0:7];
    logic [8:0]           peek_pointer_d[0:NEO_HARTS-1][0:7];
    neo_history_t         peek_q[0:NEO_HARTS-1][0:7];      //RAM output of the lane's bank //not use
    logic                 undoing[0:NEO_HARTS-1];
    logic [8:0]           peek_base[0:NEO_HARTS-1];

    // ========== Restore Lanes ==========
    // Owner hart of each output lane. Lanes 2h/2h+1 belong to hart h, but the lowest flushing hart also borrows the
    // free lanes of harts that are not flushing, so a single recovering hart undoes up to eight records per cycle.
    logic                 out_valid_q[0:7];
    logic                 out_valid_d[0:7];
    logic                 restore_q[0:7];
    logic                 restore_d[0:7];
    neo_history_t         out_q[0:7];
    neo_history_t         out_d[0:7];
    logic [15:0]          out_transaction_q[0:7];
    logic [15:0]          out_transaction_d[0:7];
    logic [1:0]           owner_q[0:7];
    logic [1:0]           owner_d[0:7];
    logic                 restore_wait[0:7];               //must go after a lower lane
    logic                 lane_live[0:7];                  //still not taken after this cycle
    logic [NEO_HARTS-1:0] lane_held;                       //hart still has live lanes

    // ========== Undo ==========
    // Flush undo: 0 waiting to start, 1 walking back from uptr toward the cut, 2 done.
    logic [1:0]           undo_q[0:NEO_HARTS-1];
    logic [1:0]           undo_d[0:NEO_HARTS-1];
    logic [8:0]           uptr_q[0:NEO_HARTS-1];
    logic [8:0]           uptr_d[0:NEO_HARTS-1];
    logic [31:0]          ulog_q[0:NEO_HARTS-1];
    logic [31:0]          ulog_d[0:NEO_HARTS-1];
    logic [31:0]          undo_from[0:NEO_HARTS-1];        //start position
    logic                 undo_ready[0:NEO_HARTS-1];
    logic                 undo_go[0:NEO_HARTS-1];
    logic                 undo_walk[0:NEO_HARTS-1];
    int                   undo_left[0:NEO_HARTS-1];
    logic [7:0]           undo_peek[0:NEO_HARTS-1];        //peek n is the record we want
    logic [7:0]           undo_ok[0:NEO_HARTS-1];
    logic [7:0]           undo_lanes[0:NEO_HARTS-1];       //lanes this hart can use
    int                   undo_take[0:NEO_HARTS-1];
    logic                 undo_done[0:NEO_HARTS-1];
    logic                 undo_finish[0:NEO_HARTS-1];
    // Background retreat of the tail to the cut (logical rcut_q), releasing each killed new_ref.
    logic [NEO_HARTS-1:0] retreat_q;
    logic [NEO_HARTS-1:0] retreat_d;
    logic [31:0]          rcut_q[0:NEO_HARTS-1];
    logic [31:0]          rcut_d[0:NEO_HARTS-1];

    // ========== Release ==========
    // Retirement and the post-flush retreat each reclaim up to eight mappings of one hart per cycle through these
    // global release registers.
    logic                 release_valid_q[0:7];
    logic                 release_valid_d[0:7];
    neo_phys_ref_t        release_ref_q[0:7];
    neo_phys_ref_t        release_ref_d[0:7];
    logic [1:0]           release_hart_q[0:7];
    logic [1:0]           release_hart_d[0:7];
    logic [1:0]           release_rr_q;
    logic [1:0]           release_rr_d;
    logic [7:0]           release_free;
    int                   release_capacity;
    logic [1:0]           turn_hart[0:NEO_HARTS-1];        //rr order
    logic [7:0]           release_ok[0:NEO_HARTS-1];
    logic [7:0]           release_nonzero[0:NEO_HARTS-1];
    logic [31:0]          release_demand;                  //in rr order
    int                   earlier[0:NEO_HARTS-1];          //slots used by earlier turns
    logic [7:0]           release_take[0:NEO_HARTS-1];
    int                   release_num[0:NEO_HARTS-1];

    // ========== Functions ==========
    function automatic logic [8:0] step(input logic [8:0] pointer, input int delta); //wrap 384
        int value;
        value = int'(pointer) + delta;
        if(value >= 384) value -= 384;
        if(value < 0) value += 384;
        return 9'(value);
    endfunction

    // All regular walks move by at most eight records. Precompute the nine
    // pointer values from registered state; late take only drives an AND-OR.
    function automatic logic [8:0] step_lanes(input logic [8:0] pointer, input logic [3:0] amount, input logic backward_);
        logic [8:0] result_;
        result_ = '0;
        for (int n = 0; n <= 8; n++)
            result_ |= (backward_ ? step(pointer, -n) : step(pointer, n)) & {9{amount == 4'(n)}};
        return result_;
    endfunction

    function automatic int count8(input logic [7:0] mask);
        return int'(popcount32({24'b0, mask}));
    endfunction

    //keep the ones before the first 0
    function automatic logic [7:0] prefix8(input logic [7:0] mask);
        logic [7:0] p;
        p = mask & ((mask << 1) | 8'h01);
        p = p & ((p << 2) | 8'h03);
        p = p & ((p << 4) | 8'h0f);
        return p;
    endfunction

    // hart h owns an output lane (this cycle's next state / the registered state)
    function automatic logic held(input int h);
        for (int p = 0; p < 8; p++) if(out_valid_d[p] && owner_d[p] == 2'(h)) return 1;
        return 0;
    endfunction

    function automatic logic held_q(input int h);
        for (int p = 0; p < 8; p++) if(out_valid_q[p] && owner_q[p] == 2'(h)) return 1;
        return 0;
    endfunction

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
        .valid_i       (ctrl_flush_valid_i),
        .transaction_i (neo_rtl_pkg::flush_transactions(ctrl_flush_i)),
        .blocked_i     (blocked),
        .ack_o         (ctrl_flush_ack_o)
    );

    // ========== Flush State ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            transaction_start[h] = ctrl_flush_valid_i[h] && restore_txn_q[h] != ctrl_flush_i[h].transaction;
            fast[h]              = checkpoint_i[h].valid && checkpoint_i[h].transaction == ctrl_flush_i[h].transaction;
        end
    end

    always_comb begin
        first_flush = -1;
        for (int h = NEO_HARTS-1; h >= 0; h--) if(ctrl_flush_valid_i[h]) first_flush = h;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) restore_txn_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(ctrl_flush_valid_i[h] && (delay_q[h] == 0 || transaction_start[h])) restore_txn_q[h] <= ctrl_flush_i[h].transaction;
    end

    //stop at 2
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) delay_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(!ctrl_flush_valid_i[h])    delay_q[h] <= 0;
                else if(transaction_start[h]) delay_q[h] <= 1;
                else if(delay_q[h] != 2)      delay_q[h] <= delay_q[h] + 1'b1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) retired_valid_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) if(retire_valid_i[h]) retired_valid_q[h] <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) retired_seq_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(retire_valid_i[h]) retired_seq_q[h] <= retire_bits_i[h].id[$unsigned(3'(retire_bits_i[h].count-1'b1))].seq;
    end

    // ========== Ingress FIFO (2 per hart) ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int p = 0; p < 2; p++)
                update_hit[h][p] = update_valid_i[p] && update_bits_i[p].count != 0 && update_bits_i[p].entry[0].id.hart == 2'(h);
            incoming[h]    = update_hit[h][0] || update_hit[h][1];
            input_empty[h] = !ingress_valid[h][0] && !ingress_valid[h][1] && !incoming[h];
        end
    end

    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_ingress_hart
        for (genvar p = 0; p < 2; p++) begin : g_ingress
            neo_rv_fifo #(
                .WIDTH (DW),
                .DEPTH (6)
            ) u_fifo (
                .clk_i,
                .rst_ni,
                .push_valid_i (update_hit[h][p] && init_done_o),
                .push_ready_o (ingress_ready[h][p]),
                .push_bits_i  (update_bits_i[p]),
                .pop_valid_o  (ingress_valid[h][p]),
                .pop_ready_i  (ingress_pop[h][p]),
                .pop_bits_o   (ingress_data[h][p]),
                .count_o      (ingress_count[h][p])
            );
            assign packet[h][p] = neo_map_delta_t'(ingress_data[h][p]);

            always_ff @(posedge clk_i or negedge rst_ni) begin
                if(!rst_ni) seq_write_q[h][p] <= 0;
                else if(update_hit[h][p] && init_done_o && ingress_ready[h][p])
                    seq_write_q[h][p] <= (seq_write_q[h][p] == 5)? 0 : seq_write_q[h][p] + 1'b1;
            end

            always_ff @(posedge clk_i or negedge rst_ni) begin
                if(!rst_ni) seq_read_q[h][p] <= 0;
                else if(ingress_valid[h][p] && ingress_pop[h][p])
                    seq_read_q[h][p] <= (seq_read_q[h][p] == 5)? 0 : seq_read_q[h][p] + 1'b1;
            end

            //no reset
            always_ff @(posedge clk_i) begin
                if(rst_ni && update_hit[h][p] && init_done_o && ingress_ready[h][p])
                    first_seq_q[h][p][seq_write_q[h][p]] <= update_bits_i[p].entry[0].id.seq;
            end
        end
    end

    // ========== Merge ==========
    // Merge the two same-hart FIFO heads in program order. No scan across
    // unrelated harts and no dependent linked-list memory reads. Writes wait
    // while the tail retreats.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 2; p++) lane_seq[h][p] = packet[h][p].entry[cursor_q[h][p][4:0]].id.seq;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(ingress_valid[h][1] && (!ingress_valid[h][0] || seq_younger(lane_seq[h][0], lane_seq[h][1]))) selected[h] = 1;
            else if(ingress_valid[h][0])                                                                     selected[h] = 0;
            else                                                                                             selected[h] = -1;
            merge_go[h] = selected[h] >= 0 && !retreat_q[h];
        end
    end

    //fifo 1 - selected can follow only if no older one is hidden
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            next_packet[h]       = (seq_read_q[h][selected[h][0]] == 5)? 0 : seq_read_q[h][selected[h][0]] + 1'b1;
            merge_second_safe[h] = merge_go[h] && (ingress_count[h][selected[h][0]] < 2 ||
                seq_younger(first_seq_q[h][selected[h][0]][next_packet[h]], lane_seq[h][!selected[h][0]]));
        end
    end

    // Both FIFO heads and the hidden next-packet sequence are registered.
    // Concatenate only consecutive oldest prefixes into one eight-record
    // bank write, rather than wasting half the log
    // bandwidth on a four-instruction publication. Each adjacent bank is
    // written at most once, including the 384-entry wrap.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            primary_left[h] = int'(packet[h][selected[h][0]].count) - int'(cursor_q[h][selected[h][0]]);
            for (int n = 0; n < 8; n++) begin
                merge_lane[h][n] = (n < primary_left[h])? int'(selected[h][0]) : int'(!selected[h][0]);
                merge_pos[h][n]  = int'(cursor_q[h][merge_lane[h][n][0]]) + ((n < primary_left[h])? n : n - primary_left[h]);
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int n = 0; n < 8; n++)
                accepted_lanes[h][n] = merge_go[h] && ingress_valid[h][merge_lane[h][n][0]] &&
                    (merge_lane[h][n] == selected[h] || merge_second_safe[h]) &&
                    merge_pos[h][n] < int'(packet[h][merge_lane[h][n][0]].count) && int'(count_q[h]) + n < 384;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 8; n++) consumed_lanes[h][p][n] = accepted_lanes[h][n] && merge_lane[h][n] == p;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            accepted[h] = count8(accepted_lanes[h]);
            for (int p = 0; p < 2; p++) consumed[h][p] = count8(consumed_lanes[h][p]);
        end
    end

    // ========== Log Write ==========
    always_comb begin
        logic [8:0] pointer;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int b = 0; b < 8; b++) begin
                write_valid[h][b] = 0;
                write_row[h][b]   = 0;
                write_value[h][b] = '0;
            end
            for (int n = 0; n < 8; n++) begin
                pointer = step(tail_q[h], n);
                if(accepted_lanes[h][n]) begin
                    write_valid[h][pointer[2:0]] = 1;
                    write_row[h][pointer[2:0]]   = pointer[8:3];
                    write_value[h][pointer[2:0]] = packet[h][merge_lane[h][n][0]].entry[$unsigned(5'(merge_pos[h][n]))];
                end
            end
        end
    end

    // ========== Ingress Cursor ==========
    //whole packet is used, pop it
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 2; p++) begin
                cursor_d[h][p]    = cursor_q[h][p] + 6'(consumed[h][p]);
                ingress_pop[h][p] = consumed[h][p] != 0 && cursor_d[h][p] == packet[h][p].count;
                if(ingress_pop[h][p]) cursor_d[h][p] = 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int p = 0; p < 2; p++) cursor_q[h][p] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) for (int p = 0; p < 2; p++) cursor_q[h][p] <= cursor_d[h][p];
    end

    // ========== Peek Predicates ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int b = 0; b < 8; b++) begin
                bank_vr[h][b]      = bank_rdata[h][b].file == NEO_REGFILE_VR;
                bank_dead[h][b]    = killed(bank_rdata[h][b].id, ctrl_flush_i[h], 1'b1);
                bank_retired[h][b] = !seq_younger(bank_rdata[h][b].id.seq, retired_seq_q[h]);
                bank_zero[h][b]    = (retreat_q[h])? is_zero(bank_rdata[h][b].new_ref) : is_zero(bank_rdata[h][b].old_ref);
            end
    end

    //bank order -> record order
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int n = 0; n < 8; n++) begin
                peek_vr[h][n]      = bank_vr[h][peek_pointer_q[h][n][2:0]];
                peek_dead[h][n]    = bank_dead[h][peek_pointer_q[h][n][2:0]];
                peek_retired[h][n] = bank_retired[h][peek_pointer_q[h][n][2:0]];
                peek_zero[h][n]    = bank_zero[h][peek_pointer_q[h][n][2:0]];
            end
    end

    // ========== Restore Out ==========
    // A batch holds newer records in lower lanes (the map applies higher lanes last, so the oldest undo wins).
    // A lane is offered only while every lower lane of the same batch transfers on that edge or already has.
    always_comb begin
        for (int p = 0; p < 8; p++) begin
            restore_wait[p] = 0;
            for (int q = 0; q < p; q++)
                if(out_valid_q[q] && restore_q[q] && owner_q[q] == owner_q[p] &&
                   ((out_q[p].file == NEO_REGFILE_VR && out_q[q].file == NEO_REGFILE_VR) || !restore_ready_i[q]))
                    restore_wait[p] = 1;
        end
    end

    always_comb begin
        for (int p = 0; p < 8; p++) begin
            restore_valid_o[p]             = out_valid_q[p] && restore_q[p] && !restore_wait[p];
            restore_bits_o[p]              = (restore_valid_o[p])? out_q[p] : '0;
            restore_owner_transaction_o[p] = out_transaction_q[p];
        end
    end

    // undo lanes only restore: the record stays in the log until the retreat releases it
    always_comb begin
        for (int p = 0; p < 8; p++) lane_live[p] = out_valid_q[p] && restore_q[p] && !(restore_valid_o[p] && restore_ready_i[p]);
    end

    always_comb begin
        lane_held = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 8; p++) if(lane_live[p] && owner_q[p] == 2'(h)) lane_held[h] = 1;
    end

    // ========== Undo Start ==========
    // Flush undo, restore only and newest first. With a checkpoint it starts at the image's cursor (the records
    // after it are covered by the image), otherwise at the tail; it stops at the first surviving record.
    // A batch may follow the previous one back to back: the previous (newer) records leave on this edge, the
    // next (older) batch is applied after them, so the oldest undo still wins.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            undo_from[h]  = (fast[h])? checkpoint_i[h].cursor : tail_log_q[h];
            undo_ready[h] = delay_q[h] != 0 && input_empty[h] && !retreat_q[h] &&
                (!fast[h] || checkpoint_i[h].installed || checkpoint_installing_i[h]);
            undo_go[h]    = ctrl_flush_valid_i[h] && !transaction_start[h] && undo_q[h] == 0 && undo_ready[h];
            undo_walk[h]  = ctrl_flush_valid_i[h] && !transaction_start[h] && undo_q[h] == 1 && !lane_held[h];
        end
    end

    // ========== Undo Batch ==========
    // restore output lanes: 8/NEO_HARTS per hart (four each); a flushing hart may also use the lanes of
    // harts that are neither flushing nor holding
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int lane = 0; lane < 8; lane++)
                undo_lanes[h][lane] = !lane_live[lane] && (lane / LPH == h ||
                    (first_flush == h && !ctrl_flush_valid_i[lane/LPH] && !lane_held[lane/LPH]));
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            undo_left[h] = int'(count_q[h]) - int'(tail_log_q[h] - ulog_q[h]);
            for (int n = 0; n < 8; n++)
                undo_peek[h][n] = peek_tail_q[h] && peek_valid_q[h][n] && peek_pointer_q[h][n] == step(uptr_q[h], -1-n);
        end
    end

    // Prefix validity is independent of the lane allocation. One vr max in a batch
    always_comb begin
        logic [7:0] eligible;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int n = 0; n < 8; n++)
                eligible[n] = n < undo_left[h] && undo_peek[h][n] && peek_dead[h][n] && count8(peek_vr[h] & (8'hff >> (7-n))) <= 1;
            undo_ok[h] = prefix8(eligible);
        end
    end

    always_comb begin
        logic [7:0] records;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int n = 0; n < 8; n++) records[n] = undo_ok[h][n] && n < count8(undo_lanes[h]);
            undo_take[h] = count8(records);
        end
    end

    //no more record, or next one survives
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            undo_done[h] = undo_take[h] >= undo_left[h];
            for (int n = 0; n < 8; n++) if(undo_take[h] == n && undo_peek[h][n] && !peek_dead[h][n]) undo_done[h] = 1;
            undo_finish[h] = undo_walk[h] && undo_done[h];
        end
    end

    // ========== Restore Lanes ==========
    always_comb begin
        int rank_;
        for (int p = 0; p < 8; p++) begin
            out_valid_d[p]       = lane_live[p];
            restore_d[p]         = restore_q[p] && !(restore_valid_o[p] && restore_ready_i[p]);
            owner_d[p]           = owner_q[p];
            out_d[p]             = out_q[p];
            out_transaction_d[p] = out_transaction_q[p];
        end
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 8; p++) begin
                rank_ = count8(undo_lanes[h] & (8'hff >> (8-p))); //free lanes before me
                if(undo_walk[h] && undo_lanes[h][p] && rank_ < undo_take[h]) begin
                    out_valid_d[p]       = 1;
                    restore_d[p]         = 1;
                    owner_d[p]           = 2'(h);
                    out_transaction_d[p] = restore_txn_q[h];
                    out_d[p]             = '0;
                    for (int n = 0; n < 8; n++)
                        for (int b = 0; b < 8; b++)
                            out_d[p] |= bank_rdata[h][b] & {$bits(neo_history_t){rank_ == n && peek_pointer_q[h][n][2:0] == 3'(b)}};
                end
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 8; p++) begin
                out_valid_q[p]       <= 0;
                restore_q[p]         <= 0;
                owner_q[p]           <= 2'(p / 2);
                out_q[p]             <= '0;
                out_transaction_q[p] <= 0;
            end
        else
            for (int p = 0; p < 8; p++) begin
                out_valid_q[p]       <= out_valid_d[p];
                restore_q[p]         <= restore_d[p];
                owner_q[p]           <= owner_d[p];
                out_q[p]             <= out_d[p];
                out_transaction_q[p] <= out_transaction_d[p];
            end
    end

    // ========== Undo State ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(!ctrl_flush_valid_i[h] || transaction_start[h]) undo_d[h] = 0;
            else if(undo_go[h])                                undo_d[h] = 1;
            else if(undo_finish[h])                            undo_d[h] = 2;
            else                                               undo_d[h] = undo_q[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(undo_go[h])        uptr_d[h] = step(tail_q[h], -int'(tail_log_q[h] - undo_from[h]));
            else if(undo_walk[h]) uptr_d[h] = step_lanes(uptr_q[h], 4'(undo_take[h]), 1'b1);
            else                  uptr_d[h] = uptr_q[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(undo_go[h])        ulog_d[h] = undo_from[h];
            else if(undo_walk[h]) ulog_d[h] = ulog_q[h] - 32'(undo_take[h]);
            else                  ulog_d[h] = ulog_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) undo_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) undo_q[h] <= undo_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) uptr_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) uptr_q[h] <= uptr_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) ulog_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) ulog_q[h] <= ulog_d[h];
    end

    // ========== Retreat ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            retreat_d[h] = retreat_q[h];
            if(undo_finish[h]) retreat_d[h] = tail_log_q[h] != ulog_d[h];
            if(release_num[h] != 0 && retreat_q[h] && tail_log_d[h] == rcut_q[h]) retreat_d[h] = 0; //reach the cut
            rcut_d[h] = (undo_finish[h])? ulog_d[h] : rcut_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) retreat_q <= 0;
        else        retreat_q <= retreat_d;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) rcut_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) rcut_q[h] <= rcut_d[h];
    end

    // ========== Release Check ==========
    // Each hart independently computes its eligible prefix and nonzero-ref
    // demand. RR arbitration then needs four small demand sums, never 32
    // serial scans of the next-state output registers.
    //retreat: from tail. Normal: from head, retired only
    always_comb begin
        logic [7:0] eligible;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int n = 0; n < 8; n++) begin
                if(retreat_q[h])
                    eligible[n] = peek_tail_q[h] && tail_log_q[h] - rcut_q[h] > 32'(n) &&
                        peek_valid_q[h][n] && peek_pointer_q[h][n] == step(tail_q[h], -1-n);
                else
                    eligible[n] = !held(h) && !peek_tail_q[h] && count_q[h] > 9'(n) && peek_valid_q[h][n] &&
                        peek_pointer_q[h][n] == step(head_q[h], n) && retired_valid_q[h] && peek_retired[h][n];
            end
            release_ok[h]      = prefix8(eligible);
            release_nonzero[h] = release_ok[h] & ~peek_zero[h];
        end
    end

    // ========== Release Arbiter ==========
    always_comb begin
        for (int p = 0; p < 8; p++) release_free[p] = !release_valid_q[p] || release_ready_i[p];
        release_capacity = count8(release_free);
    end

    always_comb begin
        release_demand = '0;
        for (int turn = 0; turn < NEO_HARTS; turn++) begin
            turn_hart[turn]           = 2'((int'(release_rr_q) + turn) % NEO_HARTS);
            release_demand[turn*8+:8] = release_nonzero[turn_hart[turn]];
        end
    end

    always_comb begin
        for (int turn = 0; turn < NEO_HARTS; turn++) begin
            earlier[turn] = int'(popcount32(release_demand & (32'hffff_ffff >> (32-turn*8))));
            if(earlier[turn] > release_capacity) earlier[turn] = release_capacity;
        end
    end

    always_comb begin
        int rank_;
        for (int h = 0; h < NEO_HARTS; h++) release_take[h] = '0;
        for (int turn = 0; turn < NEO_HARTS; turn++)
            for (int n = 0; n < 8; n++) begin
                rank_ = count8(release_nonzero[turn_hart[turn]] & (8'hff >> (7-n)));
                release_take[turn_hart[turn]][n] = release_ok[turn_hart[turn]][n] && rank_ <= release_capacity - earlier[turn];
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) release_num[h] = count8(release_take[h]);
    end

    always_comb begin
        release_rr_d = release_rr_q;
        for (int turn = 0; turn < NEO_HARTS; turn++)
            if(release_num[turn_hart[turn]] != 0) release_rr_d = neo_hart_next(turn_hart[turn]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) release_rr_q <= 0;
        else        release_rr_q <= release_rr_d;
    end

    // ========== Release Lanes ==========
    //n-th nonzero record goes to n-th free lane
    always_comb begin
        neo_phys_ref_t payload;
        logic [1:0]    hart_;
        logic [1:0]    h;
        logic          grant_;
        logic          hit;
        for (int p = 0; p < 8; p++) begin
            payload = '0;
            hart_   = '0;
            grant_  = 0;
            for (int turn = 0; turn < NEO_HARTS; turn++) begin
                h = turn_hart[turn];
                for (int n = 0; n < 8; n++) begin
                    hit = release_take[h][n] && release_nonzero[h][n] && release_free[p] &&
                        count8(release_free & (8'hff >> (8-p))) == earlier[turn] + count8(release_nonzero[h] & (8'hff >> (8-n)));
                    grant_ |= hit;
                    hart_  |= h & {2{hit}};
                    for (int b = 0; b < 8; b++)
                        payload |= (retreat_q[h] ? bank_rdata[h][b].new_ref : bank_rdata[h][b].old_ref) &
                            {$bits(neo_phys_ref_t){hit && peek_pointer_q[h][n][2:0] == 3'(b)}};
                end
            end
            release_valid_d[p] = grant_ || (release_valid_q[p] && !release_ready_i[p]);
            release_ref_d[p]   = (grant_)? payload : release_ref_q[p];
            release_hart_d[p]  = (grant_)? hart_ : release_hart_q[p];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 8; p++) begin
                release_valid_q[p] <= 0;
                release_ref_q[p]   <= '0;
                release_hart_q[p]  <= 0;
            end
        else
            for (int p = 0; p < 8; p++) begin
                release_valid_q[p] <= release_valid_d[p];
                release_ref_q[p]   <= release_ref_d[p];
                release_hart_q[p]  <= release_hart_d[p];
            end
    end

    always_comb begin
        for (int p = 0; p < 8; p++) begin
            release_valid_o[p] = release_valid_q[p];
            release_bits_o[p]  = (release_valid_q[p])? release_ref_q[p] : '0;
            release_hart_o[p]  = (release_valid_q[p])? release_hart_q[p] : 2'b0;
        end
    end

    // ========== Head / Tail / Count ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            head_d[h] = (release_num[h] != 0 && !retreat_q[h])? step_lanes(head_q[h], 4'(release_num[h]), 1'b0) : head_q[h];
    end

    //merge stops while retreat, so only one of them
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            tail_d[h]     = tail_q[h];
            tail_log_d[h] = tail_log_q[h];
            if(merge_go[h]) begin
                tail_d[h]     = step_lanes(tail_q[h], 4'(accepted[h]), 1'b0);
                tail_log_d[h] = tail_log_q[h] + 32'(accepted[h]);
            end
            if(retreat_q[h] && release_num[h] != 0) begin
                tail_d[h]     = step_lanes(tail_q[h], 4'(release_num[h]), 1'b1);
                tail_log_d[h] = tail_log_q[h] - 32'(release_num[h]);
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) count_d[h] = count_q[h] + 9'(accepted[h]) - 9'(release_num[h]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) head_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) head_q[h] <= head_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) tail_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) tail_q[h] <= tail_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) tail_log_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) tail_log_q[h] <= tail_log_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) count_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) count_q[h] <= count_d[h];
    end

    // ========== Published Cursor ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            cursor_next[h] = published_cursor_q[h];
            for (int p = 0; p < 2; p++) if(update_hit[h][p]) cursor_next[h] += 32'(update_bits_i[p].count);
            if(undo_finish[h]) cursor_next[h] = ulog_d[h]; //go back to the cut
            cursor_o[h] = published_cursor_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) published_cursor_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) published_cursor_q[h] <= cursor_next[h];
    end

    // ========== Credit ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 32; n++) begin
                    add_vector[h][p*32+n] = update_hit[h][p] && n < int'(update_bits_i[p].count) &&
                        update_bits_i[p].entry[n].file == NEO_REGFILE_VR;
                    add_scalar[h][p*32+n] = update_hit[h][p] && n < int'(update_bits_i[p].count) &&
                        update_bits_i[p].entry[n].file != NEO_REGFILE_VR;
                end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 8; p++) begin
                ack_vector[h][p] = release_valid_q[p] && release_ready_i[p] && release_hart_q[p] == 2'(h) &&
                    release_ref_q[p].file == NEO_REGFILE_VR;
                ack_scalar[h][p] = release_valid_q[p] && release_ready_i[p] && release_hart_q[p] == 2'(h) &&
                    release_ref_q[p].file != NEO_REGFILE_VR;
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            zero_vector[h] = release_take[h] & peek_zero[h] & peek_vr[h];
            zero_scalar[h] = release_take[h] & peek_zero[h] & ~peek_vr[h];
        end
    end

    // One update per counter. ACK and zero-reference reclamation are
    // independent masks; publication has two balanced 32-entry trees.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            scalar_d[h] = scalar_q[h] + 10'(popcount32(add_scalar[h][31:0])) + 10'(popcount32(add_scalar[h][63:32])) -
                10'(popcount32({16'b0, ack_scalar[h], zero_scalar[h]}));
            vector_d[h] = vector_q[h] + 10'(popcount32(add_vector[h][31:0])) + 10'(popcount32(add_vector[h][63:32])) -
                10'(popcount32({16'b0, ack_vector[h], zero_vector[h]}));
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) scalar_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) scalar_q[h] <= scalar_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) vector_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) vector_q[h] <= vector_d[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            available_o[h]        = '0;
            available_o[h].scalar = 16'd256 - 16'(scalar_q[h]);
            available_o[h].vector = 16'd128 - 16'(vector_q[h]);
            for (int p = 0; p < 2; p++) available_o[h].packets[p] = 3'd6 - ingress_count[h][p];
        end
    end

    // ========== Peek Next ==========
    // Eight adjacent reads use all eight banks once: back from the undo pointer
    // while undoing, back from the tail while retreating, otherwise forward
    // from the head. A write to the row being read is bypassed by the RAM.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            undoing[h]     = ctrl_flush_valid_i[h] && undo_d[h] == 1;
            peek_tail_d[h] = undoing[h] || retreat_d[h];
            if(undoing[h])        peek_base[h] = uptr_d[h];
            else if(retreat_d[h]) peek_base[h] = tail_d[h];
            else                  peek_base[h] = head_d[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 8; p++) begin
                peek_pointer_d[h][p] = (peek_tail_d[h])? step(peek_base[h], -1-p) : step(peek_base[h], p);
                peek_valid_d[h][p]   = count_d[h] > 9'(p);
            end
    end

    // Each bank is read once. Its row is the base row or its neighbor;
    // avoid an eight-way scatter of step(base,p) onto each SRAM address.
    always_comb begin
        logic [5:0] row_;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int b = 0; b < 8; b++) begin
                row_ = peek_base[h][8:3];
                if(peek_tail_d[h] && 3'(b) >= peek_base[h][2:0])       bank_raddr[h][b] = (row_ == 0)? 6'd47 : row_ - 6'd1;
                else if(!peek_tail_d[h] && 3'(b) < peek_base[h][2:0])  bank_raddr[h][b] = (row_ == 47)? 6'd0 : row_ + 6'd1;
                else                                                   bank_raddr[h][b] = row_;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) peek_tail_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) peek_tail_q[h] <= peek_tail_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int p = 0; p < 8; p++) peek_valid_q[h][p] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) for (int p = 0; p < 8; p++) peek_valid_q[h][p] <= peek_valid_d[h][p];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int p = 0; p < 8; p++) peek_pointer_q[h][p] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) for (int p = 0; p < 8; p++) peek_pointer_q[h][p] <= peek_pointer_d[h][p];
    end

    // ========== Done / Quiesce ==========
    // ACK needs the RAT only; the retreat releases the killed records afterwards.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            restore_done_o[h] = !ctrl_flush_valid_i[h] || (!transaction_start[h] && undo_q[h] == 2 && !held_q(h));
            restore_transaction_o[h] = restore_txn_q[h];
        end
    end

    assign blocked = ~restore_done_o;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && scalar_q[h] == 0 && vector_q[h] == 0 && input_empty[h] &&
                                  !held_q(h) && !retreat_q[h];
        for (int p = 0; p < 8; p++) if(release_valid_q[p]) ctrl_quiescent_o[release_hart_q[p]] = 0;
    end

    // ========== Log RAM ==========
    // One 1R1W RAM per hart/bank; RAM write enables are local to a bank.
    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_log_bank_hart
        for (genvar b = 0; b < 8; b++) begin : g_log_bank
            neo_rf_1r1w #(
                .DEPTH  (48),
                .WIDTH  ($bits(neo_history_t)),
                .BYPASS (1)
            ) u_log (
                .clk_i,
                .read_i       (1'b1),
                .read_addr_i  (bank_raddr[h][b]),
                .read_data_o  (bank_rdata[h][b]),
                .write_i      (write_valid[h][b]),
                .write_addr_i (write_row[h][b]),
                .write_data_i (write_value[h][b])
            );
        end
    end
    for (genvar h = 0; h < NEO_HARTS; h++)
        for (genvar p = 0; p < 8; p++) assign peek_q[h][p] = (peek_valid_q[h][p])? bank_rdata[h][peek_pointer_q[h][p][2:0]] : '0;
`ifndef SYNTHESIS
    // ========== Checks ==========
    neo_history_t log_q[0:NEO_HARTS-1][0:7][0:47]; // assertion shadow only
    always_ff @(posedge clk_i)
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 8; k++) if(write_valid[h][k]) log_q[h][k][write_row[h][k]] <= write_value[h][k];

    always @(posedge clk_i)
        if(rst_ni && init_done_o) begin
            for (int h = 0; h < NEO_HARTS; h++) begin
                assert (scalar_d[h] <= 256 && vector_d[h] <= 128 && count_d[h] <= 384)
                else $fatal(1, "history credit overrun hart=%0d", h);
                if(retire_valid_i[h]) assert (retire_bits_i[h].count >= 1 && retire_bits_i[h].count <= 8);
            end
            for (int h = 0; h < NEO_HARTS; h++)
                if(ctrl_flush_valid_i[h] && undo_q[h] == 0 && undo_d[h] == 1 && fast[h]) begin
                    // the checkpoint cursor sits right after its boundary record
                    logic [31:0] gap;
                    logic [8:0]  at;
                    gap = tail_log_q[h] - checkpoint_i[h].cursor;
                    assert (gap <= 32'(count_q[h])) else $fatal(1, "checkpoint cursor outside the log hart=%0d", h);
                    at = step(tail_q[h], -int'(gap));
                    if(gap != 0) assert (seq_younger(log_q[h][at[2:0]][at[8:3]].id.seq, checkpoint_i[h].boundary))
                        else $fatal(1, "record at checkpoint cursor not after boundary hart=%0d", h);
                    if(int'(gap) < int'(count_q[h])) begin
                        at = step(at, -1);
                        assert (!seq_younger(log_q[h][at[2:0]][at[8:3]].id.seq, checkpoint_i[h].boundary))
                            else $fatal(1, "record before checkpoint cursor after boundary hart=%0d", h);
                    end
                end
            for (int h = 0; h < NEO_HARTS; h++)
                for (int p = 0; p < 2; p++)
                    if(ingress_valid[h][p])
                        assert (first_seq_q[h][p][seq_read_q[h][p]] == packet[h][p].entry[0].id.seq)
                            else $fatal(1, "history sequence lookahead lost FIFO alignment");
            for (int p = 0; p < 2; p++)
                if(update_valid_i[p] && update_bits_i[p].count != 0) begin
                    int h;
                    h = int'(update_bits_i[p].entry[0].id.hart);
                    assert (ingress_ready[h][p] && update_bits_i[p].count <= 32)
                    else $fatal(1, "history event without packet reservation");
                    for (int n = 0; n < 32; n++)
                        if(n < int'(update_bits_i[p].count))
                            assert (update_bits_i[p].entry[n].id.hart == 2'(h) && update_bits_i[p].entry[
                                            n].new_ref.valid && update_bits_i[p].entry[n].file != NEO_REGFILE_SPECIAL)
                            else $fatal(1, "invalid history record");
                end
        end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_rename_history_checks.svh"
`endif
`endif

endmodule
