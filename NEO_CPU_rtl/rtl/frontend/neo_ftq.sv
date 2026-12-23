// =====================================================================
// File        : neo_ftq.sv
// Author      : Neo Tsai
// Description : FTQ identity and prediction pairing. It reserves a
//               generation-qualified record at first sched presentation while ifetch
//               and BPU proceed independently. S3 updates entry-local decode metadata
//               through two accepted ticket broadcasts; four fixed-hart P queries and
//               two held-fetch liveness queries replace a full verdict bus. No FTQ
//               read is on decode D's group path. Local override cuts an inclusive
//               ticket interval, preserves older misses, and refetches the correcting
//               block with a fresh ticket and the real token. Backend flush > decode
//               repair > s3 override. First-byte EOF leaving D frees the record; BPU
//               checkpoint reclamation still follows retirement. Correction history
//               reaches BPU before the scheduler. Held offers always drain intact.
//               Keeping an overridden block (R1 redirect, 2026-12-14,
//               docs/analysis/r1_frontend_redirect_design_20261214.md): an s3 override
//               whose taken branch lies inside the bytes already fetched for the block
//               (s1 not taken, an earlier s3 branch, or the same branch with another
//               target) keeps the block. The cut starts at the next ticket, the entry
//               takes the s3 prediction, and the verdict broadcast carries the s3
//               branch halfword and target, so decode truncates the fetched block
//               instead of refetching it. Decode reports a block it cannot truncate in
//               its queue (patch_fail): the FTQ then cuts the block itself and
//               refetches it with the stored s3 prediction.
// Interface   : BPU predictions in, fetch out; resolved / repair in, corrections out;
//               verdict queries from decode.
// Note        : DEPTH = 32 entries.
// =====================================================================
module neo_ftq #(
    parameter int ASSERT_MAX_RESIDENCY_CYCLES=1048576
) (
    // ========== Clock / Reset ==========
    input  logic                                              clk_i,
    input  logic                                              rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]      ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]      ctrl_quiescent_o,
    output logic                                              init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t                ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]      ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]      ctrl_flush_ack_o,

    // ========== Prediction / Fetch ==========
    input  logic                                              prediction_valid_i[0:1],
    input  neo_contract_types_pkg::neo_prediction_t           prediction_bits_i[0:1],
    output logic                                              prediction_ready_o[0:1],
    output logic                                              fetch_valid_o[0:1],
    output neo_contract_types_pkg::neo_fetch_req_t            fetch_bits_o[0:1],
    input  logic                                              fetch_ready_i[0:1],

    // ========== Resolve / Repair ==========
    input  logic                                              resolved_valid_i[0:3],
    input  neo_contract_types_pkg::neo_branch_update_t        resolved_bits_i[0:3],
    output logic                                              resolved_ready_o[0:3],
    input  logic                                              repair_valid_i,
    input  neo_contract_types_pkg::neo_frontend_repair_t      repair_bits_i,
    output logic                                              repair_ready_o,

    // ========== Correction ==========
    output logic                                              correct_valid_o,
    // REPAIR_S1: the courier's hart, one-hot and valid-qualified, as a register of its own (no decode after the FF)
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]      correct_hot_o,
    output neo_contract_types_pkg::neo_frontend_repair_t      correct_bits_o,
    input  logic                                              correct_ready_i,

    // ========== Lookup / Ticket ==========
    // free entries per hart: the scheduler's fetch credit, so a hart whose queue is full does not fill the predictor
    output logic [5:0]                                        free_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                              lookup_valid_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_req_t            lookup_bits_i[0:1],
    output logic [20:0]                                       next_ticket_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [15:0]                                       epoch_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Decode Verdict ==========
    input  neo_contract_types_pkg::neo_fetch_block_t          verdict_query_i[0:3],
    output neo_contract_types_pkg::neo_fetch_verdict_t        verdict_o[0:3],
    output logic                                              verdict_update_valid_o[0:1],
    output neo_contract_types_pkg::neo_fetch_verdict_update_t verdict_update_bits_o[0:1],

    // ========== Block Done / Empty / Patch Fail ==========
    input  logic                                              block_done_valid_i[0:7],
    input  neo_contract_types_pkg::neo_fetch_block_t          block_done_bits_i[0:7],
    output neo_contract_types_pkg::neo_fetch_cut_t            block_cut_o,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]      lookup_blocked_o,
    input  logic                                              empty_block_valid_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_empty_t          empty_block_bits_i[0:1],
    // The accepted prediction belongs to a block still on this hart's predicted path (not a drained wrong-path block).
    output logic                                              prediction_live_o[0:1],
    // decode could not truncate a kept block in its queue
    input  logic                                              patch_fail_valid_i,
    input  neo_contract_types_pkg::neo_fetch_block_t          patch_fail_bits_i,
    output logic                                              patch_fail_ready_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int DEPTH = 32; //entries

    typedef struct packed {
        logic           valid;
        neo_fetch_req_t request_;
        logic           same;               // s3 agrees, or nothing more to check
        logic           repaired;
        logic [15:0]    token;              // BPU checkpoint
        logic           decode_done;
        logic           repair_required;
        logic           patched;            // request_ is the s3 prediction, block is kept
    } entry_t;

    // ticket = {generation, index}
    // Cut order : backend flush > decode repair > s3 override. Only one cut each cycle
    // ========== Entries ==========
    entry_t               entries_q[0:NEO_HARTS-1][0:31];
    logic                 valid_now[0:NEO_HARTS-1][0:31];   // after done + new blocks, before a cut
    logic                 valid_d[0:NEO_HARTS-1][0:31];
    neo_fetch_req_t       req_now[0:NEO_HARTS-1][0:31];
    neo_fetch_req_t       req_d[0:NEO_HARTS-1][0:31];
    logic                 same_d[0:NEO_HARTS-1][0:31];
    logic                 repaired_d[0:NEO_HARTS-1][0:31];
    logic [15:0]          token_d[0:NEO_HARTS-1][0:31];
    logic                 decode_done_d[0:NEO_HARTS-1][0:31];
    logic                 repair_required_d[0:NEO_HARTS-1][0:31];
    logic                 patched_now[0:NEO_HARTS-1][0:31];
    logic                 patched_d[0:NEO_HARTS-1][0:31];
    logic [20:0]          ticket_q[0:NEO_HARTS-1];
    logic [20:0]          ticket_d[0:NEO_HARTS-1];
    logic [15:0]          epoch_q[0:NEO_HARTS-1];
    logic [15:0]          epoch_d[0:NEO_HARTS-1];
    // ========== Flush ==========
    logic [NEO_HARTS-1:0] seen_q;
    logic [15:0]          seen_transaction_q[0:NEO_HARTS-1];
    logic [15:0]          generation_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] flush_blocked;
    logic [NEO_HARTS-1:0] busy;
    // ========== Block Done ==========
    logic                 done_match[0:7];
    logic                 done_carry[0:7];      // its repair is not taken yet, keep the entry
    logic                 empty_match[0:1];
    // ========== New Blocks ==========
    logic                 lookup_go[0:1];
    logic [NEO_HARTS-1:0] refetch_plan;
    logic                 refetch_go[0:1];
    logic [1:0]           refetch_hart[0:1];
    neo_fetch_req_t       refetch_req[0:1];
    logic [27:0]          refetch_serial_q;
    logic [NEO_HARTS-1:0] pending_q;            // hart waits for a refetch
    logic [NEO_HARTS-1:0] pending_d;
    neo_fetch_req_t       final_q[0:NEO_HARTS-1];
    // ========== Repair ==========
    logic                 repair_live;
    logic                 repair_same;
    logic                 repair_fire;
    // ========== S3 Check ==========
    logic                 prediction_match[0:1];
    entry_t               pred_entry[0:1];
    logic                 pred_same[0:1];
    logic                 pred_can_patch[0:1];
    logic                 pred_repair_here[0:1];
    logic                 pred_older_wait[0:1]; // an older repair is waiting
    logic                 s3_keep[0:1];         // same as s1
    logic                 s3_patch[0:1];        // override, block stays
    logic                 s3_refetch[0:1];      // override, block goes again
    logic                 courier_free;         // after repair and s3
    logic                 patch_sent_q;
    // ========== Patch Fail ==========
    logic                 fail_live;
    logic                 fail_fire;
    // ========== Override ==========
    // s3 patch, s3 refetch and patch fail use the same path
    logic                 ov_fire;
    logic                 ov_patch;
    logic [1:0]           ov_hart;
    neo_fetch_req_t       ov_old;
    neo_fetch_req_t       ov_new;
    logic [15:0]          ov_token;
    logic [63:0]          ov_next_pc;
    logic [20:0]          ov_first;
    // ========== Cut / Correction ==========
    logic                 cut_go;
    logic [1:0]           cut_hart;
    logic [20:0]          repair_first;
    neo_fetch_cut_t       cut_d;
    neo_fetch_cut_t       cut_q;
    neo_fetch_cut_t       early_cut;            // without patch fail
    logic                 correction_dv;
    logic                 correction_qv;
    neo_frontend_repair_t correction_d;
    neo_frontend_repair_t correction_q;
    logic [NEO_HARTS-1:0] correction_hot_q;
    // ========== Fetch Output ==========
    logic                 output_valid_q[0:1];
    neo_fetch_req_t       output_q[0:1];
    logic [NEO_HARTS-1:0] held_output;

    // ========== Init / Flush Ack ==========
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
        .blocked_i     (flush_blocked),
        .ack_o         (ctrl_flush_ack_o)
    );

    always_comb begin
        flush_blocked = 0;
        for (int p = 0; p < 2; p++)
            if(output_valid_q[p] && ctrl_flush_valid_i[output_q[p].hart]) flush_blocked[output_q[p].hart] = 1;
    end

    // new flush -> new generation, an old correction is dropped by it
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) generation_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(ctrl_flush_valid_i[h] && (!seen_q[h] || seen_transaction_q[h] != ctrl_flush_i[h].transaction))
                    generation_q[h] <= generation_q[h] + 16'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            seen_q <= 0;
            for (int h = 0; h < NEO_HARTS; h++) seen_transaction_q[h] <= 0;
        end
        else begin
            seen_q <= ctrl_flush_valid_i;
            for (int h = 0; h < NEO_HARTS; h++) if(ctrl_flush_valid_i[h]) seen_transaction_q[h] <= ctrl_flush_i[h].transaction;
        end
    end

    // ========== Status ==========
    for (genvar h = 0; h < NEO_HARTS; h++) assign next_ticket_o[h] = ticket_q[h];
    for (genvar h = 0; h < NEO_HARTS; h++) assign epoch_o[h] = epoch_q[h];

    // free = free entries from the next ticket on. A hole after an old block does not count
    always_comb begin
        logic [31:0] occupied_;
        logic [31:0] first_;
        logic [4:0]  index_;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int i = 0; i < 32; i++) occupied_[i] = entries_q[h][i].valid;
            first_ = rr_first32(occupied_, ticket_q[h][4:0]);
            index_ = '0;
            for (int i = 0; i < 32; i++) index_ |= 5'(i) & {5{first_[i]}};
            free_o[h] = (|first_)? 6'((int'(index_) - int'(ticket_q[h][4:0])) & 31) : 6'd32;
        end
    end

    always_comb begin
        held_output = 0;
        for (int p = 0; p < 2; p++) if(output_valid_q[p]) held_output[output_q[p].hart] = 1;
    end

    always_comb begin
        lookup_blocked_o = pending_q | held_output;
        if(correction_qv) lookup_blocked_o[correction_q.hart] = 1;
    end

    always_comb begin
        busy = held_output;
        if(correction_qv) busy[correction_q.hart] = 1;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) if(entries_q[h][i].valid) busy[h] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy & ~pending_q;

    always_comb begin
        for (int h = 0; h < 4; h++) resolved_ready_o[h] = init_done_o;
    end

    // ========== Verdict Read ==========
    for (genvar q = 0; q < 4; q++) begin : g_verdict_read
        wire [1:0] hart_  = verdict_query_i[q].hart;
        wire [4:0] index_ = verdict_query_i[q].index;
        assign verdict_o[q].valid          = entries_q[hart_][index_].valid;
        assign verdict_o[q].generation     = entries_q[hart_][index_].request_.ftq_gen;
        assign verdict_o[q].same           = entries_q[hart_][index_].same;
        assign verdict_o[q].history_token  = entries_q[hart_][index_].token;
        assign verdict_o[q].patch          = entries_q[hart_][index_].patched;
        assign verdict_o[q].patch_taken    = entries_q[hart_][index_].request_.predicted_taken;
        assign verdict_o[q].patch_halfword = entries_q[hart_][index_].request_.taken_halfword;
        assign verdict_o[q].patch_target   = entries_q[hart_][index_].request_.predicted_target;
    end

    // ========== Block Done ==========
    // decode finished a block. If its repair still waits at our port, keep the entry for it
    always_comb begin
        neo_fetch_block_t b;
        b = '0;
        for (int n = 0; n < 8; n++) begin
            b             = block_done_bits_i[n];
            done_match[n] = block_done_valid_i[n] && entries_q[b.hart][b.index].valid &&
                entries_q[b.hart][b.index].request_.ftq_gen == b.generation;
            done_carry[n] = repair_valid_i && repair_bits_i.ftq_valid && repair_bits_i.hart == b.hart &&
                repair_bits_i.ftq_idx == b.index && repair_bits_i.ftq_gen == b.generation && !entries_q[b.hart][b.index].repaired;
        end
    end

    // block has no instruction of its own
    always_comb begin
        neo_fetch_block_t b;
        b = '0;
        for (int p = 0; p < 2; p++) begin
            b              = empty_block_bits_i[p].block;
            empty_match[p] = empty_block_valid_i[p] && entries_q[b.hart][b.index].valid &&
                entries_q[b.hart][b.index].request_.ftq_gen == b.generation;
        end
    end

    // ========== Refetch ==========
    // block goes again with the s3 prediction and a new ticket
    always_comb begin
        int chosen;
        chosen       = -1;
        refetch_plan = 0;
        for (int p = 0; p < 2; p++) begin
            chosen = -1;
            for (int h = 0; h < NEO_HARTS; h++)
                if(chosen < 0 && !output_valid_q[p] && pending_q[h] && !refetch_plan[h] && !held_output[h] &&
                   !ctrl_flush_valid_i[h] && !entries_q[h][ticket_q[h][4:0]].valid)
                    chosen = h;
            refetch_go[p]   = chosen >= 0;
            refetch_hart[p] = 2'(chosen);
            if(chosen >= 0) refetch_plan[chosen] = 1;
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            refetch_req[p]                  = final_q[refetch_hart[p]];
            refetch_req[p].ftq_valid        = 1;
            refetch_req[p].ftq_idx          = ticket_q[refetch_hart[p]][4:0];
            refetch_req[p].ftq_gen          = ticket_q[refetch_hart[p]][20:5];
            refetch_req[p].final_prediction = 1;
            refetch_req[p].tag              = {2'b10, refetch_serial_q + 28'(p == 1 && refetch_go[0]), refetch_hart[p]};
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) refetch_serial_q <= 0;
        else        refetch_serial_q <= refetch_serial_q + 28'(refetch_go[0]) + 28'(refetch_go[1]);
    end

    // ========== New Lookup ==========
    always_comb begin
        for (int p = 0; p < 2; p++) lookup_go[p] = lookup_valid_i[p] && !refetch_plan[lookup_bits_i[p].hart];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            ticket_d[h] = ticket_q[h] + 21'(refetch_plan[h]);
            for (int p = 0; p < 2; p++) if(lookup_go[p] && lookup_bits_i[p].hart == 2'(h)) ticket_d[h] = ticket_d[h] + 21'd1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) ticket_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) ticket_q[h] <= ticket_d[h];
    end

    // ========== Decode Repair ==========
    always_comb begin
        repair_live    = repair_bits_i.ftq_valid && entries_q[repair_bits_i.hart][repair_bits_i.ftq_idx].valid &&
            entries_q[repair_bits_i.hart][repair_bits_i.ftq_idx].request_.ftq_gen == repair_bits_i.ftq_gen;
        repair_same    = repair_live && entries_q[repair_bits_i.hart][repair_bits_i.ftq_idx].same;
        repair_ready_o = init_done_o && (!repair_live || (!correction_qv && repair_same));
        repair_fire    = repair_valid_i && repair_ready_o && repair_live && !ctrl_flush_valid_i[repair_bits_i.hart];
    end

    // ========== S3 Compare ==========
    always_comb begin
        neo_fetch_req_t s1;
        neo_fetch_req_t s3;
        logic [20:0]    repair_age;
        logic [5:0]     cut_rel;
        logic           s3_before_cut;
        logic           agree;
        for (int p = 0; p < 2; p++) begin
            s3                  = prediction_bits_i[p].request;
            pred_entry[p]       = entries_q[s3.hart][s3.ftq_idx];
            s1                  = pred_entry[p].request_;
            prediction_match[p] = s3.ftq_valid && pred_entry[p].valid && s1.ftq_gen == s3.ftq_gen && s1.tag == s3.tag;
            // ----- repair of this hart -----
            pred_repair_here[p] = repair_valid_i && repair_live && repair_bits_i.hart == s3.hart && repair_bits_i.ftq_idx == s3.ftq_idx;
            repair_age          = {s3.ftq_gen, s3.ftq_idx} - {repair_bits_i.ftq_gen, repair_bits_i.ftq_idx};
            pred_older_wait[p]  = repair_valid_i && repair_live && repair_bits_i.hart == s3.hart && repair_age != 0 && !repair_age[20];
            // ----- same or not -----
            // s3 takes a branch before the repair cut -> s3 knows more, still override
            cut_rel       = repair_bits_i.cut_pc[6:1] - s1.va[6:1];
            s3_before_cut = s3.predicted_taken && cut_rel < 6'd16 && {2'b0, s3.taken_halfword} < cut_rel;
            agree         = s1.predicted_taken == s3.predicted_taken && (!s3.predicted_taken ||
                (s1.taken_halfword == s3.taken_halfword && s1.predicted_target == s3.predicted_target && s1.split_head == s3.split_head));
            pred_same[p]  = pred_entry[p].repaired || (pred_repair_here[p] && !s3_before_cut) || agree;
            // ----- block bytes are still right -> only patch it -----
            pred_can_patch[p] = !patch_sent_q && !patch_fail_valid_i && !s3.split_head && !s1.split_head && !s1.tail &&
                !pred_entry[p].repaired && !pred_repair_here[p] && s3.va == s1.va && s3.bytes == s1.bytes;
        end
    end

    // lane 0 first, one correction each cycle
    always_comb begin
        logic [NEO_HARTS-1:0] higher;
        logic [1:0]           h;
        logic                 live;
        higher       = ctrl_flush_valid_i;
        courier_free = !correction_qv;
        h            = 0;
        live         = 0;
        if(repair_fire) begin
            higher[repair_bits_i.hart] = 1;
            courier_free               = 0;
        end
        for (int p = 0; p < 2; p++) begin
            h    = prediction_bits_i[p].request.hart;
            live = prediction_valid_i[p] && prediction_match[p] && !ctrl_flush_valid_i[h];
            prediction_ready_o[p] = init_done_o && (!prediction_match[p] || !higher[h] || pred_repair_here[p]);
            if(prediction_match[p] && pred_older_wait[p])  prediction_ready_o[p] = 0;
            if(live && !pred_same[p] && !courier_free)     prediction_ready_o[p] = 0;
            prediction_live_o[p] = live && prediction_ready_o[p];
            s3_keep[p]           = prediction_live_o[p] && pred_same[p];
            s3_patch[p]          = prediction_live_o[p] && !pred_same[p] && pred_can_patch[p];
            s3_refetch[p]        = prediction_live_o[p] && !pred_same[p] && !pred_can_patch[p];
            if(s3_patch[p] || s3_refetch[p]) begin
                higher[h]    = 1;
                courier_free = 0;
            end
        end
    end

`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    // same direction, branch and target -> must be the same, no useless cut
    // check at the clock edge, pred_same is from another block
    always @(posedge clk_i) begin
        for (int p = 0; p < 2; p++)
            if(rst_ni && prediction_valid_i[p] && prediction_match[p] && !ctrl_flush_valid_i[prediction_bits_i[p].request.hart])
                assert (!(pred_entry[p].request_.predicted_taken == prediction_bits_i[p].request.predicted_taken &&
                    (!prediction_bits_i[p].request.predicted_taken ||
                     (pred_entry[p].request_.taken_halfword == prediction_bits_i[p].request.taken_halfword &&
                      pred_entry[p].request_.predicted_target == prediction_bits_i[p].request.predicted_target))) || pred_same[p])
                    else $fatal(1, "FTQ metadata-only s1/s3 override hart=%0d tag=%0d",
                        int'(prediction_bits_i[p].request.hart), prediction_bits_i[p].request.tag);
    end
`endif
`endif

    // tell decode : checked, or checked with a patch
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            verdict_update_valid_o[p] = s3_keep[p] || s3_patch[p];
            verdict_update_bits_o[p]  = '0;
            if(s3_keep[p] || s3_patch[p]) begin
                verdict_update_bits_o[p].block.hart       = prediction_bits_i[p].request.hart;
                verdict_update_bits_o[p].block.index      = prediction_bits_i[p].request.ftq_idx;
                verdict_update_bits_o[p].block.generation = prediction_bits_i[p].request.ftq_gen;
                verdict_update_bits_o[p].history_token    = prediction_bits_i[p].history_token;
            end
            if(s3_patch[p]) begin
                verdict_update_bits_o[p].patch          = 1;
                verdict_update_bits_o[p].patch_taken    = prediction_bits_i[p].request.predicted_taken;
                verdict_update_bits_o[p].patch_halfword = prediction_bits_i[p].request.taken_halfword;
                verdict_update_bits_o[p].patch_target   = prediction_bits_i[p].request.predicted_target;
            end
        end
    end

    // one patch, then wait one cycle for the decode answer
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) patch_sent_q <= 0;
        else        patch_sent_q <= s3_patch[0] || s3_patch[1];
    end

    // ========== Patch Fail ==========
    // decode can not cut the kept block -> refetch it. If the block is gone already, do nothing
    always_comb begin
        logic [1:0] h;
        logic [4:0] i;
        h                  = patch_fail_bits_i.hart;
        i                  = patch_fail_bits_i.index;
        fail_live          = patch_fail_valid_i && !ctrl_flush_valid_i[h] && valid_now[h][i] && patched_now[h][i] &&
            req_now[h][i].ftq_gen == patch_fail_bits_i.generation && !(early_cut.hart == h && fetch_cut_contains(req_now[h][i], early_cut));
        fail_fire          = fail_live && courier_free && !(pending_q[h] && !refetch_plan[h]);
        patch_fail_ready_o = !fail_live || fail_fire;
    end

    // ========== Override ==========
    always_comb begin
        ov_fire    = fail_fire;
        ov_patch   = 0;
        ov_hart    = patch_fail_bits_i.hart;
        ov_old     = req_now[patch_fail_bits_i.hart][patch_fail_bits_i.index];
        ov_new     = ov_old;
        ov_token   = token_d[patch_fail_bits_i.hart][patch_fail_bits_i.index];
        ov_next_pc = (ov_old.predicted_taken)? ov_old.predicted_target : ov_old.va + 64'(ov_old.bytes);
        for (int p = 0; p < 2; p++)
            if(s3_patch[p] || s3_refetch[p]) begin
                ov_fire    = 1;
                ov_patch   = s3_patch[p];
                ov_hart    = prediction_bits_i[p].request.hart;
                ov_old     = pred_entry[p].request_;
                ov_new     = prediction_bits_i[p].request;
                ov_token   = prediction_bits_i[p].history_token;
                ov_next_pc = prediction_bits_i[p].next_pc;
            end
        ov_first = {ov_old.ftq_gen, ov_old.ftq_idx} + 21'(ov_patch); // patch keeps its own block
    end

    // ========== Cut ==========
    // cut every block from "first" to the newest ticket
    assign repair_first = {repair_bits_i.ftq_gen, repair_bits_i.ftq_idx} + 21'd1;
    assign cut_go       = repair_fire || ov_fire;
    assign cut_hart     = (repair_fire)? repair_bits_i.hart : ov_hart;

    // patch fail checks this one
    always_comb begin
        early_cut = '0;
        if(repair_fire) begin
            early_cut.valid = 1;
            early_cut.hart  = repair_bits_i.hart;
            early_cut.first = repair_first;
            early_cut.last  = ticket_d[repair_bits_i.hart] - 21'd1;
        end
        for (int p = 0; p < 2; p++)
            if(s3_patch[p] || s3_refetch[p]) begin
                early_cut.valid = 1;
                early_cut.hart  = prediction_bits_i[p].request.hart;
                early_cut.first = {pred_entry[p].request_.ftq_gen, pred_entry[p].request_.ftq_idx} + 21'(s3_patch[p]);
                early_cut.last  = ticket_d[prediction_bits_i[p].request.hart] - 21'd1;
            end
    end

    always_comb begin
        cut_d = '0;
        if(cut_go) begin
            cut_d.valid      = 1;
            cut_d.hart       = cut_hart;
            cut_d.first      = (repair_fire)? repair_first : ov_first;
            cut_d.last       = ticket_d[cut_hart] - 21'd1;
            cut_d.epoch      = epoch_q[cut_hart] + 16'd1;
            cut_d.restart_pc = (repair_fire)? repair_bits_i.new_pc : ((ov_patch)? ov_next_pc : ov_old.va);
            cut_d.first_pc   = (repair_fire || ov_patch)? entries_q[cut_hart][cut_d.first[4:0]].request_.va : ov_old.va;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) cut_q <= '0;
        else        cut_q <= cut_d;
    end

    assign block_cut_o = cut_q;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            epoch_d[h] = epoch_q[h];
            if(ctrl_flush_valid_i[h])               epoch_d[h] = ctrl_flush_i[h].fetch_epoch;
            else if(cut_go && cut_hart == 2'(h)) epoch_d[h] = epoch_q[h] + 16'd1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) epoch_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) epoch_q[h] <= epoch_d[h];
    end

    // ----- wait for the refetch -----
    always_comb begin
        pending_d = pending_q & ~refetch_plan;
        if(ov_fire && !ov_patch) pending_d[ov_hart] = 1;
        pending_d = pending_d & ~ctrl_flush_valid_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) pending_q <= 0;
        else        pending_q <= pending_d;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) final_q[h] <= '0;
        else if(ov_fire && !ov_patch) begin
            final_q[ov_hart]               <= ov_new;
            final_q[ov_hart].epoch         <= epoch_q[ov_hart] + 16'd1;
            final_q[ov_hart].history_token <= ov_token;
        end
    end

    // ========== Correction ==========
    // to BPU, scheduler and ifetch
    always_comb begin
        correction_dv = cut_go || (correction_qv && !correct_ready_i);
        correction_d  = correction_q;
        if(repair_fire) begin
            correction_d                    = repair_bits_i;
            correction_d.history_token      = entries_q[repair_bits_i.hart][repair_bits_i.ftq_idx].token;
            correction_d.control_generation = generation_q[repair_bits_i.hart];
            correction_d.new_epoch          = epoch_q[repair_bits_i.hart] + 16'd1;
        end
        else if(ov_fire) begin
            correction_d.hart               = ov_hart;
            correction_d.from_tag           = ov_old.tag;
            correction_d.new_pc             = ov_next_pc;
            correction_d.new_epoch          = epoch_q[ov_hart] + 16'd1;
            correction_d.history_token      = ov_token;
            correction_d.cut_pc             = ov_old.va + 64'(ov_old.bytes);
            correction_d.keep_block         = 1;
            correction_d.control_generation = generation_q[ov_hart];
            correction_d.ftq_valid          = 1;
            correction_d.ftq_idx            = ov_old.ftq_idx;
            correction_d.ftq_gen            = ov_old.ftq_gen;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            correction_qv    <= 0;
            correction_q     <= '0;
            correction_hot_q <= 0;
        end
        else begin
            correction_qv    <= correction_dv;
            correction_q     <= correction_d;
            correction_hot_q <= (correction_dv)? (NEO_HARTS)'(1) << correction_d.hart : '0;
        end
    end

    assign correct_valid_o = correction_qv;
    assign correct_hot_o   = correction_hot_q;
    assign correct_bits_o  = (correction_qv)? correction_q : '0;

    // ========== Entry Next ==========
    // new block = refetch or lookup
    always_comb begin
        neo_fetch_req_t r;
        r = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) begin
                valid_now[h][i]         = entries_q[h][i].valid;
                req_now[h][i]           = entries_q[h][i].request_;
                patched_now[h][i]       = entries_q[h][i].patched;
                same_d[h][i]            = entries_q[h][i].same;
                repaired_d[h][i]        = entries_q[h][i].repaired;
                token_d[h][i]           = entries_q[h][i].token;
                decode_done_d[h][i]     = entries_q[h][i].decode_done;
                repair_required_d[h][i] = entries_q[h][i].repair_required;
            end
        // ----- decode is done -----
        for (int n = 0; n < 8; n++)
            if(done_match[n] && done_carry[n]) begin
                decode_done_d[block_done_bits_i[n].hart][block_done_bits_i[n].index]     = 1;
                repair_required_d[block_done_bits_i[n].hart][block_done_bits_i[n].index] = 1;
            end
            else if(done_match[n]) valid_now[block_done_bits_i[n].hart][block_done_bits_i[n].index] = 0;
        for (int p = 0; p < 2; p++)
            if(empty_match[p]) begin
                decode_done_d[empty_block_bits_i[p].block.hart][empty_block_bits_i[p].block.index] = 1;
                if(empty_block_bits_i[p].wait_repair)
                    repair_required_d[empty_block_bits_i[p].block.hart][empty_block_bits_i[p].block.index] = 1;
            end
        // ----- new block -----
        for (int p = 0; p < 2; p++) begin
            r = refetch_req[p];
            if(refetch_go[p]) begin
                valid_now[refetch_hart[p]][r.ftq_idx]         = 1;
                req_now[refetch_hart[p]][r.ftq_idx]           = r;
                patched_now[refetch_hart[p]][r.ftq_idx]       = 0;
                same_d[refetch_hart[p]][r.ftq_idx]            = 1; // s3 prediction already
                repaired_d[refetch_hart[p]][r.ftq_idx]        = 0;
                token_d[refetch_hart[p]][r.ftq_idx]           = r.history_token;
                decode_done_d[refetch_hart[p]][r.ftq_idx]     = 0;
                repair_required_d[refetch_hart[p]][r.ftq_idx] = 0;
            end
        end
        for (int p = 0; p < 2; p++) begin
            r = lookup_bits_i[p];
            if(lookup_go[p] && !ctrl_flush_valid_i[r.hart] && r.epoch == epoch_q[r.hart]) begin
                valid_now[r.hart][r.ftq_idx]         = 1;
                req_now[r.hart][r.ftq_idx]           = r;
                patched_now[r.hart][r.ftq_idx]       = 0;
                same_d[r.hart][r.ftq_idx]            = 0;
                repaired_d[r.hart][r.ftq_idx]        = 0;
                token_d[r.hart][r.ftq_idx]           = 0;
                decode_done_d[r.hart][r.ftq_idx]     = 0;
                repair_required_d[r.hart][r.ftq_idx] = 0;
            end
        end
        // ----- repair / s3 result -----
        if(repair_fire) repaired_d[repair_bits_i.hart][repair_bits_i.ftq_idx] = 1;
        for (int p = 0; p < 2; p++) begin
            r = prediction_bits_i[p].request;
            if(prediction_live_o[p])       token_d[r.hart][r.ftq_idx] = prediction_bits_i[p].history_token;
            if(s3_keep[p] || s3_patch[p]) same_d[r.hart][r.ftq_idx]  = 1;
        end
    end

    // block with a patch : take the s3 prediction
    always_comb begin
        neo_fetch_req_t r;
        r = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) begin
                req_d[h][i]     = req_now[h][i];
                patched_d[h][i] = patched_now[h][i];
            end
        for (int p = 0; p < 2; p++) begin
            r = prediction_bits_i[p].request;
            if(s3_patch[p]) begin
                req_d[r.hart][r.ftq_idx]     = r;
                patched_d[r.hart][r.ftq_idx] = 1;
            end
        end
    end

    // free : cut, flush, or decode done + s3 done (+ repair done)
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) begin
                valid_d[h][i] = valid_now[h][i];
                if(cut_go && cut_hart == 2'(h) && fetch_cut_contains(req_now[h][i], cut_d)) valid_d[h][i] = 0;
                if(decode_done_d[h][i] && same_d[h][i] && (!repair_required_d[h][i] || repaired_d[h][i])) valid_d[h][i] = 0;
                if(ctrl_flush_valid_i[h]) valid_d[h][i] = 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 32; i++) entries_q[h][i] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 32; i++) begin
                    entries_q[h][i].valid           <= valid_d[h][i];
                    entries_q[h][i].request_        <= req_d[h][i];
                    entries_q[h][i].same            <= same_d[h][i];
                    entries_q[h][i].repaired        <= repaired_d[h][i];
                    entries_q[h][i].token           <= token_d[h][i];
                    entries_q[h][i].decode_done     <= decode_done_d[h][i];
                    entries_q[h][i].repair_required <= repair_required_d[h][i];
                    entries_q[h][i].patched         <= patched_d[h][i];
                end
    end

    // ========== Fetch Output ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) output_valid_q[p] <= 0;
        else
            for (int p = 0; p < 2; p++) begin
                if(refetch_go[p])         output_valid_q[p] <= 1;
                else if(fetch_ready_i[p]) output_valid_q[p] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) output_q[p] <= '0;
        else
            for (int p = 0; p < 2; p++) if(refetch_go[p]) output_q[p] <= refetch_req[p];
    end

    for (genvar p = 0; p < 2; p++) begin
        assign fetch_valid_o[p] = output_valid_q[p];
        assign fetch_bits_o[p]  = (output_valid_q[p])? output_q[p] : '0;
    end

`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    // Environment liveness watchdog, not an architectural response bound:
    // memory and downstream READY may legally stall indefinitely. Tests with
    // intentionally longer stalls must choose a corresponding parameter.
    // Generation changes and flushes start a fresh residence interval.
    int unsigned residence[0:NEO_HARTS-1][0:31];
    logic [15:0] residence_gen[0:NEO_HARTS-1][0:31];
    int unsigned residence_max;
    always @(posedge clk_i) begin
        if(!rst_ni) residence_max=0;
        for (int h = 0; h < NEO_HARTS; h++) for (int i = 0; i < 32; i++) begin
        if(!rst_ni || ctrl_flush_valid_i[h] || !entries_q[h][i].valid) begin
            residence[h][i]     = 0;
            residence_gen[h][i] = entries_q[h][i].request_.ftq_gen;
        end
        else begin
            if(residence_gen[h][i]!=entries_q[h][i].request_.ftq_gen) residence[h][i]=0;
            residence_gen[h][i] = entries_q[h][i].request_.ftq_gen;
            residence[h][i]++;
            if(residence[h][i]>residence_max) residence_max=residence[h][i];
            if(ASSERT_MAX_RESIDENCY_CYCLES>0 && residence[h][i]>ASSERT_MAX_RESIDENCY_CYCLES)
                $fatal(1,"FTQ residency watchdog hart=%0d idx=%0d gen=%0d va=%h age=%0d same=%b repaired=%b empty=%b wait_repair=%b",
                    h,i,residence_gen[h][i],entries_q[h][i].request_.va,residence[h][i],entries_q[h][i].same,
                    entries_q[h][i].repaired,entries_q[h][i].decode_done,entries_q[h][i].repair_required);
        end
        end
    end
    final $display("NEO_FTQ_RESIDENCY max=%0d limit=%0d",residence_max,ASSERT_MAX_RESIDENCY_CYCLES);
`endif
`endif
`ifndef SYNTHESIS
    always @(posedge clk_i) if(rst_ni)
        for (int p = 0; p < 2; p++) if(lookup_valid_i[p] && !ctrl_flush_valid_i[lookup_bits_i[p].hart] &&
            lookup_bits_i[p].epoch==epoch_q[lookup_bits_i[p].hart]) begin
            assert(!entries_q[lookup_bits_i[p].hart][lookup_bits_i[p].ftq_idx].valid)
                else $fatal(1,"FTQ ring credit reused an owned identity");
            assert({lookup_bits_i[p].ftq_gen,lookup_bits_i[p].ftq_idx}==ticket_q[lookup_bits_i[p].hart]+
                21'(p==1 && lookup_valid_i[0] && lookup_bits_i[0].hart==lookup_bits_i[p].hart))
                else $fatal(1,"FTQ reservation ticket mismatch");
        end
`endif
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_ftq_checks.svh"
`endif
`endif

endmodule
