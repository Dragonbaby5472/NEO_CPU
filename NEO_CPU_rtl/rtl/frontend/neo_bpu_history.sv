// =====================================================================
// File        : neo_bpu_history.sv
// Author      : Neo Tsai
// Description : Per-hart speculative history, return stack and bounded fetch
//               checkpoints. All registers; no SRAM. The predictor history is a
//               direction history (dir_push, GHW bits): a live accepted lookup, lane 0
//               before lane 1, pushes the directions of its block's conditional
//               branches up to its fast-predicted exit. They are known at lookup
//               acceptance (the block's own fast prediction and the learned line mask
//               cbm), so a lookup never waits for the previous block's final
//               prediction. A checkpoint keeps the history before its block
//               (query_history, its table index) and cbm. A restart restores that
//               history plus the part of the block it keeps: the branches before the
//               cut, then the flushing branch's outcome or the block's own kept
//               transfer. Every restore completes on the next edge.
//               Checkpoints form a FIFO per hart: they are allocated at the tail in
//               prediction order, retirement frees everything older than the youngest
//               retiring checkpoint (head moves up to it) and a restore drops
//               everything younger than its anchor (tail moves back). A token is
//               {valid, generation, index}; it is live while its index lies in [head,
//               tail) and the generation matches. CP_BITS: 2**CP_BITS checkpoints per
//               hart.
//               Return stack (commit stack plus speculative queue): retirement keeps a
//               circular commit stack of CSD return addresses. A speculative push
//               allocates the next entry of a per-hart queue of RQ entries {link,
//               next-older, next is in the queue}; queue entries are freed in order
//               when their calls retire. The speculative state is {ssp: stack depth
//               position, cnt: depth (saturating at CSD), tosr: top entry, tosw: next
//               queue entry, tsq: the top is a queue entry}. The top is the queue
//               entry while it is still uncommitted, else the commit stack at ssp-1 (a
//               committed push was written there in order). A checkpoint keeps this
//               state from before its block's action, so a restore is a register
//               write; the squashed path allocated only after the checkpoint's tosw. A
//               block ends at its first predicted-taken transfer and calls/returns are
//               always taken, so a block has at most one return-stack action: its own
//               selected transfer, or the flushing branch itself. The queue never
//               holds a lookup: a push beyond RQ uncommitted entries drops the oldest
//               one (its address is then read from the commit stack, a possible return
//               misprediction), and the commits of dropped entries are skipped (drop
//               debt) so the queue bottom stays with its entries.
// Interface   : lookup / take / update / retire / repair / flush in; history, RAS top
//               and checkpoint state out.
// Note        : NCP = 2^CP_BITS checkpoints, RQ = 2^RQ_BITS retire queue
//               entries.
//               All state is in registers; no SRAM.
// =====================================================================
module neo_bpu_history #(parameter int CP_BITS = 7, parameter int RQ_BITS = 5, parameter int CSD = 16) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Lookup ==========
    input  logic                                         lookup_valid_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_req_t       lookup_i[0:1],
    output logic [neo_predictor_pkg::GHW-1:0]            lookup_history_o[0:1],

    // ========== Take / Action ==========
    input  neo_contract_types_pkg::neo_fetch_req_t       request_i[0:1],
    input  logic                                         take_i[0:1],
    input  logic [neo_predictor_pkg::GHW-1:0]            query_history_i[0:1],
    // SC training metadata per BTB way of the block: halfword offset and meta (zero meta: none)
    input  logic [3:0][3:0]                              sc_way_off_i[0:1],
    input  logic [3:0][4:0]                              sc_way_meta_i[0:1],
    input  logic                                         action_taken_i[0:1],
    input  logic [3:0]                                   action_kind_i[0:1],
    input  logic [63:0]                                  action_pc_i[0:1],

    // ========== Status ==========
    output logic                                         ready_o[0:1],
    output logic                                         stale_o[0:1],
    output logic [15:0]                                  token_o[0:1],
    output logic [neo_predictor_pkg::GHW-1:0]            ghr_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // return-stack top before this lane's block (lane 1 sees lane 0's action of the same hart)
    output logic [63:0]                                  ras_top_o[0:1],
    output logic                                         ras_nonempty_o[0:1],

    // ========== Update / Training ==========
    input  logic                                         update_valid_i,
    input  neo_contract_types_pkg::neo_branch_update_t   update_i,
    input  logic                                         record_valid_i[0:3],
    output logic                                         update_live_o,
    output logic [neo_predictor_pkg::GHW-1:0]            training_history_o,
    output neo_predictor_pkg::sc_meta_t                  training_meta_o,

    // ========== Retire / Repair / Flush ==========
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         repair_valid_i,
    output logic                                         repair_ready_o,
    input  neo_contract_types_pkg::neo_frontend_repair_t repair_i,
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,
    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Busy / Epoch ==========
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] busy_o,
    // the hart's current lookup epoch (advanced by a flush or a correction): a lookup of another epoch is stale
    output logic [15:0]                                  epoch_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] epoch_valid_o,
    // the hart's speculative return-stack position (rs.ssp after every accepted block action and restore): the S1
    // return stack in the scheduler reads its own flat stack at this position plus its not-yet-predicted actions
    output logic [3:0]                                   ras_ssp_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // return-stack position this lane's accepted block pushes at (valid with a push action)
    output logic [3:0]                                   push_pos_o[0:1],
    // a restore rewrites the anchor checkpoint in its only cycle; outcomes are not recorded then
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] record_block_o,

    // ========== Training Probe ==========
    // Parallel metadata probes precede update arbitration. They do not mutate a checkpoint.
    input  neo_contract_types_pkg::neo_branch_update_t   training_probe_i[0:3],
    output logic                                         training_probe_live_o[0:3],
    output logic                                         training_probe_direct_o[0:3],
    // the live checkpoint predicted this exact taken transfer (position and kind): its BTB entry exists
    output logic                                         training_probe_known_o[0:3],
    output logic [neo_predictor_pkg::GHW-1:0]            training_probe_history_o[0:3],
    output neo_predictor_pkg::sc_meta_t                  training_probe_meta_o[0:3]
);
    import neo_contract_types_pkg::*;
    import neo_predictor_pkg::*;
    import neo_rtl_pkg::*;

    localparam int NCP  = 1 << CP_BITS;
    localparam int GENW = 15 - CP_BITS; //gen bits
    localparam int RQ   = 1 << RQ_BITS;

    typedef logic [CP_BITS-1:0]     cidx_t;
    typedef logic [CP_BITS:0]       cpos_t;         // index + wrap bit
    typedef logic [RQ_BITS-1:0]     ridx_t;
    typedef logic [RQ_BITS:0]       rpos_t;         // queue index + wrap bit
    typedef logic [$clog2(CSD)-1:0] sidx_t;

    // return stack state
    typedef struct packed {
        sidx_t                ssp;                  // depth position
        logic [$clog2(CSD):0] cnt;
        ridx_t                tosr;                 // top entry
        rpos_t                tosw;                 // next free entry
        logic                 tsq;                  // top is in the queue
    } rs_t;

    typedef struct packed {
        logic [GENW-1:0]      gen;
        logic [11:0]          base;                 // block start pc, low bits
        logic [GHW-1:0]       query_history;
        logic [3:0]           sc_v;
        logic [3:0][3:0]      sc_off;
        logic [3:0][4:0]      sc_meta;
        logic [5:0]           bytes;
        rs_t                  rs;                   // before the action of this block
        logic                 act;                  // block has a taken transfer
        logic [15:0]          cbm;                  // conditional branch mask
        logic [3:0]           act_off;
        logic [3:0]           act_kind;
    } checkpoint_t;

    // ========== Checkpoints ==========
    // fifo for each hart, live in [head, tail)
    checkpoint_t          cp_q[0:NEO_HARTS-1][0:NCP-1];
    cpos_t                head_q[0:NEO_HARTS-1];
    cpos_t                head_d[0:NEO_HARTS-1];
    cpos_t                tail_q[0:NEO_HARTS-1];
    cpos_t                tail_c[0:NEO_HARTS-1];
    logic                 alloc[0:1];
    cidx_t                alloc_idx[0:1];
    logic [GENW-1:0]      alloc_gen[0:1];
    checkpoint_t          alloc_cp[0:1];
    // ========== Direction History ==========
    logic [GHW-1:0]       gh_q[0:NEO_HARTS-1];
    logic [GHW-1:0]       gh_c[0:NEO_HARTS-1];
    // ========== Return Stack ==========
    // commit stack (cs) + queue of not committed pushes (sq)
    rs_t                  rs_q[0:NEO_HARTS-1];
    rs_t                  rs_c[0:NEO_HARTS-1];
    rs_t                  lane_rs[0:1];             // before this lane
    logic                 lane_fwd[0:1];            // top is lane 0's push of this cycle
    logic                 lane_pop[0:1];
    logic                 lane_push[0:1];
    logic [63:0]          sq_addr_q[0:NEO_HARTS-1][0:RQ-1];
    ridx_t                sq_nos_q[0:NEO_HARTS-1][0:RQ-1];  // next older entry
    logic                 sq_nsq_q[0:NEO_HARTS-1][0:RQ-1];  // next one is in the queue too
    logic                 pw_v[0:NEO_HARTS-1][0:1];         // lane push
    ridx_t                pw_i[0:NEO_HARTS-1][0:1];
    logic [63:0]          pw_addr[0:NEO_HARTS-1][0:1];
    ridx_t                pw_nos[0:NEO_HARTS-1][0:1];
    logic                 pw_nsq[0:NEO_HARTS-1][0:1];
    logic                 rw_v[0:NEO_HARTS-1];              // restore push
    ridx_t                rw_i[0:NEO_HARTS-1];
    logic [63:0]          rw_addr[0:NEO_HARTS-1];
    ridx_t                rw_nos[0:NEO_HARTS-1];
    logic                 rw_nsq[0:NEO_HARTS-1];
    // ========== Commit ==========
    logic                 ret_live[0:NEO_HARTS-1][0:7];
    logic                 ret_act[0:NEO_HARTS-1][0:7];
    logic [3:0]           ret_kind[0:NEO_HARTS-1][0:7];
    logic                 reclaim[0:NEO_HARTS-1];
    logic [63:0]          cs_q[0:NEO_HARTS-1][0:CSD-1];
    logic                 cs_wv[0:NEO_HARTS-1][0:CSD-1];
    logic [63:0]          cs_wd[0:NEO_HARTS-1][0:CSD-1];
    sidx_t                nsp_q[0:NEO_HARTS-1];             // commit stack position
    sidx_t                nsp_c[0:NEO_HARTS-1];
    logic [$clog2(CSD):0] ccnt_q[0:NEO_HARTS-1];
    logic [$clog2(CSD):0] ccnt_c[0:NEO_HARTS-1];
    int                   commit_push[0:NEO_HARTS-1];
    rpos_t                bos_q[0:NEO_HARTS-1];             // queue bottom
    rpos_t                bos_free[0:NEO_HARTS-1];
    rpos_t                bos_c[0:NEO_HARTS-1];
    rpos_t                debt_q[0:NEO_HARTS-1];            // dropped by overflow, will still commit
    rpos_t                debt_free[0:NEO_HARTS-1];
    rpos_t                debt_c[0:NEO_HARTS-1];
    // ========== Restore ==========
    logic                 start[0:NEO_HARTS-1];
    neo_predictor_event_t context_[0:NEO_HARTS-1];
    logic                 keep[0:NEO_HARTS-1];              // anchor block stays
    logic [63:0]          cut_pc[0:NEO_HARTS-1];
    logic [15:0]          next_epoch[0:NEO_HARTS-1];
    cidx_t                anchor_idx[0:NEO_HARTS-1];
    cpos_t                anchor_pos[0:NEO_HARTS-1];
    logic                 anchor_ok[0:NEO_HARTS-1];
    checkpoint_t          anchor_cp[0:NEO_HARTS-1];
    logic [11:0]          cut_rel[0:NEO_HARTS-1];
    logic                 act_kept[0:NEO_HARTS-1];          // block transfer is before the cut
    logic                 resolved[0:NEO_HARTS-1];          // flush keeps its own instruction
    logic                 taken_flush[0:NEO_HARTS-1];
    rs_t                  restore_rs[0:NEO_HARTS-1];
    logic [GHW-1:0]       restore_gh[0:NEO_HARTS-1];
    // ========== Epoch ==========
    logic [15:0]          epoch_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] epoch_valid_q;
    logic [15:0]          generation_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] seen_q;
    logic [15:0]          seen_transaction_q[0:NEO_HARTS-1];
    logic                 new_flush[0:NEO_HARTS-1];

    // ========== Helpers ==========
    function automatic cpos_t pos_of(input int h, input cidx_t i); // index -> position
        cidx_t d;
        d = i - head_q[h][CP_BITS-1:0];
        return head_q[h] + cpos_t'(d);
    endfunction

    function automatic logic live(input int h, input logic [15:0] token);
        cidx_t i;
        cidx_t d;
        cpos_t n;
        i = token[CP_BITS-1:0];
        d = i - head_q[h[1:0]][CP_BITS-1:0];
        n = tail_q[h[1:0]] - head_q[h[1:0]];
        return token[15] && cpos_t'(d) < n && cp_q[h[1:0]][i].gen == token[14:CP_BITS];
    endfunction

    function automatic logic is_pop(input logic [3:0] kind);
        return kind[2:0] inside {3'd3, 3'd5};
    endfunction

    function automatic logic is_push(input logic [3:0] kind);
        return kind[2:0] inside {3'd2, 3'd5};
    endfunction

    function automatic logic [63:0] link_pc(input logic [63:0] pc, input logic [3:0] kind); // kind[3] = 2 bytes
        return pc + (kind[3] ? 64'd2 : 64'd4);
    endfunction

    function automatic logic [11:0] rel(input logic [63:0] pc, input logic [11:0] base); // offset in block
        return pc[11:0] - base;
    endfunction

    function automatic logic [$clog2(CSD):0] cnt_inc(input logic [$clog2(CSD):0] c);
        return (c == ($clog2(CSD)+1)'(CSD))? c : c + 1'b1;
    endfunction

    function automatic logic sq_in(input int h, input rs_t s); // top is still in the queue
        ridx_t d;
        d = s.tosr - bos_q[h][RQ_BITS-1:0];
        return s.tsq && rpos_t'(d) < rpos_t'(s.tosw - bos_q[h]);
    endfunction

    function automatic rs_t rs_pop(input int h, input rs_t s);
        rs_pop = s;
        if(sq_in(h, s)) begin
            rs_pop.tsq  = sq_nsq_q[h][s.tosr];
            rs_pop.tosr = sq_nos_q[h][s.tosr];
        end
        else rs_pop.tsq = 0;
        rs_pop.ssp = s.ssp - 1'b1;
        rs_pop.cnt = s.cnt - 1'b1;
    endfunction

    function automatic rs_t rs_push(input rs_t s);
        rs_push.tosr = s.tosw[RQ_BITS-1:0];
        rs_push.tosw = s.tosw + 1'b1;
        rs_push.tsq  = 1;
        rs_push.ssp  = s.ssp + 1'b1;
        rs_push.cnt  = cnt_inc(s.cnt);
    endfunction

    function automatic sc_meta_t sc_of(input checkpoint_t c, input logic [3:0] off);
        sc_meta_t m;
        m = '0;
        for (int w = 0; w < 4; w++) if(c.sc_v[w] && c.sc_off[w] == off) m = sc_meta_t'(c.sc_meta[w]);
        return m;
    endfunction

    // ========== Retire ==========
    always_comb begin
        neo_predictor_event_t e;
        e = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int n = 0; n < 8; n++) begin
                e              = retire_bits_i[h].predictor[n];
                ret_live[h][n] = retire_valid_i[h] && n < int'(retire_bits_i[h].count) && live(h, e.history_token);
                ret_kind[h][n] = cp_q[h][e.history_token[CP_BITS-1:0]].act_kind;
                ret_act[h][n]  = ret_live[h][n] && cp_q[h][e.history_token[CP_BITS-1:0]].act &&
                    cp_q[h][e.history_token[CP_BITS-1:0]].act_off == e.pc[4:1];
            end
    end

    // youngest retired checkpoint is the new head, older ones are free
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            reclaim[h] = 0;
            head_d[h]  = head_q[h];
            for (int n = 0; n < 8; n++)
                if(ret_live[h][n]) begin
                    reclaim[h] = 1;
                    head_d[h]  = pos_of(h, retire_bits_i[h].predictor[n].history_token[CP_BITS-1:0]);
                end
        end
    end

    // commit stack does the same action as the prediction did, so both stay in step
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            nsp_c[h]       = nsp_q[h];
            ccnt_c[h]      = ccnt_q[h];
            commit_push[h] = 0;
            for (int k = 0; k < CSD; k++) begin
                cs_wv[h][k] = 0;
                cs_wd[h][k] = 0;
            end
            for (int n = 0; n < 8; n++) begin
                if(ret_act[h][n] && is_pop(ret_kind[h][n]) && ccnt_c[h] != 0) begin
                    nsp_c[h]  = nsp_c[h] - 1'b1;
                    ccnt_c[h] = ccnt_c[h] - 1'b1;
                end
                if(ret_act[h][n] && is_push(ret_kind[h][n])) begin
                    cs_wv[h][nsp_c[h]] = 1;
                    cs_wd[h][nsp_c[h]] = link_pc(retire_bits_i[h].predictor[n].pc, ret_kind[h][n]);
                    nsp_c[h]           = nsp_c[h] + 1'b1;
                    ccnt_c[h]          = cnt_inc(ccnt_c[h]);
                    commit_push[h]++;
                end
            end
        end
    end

    // committed push frees its queue entry. Pay the debt first
    always_comb begin
        rpos_t eff;
        rpos_t avail;
        for (int h = 0; h < NEO_HARTS; h++) begin
            eff          = (rpos_t'(commit_push[h]) > debt_q[h])? rpos_t'(commit_push[h]) - debt_q[h] : '0;
            avail        = rs_q[h].tosw - bos_q[h];
            debt_free[h] = (rpos_t'(commit_push[h]) > debt_q[h])? '0 : debt_q[h] - rpos_t'(commit_push[h]);
            bos_free[h]  = (eff > avail)? rs_q[h].tosw : bos_q[h] + eff;
        end
    end

    // queue is too full -> drop the oldest
    always_comb begin
        rpos_t occ;
        for (int h = 0; h < NEO_HARTS; h++) begin
            occ       = rs_c[h].tosw - bos_free[h];
            bos_c[h]  = bos_free[h];
            debt_c[h] = debt_free[h];
            if(occ > rpos_t'(RQ)) begin
                bos_c[h]  = rs_c[h].tosw - rpos_t'(RQ);
                debt_c[h] = debt_free[h] + (occ - rpos_t'(RQ));
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < CSD; k++) cs_q[h][k] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < CSD; k++) if(cs_wv[h][k]) cs_q[h][k] <= cs_wd[h][k];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                nsp_q[h]  <= 0;
                ccnt_q[h] <= 0;
                bos_q[h]  <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                nsp_q[h]  <= nsp_c[h];
                ccnt_q[h] <= ccnt_c[h];
                bos_q[h]  <= bos_c[h];
            end
    end

    // restored to an empty queue : squashed ones never commit
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) debt_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(start[h] && (!anchor_ok[h] || restore_rs[h].tosw == bos_c[h])) debt_q[h] <= 0;
                else                                                              debt_q[h] <= debt_c[h];
            end
    end

    // ========== Lookup History ==========
    // push the branch directions of this block. Lane 0 goes first
    always_comb begin
        logic [1:0] h;
        logic [4:0] st_;
        logic [4:0] sp_;
        h   = 0;
        st_ = 0;
        sp_ = 0;
        for (int k = 0; k < NEO_HARTS; k++) gh_c[k] = gh_q[k];
        for (int p = 0; p < 2; p++) begin
            h   = lookup_i[p].hart;
            st_ = {1'b0, lookup_i[p].va[4:1]};
            sp_ = (lookup_i[p].predicted_taken)? st_ + {1'b0, lookup_i[p].taken_halfword} : st_ + 5'(lookup_i[p].bytes >> 1);
            lookup_history_o[p] = gh_c[h];
            if(lookup_valid_i[p] && !flush_valid_i[h] && !(epoch_valid_q[h] && lookup_i[p].epoch != epoch_q[h]))
                gh_c[h] = dir_push(lookup_history_o[p], dir_bits(lookup_i[p].cbm, st_, sp_, lookup_i[p].predicted_taken));
        end
    end

    // ========== Checkpoint Alloc ==========
    always_comb begin
        logic [1:0] h;
        cpos_t      n;
        h = 0;
        n = 0;
        for (int k = 0; k < NEO_HARTS; k++) tail_c[k] = tail_q[k];
        for (int p = 0; p < 2; p++) begin
            h            = request_i[p].hart;
            n            = tail_c[h] - head_q[h];
            alloc_idx[p] = tail_c[h][CP_BITS-1:0];
            alloc_gen[p] = GENW'(cp_q[h][alloc_idx[p]].gen + 1'b1);
            stale_o[p]   = flush_valid_i[h] || (epoch_valid_q[h] && request_i[p].epoch != epoch_q[h]);
            ready_o[p]   = stale_o[p] || (!start[h] && n < cpos_t'(NCP));
            token_o[p]   = (stale_o[p])? 16'b0 : {1'b1, alloc_gen[p], alloc_idx[p]};
            alloc[p]     = take_i[p] && ready_o[p] && !stale_o[p];
            if(alloc[p]) tail_c[h] = tail_c[h] + 1'b1;
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            alloc_cp[p] = '0;
            if(alloc[p]) begin
                alloc_cp[p].gen           = alloc_gen[p];
                alloc_cp[p].base          = request_i[p].va[11:0];
                alloc_cp[p].bytes         = request_i[p].bytes;
                alloc_cp[p].query_history = query_history_i[p];
                for (int w = 0; w < 4; w++) begin
                    alloc_cp[p].sc_v[w]    = sc_way_meta_i[p][w] != 0;
                    alloc_cp[p].sc_off[w]  = sc_way_off_i[p][w];
                    alloc_cp[p].sc_meta[w] = sc_way_meta_i[p][w];
                end
                alloc_cp[p].rs       = lane_rs[p];
                alloc_cp[p].act      = action_taken_i[p];
                alloc_cp[p].cbm      = request_i[p].cbm;
                alloc_cp[p].act_off  = action_pc_i[p][4:1];
                alloc_cp[p].act_kind = action_kind_i[p];
            end
        end
    end

    // ========== Return Stack ==========
    // lane 1 sees the push of lane 0 (it is not in the queue yet)
    always_comb begin
        logic [1:0] h;
        rs_t        s;
        h = 0;
        s = '0;
        for (int k = 0; k < NEO_HARTS; k++) begin
            rs_c[k] = rs_q[k];
            for (int p = 0; p < 2; p++) begin
                pw_v[k][p]    = 0;
                pw_i[k][p]    = 0;
                pw_addr[k][p] = 0;
                pw_nos[k][p]  = 0;
                pw_nsq[k][p]  = 0;
            end
        end
        for (int p = 0; p < 2; p++) begin
            h            = request_i[p].hart;
            s            = rs_c[h];
            lane_rs[p]   = s;
            lane_fwd[p]  = p == 1 && pw_v[h][0] && pw_i[h][0] == s.tosr;
            lane_pop[p]  = alloc[p] && action_taken_i[p] && is_pop(action_kind_i[p]) && s.cnt != 0;
            lane_push[p] = alloc[p] && action_taken_i[p] && is_push(action_kind_i[p]);
            if(lane_pop[p]) begin
                s = rs_pop(int'(h), s);
                if(lane_fwd[p]) begin
                    s.tsq  = pw_nsq[h][0];
                    s.tosr = pw_nos[h][0];
                end
            end
            push_pos_o[p] = (lane_push[p])? 4'(s.ssp) : 4'(lane_rs[p].ssp);
            if(lane_push[p]) begin
                pw_v[h][p]    = 1;
                pw_i[h][p]    = s.tosw[RQ_BITS-1:0];
                pw_addr[h][p] = link_pc(action_pc_i[p], action_kind_i[p]);
                pw_nos[h][p]  = s.tosr;
                pw_nsq[h][p]  = s.tsq;
                s             = rs_push(s);
            end
            if(alloc[p]) rs_c[h] = s;
        end
    end

    // top of the stack before this block
    always_comb begin
        logic [1:0] h;
        h = 0;
        for (int p = 0; p < 2; p++) begin
            h                 = request_i[p].hart;
            ras_nonempty_o[p] = lane_rs[p].cnt != 0;
            if(lane_fwd[p])                     ras_top_o[p] = pw_addr[h][0];
            else if(sq_in(int'(h), lane_rs[p])) ras_top_o[p] = sq_addr_q[h][lane_rs[p].tosr];
            else                                ras_top_o[p] = cs_q[h][sidx_t'(lane_rs[p].ssp - 1'b1)];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < RQ; k++) begin
                    sq_addr_q[h][k] <= 0;
                    sq_nos_q[h][k]  <= 0;
                    sq_nsq_q[h][k]  <= 0;
                end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(rw_v[h]) begin
                    sq_addr_q[h][rw_i[h]] <= rw_addr[h];
                    sq_nos_q[h][rw_i[h]]  <= rw_nos[h];
                    sq_nsq_q[h][rw_i[h]]  <= rw_nsq[h];
                end
                for (int p = 0; p < 2; p++)
                    if(pw_v[h][p]) begin
                        sq_addr_q[h][pw_i[h][p]] <= pw_addr[h][p];
                        sq_nos_q[h][pw_i[h][p]]  <= pw_nos[h][p];
                        sq_nsq_q[h][pw_i[h][p]]  <= pw_nsq[h][p];
                    end
            end
    end

    // ========== Restore Start ==========
    // backend flush first, then a frontend correction
    assign repair_ready_o = 1;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            new_flush[h]  = flush_valid_i[h] && (!seen_q[h] || seen_transaction_q[h] != flush_i[h].transaction);
            start[h]      = new_flush[h];
            context_[h]   = '0;
            keep[h]       = 0;
            cut_pc[h]     = 0;
            next_epoch[h] = epoch_q[h];
            if(new_flush[h]) begin
                context_[h]   = flush_i[h].predictor;
                keep[h]       = 1;
                cut_pc[h]     = flush_i[h].predictor.pc;
                next_epoch[h] = flush_i[h].fetch_epoch;
            end
            else if(repair_valid_i && repair_i.hart == 2'(h) && !flush_valid_i[h] &&
                    repair_i.control_generation == generation_q[h]) begin
                start[h]                  = 1;
                context_[h].history_token = repair_i.history_token;
                context_[h].pc            = repair_i.cut_pc;
                keep[h]                   = repair_i.keep_block;
                cut_pc[h]                 = repair_i.cut_pc;
                next_epoch[h]             = repair_i.new_epoch;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            anchor_idx[h]  = context_[h].history_token[CP_BITS-1:0];
            anchor_pos[h]  = pos_of(h, anchor_idx[h]);
            anchor_ok[h]   = live(h, context_[h].history_token);
            anchor_cp[h]   = cp_q[h][anchor_idx[h]];
            cut_rel[h]     = rel(cut_pc[h], anchor_cp[h].base);
            act_kept[h]    = anchor_cp[h].act && 12'({anchor_cp[h].act_off, 1'b0}) - 12'(anchor_cp[h].base[4:0]) < cut_rel[h];
            resolved[h]    = flush_valid_i[h] && !flush_i[h].kill_equal;
            taken_flush[h] = resolved[h] && context_[h].branch && context_[h].taken;
        end
    end

    // ----- return stack -----
    // state before the anchor block, then its kept transfer, then the flushing branch
    always_comb begin
        rs_t s;
        s = '0;
        for (int h = 0; h < NEO_HARTS; h++) begin
            s          = anchor_cp[h].rs;
            rw_v[h]    = 0;
            rw_i[h]    = 0;
            rw_addr[h] = 0;
            rw_nos[h]  = 0;
            rw_nsq[h]  = 0;
            // place was dropped by an overflow
            if(rpos_t'(s.tosw - bos_c[h]) > rpos_t'(RQ)) s.tosw = bos_c[h];
            // same push again uses the same entry, no write
            if(keep[h] && act_kept[h] && is_pop(anchor_cp[h].act_kind) && s.cnt != 0) s = rs_pop(h, s);
            if(keep[h] && act_kept[h] && is_push(anchor_cp[h].act_kind))              s = rs_push(s);
            if(start[h] && anchor_ok[h] && taken_flush[h]) begin
                if(is_pop(context_[h].kind) && s.cnt != 0) s = rs_pop(h, s);
                if(is_push(context_[h].kind)) begin
                    rw_v[h]    = 1;
                    rw_i[h]    = s.tosw[RQ_BITS-1:0];
                    rw_addr[h] = link_pc(context_[h].pc, context_[h].kind);
                    rw_nos[h]  = s.tosr;
                    rw_nsq[h]  = s.tsq;
                    s          = rs_push(s);
                end
            end
            // no checkpoint : use the commit stack, queue is empty
            if(!anchor_ok[h]) begin
                s      = '0;
                s.ssp  = nsp_c[h];
                s.cnt  = ccnt_c[h];
                s.tosw = bos_c[h];
            end
            restore_rs[h] = s;
        end
    end

    // ----- direction history -----
    // history before the block + branches we keep
    always_comb begin
        logic [4:0] st_;
        logic [4:0] sp_;
        logic       ex_;
        for (int h = 0; h < NEO_HARTS; h++) begin
            st_ = {1'b0, anchor_cp[h].base[4:1]};
            sp_ = st_ + 5'(cut_rel[h][5:1]);
            ex_ = 0;
            if(flush_valid_i[h]) begin
                ex_ = taken_flush[h];
                if(resolved[h] && context_[h].branch && !context_[h].taken && anchor_cp[h].cbm[context_[h].pc[4:1]]) sp_ = sp_ + 5'd1;
            end
            else if(act_kept[h]) begin
                sp_ = {1'b0, anchor_cp[h].act_off};
                ex_ = 1;
            end
            restore_gh[h] = anchor_cp[h].query_history;
            if(keep[h] && (cut_rel[h] != 0 || resolved[h]))
                restore_gh[h] = dir_push(anchor_cp[h].query_history, dir_bits(anchor_cp[h].cbm, st_, sp_, ex_));
        end
    end

    // ========== State Update ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rs_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) rs_q[h] <= (start[h])? restore_rs[h] : rs_c[h];
    end

    // history is only an index, so no anchor -> just keep it
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) gh_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) gh_q[h] <= (start[h] && anchor_ok[h])? restore_gh[h] : gh_c[h];
    end

    // restore drops everything after the anchor. No anchor -> drop all
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) tail_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(start[h] && anchor_ok[h]) tail_q[h] <= anchor_pos[h] + cpos_t'(keep[h]);
                else if(!start[h])           tail_q[h] <= tail_c[h];
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) head_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(start[h] && !anchor_ok[h]) head_q[h] <= tail_q[h];
                else if(reclaim[h])           head_q[h] <= head_d[h];
            end
    end

    // kept anchor : cut its range, and write the real result of the branch
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int c = 0; c < NCP; c++) cp_q[h][c] <= '0;
        end
        else begin
            for (int h = 0; h < NEO_HARTS; h++)
                if(start[h] && anchor_ok[h] && keep[h]) begin
                    cp_q[h][anchor_idx[h]].bytes <= 6'(clamp((cut_rel[h][11] ? 0 : int'(cut_rel[h])) +
                        (resolved[h] ? (context_[h].kind[3] ? 2 : 4) : 0), 0, int'(anchor_cp[h].bytes)));
                    if(resolved[h] && context_[h].branch) begin
                        cp_q[h][anchor_idx[h]].act      <= context_[h].taken;
                        cp_q[h][anchor_idx[h]].act_off  <= context_[h].pc[4:1];
                        cp_q[h][anchor_idx[h]].act_kind <= context_[h].kind;
                    end
                    else if(!act_kept[h]) cp_q[h][anchor_idx[h]].act <= 0;
                end
            for (int p = 0; p < 2; p++) if(alloc[p]) cp_q[request_i[p].hart][alloc_idx[p]] <= alloc_cp[p];
        end
    end

    // ========== Epoch / Generation ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            epoch_valid_q <= 0;
            for (int h = 0; h < NEO_HARTS; h++) epoch_q[h] <= 0;
        end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(start[h]) begin
                    epoch_valid_q[h] <= 1;
                    epoch_q[h]       <= next_epoch[h];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) generation_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(new_flush[h]) generation_q[h] <= generation_q[h] + 16'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            seen_q <= 0;
            for (int h = 0; h < NEO_HARTS; h++) seen_transaction_q[h] <= 0;
        end
        else begin
            seen_q <= flush_valid_i;
            for (int h = 0; h < NEO_HARTS; h++) if(flush_valid_i[h]) seen_transaction_q[h] <= flush_i[h].transaction;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            busy_o[h]         = start[h];
            record_block_o[h] = start[h];
            epoch_o[h]        = epoch_q[h];
            epoch_valid_o[h]  = epoch_valid_q[h];
            ras_ssp_o[h]      = 4'(rs_q[h].ssp);
            ghr_o[h]          = gh_q[h];
        end
    end

    // ========== Training Read ==========
    // give back the history of the lookup, if the checkpoint is still live
    always_comb begin
        checkpoint_t c;
        logic        l;
        l                  = live(int'(update_i.id.hart), update_i.history_token);
        c                  = cp_q[update_i.id.hart][update_i.history_token[CP_BITS-1:0]];
        update_live_o      = update_i.history_token == 0 || (l && rel(update_i.pc, c.base) < 12'(c.bytes));
        training_meta_o    = (l && update_live_o)? sc_of(c, update_i.pc[4:1]) : sc_meta_t'('0);
        training_history_o = (l)? c.query_history : gh_q[update_i.id.hart];
    end

    // known = the checkpoint predicted this same transfer already
    always_comb begin
        neo_branch_update_t u;
        checkpoint_t        c;
        logic               cp_live;
        logic               in_range;
        logic               low_range;
        for (int p = 0; p < 4; p++) begin
            u         = training_probe_i[p];
            c         = cp_q[u.id.hart][u.history_token[CP_BITS-1:0]];
            cp_live   = live(int'(u.id.hart), u.history_token);
            in_range  = rel(u.pc, c.base) < 12'(c.bytes);
            low_range = u.pc[11:5] == c.base[11:5] && u.pc[4:0] >= c.base[4:0] &&
                {2'b0, u.pc[4:0]} < ({2'b0, c.base[4:0]} + 7'(c.bytes)); // same line only, small adder
            training_probe_live_o[p]    = u.history_token == 0 || (cp_live && in_range);
            training_probe_history_o[p] = (cp_live)? c.query_history : gh_q[u.id.hart];
            training_probe_meta_o[p]    = (cp_live && in_range)? sc_of(c, u.pc[4:1]) : sc_meta_t'(0);
            training_probe_known_o[p]   = u.history_token != 0 && cp_live && low_range && c.act &&
                c.act_off == u.pc[4:1] && c.act_kind == u.kind;
            training_probe_direct_o[p]  = training_probe_known_o[p] && (u.kind[2:0] inside {3'd1, 3'd2}) &&
                !u.indirect && u.taken && !u.mispredict;
        end
    end
`ifndef SYNTHESIS

    always @(posedge clk_i)
        if(rst_ni) begin
            for (int p = 0; p < 2; p++)
                if(take_i[p])
                    assert (ready_o[p])
                    else $fatal(1, "checkpoint accepted without capacity");
            for (int h = 0; h < NEO_HARTS; h++)
                if(retire_valid_i[h])
                    assert (retire_bits_i[h].hart == 2'(h))
                    else $fatal(1, "predictor retire lane must equal hart");
        end
`endif

endmodule
