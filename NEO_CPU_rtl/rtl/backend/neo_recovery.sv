// =====================================================================
// File        : neo_recovery.sv
// Author      : Neo Tsai
// Description : Recovery: one flush per hart at a time (held until every unit
//               acknowledges it). Redirects arrive two ways:
//               - handshake lanes (retirement, system, load-queue replays), up to four
//               pending per hart;
//               - mispredicted branches as events from the ALUs (no ready). Per hart
//               only the oldest one that no flush already covers matters: it is kept
//               in one register (bnext) until it can start.
//               With nothing pending and no flush active, the oldest arriving redirect
//               starts its flush in the same cycle.
// Interface   : redirect handshake lanes x4, branch events x8 (no ready), flush per
//               hart + ack mask, retire hold, early notice.
// Note        : contains() 只給 assert 用
// =====================================================================
module neo_recovery #(
    parameter logic [63:0] ACK_MASK = 64'h7f
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Redirect / Branch In ==========
    input  logic                                         redirect_valid_i[0:2*neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_redirect_t        redirect_bits_i[0:2*neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         redirect_ready_o[0:2*neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         branch_valid_i[0:7],
    input  neo_contract_types_pkg::neo_redirect_t        branch_bits_i[0:7],
    // ========== Flush Out / Ack ==========
    output neo_contract_types_pkg::neo_flush_t           flush_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_o,
    input  logic [63:0]                                  flush_ack_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // the seq allocator's next seq (including its allocations of this cycle): the flush fence is this minus one
    input  logic [31:0]                                  next_seq_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== Hold / Notice ==========
    // per hart the oldest queued handshake redirect (registered): retirement must not pass it before its flush starts
    // (a branch needs no hold: its completion stays not-done until its cut is installed)
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] hold_valid_o,
    output neo_contract_types_pkg::neo_redirect_t        hold_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // Registered acceptance events, independent of formal flush serialization.
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] notice_valid_o,
    output neo_contract_types_pkg::neo_flush_t           notice_o[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int NRL = 2 * NEO_HARTS;

    typedef enum logic [1:0] {
        IDLE,
        ACTIVE,
        WAIT_LOW //all ack in, wait them drop
    } phase_t;
    // Only identity/fence are duplicated alongside the existing redirect banks.
    // The accepted notice and later level-held formal flush use exactly this metadata.
    typedef struct packed {
        logic [15:0] transaction;
        logic [15:0] epoch;
        logic [31:0] fence;
    } meta_t;
    typedef struct packed {logic eq, a_younger, b_younger;} rel_t;

    // ========== Per Hart State ==========
    phase_t               phase_q[0:NEO_HARTS-1];
    phase_t               phase_d[0:NEO_HARTS-1];
    neo_redirect_t        pending_q[0:NEO_HARTS-1][0:3]; //4 pending per hart
    neo_redirect_t        pending_d[0:NEO_HARTS-1][0:3];
    meta_t                pm_q[0:NEO_HARTS-1][0:3];      //meta of pending
    meta_t                pm_d[0:NEO_HARTS-1][0:3];
    logic [3:0]           valid_q[0:NEO_HARTS-1];
    logic [3:0]           valid_d[0:NEO_HARTS-1];
    logic                 bnext_v_q[0:NEO_HARTS-1];
    logic                 bnext_v_d[0:NEO_HARTS-1];
    neo_redirect_t        bnext_q[0:NEO_HARTS-1];        //oldest uncovered branch
    neo_redirect_t        bnext_d[0:NEO_HARTS-1];
    meta_t                bm_q[0:NEO_HARTS-1];           //meta of branch
    meta_t                bm_d[0:NEO_HARTS-1];
    neo_flush_t           flush_q[0:NEO_HARTS-1];
    neo_flush_t           flush_d[0:NEO_HARTS-1];
    logic [2:0]           rr_q[0:NEO_HARTS-1];
    logic [2:0]           rr_d[0:NEO_HARTS-1];
    logic [15:0]          epoch_q[0:NEO_HARTS-1];
    logic [15:0]          transaction_q[0:NEO_HARTS-1];  //flush id
    neo_flush_t           notice_q[0:NEO_HARTS-1];
    neo_flush_t           notice_d[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] nv_q;
    logic [NEO_HARTS-1:0] nv_d;

    // ========== Inputs ==========
    // The handshake lanes (two per hart, 2*NEO_HARTS of them) are padded to eight inside: lanes past 2*NEO_HARTS are
    // never valid (synthesis drops them), so the arbitration below is written for eight lanes.
    logic                 rv8[0:7];
    logic                 rr8[0:7];
    neo_redirect_t        rb8[0:7];
    neo_redirect_t        src[0:15];                     //0~7 branch, 8~15 lane
    logic [1:0]           src_h[0:15];

    // ========== Relations ==========
    // cov = covers, eq = same seq
    rel_t                 rel_f[0:15];                   //source vs running flush
    rel_t                 rel_p[0:15][0:3];              //source vs pending
    rel_t                 rel_b[0:15];                   //source vs bnext
    logic [15:0]          in_flush;                      //already contained by running flush
    logic [15:0]          in_pending;
    logic [15:0]          in_branch;
    logic [15:0]          qcov;                          //some queued recovery of its hart already contains it
    logic [15:0][3:0]     s_cov_p;                       //covers(src,P[k]), covers(P[k],src), same seq
    logic [15:0][3:0]     p_cov_s;
    logic [15:0][3:0]     s_eq_p;
    logic [15:0]          s_cov_b;                       //the same against the queued branch (bnext)
    logic [15:0]          b_cov_s;
    logic [15:0]          s_eq_b;
    logic [7:0][7:0]      bb_cov;                        //bb_cov[i][q] = covers(branch i, branch q)
    logic [7:0][7:0]      br_cov;                        //br_cov[i][p] = covers(branch i, handshake p)
    logic [3:0][3:0]      pp_cov[0:NEO_HARTS-1];         //[t][s]: covers / contains(image P[t], P[s])
    logic [3:0][3:0]      pp_kill[0:NEO_HARTS-1];
    logic [3:0]           pb_cov[0:NEO_HARTS-1];         //[t]: covers / contains(image P[t], bnext)
    logic [3:0]           pb_kill[0:NEO_HARTS-1];
    logic [3:0]           bp_kill[0:NEO_HARTS-1];        //[s]: contains(image bnext, P[s])
    logic [31:0]          fence_new[0:NEO_HARTS-1];      //last seq given out
    logic [3:0]           p_past_fence[0:NEO_HARTS-1];   //P[k] younger than this cycle's new fence
    logic                 b_past_fence[0:NEO_HARTS-1];

    // ========== Accept ==========
    logic [7:0]           cand[0:NEO_HARTS-1];           //new branches of this hart
    logic [7:0]           bwin[0:NEO_HARTS-1];           //strongest one, onehot
    logic [7:0]           bc[0:NEO_HARTS-1];             //lane covered by that branch
    logic [3:0]           empty1h[0:NEO_HARTS-1];        //first empty slot, onehot
    logic [7:0]           elig[0:NEO_HARTS-1];           //lane can be taken
    logic [7:0]           hi[0:NEO_HARTS-1];             //after rr pointer
    logic [7:0]           lane[0:NEO_HARTS-1];           //taken lane, onehot
    logic                 branch_fresh[0:NEO_HARTS-1];
    logic                 rv_fresh[0:NEO_HARTS-1];
    logic                 from_branch[0:NEO_HARTS-1];
    logic                 rv_acc[0:NEO_HARTS-1];
    logic                 fresh[0:NEO_HARTS-1];          //new recovery this cycle
    logic [15:0]          sel[0:NEO_HARTS-1];            //accepted source, onehot
    neo_redirect_t        accepted[0:NEO_HARTS-1];
    meta_t                allocated[0:NEO_HARTS-1];
    logic [3:0]           a_cov_p[0:NEO_HARTS-1];        //a = accepted
    logic [3:0]           p_cov_a[0:NEO_HARTS-1];
    logic [3:0]           a_eq_p[0:NEO_HARTS-1];
    logic                 a_cov_b[0:NEO_HARTS-1];
    logic                 a_eq_b[0:NEO_HARTS-1];
    logic [3:0]           kill_a[0:NEO_HARTS-1];         //pending killed by the accepted one
    logic                 kill_a_b[0:NEO_HARTS-1];
    logic [3:0]           is_acc[0:NEO_HARTS-1];         //slot of the accepted one
    logic [3:0]           vp[0:NEO_HARTS-1];             //live slots after accept
    logic                 bnv[0:NEO_HARTS-1];            //branch bank live after accept

    // ========== Formal Flush ==========
    logic [3:0][3:0]      cpp[0:NEO_HARTS-1];
    logic [3:0]           win[0:NEO_HARTS-1];            //strongest pending, onehot
    logic [3:0]           c_tb[0:NEO_HARTS-1];
    logic                 any_p[0:NEO_HARTS-1];
    logic                 use_branch[0:NEO_HARTS-1];
    logic                 ack_all[0:NEO_HARTS-1];
    logic                 ack_none[0:NEO_HARTS-1];
    logic                 start[0:NEO_HARTS-1];
    neo_redirect_t        chosen_r[0:NEO_HARTS-1];
    meta_t                chosen_m[0:NEO_HARTS-1];
    logic [3:0]           kill_c[0:NEO_HARTS-1];         //pending killed by the started flush
    logic                 kc_b[0:NEO_HARTS-1];
    logic [3:0]           hold_win[0:NEO_HARTS-1];
    logic                 input_live[0:NEO_HARTS-1];

    for (genvar p = 0; p < 8; p++) begin : g_lane_pad
        if(p < NRL) begin : g_live
            assign rv8[p] = redirect_valid_i[p];
            assign rb8[p] = redirect_bits_i[p];
            assign redirect_ready_o[p] = rr8[p];
        end else begin : g_pad
            assign rv8[p] = 1'b0;
            assign rb8[p] = '0;
        end
    end

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    // ========== Functions ==========
    // 1 when a is at least as strong a recovery as b (older, or the same instruction with an inclusive cut)
    function automatic logic covers(input neo_redirect_t a, input neo_redirect_t b);
        if(a.id.seq == b.id.seq) return a.kill_equal || !b.kill_equal;
        return seq_younger(b.id.seq, a.id.seq);
    endfunction

    function automatic neo_flush_t image(input neo_redirect_t r, input meta_t m);
        neo_flush_t f;
        f             = '0;
        f.hart        = r.id.hart;
        f.cut_seq     = r.id.seq;
        f.kill_equal  = r.kill_equal;
        f.cut_slot    = r.id.rob_slot;
        f.fence_valid = 1;
        f.fence_seq   = m.fence;
        f.new_pc      = r.target;
        f.reason      = r.reason;
        f.predictor   = r.predictor;
        f.transaction = m.transaction;
        f.fetch_epoch = m.epoch;
        return f;
    endfunction

    // Reference form (assertions only). Repeated redirects from the cut instruction are
    // covered too; an inclusive request at that instruction is stronger than an exclusive cut.
    function automatic logic contains(input neo_flush_t f, input neo_redirect_t r);
        return killed(r.id, f, 1'b1) || (r.id.seq == f.cut_seq && (f.kill_equal || !r.kill_equal));
    endfunction

    // Every decision below is a one-hot AND-OR over relations that are each one compare
    // deep from a register. Nothing compares against a value selected in the same cycle.
    //
    // One subtractor per pair gives both directions. Live sequence numbers of a hart span
    // far less than half the 32-bit space, so a-b is never exactly 2^31.
    function automatic rel_t rel(input logic [31:0] a, input logic [31:0] b);
        logic [31:0] d;
        rel_t        r;
        d           = a - b;
        r.eq        = a == b;
        r.a_younger = !r.eq && !d[31];
        r.b_younger = !r.eq && d[31];
        return r;
    endfunction

    // covers(A,B) and covers(B,A) from rel(A.seq,B.seq)
    function automatic logic cov_ab(input rel_t r, input logic a_ke, input logic b_ke);
        return (r.eq)? (a_ke || !b_ke) : r.b_younger;
    endfunction
    function automatic logic cov_ba(input rel_t r, input logic a_ke, input logic b_ke);
        return (r.eq)? (b_ke || !a_ke) : r.a_younger;
    endfunction
    // contains(image X, r) == covers(X, r) && (same seq || r not beyond X's fence)

    // ========== Source Relations ==========
    // Each source is related once to the queued state of its own hart (state muxed by the source's hart, not one copy
    // per hart).
    always_comb begin
        for (int j = 0; j < 16; j++) begin
            src[j]   = (j < 8)? branch_bits_i[j] : rb8[j-8];
            src_h[j] = src[j].id.hart;
        end
    end

    always_comb begin
        for (int j = 0; j < 16; j++) begin
            rel_f[j] = rel(src[j].id.seq, flush_q[src_h[j]].cut_seq);
            rel_b[j] = rel(src[j].id.seq, bnext_q[src_h[j]].id.seq);
            for (int k = 0; k < 4; k++) rel_p[j][k] = rel(src[j].id.seq, pending_q[src_h[j]][k].id.seq);
        end
    end

    always_comb begin
        for (int j = 0; j < 16; j++)
            for (int k = 0; k < 4; k++) begin
                s_eq_p[j][k]  = rel_p[j][k].eq;
                s_cov_p[j][k] = cov_ab(rel_p[j][k], src[j].kill_equal, pending_q[src_h[j]][k].kill_equal);
                p_cov_s[j][k] = cov_ba(rel_p[j][k], src[j].kill_equal, pending_q[src_h[j]][k].kill_equal);
            end
    end

    always_comb begin
        for (int j = 0; j < 16; j++) begin
            s_eq_b[j]  = rel_b[j].eq;
            s_cov_b[j] = cov_ab(rel_b[j], src[j].kill_equal, bnext_q[src_h[j]].kill_equal);
            b_cov_s[j] = cov_ba(rel_b[j], src[j].kill_equal, bnext_q[src_h[j]].kill_equal);
        end
    end

    //already covered by what we have? then it is not new
    always_comb begin
        for (int j = 0; j < 16; j++)
            in_flush[j] = phase_q[src_h[j]] == ACTIVE && cov_ba(rel_f[j], src[j].kill_equal, flush_q[src_h[j]].kill_equal) &&
                (rel_f[j].eq || !seq_younger(src[j].id.seq, flush_q[src_h[j]].fence_seq));
    end

    always_comb begin
        for (int j = 0; j < 16; j++) begin
            in_pending[j] = 0;
            for (int k = 0; k < 4; k++)
                if(valid_q[src_h[j]][k] && p_cov_s[j][k] &&
                   (s_eq_p[j][k] || !seq_younger(src[j].id.seq, pm_q[src_h[j]][k].fence))) in_pending[j] = 1;
        end
    end

    always_comb begin
        for (int j = 0; j < 16; j++)
            in_branch[j] = bnext_v_q[src_h[j]] && b_cov_s[j] &&
                (s_eq_b[j] || !seq_younger(src[j].id.seq, bm_q[src_h[j]].fence));
    end

    assign qcov = in_flush | in_pending | in_branch;

    // ========== Branch Relations ==========
    // Branch-vs-branch and branch-vs-handshake relations (hart-independent).
    always_comb begin
        rel_t r;
        for (int i = 0; i < 8; i++) bb_cov[i][i] = 1;
        for (int i = 0; i < 8; i++)
            for (int q = i+1; q < 8; q++) begin
                r            = rel(branch_bits_i[i].id.seq, branch_bits_i[q].id.seq);
                bb_cov[i][q] = cov_ab(r, branch_bits_i[i].kill_equal, branch_bits_i[q].kill_equal);
                bb_cov[q][i] = cov_ba(r, branch_bits_i[i].kill_equal, branch_bits_i[q].kill_equal);
            end
    end

    always_comb begin
        for (int i = 0; i < 8; i++)
            for (int p = 0; p < 8; p++)
                br_cov[i][p] = cov_ab(rel(branch_bits_i[i].id.seq, rb8[p].id.seq), branch_bits_i[i].kill_equal, rb8[p].kill_equal);
    end

    // ========== Queued Relations ==========
    // Queued-vs-queued relations: register to register.
    always_comb begin
        rel_t r;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int t = 0; t < 4; t++) begin
                pp_cov[h][t][t]  = 1;
                pp_kill[h][t][t] = 1;
            end
            for (int t = 0; t < 4; t++)
                for (int s = t+1; s < 4; s++) begin
                    r                = rel(pending_q[h][t].id.seq, pending_q[h][s].id.seq);
                    pp_cov[h][t][s]  = cov_ab(r, pending_q[h][t].kill_equal, pending_q[h][s].kill_equal);
                    pp_cov[h][s][t]  = cov_ba(r, pending_q[h][t].kill_equal, pending_q[h][s].kill_equal);
                    pp_kill[h][t][s] = pp_cov[h][t][s] && (r.eq || !seq_younger(pending_q[h][s].id.seq, pm_q[h][t].fence));
                    pp_kill[h][s][t] = pp_cov[h][s][t] && (r.eq || !seq_younger(pending_q[h][t].id.seq, pm_q[h][s].fence));
                end
        end
    end

    always_comb begin
        rel_t r;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int t = 0; t < 4; t++) begin
                r             = rel(pending_q[h][t].id.seq, bnext_q[h].id.seq);
                pb_cov[h][t]  = cov_ab(r, pending_q[h][t].kill_equal, bnext_q[h].kill_equal);
                pb_kill[h][t] = pb_cov[h][t] && (r.eq || !seq_younger(bnext_q[h].id.seq, pm_q[h][t].fence));
                bp_kill[h][t] = cov_ba(r, pending_q[h][t].kill_equal, bnext_q[h].kill_equal) &&
                    (r.eq || !seq_younger(pending_q[h][t].id.seq, bm_q[h].fence));
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            fence_new[h]    = next_seq_i[h] - 32'd1;
            b_past_fence[h] = seq_younger(bnext_q[h].id.seq, fence_new[h]);
            for (int t = 0; t < 4; t++) p_past_fence[h][t] = seq_younger(pending_q[h][t].id.seq, fence_new[h]);
        end
    end

    // ========== Pick Branch ==========
    // ALU events have no backpressure. All newly resolved branches were allocated by
    // this edge's fence: the strongest uncovered one covers the others (first wins ties).
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int i = 0; i < 8; i++)
                cand[h][i] = init_done_o && branch_valid_i[i] && branch_bits_i[i].id.hart == 2'(h) && !qcov[i];
            branch_fresh[h] = |cand[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 8; i++) begin
                bwin[h][i] = cand[h][i];
                for (int q = 0; q < 8; q++) begin
                    if(q < i && cand[h][q] && bb_cov[q][i])  bwin[h][i] = 0;
                    if(q > i && cand[h][q] && !bb_cov[i][q]) bwin[h][i] = 0;
                end
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 8; p++) begin
                bc[h][p] = 0;
                for (int i = 0; i < 8; i++) if(bwin[h][i] && br_cov[i][p]) bc[h][p] = 1;
            end
    end

    // ========== Pick Lane ==========
    // Covered offers consume no queue slot and do not allocate a new ID.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            empty1h[h] = ~valid_q[h] & (valid_q[h] + 4'd1);
            for (int p = 0; p < 8; p++)
                elig[h][p] = init_done_o && rv8[p] && rb8[p].id.hart == 2'(h) && (|empty1h[h] || qcov[8+p] || bc[h][p]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            hi[h]   = elig[h] & (8'hff << rr_q[h]);
            lane[h] = (|hi[h])? (hi[h] & (~hi[h] + 8'd1)) : (elig[h] & (~elig[h] + 8'd1)); //lowest bit
        end
    end

    always_comb begin
        for (int p = 0; p < 8; p++) begin
            rr8[p] = 0;
            for (int h = 0; h < NEO_HARTS; h++) if(lane[h][p]) rr8[p] = 1;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            rr_d[h] = rr_q[h];
            for (int p = 0; p < 8; p++) if(lane[h][p]) rr_d[h] = 3'(p + 1);
        end
    end

    // ========== Accept ==========
    //branch wins if the lane is covered by it
    // A fresh RV candidate was granted only against a real queue slot.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            rv_fresh[h]    = |(lane[h] & ~qcov[15:8]);
            from_branch[h] = branch_fresh[h] && (!rv_fresh[h] || |(lane[h] & bc[h]));
            rv_acc[h]      = rv_fresh[h] && !from_branch[h];
            fresh[h]       = branch_fresh[h] || rv_fresh[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(from_branch[h]) sel[h] = {8'b0, bwin[h]};
            else if(rv_acc[h]) sel[h] = {lane[h], 8'b0};
            else               sel[h] = 16'b0;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            accepted[h] = '0;
            for (int j = 0; j < 16; j++) if(sel[h][j]) accepted[h] |= src[j];
        end
    end

    //relations of the accepted one, from its source
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            a_cov_p[h] = 0;
            p_cov_a[h] = 0;
            a_eq_p[h]  = 0;
            a_cov_b[h] = 0;
            a_eq_b[h]  = 0;
            for (int j = 0; j < 16; j++)
                if(sel[h][j]) begin
                    a_cov_p[h] |= s_cov_p[j];
                    p_cov_a[h] |= p_cov_s[j];
                    a_eq_p[h]  |= s_eq_p[j];
                    a_cov_b[h] |= s_cov_b[j];
                    a_eq_b[h]  |= s_eq_b[j];
                end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            allocated[h].transaction = transaction_q[h];
            allocated[h].epoch       = epoch_q[h] + 16'd1;
            allocated[h].fence       = fence_new[h];
        end
    end

    // ========== Kill By Accept ==========
    // An older accepted notice supersedes queued work it actually kills;
    // requests beyond that acceptance fence retain independent ownership.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            kill_a_b[h] = fresh[h] && bnext_v_q[h] && a_cov_b[h] && (a_eq_b[h] || !b_past_fence[h]);
            for (int k = 0; k < 4; k++)
                kill_a[h][k] = fresh[h] && valid_q[h][k] && a_cov_p[h][k] && (a_eq_p[h][k] || !p_past_fence[h][k]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            is_acc[h] = (rv_acc[h])? empty1h[h] : 4'b0;
            vp[h]     = (valid_q[h] & ~kill_a[h]) | is_acc[h];
            bnv[h]    = from_branch[h] || (bnext_v_q[h] && !kill_a_b[h]);
            any_p[h]  = |vp[h];
        end
    end

    // ========== Pick Flush ==========
    // Formal flush: the strongest live request (first wins ties), branch bank last.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int t = 0; t < 4; t++)
                for (int s = 0; s < 4; s++)
                    cpp[h][t][s] = (is_acc[h][t])? a_cov_p[h][s] : (is_acc[h][s] ? p_cov_a[h][t] : pp_cov[h][t][s]);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < 4; s++) begin
                win[h][s] = vp[h][s];
                for (int t = 0; t < 4; t++) begin
                    if(t < s && vp[h][t] && cpp[h][t][s])  win[h][s] = 0;
                    if(t > s && vp[h][t] && !cpp[h][s][t]) win[h][s] = 0;
                end
            end
    end

    // covers(chosen pending, bnext_d); an accepted branch is never in a pending slot
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int t = 0; t < 4; t++)
                c_tb[h][t] = (from_branch[h])? p_cov_a[h][t] : (is_acc[h][t] ? a_cov_b[h] : pb_cov[h][t]);
            use_branch[h] = bnv[h] && (!any_p[h] || !(|(win[h] & c_tb[h])));
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            ack_all[h]  = (flush_ack_i[h] & ACK_MASK) == ACK_MASK;
            ack_none[h] = (flush_ack_i[h] & ACK_MASK) == 0;
            start[h]    = phase_q[h] == IDLE && init_done_o && ack_none[h] && (any_p[h] || use_branch[h]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            chosen_r[h] = '0;
            chosen_m[h] = '0;
            for (int t = 0; t < 4; t++)
                if(win[h][t]) begin
                    chosen_r[h] |= pending_d[h][t];
                    chosen_m[h] |= pm_d[h][t];
                end
        end
    end

    // ========== Kill By Flush ==========
    // What the started flush also kills. A fresh acceptance is by definition not
    // contained by any queued recovery, so the accepted slot is only cleared when chosen.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < 4; s++) begin
                kill_c[h][s] = 0;
                if(use_branch[h]) kill_c[h][s] = (from_branch[h])? kill_a[h][s] : bp_kill[h][s];
                for (int t = 0; t < 4; t++)
                    if(!use_branch[h] && win[h][t] && (is_acc[h][t] ? kill_a[h][s] : pp_kill[h][t][s])) kill_c[h][s] = 1;
                if(is_acc[h][s]) kill_c[h][s] = 0;
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            kc_b[h] = 0;
            for (int t = 0; t < 4; t++) if(win[h][t] && (is_acc[h][t] ? kill_a_b[h] : pb_kill[h][t])) kc_b[h] = 1;
        end
    end

    // ========== Pending ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < 4; s++)
                valid_d[h][s] = vp[h][s] && !(start[h] && ((win[h][s] && !use_branch[h]) || kill_c[h][s]));
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < 4; s++) begin
                pending_d[h][s] = (is_acc[h][s])? accepted[h] : pending_q[h][s];
                pm_d[h][s]      = (is_acc[h][s])? allocated[h] : pm_q[h][s];
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) valid_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) valid_q[h] <= valid_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int s = 0; s < 4; s++) pending_q[h][s] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) for (int s = 0; s < 4; s++) pending_q[h][s] <= pending_d[h][s];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int s = 0; s < 4; s++) pm_q[h][s] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) for (int s = 0; s < 4; s++) pm_q[h][s] <= pm_d[h][s];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) rr_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) rr_q[h] <= rr_d[h];
    end

    // ========== Branch Bank ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            bnext_v_d[h] = bnv[h] && !(start[h] && (use_branch[h] || (!from_branch[h] && kc_b[h])));
            bnext_d[h]   = (from_branch[h])? accepted[h] : bnext_q[h];
            bm_d[h]      = (from_branch[h])? allocated[h] : bm_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) bnext_v_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) bnext_v_q[h] <= bnext_v_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) bnext_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) bnext_q[h] <= bnext_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) bm_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) bm_q[h] <= bm_d[h];
    end

    // ========== Epoch / Transaction ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) epoch_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) if(fresh[h]) epoch_q[h] <= allocated[h].epoch;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) transaction_q[h] <= 1;
        else        for (int h = 0; h < NEO_HARTS; h++) if(fresh[h]) transaction_q[h] <= transaction_q[h] + 16'd1;
    end

    // ========== Early Notice ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            nv_d[h]     = fresh[h];
            notice_d[h] = (fresh[h])? image(accepted[h], allocated[h]) : notice_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) nv_q <= 0;
        else        nv_q <= nv_d;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) notice_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) notice_q[h] <= notice_d[h];
    end

    assign notice_valid_o = nv_q;
    for (genvar h = 0; h < NEO_HARTS; h++) assign notice_o[h] = notice_q[h];

    // ========== Formal Flush ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(start[h])                                    phase_d[h] = ACTIVE;
            else if(phase_q[h] == ACTIVE && ack_all[h])     phase_d[h] = WAIT_LOW;
            else if(phase_q[h] == WAIT_LOW && ack_none[h])  phase_d[h] = IDLE;
            else                                            phase_d[h] = phase_q[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(start[h] && use_branch[h]) flush_d[h] = image(bnext_d[h], bm_d[h]);
            else if(start[h])             flush_d[h] = image(chosen_r[h], chosen_m[h]);
            else                          flush_d[h] = flush_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) phase_q[h] <= IDLE;
        else        for (int h = 0; h < NEO_HARTS; h++) phase_q[h] <= phase_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) flush_q[h] <= '0;
        else        for (int h = 0; h < NEO_HARTS; h++) flush_q[h] <= flush_d[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            flush_valid_o[h] = phase_q[h] == ACTIVE;
            flush_o[h]       = flush_q[h];
        end
    end

    // ========== Hold Out ==========
    // Oldest queued handshake redirect (first wins ties), from register relations only.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < 4; s++) begin
                hold_win[h][s] = valid_q[h][s];
                for (int t = 0; t < 4; t++) begin
                    if(t < s && valid_q[h][t] && pp_cov[h][t][s])  hold_win[h][s] = 0;
                    if(t > s && valid_q[h][t] && !pp_cov[h][s][t]) hold_win[h][s] = 0;
                end
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            hold_valid_o[h] = |valid_q[h];
            hold_o[h]       = '0;
            for (int s = 0; s < 4; s++) if(hold_win[h][s]) hold_o[h] |= pending_q[h][s];
        end
    end

    // ========== Quiesce ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            input_live[h] = 0;
            for (int p = 0; p < 8; p++) begin
                if(rv8[p] && rb8[p].id.hart == 2'(h))                     input_live[h] = 1;
                if(branch_valid_i[p] && branch_bits_i[p].id.hart == 2'(h)) input_live[h] = 1;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && valid_q[h] == 0 && phase_q[h] == IDLE && !bnext_v_q[h] &&
                                  !nv_q[h] && !input_live[h];
    end
`ifndef SYNTHESIS
    // ========== Checks ==========
    // A pending branch closes rename admission at acceptance. Any later older
    // branch from that allocation window must therefore supersede the bank;
    // a second independent window cannot execute before the bank's formal undo.
    for (genvar h = 0; h < NEO_HARTS; h++)
        assert property (@(posedge clk_i) disable iff(!rst_ni)
            nv_d[h] && bnext_v_q[h] |-> contains(notice_d[h],bnext_q[h]))
            else $fatal(1,"independent branch window overwrote pending recovery");
`endif
`ifndef SYNTHESIS
    initial assert (ACK_MASK != 0);
    for (genvar h = 0; h < NEO_HARTS; h++) begin
        assert property (@(posedge clk_i) disable iff (!rst_ni) flush_valid_o[h] &&
                         (flush_ack_i[h] & ACK_MASK) != ACK_MASK |=> flush_valid_o[h] && $stable(flush_o[h]));
    end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_recovery_checks.svh"
`endif
`endif

endmodule
