// =====================================================================
// File        : neo_smt_sched.sv
// Author      : Neo Tsai
// Description : SMT scheduler with a one-cycle, shared four-way S1 predictor. Two
//               sorted branch slots learn s3 outcomes; the bring-up BTB supplies cold
//               misses. Parameters retain direct/single-slot profiles for isolated
//               phase validation.
// Interface   : fetch blocks out per hart; repair, branch update, BPU training and S3
//               RAS actions in.
// Note        : Parameters keep the direct / single-slot profiles for
//               isolated phase validation.
// =====================================================================
module neo_smt_sched #(
    parameter bit FAST_PREDICT          = 0,
    parameter int S1_SLOTS              = 2,
    // S1 return stack (2026-11-30): an S1 slot learns from the s3 prediction whether its branch is a call or a return. A
    // predicted return takes the top of a per-hart flat stack of return addresses that only S1 pushes write; the stack
    // is read at the S3 return-stack position (s3_ras_ssp_i, which follows every s3 action and restore) plus the net
    // pushes of this hart's blocks S1 predicted that s3 has not acted on yet. A redirect of the hart (s3 correction,
    // decode repair, flush) clears that count: the s3 position is then exact. Nothing checkpoints the S1 stack; a wrong
    // S1 target is an ordinary s3 override.
    parameter bit S1_RAS                = 0,
    // S1 loop predictor (2026-11-30): S1 has no history, so it mispredicts every exit of a loop (an s3 override). A
    // 16-entry table keyed by the loop block's start learns, from the s3 prediction stream only, the trip count of the
    // block's first taken branch (s3c counts s3's taken predictions of it, an s3 not-taken ends a trip). S1 counts its
    // own predictions of the block (spc) and, with a twice-confirmed trip, predicts the exit (that slot not taken) when
    // spc+1 equals it. A redirect sets spc to s3c (a flush, whose s3 count may include squashed predictions, desyncs the
    // hart's entries until s3 sees the next exit). Allocation: s3 did not take a branch S1 predicted taken.
    parameter bit S1_LOOP               = 0,
    // restart-prediction entries per hart (redirect targets, trained by the s3 prediction of the block there)
    parameter int RPE                   = 16,
    parameter logic [63:0] RESET_PC     = 64'h80000000,
    parameter logic [63:0] HART_STRIDE  = 64'h10000
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Run / Credit / Restart ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] run_mask_i,
    input  logic [7:0]                                   fetch_credit_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [7:0]                                   commit_progress_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // the hart's flush ends this cycle: its first block at the redirect target may already be chosen
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_restart_i,

    // ========== Fetch Out ==========
    output logic                                         fetch_valid_o[0:1],
    output neo_contract_types_pkg::neo_fetch_req_t       fetch_bits_o[0:1],
    input  logic                                         fetch_ready_i[0:1],

    // ========== Repair ==========
    input  logic                                         repair_valid_i,
    input  neo_contract_types_pkg::neo_frontend_repair_t repair_bits_i,
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] repair_hot_i,
    input  logic [63:0]                                  repair_pc_i,
    output logic                                         repair_ready_o,

    // ========== Boot / Lookup ==========
    input  logic [63:0]                                  boot_pc_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [1:0]                                   reserved_lookup_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // The held offer belongs to an older epoch of its hart (an s3 correction or a flush already moved the hart): the
    // frontend may consume it without presenting it, so it does not hold the lane for the restart.
    output logic                                         lookup_stale_o[0:1],

    // ========== Branch Update / Training ==========
    input  logic                                         branch_update_valid_i[0:3],
    input  neo_contract_types_pkg::neo_branch_update_t   branch_update_bits_i[0:3],
    input  logic                                         bpu_train_valid_i[0:1],
    input  neo_contract_types_pkg::neo_prediction_t      bpu_train_bits_i[0:1],

    // ========== S3 RAS Action ==========
    // S1_RAS: the S3 return-stack position of each hart and the C-stage action of every accepted live block
    input  logic [3:0]                                   s3_ras_ssp_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         s3_action_valid_i[0:1],
    input  logic [1:0]                                   s3_action_hart_i[0:1],
    input  logic [5:0]                                   s3_action_tag_i[0:1],
    input  logic [3:0]                                   s3_action_kind_i[0:1],
    input  logic [3:0]                                   s3_action_push_pos_i[0:1],
    input  logic [63:0]                                  s3_action_ra_i[0:1],

    // ========== CBM Write ==========
    // decode's line masks (direction history): the scheduler keeps its own table so every request carries its line's
    input  logic                                         cbm_write_valid_i[0:1],
    input  logic [1:0]                                   cbm_write_hart_i[0:1],
    input  logic [63:0]                                  cbm_write_va_i[0:1],
    input  logic [15:0]                                  cbm_write_cover_i[0:1],
    input  logic [15:0]                                  cbm_write_mask_i[0:1]
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int LPN = 16; //lp table大小
    localparam int RPW = (RPE > 1)? $clog2(RPE) : 1;

    // bring-up BTB, only for S1 cold miss
    typedef struct packed {
        logic        valid;
        logic [58:0] tag;
        logic [3:0]  offset;
        logic [63:0] target;
        logic [1:0]  counter;
        logic        compressed;
    } btb_t;

    // ----- S1 table : 4 way, all harts share it -----
    typedef struct packed {
        logic        valid;
        logic [3:0]  off;
        logic        is_long;
        logic [1:0]  ctr;
        logic [19:0] tgt_lo;
        logic [1:0]  tgt_hi;        // 0 same upper part, 1 +1, 2 -1, 3 too far
        logic        ret;           // target comes from the S1 return stack
        logic        call;
        logic        c;             // 2 byte call
    } s1_slot_t;

    // Next-block record : what s3 said about the block after this one.
    // Lane 1 uses it, so there is no second serial S1 lookup
    typedef struct packed {
        logic        valid;
        logic        a_taken;       // this block has to end the same way
        logic [3:0]  a_hw;
        logic        taken;         // next block
        logic [3:0]  off;
        logic        split;
        logic [19:0] tgt_lo;        // relative to THIS block va[63:21]
        logic [1:0]  tgt_hi;
        logic        ret;
        logic        call;
        logic        c;
        logic [7:0]  fva;           // next block va[8:1], a return depends on its call site
        logic [15:0] cbm;           // line mask of the next block
        logic        lpm;           // loop table manages the next block, do not pair
    } s1_next_t;

    typedef struct packed {
        logic           valid;
        logic [1:0]     hart;
        logic [17:0]    tag;
        logic [3:0]     start_off;
        s1_slot_t [1:0] slot;
        s1_next_t       nx;
    } s1_entry_t;

    // line mask of each 32 byte line
    typedef struct packed {
        logic        valid;
        logic [11:0] tag;
        logic [15:0] mask;
    } lmask_t;

    // ----- loop table -----
    typedef struct packed {
        logic        valid;
        logic [1:0]  hart;
        logic [23:0] va;            // block start va[24:1]
        logic [3:0]  off;           // loop branch halfword
        logic [7:0]  trip;
        logic [1:0]  conf;
        logic [7:0]  s3c;           // taken count of s3
        logic [7:0]  spc;           // taken count of S1, runs ahead of s3
        logic        sync;
        logic        self_;         // branch jumps to its own block
        logic        ev;            // last exit was an earlier branch, at eoff
        logic [3:0]  eoff;
        logic        evc;           // last two exits were both eoff
    } lp_t;

    // s3 prediction of the block at a recent redirect target
    typedef struct packed {
        logic        allocated;
        logic        valid;
        logic [63:0] va;
        logic        taken;
        logic [3:0]  rel;
        logic        split;
        logic [63:0] target;
        logic        used;          // second chance
    } restart_prediction_t;

    // result of one S1 lookup
    typedef struct packed {
        neo_fetch_req_t req;
        logic [1:0]     op;         // {return, call}
        logic [63:0]    ra;         // return address of the call
        logic           hit;
        logic           loop_v;     // block is in the loop table
        logic [3:0]     loop_i;
    } look_t;

    // ========== Hart State ==========
    logic [63:0]          pc_q[0:NEO_HARTS-1];
    logic [15:0]          epoch_q[0:NEO_HARTS-1];
    logic [15:0]          epoch_d[0:NEO_HARTS-1];
    logic [15:0]          epoch_inc_q[0:NEO_HARTS-1];   // epoch_q + 1, saves an adder
    logic [15:0]          control_gen_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] booted_q;
    logic [NEO_HARTS-1:0] restart_q;                    // flush target not sent yet
    logic [NEO_HARTS-1:0] restart_d;
    logic [NEO_HARTS-1:0] seen_q;
    logic [15:0]          seen_transaction_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] seen_current;                 // this flush was seen already
    logic [NEO_HARTS-1:0] repair_go;                    // fast compare, for the S1 read in this cycle
    logic [NEO_HARTS-1:0] repair_ok;                    // same thing from epoch_q
    logic [NEO_HARTS-1:0] redirect;
    // ========== Offer ==========
    logic                 valid_q[0:1];
    neo_fetch_req_t       request_q[0:1];
    logic [31:0]          tag_q;
    logic [1:0]           rr_q;
    logic [NEO_HARTS-1:0] occupied;
    logic [NEO_HARTS-1:0] blocked;
    // ========== Plan ==========
    logic [63:0]          base_pc[0:NEO_HARTS-1];
    logic [15:0]          base_epoch[0:NEO_HARTS-1];
    logic                 top_ok1[0:NEO_HARTS-1];
    logic                 top_ok2[0:NEO_HARTS-1];
    logic                 plan[0:1];
    logic [1:0]           plan_h[0:1];
    look_t                planned[0:1];
    logic [63:0]          next_pc0;                     // after the lane 0 block
    s1_next_t             rec0;
    look_t                pair_rec;                     // lane 0 taken : from its record
    look_t                pair_seq;                     // not taken : next 32 bytes
    logic                 rec_ok;
    logic                 pair_ok;
    // ========== Send ==========
    int                   direct_h[0:1];
    logic                 direct_go[0:1];               // flush target goes directly
    neo_fetch_req_t       direct_req[0:1];
    logic                 send_go[0:1];
    logic [1:0]           send_h[0:1];
    look_t                send[0:1];
    logic [63:0]          send_next[0:1];
    logic [NEO_HARTS-1:0] direct_sent;
    logic [NEO_HARTS-1:0] repair_sent;
    // ========== S1 Table ==========
    btb_t                 btb_q[0:NEO_HARTS-1][0:63];
    s1_entry_t            s1_q[0:63][0:3];
    logic [2:0]           plru_q[0:63];
    lmask_t               lmask_q[0:255];
    // ========== S1 Train ==========
    // a block waits here for the next s3 block, then slots and record are written together
    neo_prediction_t      pend_q[0:NEO_HARTS-1];
    neo_prediction_t      pend_d[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] pend_v_q;
    logic [NEO_HARTS-1:0] pend_v_d;
    logic [NEO_HARTS-1:0] pend_link_q;                  // no redirect since then
    logic [NEO_HARTS-1:0] pend_link_d;
    logic [3:0]           pendk_q[0:NEO_HARTS-1];
    logic [3:0]           pendk_d[0:NEO_HARTS-1];
    logic                 train_v[0:1];
    neo_prediction_t      train_x[0:1];                 // block to write
    logic [3:0]           train_xk[0:1];
    logic [3:0]           train_bk[0:1];                // kind of the block after it
    logic [15:0]          train_bc[0:1];
    logic                 train_link[0:1];
    logic                 s1_train_write[0:1];
    logic [5:0]           s1_train_set[0:1];
    logic [1:0]           s1_train_way[0:1];
    s1_entry_t            s1_train_entry[0:1];
    logic [2:0]           s1_train_plru[0:1];
    // ========== Return Stack ==========
    // rstk : S1 push, rstk3 : s3 push. s1w = S1 wrote this one after the last redirect, then use rstk
    logic [63:1]          rstk_q[0:NEO_HARTS-1][0:7];
    logic [63:1]          rstk3_q[0:NEO_HARTS-1][0:7];
    logic [7:0]           rval_q[0:NEO_HARTS-1];
    logic [7:0]           rval3_q[0:NEO_HARTS-1];
    logic [7:0]           s1w_q[0:NEO_HARTS-1];
    logic signed [4:0]    rd_q[0:NEO_HARTS-1];          // S1 push - pop, not yet done by s3
    logic signed [4:0]    rd_d[0:NEO_HARTS-1];
    logic [1:0]           s1op_q[0:63];                 // by tag : what S1 did
    logic [3:0]           s3k_q[0:63];                  // by tag : kind from s3
    logic [3:0]           rptr[0:NEO_HARTS-1];
    logic [63:0]          rtop1[0:NEO_HARTS-1];
    logic [63:0]          rtop2[0:NEO_HARTS-1];
    logic                 rok1[0:NEO_HARTS-1];
    logic                 rok2[0:NEO_HARTS-1];
    logic                 push_go[0:1];
    logic [3:0]           push_pos[0:1];
    // ========== Loop Table ==========
    lp_t                  lp_q[0:LPN-1];
    lp_t                  lp_d[0:LPN-1];
    logic [3:0]           lp_rr_q;
    logic [3:0]           lp_rr_d;
    logic [5:0]           s1off_q[0:63];                // by tag : {taken, backward, halfword}
    logic                 s1hit_q[0:63];
    // ========== Restart Prediction ==========
    restart_prediction_t  restart_prediction_q[0:NEO_HARTS-1][0:RPE-1];
    restart_prediction_t  restart_prediction_d[0:NEO_HARTS-1][0:RPE-1];
    logic [RPW-1:0]       restart_prediction_rr_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] rp_look;                      // new flush
    logic [NEO_HARTS-1:0] rp_found;
    logic [NEO_HARTS-1:0] rp_free;                      // found an unused one
    int                   rp_victim[0:NEO_HARTS-1];

    // ========== Index / Match ==========
    function automatic logic [5:0] ub_idx(input logic [63:0] pc);
        return pc[6:1] ^ pc[12:7];
    endfunction

    function automatic logic [5:0] s1_idx(input logic [63:0] pc, input logic [1:0] h);
        return ub_idx(pc) ^ {h, 4'b0};
    endfunction

    // index folds pc[12:7], so keep pc[6:5] in the tag or two blocks look the same
    function automatic logic [17:0] s1_tag(input logic [63:0] pc);
        return {pc[6:5], pc[28:13] ^ {pc[40:29], 4'b0}};
    endfunction

    function automatic bit entry_match(input s1_entry_t e, input neo_fetch_req_t r);
        return e.valid && e.hart == r.hart && e.tag == s1_tag(r.va) && e.start_off == r.va[4:1];
    endfunction

    function automatic int s1_way(input neo_fetch_req_t r);
        int way_;
        way_ = -1;
        for (int w = 0; w < 4; w++) if(way_ < 0 && entry_match(s1_q[s1_idx(r.va, r.hart)][w], r)) way_ = w;
        return way_;
    endfunction

    // only for TB
    function automatic bit s1_hit(input neo_fetch_req_t r);
        return s1_way(r) >= 0;
    endfunction

    function automatic logic [7:0] lm_idx(input logic [1:0] h, input logic [63:0] va);
        return va[12:5] ^ {h, 6'b0};
    endfunction

    function automatic logic [11:0] lm_tag(input logic [63:0] va);
        return va[24:13];
    endfunction

    function automatic logic [15:0] line_mask(input logic [1:0] h, input logic [63:0] va);
        lmask_t e;
        e = lmask_q[lm_idx(h, va)];
        return (e.valid && e.tag == lm_tag(va))? e.mask : 16'b0;
    endfunction

    // ========== Branch Kind ==========
    function automatic logic k_ret(input logic [3:0] k);
        return k[2:0] == 3'd3 || k[2:0] == 3'd5;
    endfunction

    function automatic logic k_call(input logic [3:0] k);
        return k[2:0] == 3'd2 || k[2:0] == 3'd5;
    endfunction

    // s3 kind of this tag, action of this cycle goes first
    function automatic logic [3:0] s3kind(input logic [31:0] tag);
        logic [3:0] k;
        k = s3k_q[tag[5:0]];
        for (int p = 0; p < 2; p++) if(s3_action_valid_i[p] && s3_action_tag_i[p] == tag[5:0]) k = s3_action_kind_i[p];
        return k;
    endfunction

    // ========== Target Code ==========
    function automatic logic [1:0] far_code(input logic [63:0] target, input logic [63:0] va);
        if(target[63:21] == va[63:21])              return 2'b00;
        else if(target[63:21] == va[63:21] + 43'd1) return 2'b01;
        else if(target[63:21] == va[63:21] - 43'd1) return 2'b10;
        else                                        return 2'b11;
    endfunction

    // adders only use the registered PC, same time as the table read
    function automatic logic [63:0] near_target(input logic [63:0] va, input logic [1:0] hi, input logic [19:0] lo);
        logic [42:0] upper;
        upper = va[63:21];
        case (hi)
            2'b00:   return {upper, lo, 1'b0};
            2'b01:   return {upper + 43'd1, lo, 1'b0};
            default: return {upper - 43'd1, lo, 1'b0};
        endcase
    endfunction

    // ========== Loop Helpers ==========
    function automatic int lp_find(input logic [1:0] h, input logic [63:0] va);
        int k;
        k = -1;
        for (int i = 0; i < LPN; i++) if(lp_q[i].valid && lp_q[i].hart == h && lp_q[i].va == va[24:1]) k = i;
        return k;
    endfunction

    function automatic logic lp_confirmed(input logic [1:0] h, input logic [63:0] va);
        logic c;
        c = 0;
        for (int i = 0; i < LPN; i++)
            if(lp_q[i].valid && lp_q[i].hart == h && lp_q[i].va == va[24:1] && lp_q[i].conf >= 2) c = 1;
        return S1_LOOP && c;
    endfunction

    // n = predictions of this block already ahead in this cycle
    function automatic logic lp_exit(input lp_t e, input int n);
        return S1_LOOP && e.sync && e.conf >= 2 && e.trip >= 2 && 8'(int'(e.spc) + n + 1) == e.trip;
    endfunction

    function automatic logic lp_cont(input lp_t e, input int n);
        return S1_LOOP && e.sync && e.conf >= 2 && e.trip >= 2 && 8'(int'(e.spc) + n + 1) < e.trip;
    endfunction

    // how the loop went, from one s3 block
    function automatic lp_t lp_learn(input lp_t e, input neo_prediction_t x);
        lp_t        r;
        logic [3:0] off;
        r   = e;
        off = x.request.va[4:1] + x.request.taken_halfword;
        if(x.taken && off == e.off) begin // one more iteration
            r.s3c   = (e.s3c == 8'hff)? 8'hff : e.s3c + 8'd1;
            r.self_ = x.next_pc == x.request.va;
        end
        else begin // exit
            r.evc  = e.ev && x.taken && e.eoff == off;
            r.ev   = x.taken && off < e.off;
            r.eoff = off;
            r.s3c  = 0;
            r.sync = 1;
            if(e.sync && 8'(e.s3c + 8'd1) == e.trip) r.conf = (e.conf == 3)? 2'd3 : e.conf + 2'd1;
            else begin
                r.trip = (e.s3c == 8'hff)? 8'h0 : e.s3c + 8'd1;
                r.conf = 0;
            end
        end
        return r;
    endfunction

    // ========== Pick Hart ==========
    // restart > not occupied > not issued, same level -> round robin. 8 groups at the same time
    function automatic int choose_hart(input logic [3:0] eligible_, restart_, occupied_, issued_, input logic [1:0] rr_);
        logic [31:0] group_;
        logic [31:0] first_group;
        logic [31:0] selected_;
        logic [3:0]  candidate_[0:7];
        group_ = '0;
        for (int g = 0; g < 8; g++) begin
            for (int h = 0; h < 4; h++)
                candidate_[g][h] = eligible_[h] && (g / 4 != 0 || restart_[h]) &&
                    ((g / 2) % 2 != 0 || !occupied_[h]) && (g % 2 != 0 || !issued_[h]);
            group_[g] = |candidate_[g];
        end
        first_group = first32(group_);
        selected_   = '0;
        for (int g = 0; g < 8; g++)
            selected_ |= rr_first32({28'b0, candidate_[g]}, {3'b0, rr_}) & {32{first_group[g]}};
        return onehot_index32(selected_);
    endfunction

    function automatic neo_fetch_req_t new_request(input logic [1:0] h, input logic [63:0] va,
                                                   input logic [15:0] epoch, input logic [31:0] tag);
        new_request               = '0;
        new_request.hart          = h;
        new_request.tag           = tag;
        new_request.history_token = tag[15:0];
        new_request.epoch         = epoch;
        new_request.va            = va;
        new_request.bytes         = 6'd32 - {1'b0, va[4:0]};
    endfunction

    // ========== S1 Lookup ==========
    // first taken slot of one entry.
    // kill = loop exit, this slot is not taken. force = loop goes on, this slot is the first taken one
    function automatic look_t entry_prediction(input neo_fetch_req_t r, input s1_entry_t e, input logic [63:0] top, input logic top_ok,
                                               input logic kill_v, input logic [3:0] kill_off,
                                               input logic force_v, input logic [3:0] force_off);
        look_t    l;
        s1_slot_t s;
        logic     dir;
        logic     has_target;
        l     = '0;
        l.req = r;
        l.req.predicted_taken  = 0;
        l.req.taken_halfword   = 0;
        l.req.predicted_target = 0;
        l.req.split_head       = 0;
        for (int i = 0; i < S1_SLOTS; i++) begin
            s          = e.slot[i];
            dir        = (s.ctr[1] || (force_v && s.off == force_off)) && !(S1_LOOP && kill_v && s.off == kill_off) &&
                !(force_v && s.off < force_off);
            has_target = s.tgt_hi != 2'b11 || (S1_RAS && s.ret);
            if(!l.req.predicted_taken && s.valid && s.off >= r.va[4:1] && dir && has_target) begin
                l.req.predicted_taken  = 1;
                l.req.taken_halfword   = s.off - r.va[4:1];
                l.req.split_head       = s.off == 15 && s.is_long;
                l.req.predicted_target = (s.tgt_hi == 2'b11)? 64'd0 : near_target(r.va, s.tgt_hi, s.tgt_lo);
                if(S1_RAS && s.ret && top_ok) l.req.predicted_target = top;
                if(S1_RAS) begin
                    l.op = {s.ret, s.call};
                    l.ra = {r.va[63:5], s.off, 1'b0} + (s.c ? 64'd2 : 64'd4);
                end
            end
        end
        return l;
    endfunction

    // all 4 ways at the same time, only one can hit so just OR them
    function automatic look_t s1_predict(input neo_fetch_req_t r, input logic [63:0] top, input logic top_ok,
                                         input logic kill_v, input logic [3:0] kill_off,
                                         input logic force_v, input logic [3:0] force_off);
        look_t      l;
        look_t      way;
        btb_t       b;
        logic [3:0] hits;
        l     = '0;
        l.req = r;
        l.req.predicted_taken  = 0;
        l.req.taken_halfword   = 0;
        l.req.predicted_target = 0;
        l.req.split_head       = 0;
        hits  = 0;
        way   = '0;
        b     = btb_q[r.hart][r.va[10:5]];
        if(FAST_PREDICT) begin
            for (int w = 0; w < 4; w++) begin
                way = entry_prediction(r, s1_q[s1_idx(r.va, r.hart)][w], top, top_ok, kill_v, kill_off, force_v, force_off);
                if(entry_match(s1_q[s1_idx(r.va, r.hart)][w], r)) begin
                    hits[w] = 1;
                    l.hit   = 1;
                    l.op   |= way.op;
                    l.ra   |= way.ra;
                    l.req.predicted_taken  |= way.req.predicted_taken;
                    l.req.taken_halfword   |= way.req.taken_halfword;
                    l.req.predicted_target |= way.req.predicted_target;
                    l.req.split_head       |= way.req.split_head;
                end
            end
            if(!l.hit && b.valid && b.tag == r.va[63:5] && b.counter[1] && b.offset >= r.va[4:1]) begin
                l.req.predicted_taken  = 1;
                l.req.taken_halfword   = b.offset - r.va[4:1];
                l.req.predicted_target = b.target;
                l.req.split_head       = b.offset == 15 && !b.compressed;
            end
        end
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
        if(rst_ni && init_done_o) assert($onehot0(hits))
            else $fatal(1, "S1 duplicate shared-table key pc=%h hart=%0d hits=%b", r.va, r.hart, hits);
`endif
`endif
        return l;
    endfunction

    // S1 table + loop table + line mask. No loop / stack in the repair cycle, they are restored in that cycle
    function automatic look_t s1_look(input neo_fetch_req_t r);
        look_t      l;
        lp_t        e;
        int         k;
        logic       force_v;
        logic [3:0] force_off;
        k         = (S1_LOOP && !repair_hot_i[r.hart])? lp_find(r.hart, r.va) : -1;
        e         = (k >= 0)? lp_q[k] : '0;
        force_v   = lp_cont(e, 0) || (lp_exit(e, 0) && e.ev && e.evc && e.conf == 3 && e.trip <= 8'd2);
        force_off = (lp_cont(e, 0))? e.off : e.eoff;
        l         = s1_predict(r, rtop1[r.hart], top_ok1[r.hart], lp_exit(e, 0), e.off, force_v, force_off);
        l.req.cbm = line_mask(r.hart, r.va);
        l.loop_v  = k >= 0;
        l.loop_i  = 4'(k);
        return l;
    endfunction

    function automatic s1_next_t s1_record(input neo_fetch_req_t r);
        s1_next_t n;
        n = '0;
        if(FAST_PREDICT)
            for (int w = 0; w < 4; w++)
                if(entry_match(s1_q[s1_idx(r.va, r.hart)][w], r)) n |= s1_q[s1_idx(r.va, r.hart)][w].nx;
        return n;
    endfunction

    // ========== S1 Train Helpers ==========
    // record of block b, stored in the entry of block a
    function automatic s1_next_t make_record(input neo_prediction_t a, input neo_prediction_t b,
                                             input logic [3:0] bk, input logic [15:0] bcbm);
        s1_next_t   n;
        logic [1:0] far;
        n         = '0;
        far       = far_code(b.next_pc, a.request.va);
        n.valid   = 1;
        n.a_taken = a.taken;
        n.a_hw    = (a.taken)? a.request.taken_halfword : 4'b0;
        n.fva     = b.request.va[8:1];
        n.cbm     = bcbm;
        if(b.taken) begin
            n.taken  = 1;
            n.off    = b.request.va[4:1] + b.request.taken_halfword;
            n.split  = b.request.split_head;
            n.tgt_lo = b.next_pc[20:1];
            n.ret    = S1_RAS && k_ret(bk);
            n.call   = S1_RAS && k_call(bk);
            n.c      = bk[3];
            n.tgt_hi = (far == 2'b11)? 2'b00 : far;
            n.valid  = far != 2'b11 || n.ret; // return target comes from the stack
        end
        return n;
    endfunction

    function automatic logic [1:0] plru_victim(input logic [2:0] tree);
        return (tree[0])? {1'b1, tree[2]} : {1'b0, tree[1]};
    endfunction

    function automatic logic [2:0] plru_touch(input logic [2:0] tree, input logic [1:0] way_);
        logic [2:0] next_;
        next_    = tree;
        next_[0] = !way_[1];
        if(way_[1]) next_[2] = !way_[0];
        else        next_[1] = !way_[0];
        return next_;
    endfunction

    // two slots, sorted by offset
    function automatic s1_entry_t train_s1(input s1_entry_t old_, input neo_prediction_t x, input logic [3:0] xk);
        s1_entry_t e;
        s1_slot_t  fresh_;
        s1_slot_t  temp_;
        int        selected_;
        int        dest_;
        int        off_t;
        int        start_;
        bit        protect_late;
        e         = old_;
        fresh_    = '0;
        temp_     = '0;
        start_    = int'(x.request.va[4:1]);
        off_t     = start_ + int'(x.request.taken_halfword);
        selected_ = -1;
        dest_     = -1;
        if(!entry_match(e, x.request)) begin
            e           = '0;
            e.valid     = 1;
            e.hart      = x.request.hart;
            e.start_off = x.request.va[4:1];
            e.tag       = s1_tag(x.request.va);
        end
        protect_late = e.slot[0].valid && e.slot[1].valid && e.slot[0].ctr[1] && e.slot[1].ctr[1];
        // slots before the taken branch were not taken
        for (int s = 0; s < S1_SLOTS; s++)
            if(e.slot[s].valid) begin
                if(x.taken && int'(e.slot[s].off) == off_t) selected_ = s;
                if(((x.taken && int'(e.slot[s].off) < off_t) ||
                    (!x.taken && int'(e.slot[s].off) >= start_ && (int'(e.slot[s].off) - start_) * 2 < int'(x.request.bytes))) &&
                   e.slot[s].ctr != 0)
                    e.slot[s].ctr--;
            end
        if(x.taken) begin
            fresh_.valid   = 1;
            fresh_.off     = 4'(off_t);
            fresh_.is_long = off_t == 15 && x.request.split_head;
            fresh_.ctr     = 2'b10;
            fresh_.ret     = S1_RAS && k_ret(xk);
            fresh_.call    = S1_RAS && k_call(xk);
            fresh_.c       = xk[3];
            fresh_.tgt_lo  = x.next_pc[20:1];
            fresh_.tgt_hi  = far_code(x.next_pc, x.request.va);
            if(selected_ >= 0) begin
                fresh_.ctr        = (e.slot[selected_].ctr == 3)? 2'b11 : e.slot[selected_].ctr + 2'd1;
                e.slot[selected_] = fresh_;
            end
            else begin
                if(!e.slot[0].valid || S1_SLOTS == 1)                         dest_ = 0;
                else if(!e.slot[1].valid)                                     dest_ = 1;
                else if(!(off_t > int'(e.slot[1].off) && protect_late))       dest_ = 1;
                if(dest_ >= 0) e.slot[dest_] = fresh_;
            end
        end
        if(S1_SLOTS == 2 && e.slot[1].valid && (!e.slot[0].valid || e.slot[1].off < e.slot[0].off)) begin
            temp_     = e.slot[0];
            e.slot[0] = e.slot[1];
            e.slot[1] = temp_;
        end
        return e;
    endfunction

    function automatic btb_t btb_next(input btb_t old_, input neo_branch_update_t u);
        btb_t e;
        e = old_;
        if(!e.valid || e.tag != u.pc[63:5] || e.offset != u.pc[4:1]) e.counter = (u.taken)? 2'b10 : 2'b01;
        else if(u.taken && e.counter != 3)                           e.counter++;
        else if(!u.taken && e.counter != 0)                          e.counter--;
        e.valid      = 1;
        e.tag        = u.pc[63:5];
        e.offset     = u.pc[4:1];
        e.target     = u.target;
        e.compressed = u.kind[3];
        return e;
    endfunction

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
        .blocked_i     (blocked),
        .ack_o         (ctrl_flush_ack_o)
    );

    // ========== Flush / Repair ==========
    for (genvar h = 0; h < NEO_HARTS; h++)
        assign seen_current[h] = seen_q[h] && seen_transaction_q[h] == ctrl_flush_i[h].transaction;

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

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) control_gen_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(ctrl_flush_valid_i[h] && !seen_current[h]) control_gen_q[h] <= control_gen_q[h] + 16'd1;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            repair_go[h] = repair_valid_i && init_done_o && repair_bits_i.hart == 2'(h) && !ctrl_flush_valid_i[h] &&
                repair_bits_i.control_generation == control_gen_q[h] && repair_bits_i.new_epoch == epoch_inc_q[h];
            repair_ok[h] = repair_valid_i && repair_ready_o && repair_bits_i.hart == 2'(h) && !ctrl_flush_valid_i[h] &&
                repair_bits_i.control_generation == control_gen_q[h] && repair_bits_i.new_epoch == epoch_q[h] + 16'd1;
        end
    end

    assign repair_ready_o = init_done_o;
    assign redirect       = ctrl_flush_valid_i | repair_ok;

    // ========== Offer Status ==========
    always_comb begin
        occupied = 0;
        blocked  = 0;
        for (int p = 0; p < 2; p++)
            if(valid_q[p]) begin
                occupied[request_q[p].hart] = 1;
                if(ctrl_flush_valid_i[request_q[p].hart]) blocked[request_q[p].hart] = 1;
            end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            fetch_valid_o[p] = valid_q[p];
            fetch_bits_o[p]  = (valid_q[p])? request_q[p] : '0;
        end
    end

    // old epoch, the frontend can drop it
    for (genvar p = 0; p < 2; p++)
        assign lookup_stale_o[p] = valid_q[p] && (request_q[p].epoch != epoch_q[request_q[p].hart] || repair_go[request_q[p].hart]);

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            reserved_lookup_o[h] = 0;
            for (int p = 0; p < 2; p++) if(valid_q[p] && request_q[p].hart == 2'(h)) reserved_lookup_o[h]++;
        end
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~(occupied | restart_q);

    // ========== Plan : Start PC ==========
    // repair PC can be looked up in its own cycle
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(repair_hot_i[h])    base_pc[h] = repair_pc_i;
            else if(!booted_q[h])  base_pc[h] = boot_pc_i[h];
            else                   base_pc[h] = pc_q[h];
            base_epoch[h] = (repair_hot_i[h])? repair_bits_i.new_epoch : epoch_q[h];
            top_ok1[h]    = rok1[h] && !repair_hot_i[h];
            top_ok2[h]    = rok2[h] && !repair_hot_i[h];
        end
    end

    // ========== Plan : Lane 0 ==========
    // all choices use registers only, READY and flush only gate the write
    always_comb begin
        logic [NEO_HARTS-1:0] can;
        int                   h;
        for (int i = 0; i < NEO_HARTS; i++) can[i] = run_mask_i[i] && !ctrl_quiesce_req_i[i] && fetch_credit_i[i] > 8'd0;
        h          = choose_hart(4'(can), 4'(restart_q), 4'(occupied), 4'b0, rr_q);
        plan[0]    = h >= 0;
        plan_h[0]  = (h >= 0)? 2'(h) : 2'd0;
        planned[0] = '0;
        if(h >= 0) planned[0] = s1_look(new_request(2'(h), base_pc[h], base_epoch[h], tag_q));
    end

    assign next_pc0 = (planned[0].req.predicted_taken)? planned[0].req.predicted_target :
        planned[0].req.va + 64'(planned[0].req.bytes);

    // ========== Plan : Pair ==========
    // lane 0 taken : lane 1 is the recorded next block
    always_comb begin
        logic [1:0]  h;
        logic [63:0] top;
        logic        top_ok;
        lp_t         e;
        logic        self_loop;
        logic        same_end;
        logic        no_conflict;
        logic        same_site;
        h      = plan_h[0];
        rec0   = s1_record(planned[0].req);
        // stack top after lane 0
        top    = rtop1[h];
        top_ok = top_ok1[h];
        if(planned[0].op[0]) begin
            top    = planned[0].ra;
            top_ok = 1;
        end
        else if(planned[0].op[1]) begin
            top    = rtop2[h];
            top_ok = top_ok2[h];
        end
        // self loop : lane 1 is the same block again
        e           = lp_q[planned[0].loop_i];
        self_loop   = S1_LOOP && planned[0].loop_v && e.self_ && planned[0].req.predicted_taken &&
            4'(planned[0].req.va[4:1] + planned[0].req.taken_halfword) == e.off;
        same_end    = rec0.a_taken == planned[0].req.predicted_taken &&
            (!planned[0].req.predicted_taken || rec0.a_hw == planned[0].req.taken_halfword);
        no_conflict = next_pc0[63:6] == planned[0].req.va[63:6] || next_pc0[5] != planned[0].req.va[5]; // L1I bank
        same_site   = !(S1_RAS && planned[0].op[1]) || rec0.fva == rtop1[h][8:1];
        rec_ok      = rec0.valid && same_end && (!rec0.taken || rec0.off >= next_pc0[4:1]) && no_conflict && same_site &&
            ((self_loop)? !lp_exit(e, 1) : !rec0.lpm);

        pair_rec         = '0;
        pair_rec.req     = new_request(h, next_pc0, base_epoch[h], tag_q + 32'd1);
        pair_rec.req.cbm = rec0.cbm;
        if(rec0.taken) begin
            pair_rec.req.predicted_taken  = 1;
            pair_rec.req.taken_halfword   = rec0.off - next_pc0[4:1];
            pair_rec.req.split_head       = rec0.split;
            pair_rec.req.predicted_target = (S1_RAS && rec0.ret && top_ok)? top :
                near_target(planned[0].req.va, rec0.tgt_hi, rec0.tgt_lo);
        end
        pair_rec.op     = (S1_RAS && rec0.taken)? {rec0.ret, rec0.call} : 2'b0;
        pair_rec.ra     = {next_pc0[63:5], rec0.off, 1'b0} + (rec0.c ? 64'd2 : 64'd4);
        pair_rec.hit    = 1;
        pair_rec.loop_v = self_loop;
        pair_rec.loop_i = planned[0].loop_i;
    end

    // lane 0 not taken : next 32 bytes, second S1 read at the same time
    always_comb begin
        logic [63:0] pc;
        pc       = {base_pc[plan_h[0]][63:5] + 59'd1, 5'b0};
        pair_seq = s1_look(new_request(plan_h[0], pc, base_epoch[plan_h[0]], tag_q + 32'd1));
    end

    assign pair_ok = FAST_PREDICT && plan[0] && restart_q == 0 && fetch_credit_i[plan_h[0]] > 8'd1 &&
        (!planned[0].req.predicted_taken || rec_ok);

    // ========== Plan : Lane 1 ==========
    // pair with lane 0, or another hart
    always_comb begin
        logic [NEO_HARTS-1:0] can;
        logic [NEO_HARTS-1:0] same;
        logic [63:0]          pc;
        int                   h;
        for (int i = 0; i < NEO_HARTS; i++) begin
            same[i] = plan[0] && plan_h[0] == 2'(i);
            can[i]  = run_mask_i[i] && !ctrl_quiesce_req_i[i] && fetch_credit_i[i] > 8'(same[i]) && !(FAST_PREDICT && same[i]);
        end
        pc         = '0;
        h          = choose_hart(4'(can), 4'(restart_q), 4'(occupied), 4'(same), (plan[0])? 2'(plan_h[0] + 2'd1) : rr_q);
        plan[1]    = 0;
        plan_h[1]  = 0;
        planned[1] = '0;
        if(pair_ok) begin
            plan[1]    = 1;
            plan_h[1]  = plan_h[0];
            planned[1] = (planned[0].req.predicted_taken)? pair_rec : pair_seq;
        end
        else if(h >= 0) begin
            pc         = (!FAST_PREDICT && same[h])? next_pc0 : base_pc[h];
            plan[1]    = 1;
            plan_h[1]  = 2'(h);
            planned[1] = s1_look(new_request(2'(h), pc, base_epoch[h], tag_q + 32'd1));
        end
    end

    // ========== Flush Restart Request ==========
    // a flush target can use a lane directly. No S1 lookup, prediction comes from the small table
    always_comb begin
        logic [NEO_HARTS-1:0] can;
        logic [NEO_HARTS-1:0] used;
        can  = run_mask_i & ~ctrl_quiesce_req_i;
        used = 0;
        for (int p = 0; p < 2; p++) begin
            direct_h[p] = choose_hart(4'(can & ~used), 4'(restart_q), 4'b0, 4'b0, rr_q);
            if(direct_h[p] < 0) direct_h[p] = choose_hart(4'(can), 4'b0, 4'b0, 4'b0, rr_q);
            if(direct_h[p] >= 0) used[direct_h[p]] = 1;
        end
    end

    always_comb begin
        logic [1:0]     h;
        neo_fetch_req_t r;
        for (int p = 0; p < 2; p++) begin
            h = 2'(direct_h[p]);
            if(seen_current[h]) r = new_request(h, pc_q[h], epoch_q[h], tag_q + 32'd2 + 32'(p));
            else                r = new_request(h, ctrl_flush_i[h].new_pc, ctrl_flush_i[h].fetch_epoch, tag_q + 32'd2 + 32'(p));
            if(FAST_PREDICT)
                for (int k = 0; k < RPE; k++)
                    if(restart_prediction_q[h][k].allocated && restart_prediction_q[h][k].valid && restart_prediction_q[h][k].va == r.va) begin
                        r.predicted_taken  = restart_prediction_q[h][k].taken;
                        r.taken_halfword   = restart_prediction_q[h][k].rel;
                        r.split_head       = restart_prediction_q[h][k].split;
                        r.predicted_target = restart_prediction_q[h][k].target;
                    end
            r.cbm         = line_mask(h, r.va);
            direct_req[p] = r;
        end
    end

    // ========== Send ==========
    // the hart has no held offer
    function automatic logic hart_free(input logic [1:0] h);
        hart_free = 1;
        for (int q = 0; q < 2; q++) if(valid_q[q] && request_q[q].hart == h && !fetch_ready_i[q]) hart_free = 0;
    endfunction

    always_comb begin
        logic [1:0] h;
        logic [1:0] dh;
        logic       room;
        logic       normal_go;
        for (int p = 0; p < 2; p++) begin
            h            = plan_h[p];
            dh           = 2'(direct_h[p]);
            room         = init_done_o && (!valid_q[p] || fetch_ready_i[p]);
            direct_go[p] = room && direct_h[p] >= 0 && hart_free(dh) && ctrl_flush_valid_i[dh] && flush_restart_i[dh] &&
                (!seen_current[dh] || restart_q[dh]) && !(p == 1 && direct_go[0] && direct_h[0] == direct_h[1]);
            normal_go    = room && plan[p] && hart_free(h) && !ctrl_flush_valid_i[h] &&
                ((repair_hot_i[h])? repair_go[h] : !(repair_valid_i && repair_bits_i.hart == h));
            // same hart on both lanes : lane 1 needs lane 0
            if(p == 1 && plan[0] && plan_h[0] == plan_h[1] && !(send_go[0] && send_h[0] == h)) normal_go = 0;
            send_go[p] = direct_go[p] || normal_go;
            send_h[p]  = (direct_go[p])? dh : h;
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            send[p] = planned[p];
            if(repair_hot_i[plan_h[p]] && repair_go[plan_h[p]]) send[p].op = 0; // stack is restored now
            if(direct_go[p]) begin
                send[p]     = '0;
                send[p].req = direct_req[p];
            end
            send_next[p] = (send[p].req.predicted_taken)? send[p].req.predicted_target : send[p].req.va + 64'(send[p].req.bytes);
        end
    end

    always_comb begin
        direct_sent = 0;
        repair_sent = 0;
        for (int p = 0; p < 2; p++) begin
            if(direct_go[p]) direct_sent[send_h[p]] = 1;
            if(send_go[p] && repair_hot_i[send_h[p]] && repair_go[send_h[p]]) repair_sent[send_h[p]] = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                valid_q[p]   <= 0;
                request_q[p] <= '0;
            end
        else
            for (int p = 0; p < 2; p++) begin
                if(send_go[p])            valid_q[p] <= 1;
                else if(fetch_ready_i[p]) valid_q[p] <= 0;
                if(send_go[p]) request_q[p] <= send[p].req;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            tag_q <= 1;
            rr_q  <= 0;
        end
        else begin
            if(send_go[0] || send_go[1]) tag_q <= tag_q + 32'd4;
            if(send_go[1])      rr_q <= send_h[1] + 2'd1;
            else if(send_go[0]) rr_q <= send_h[0] + 2'd1;
        end
    end

    // ========== Hart State ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) booted_q <= 0;
        else
            for (int p = 0; p < 2; p++) if(send_go[p]) booted_q[send_h[p]] <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) pc_q[h] <= RESET_PC + 64'(h) * HART_STRIDE;
        else begin
            for (int p = 0; p < 2; p++) if(send_go[p]) pc_q[send_h[p]] <= send_next[p];
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(repair_ok[h] && !repair_sent[h])                                pc_q[h] <= repair_bits_i.new_pc;
                if(ctrl_flush_valid_i[h] && !seen_current[h] && !direct_sent[h]) pc_q[h] <= ctrl_flush_i[h].new_pc;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            epoch_d[h] = epoch_q[h];
            if(repair_ok[h])                                epoch_d[h] = repair_bits_i.new_epoch;
            if(ctrl_flush_valid_i[h] && !seen_current[h]) epoch_d[h] = ctrl_flush_i[h].fetch_epoch;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                epoch_q[h]     <= 0;
                epoch_inc_q[h] <= 16'd1;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                epoch_q[h]     <= epoch_d[h];
                epoch_inc_q[h] <= epoch_d[h] + 16'd1;
            end
    end

    always_comb begin
        restart_d = restart_q & ~ctrl_quiesce_req_i;
        for (int p = 0; p < 2; p++) if(send_go[p]) restart_d[send_h[p]] = 0;
        for (int h = 0; h < NEO_HARTS; h++) if(ctrl_flush_valid_i[h] && !seen_current[h] && !direct_sent[h]) restart_d[h] = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) restart_q <= 0;
        else        restart_q <= restart_d;
    end

    // ========== Return Stack ==========
    // position = s3 position + S1 actions not done by s3 yet
    always_comb begin
        logic [2:0] i1;
        logic [2:0] i2;
        for (int h = 0; h < NEO_HARTS; h++) begin
            rptr[h]  = s3_ras_ssp_i[h] + 4'(rd_q[h]);
            i1       = 3'(rptr[h] - 4'd1);
            i2       = 3'(rptr[h] - 4'd2);
            rtop1[h] = {s1w_q[h][i1] ? rstk_q[h][i1] : rstk3_q[h][i1], 1'b0};
            rtop2[h] = {s1w_q[h][i2] ? rstk_q[h][i2] : rstk3_q[h][i2], 1'b0};
            rok1[h]  = S1_RAS && (s1w_q[h][i1] ? rval_q[h][i1] : rval3_q[h][i1]);
            rok2[h]  = S1_RAS && (s1w_q[h][i2] ? rval_q[h][i2] : rval3_q[h][i2]);
        end
    end

    // return pops first, then call pushes
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) rd_d[h] = rd_q[h];
        for (int p = 0; p < 2; p++) begin
            push_go[p] = S1_RAS && send_go[p] && send[p].op[0];
            if(send_go[p] && send[p].op[1]) rd_d[send_h[p]] = rd_d[send_h[p]] - 5'sd1;
            push_pos[p] = s3_ras_ssp_i[send_h[p]] + 4'(rd_d[send_h[p]]);
            if(push_go[p]) rd_d[send_h[p]] = rd_d[send_h[p]] + 5'sd1;
        end
        // s3 did this block, take it out of the count
        for (int p = 0; p < 2; p++)
            if(s3_action_valid_i[p]) begin
                if(s1op_q[s3_action_tag_i[p]][1]) rd_d[s3_action_hart_i[p]] = rd_d[s3_action_hart_i[p]] + 5'sd1;
                if(s1op_q[s3_action_tag_i[p]][0]) rd_d[s3_action_hart_i[p]] = rd_d[s3_action_hart_i[p]] - 5'sd1;
            end
        for (int h = 0; h < NEO_HARTS; h++) if(redirect[h]) rd_d[h] = 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rd_q[h] <= 0;
        else if(S1_RAS)
            for (int h = 0; h < NEO_HARTS; h++) rd_q[h] <= rd_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                rval_q[h] <= 0;
                for (int k = 0; k < 8; k++) rstk_q[h][k] <= '0;
            end
        else
            for (int p = 0; p < 2; p++)
                if(push_go[p]) begin
                    rval_q[send_h[p]][push_pos[p][2:0]] <= 1;
                    rstk_q[send_h[p]][push_pos[p][2:0]] <= send[p].ra[63:1];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) s1w_q[h] <= 0;
        else if(S1_RAS) begin
            for (int p = 0; p < 2; p++) if(push_go[p]) s1w_q[send_h[p]][push_pos[p][2:0]] <= 1;
            for (int h = 0; h < NEO_HARTS; h++) if(redirect[h]) s1w_q[h] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                rval3_q[h] <= 0;
                for (int k = 0; k < 8; k++) rstk3_q[h][k] <= '0;
            end
        else if(S1_RAS)
            for (int p = 0; p < 2; p++)
                if(s3_action_valid_i[p] && k_call(s3_action_kind_i[p])) begin
                    rval3_q[s3_action_hart_i[p]][s3_action_push_pos_i[p][2:0]] <= 1;
                    rstk3_q[s3_action_hart_i[p]][s3_action_push_pos_i[p][2:0]] <= s3_action_ra_i[p][63:1];
                end
    end

    // ----- by tag -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 64; k++) s1op_q[k] <= 0;
        else if(S1_RAS)
            for (int p = 0; p < 2; p++) if(send_go[p]) s1op_q[send[p].req.tag[5:0]] <= send[p].op;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 64; k++) s3k_q[k] <= 0;
        else if(S1_RAS)
            for (int p = 0; p < 2; p++) if(s3_action_valid_i[p]) s3k_q[s3_action_tag_i[p]] <= s3_action_kind_i[p];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 64; k++) begin
                s1off_q[k] <= 0;
                s1hit_q[k] <= 0;
            end
        else if(S1_LOOP)
            for (int p = 0; p < 2; p++)
                if(send_go[p]) begin
                    s1off_q[send[p].req.tag[5:0]] <= (!send[p].req.predicted_taken)? 6'b0 :
                        {1'b1, send[p].req.predicted_target <= send[p].req.va, 4'(send[p].req.va[4:1] + send[p].req.taken_halfword)};
                    s1hit_q[send[p].req.tag[5:0]] <= send[p].hit;
                end
    end

    // ========== Loop Table ==========
    // S1 count -> learn from s3 -> redirect
    always_comb begin
        neo_prediction_t x;
        logic [5:0]      so;
        logic [3:0]      xk;
        logic [3:0]      off;
        logic            lost_exit;     // S1 took a backward branch, s3 did not
        logic            lost_taken;    // S1 hit but missed a taken branch
        int              k;
        int              v;
        bit              found_;
        x          = '0;
        so         = '0;
        xk         = '0;
        off        = '0;
        lost_exit  = 0;
        lost_taken = 0;
        k          = -1;
        v          = 0;
        found_     = 0;
        lp_rr_d    = lp_rr_q;
        for (int i = 0; i < LPN; i++) lp_d[i] = lp_q[i];
        // ----- S1 count -----
        for (int p = 0; p < 2; p++)
            if(send_go[p] && send[p].loop_v) begin
                off = send[p].req.va[4:1] + send[p].req.taken_halfword;
                if(send[p].req.predicted_taken && off == lp_d[send[p].loop_i].off)
                    lp_d[send[p].loop_i].spc = lp_d[send[p].loop_i].spc + 8'd1;
                else lp_d[send[p].loop_i].spc = 0;
            end
        // ----- s3 -----
        for (int p = 0; p < 2; p++) begin
            x   = bpu_train_bits_i[p];
            xk  = s3kind(x.request.tag);
            so  = s1off_q[x.request.tag[5:0]];
            off = x.request.va[4:1] + x.request.taken_halfword;
            k   = -1;
            for (int i = 0; i < LPN; i++)
                if(lp_d[i].valid && lp_d[i].hart == x.request.hart && lp_d[i].va == x.request.va[24:1]) k = i;
            lost_exit  = so[5] && so[4] && s1op_q[x.request.tag[5:0]] == 2'b0 && !(x.taken && off == so[3:0]);
            lost_taken = !so[5] && s1hit_q[x.request.tag[5:0]] && x.taken && x.next_pc != x.request.va && xk[2:0] == 3'd0;
            // victim : free, or next one not confirmed
            v      = int'(lp_rr_d);
            found_ = 0;
            for (int j = 0; j < LPN; j++)
                if(!found_ && lp_d[(int'(lp_rr_d)+j)%LPN].conf < 2) begin
                    v      = (int'(lp_rr_d) + j) % LPN;
                    found_ = 1;
                end
            for (int i = LPN - 1; i >= 0; i--) if(!lp_d[i].valid) v = i;
            if(bpu_train_valid_i[p] && k >= 0) lp_d[k] = lp_learn(lp_d[k], x);
            else if(bpu_train_valid_i[p] && (lost_exit || lost_taken)) begin
                lp_d[v]       = '0;
                lp_d[v].valid = 1;
                lp_d[v].hart  = x.request.hart;
                lp_d[v].va    = x.request.va[24:1];
                lp_d[v].off   = (so[5])? so[3:0] : off;
                lp_d[v].s3c   = (so[5])? 8'd0 : 8'd1; // this taken is the first one
                lp_d[v].sync  = 1;
                lp_rr_d       = 4'(v + 1);
            end
        end
        // ----- redirect -----
        for (int i = 0; i < LPN; i++)
            for (int h = 0; h < NEO_HARTS; h++)
                if(lp_d[i].valid && lp_d[i].hart == 2'(h)) begin
                    if(ctrl_flush_valid_i[h]) begin
                        lp_d[i].spc  = 0;
                        lp_d[i].sync = 0;
                        lp_d[i].s3c  = 0;
                    end
                    else if(repair_ok[h]) lp_d[i].spc = lp_d[i].s3c;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            lp_rr_q <= 0;
            for (int i = 0; i < LPN; i++) lp_q[i] <= '0;
        end
        else if(S1_LOOP) begin
            lp_rr_q <= lp_rr_d;
            for (int i = 0; i < LPN; i++) lp_q[i] <= lp_d[i];
        end
    end

    // ========== S1 Train ==========
    always_comb begin
        int h;
        h           = 0;
        pend_v_d    = pend_v_q;
        pend_link_d = pend_link_q;
        for (int i = 0; i < NEO_HARTS; i++) begin
            pend_d[i]  = pend_q[i];
            pendk_d[i] = pendk_q[i];
        end
        for (int p = 0; p < 2; p++) begin
            h             = int'(bpu_train_bits_i[p].request.hart);
            train_bk[p]   = (S1_RAS)? s3kind(bpu_train_bits_i[p].request.tag) : 4'b0;
            train_bc[p]   = line_mask(bpu_train_bits_i[p].request.hart, bpu_train_bits_i[p].request.va);
            train_v[p]    = bpu_train_valid_i[p] && pend_v_d[h];
            train_x[p]    = pend_d[h];
            train_xk[p]   = pendk_d[h];
            train_link[p] = pend_link_d[h] && bpu_train_bits_i[p].request.va == pend_d[h].next_pc;
            if(bpu_train_valid_i[p]) begin
                pend_d[h]      = bpu_train_bits_i[p];
                pend_v_d[h]    = 1;
                pend_link_d[h] = 1;
                pendk_d[h]     = train_bk[p];
            end
        end
        for (int i = 0; i < NEO_HARTS; i++)
            if(ctrl_flush_valid_i[i] || (repair_valid_i && repair_bits_i.hart == 2'(i))) pend_link_d[i] = 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            pend_v_q    <= 0;
            pend_link_q <= 0;
            for (int h = 0; h < NEO_HARTS; h++) begin
                pend_q[h]  <= '0;
                pendk_q[h] <= 0;
            end
        end
        else if(FAST_PREDICT) begin
            pend_v_q    <= pend_v_d;
            pend_link_q <= pend_link_d;
            for (int h = 0; h < NEO_HARTS; h++) begin
                pend_q[h]  <= pend_d[h];
                pendk_q[h] <= pendk_d[h];
            end
        end
    end

    // lane 1 sees the write of lane 0 if same set
    always_comb begin
        s1_entry_t  row_[0:3];
        logic [2:0] tree_;
        int         way_;
        int         empty_;
        for (int p = 0; p < 2; p++) begin
            s1_train_set[p] = s1_idx(train_x[p].request.va, train_x[p].request.hart);
            tree_           = plru_q[s1_train_set[p]];
            for (int w = 0; w < 4; w++) row_[w] = s1_q[s1_train_set[p]][w];
            if(p == 1 && s1_train_write[0] && s1_train_set[0] == s1_train_set[1]) begin
                row_[s1_train_way[0]] = s1_train_entry[0];
                tree_                 = s1_train_plru[0];
            end
            way_   = -1;
            empty_ = -1;
            for (int w = 0; w < 4; w++) begin
                if(way_ < 0 && entry_match(row_[w], train_x[p].request)) way_ = w;
                if(empty_ < 0 && !row_[w].valid) empty_ = w;
            end
            s1_train_write[p] = FAST_PREDICT && train_v[p] && (way_ >= 0 || train_x[p].taken);
            if(way_ < 0) way_ = (empty_ >= 0)? empty_ : int'(plru_victim(tree_));
            s1_train_way[p]   = 2'(way_);
            s1_train_entry[p] = train_s1(row_[way_], train_x[p], train_xk[p]);
            if(train_link[p]) begin
                s1_train_entry[p].nx     = make_record(train_x[p], bpu_train_bits_i[p], train_bk[p], train_bc[p]);
                s1_train_entry[p].nx.lpm = lp_confirmed(bpu_train_bits_i[p].request.hart, bpu_train_bits_i[p].request.va);
            end
            s1_train_plru[p] = (s1_train_write[p])? plru_touch(tree_, 2'(way_)) : tree_;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int b = 0; b < 64; b++) begin
                plru_q[b] <= 0;
                for (int w = 0; w < 4; w++) s1_q[b][w] <= '0;
            end
        else
            for (int p = 0; p < 2; p++)
                if(s1_train_write[p]) begin
                    s1_q[s1_train_set[p]][s1_train_way[p]] <= s1_train_entry[p];
                    plru_q[s1_train_set[p]]                <= s1_train_plru[p];
                end
    end

    // ----- bring-up BTB -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        neo_branch_update_t u;
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int b = 0; b < 64; b++) btb_q[h][b] <= '0;
        else if(FAST_PREDICT)
            for (int p = 0; p < 4; p++) begin
                u = branch_update_bits_i[p];
                if(branch_update_valid_i[p] && !killed(u.id, ctrl_flush_i[u.id.hart], ctrl_flush_valid_i[u.id.hart]))
                    btb_q[u.id.hart][u.pc[10:5]] <= btb_next(btb_q[u.id.hart][u.pc[10:5]], u);
            end
    end

    // ----- line mask -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        lmask_t     e;
        logic [7:0] i;
        if(!rst_ni)
            for (int k = 0; k < 256; k++) lmask_q[k] <= '0;
        else
            for (int p = 0; p < 2; p++)
                if(cbm_write_valid_i[p]) begin
                    i = lm_idx(cbm_write_hart_i[p], cbm_write_va_i[p]);
                    e = lmask_q[i];
                    if(!e.valid || e.tag != lm_tag(cbm_write_va_i[p])) e = '0;
                    e.valid    = 1;
                    e.tag      = lm_tag(cbm_write_va_i[p]);
                    e.mask     = (e.mask & ~cbm_write_cover_i[p]) | (cbm_write_mask_i[p] & cbm_write_cover_i[p]);
                    lmask_q[i] <= e;
                end
    end

    // ========== Restart Prediction ==========
    // new flush : find its target, or take an unused entry (second chance)
    always_comb begin
        logic [RPE-1:0] unused_;
        logic [RPE-1:0] upper_;
        logic [RPE-1:0] prefix_;
        logic [RPE-1:0] winner_;
        for (int h = 0; h < NEO_HARTS; h++) begin
            rp_look[h]  = ctrl_flush_valid_i[h] && !seen_current[h];
            rp_found[h] = 0;
            for (int k = 0; k < RPE; k++) begin
                if(restart_prediction_q[h][k].allocated && restart_prediction_q[h][k].va == ctrl_flush_i[h].new_pc) rp_found[h] = 1;
                unused_[k] = !restart_prediction_q[h][k].used;
            end
            upper_  = unused_ & ({RPE{1'b1}} << restart_prediction_rr_q[h]);
            prefix_ = (|upper_)? upper_ : unused_;
            winner_ = prefix_;
            for (int s = 0; s < $clog2(RPE); s++) prefix_ |= prefix_ << (1 << s);
            winner_      = winner_ & ~(prefix_ << 1);
            rp_free[h]   = |winner_;
            rp_victim[h] = 0;
            for (int k = 0; k < RPE; k++) rp_victim[h] |= k & {32{winner_[k]}};
            if(!rp_free[h]) rp_victim[h] = int'(restart_prediction_rr_q[h]);
        end
    end

    // k is in [rr, victim), with wrap
    function automatic logic rp_passed(input int k, input int rr, input int victim);
        return (victim >= rr)? (k >= rr && k < victim) : (k >= rr || k < victim);
    endfunction

    always_comb begin
        neo_fetch_req_t r;
        r = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < RPE; k++) restart_prediction_d[h][k] = restart_prediction_q[h][k];
        // ----- s3 fills the prediction -----
        for (int p = 0; p < 2; p++) begin
            r = bpu_train_bits_i[p].request;
            for (int k = 0; k < RPE; k++)
                if(bpu_train_valid_i[p] && restart_prediction_d[r.hart][k].allocated && restart_prediction_d[r.hart][k].va == r.va) begin
                    restart_prediction_d[r.hart][k].valid  = 1;
                    restart_prediction_d[r.hart][k].taken  = r.predicted_taken;
                    restart_prediction_d[r.hart][k].rel    = r.taken_halfword;
                    restart_prediction_d[r.hart][k].split  = r.split_head;
                    restart_prediction_d[r.hart][k].target = r.predicted_target;
                end
        end
        // ----- flush -----
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < RPE; k++) begin
                if(rp_look[h] && rp_found[h] && restart_prediction_d[h][k].allocated &&
                   restart_prediction_d[h][k].va == ctrl_flush_i[h].new_pc)
                    restart_prediction_d[h][k].used = 1;
                if(rp_look[h] && !rp_found[h] && (!rp_free[h] || rp_passed(k, int'(restart_prediction_rr_q[h]), rp_victim[h])))
                    restart_prediction_d[h][k].used = 0;
                if(rp_look[h] && !rp_found[h] && k == rp_victim[h]) begin
                    restart_prediction_d[h][k]           = '0;
                    restart_prediction_d[h][k].allocated = 1;
                    restart_prediction_d[h][k].va        = ctrl_flush_i[h].new_pc;
                end
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < RPE; k++) restart_prediction_q[h][k] <= '0;
        else if(FAST_PREDICT)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < RPE; k++) restart_prediction_q[h][k] <= restart_prediction_d[h][k];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) restart_prediction_rr_q[h] <= 0;
        else if(FAST_PREDICT)
            for (int h = 0; h < NEO_HARTS; h++)
                if(rp_look[h] && !rp_found[h]) restart_prediction_rr_q[h] <= (rp_victim[h] == RPE - 1)? RPW'(0) : RPW'(rp_victim[h] + 1);
    end
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_smt_sched_checks.svh"
`endif
`endif

endmodule
