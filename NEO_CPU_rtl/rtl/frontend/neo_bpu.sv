// =====================================================================
// File        : neo_bpu.sv
// Author      : Neo Tsai
// Description : Two-lane BPU with directly indexed predictor tables that never stall a
//               lookup (the BOOM/XiangShan organization). Each lane owns a copy of the
//               BTB, TAGE and bimodal tables in 512x64/128 1R1W arrays; a third copy
//               serves training reads only; training writes all three. All tables are
//               indexed by the 32-byte line of the block and the hart's path history,
//               so the BTB and the direction tables are read in the same cycle:
//               A  lookup accepted: line + path history index every table of the
//               lane's copy
//               B  array outputs: BTB and TAGE tag compares, fixed-position counter
//               picks -> registered (the SRAM read cycle leaves only compare-depth
//               logic after clock-to-Q). A B record that cannot move on keeps its
//               outputs: nothing else reads its lane's copy.
//               M  per BTB way: window match, TAGE provider, SC sum and its
//               sign/threshold decision -> registered
//               C  final: direction, ITTAGE (a reachable indirect without a usable RAS
//               takes one more cycle), earliest taken, target, RAS A prediction is
//               offered three cycles after its lookup is accepted; every stage takes a
//               new lookup each cycle. The taken-path history (neo_bpu_history, 128
//               bits) advances with the start address of every accepted lookup entered
//               by a taken transfer (known from the previous block's fast prediction),
//               so a hart's next lookup does not wait for the previous block's final
//               prediction; a continuity correction or flush restores it from the
//               checkpoint. Eight tagged tables read histories of 4..256 bits (hl). A
//               TAGE/SC row holds four fixed way slots. The tag includes the branch halfword, so a BTB
//               way taken over by another branch does not inherit the old branch's
//               entries. SC counters share the TAGE rows and indices (the bias
//               counters sit in the bimodal row). Branch resolution never waits for
//               training (as in BOOM/XiangShan, where execution writes its outcome and
//               the predictor trains later): every update lane is accepted each cycle
//               while the 16-entry update queue has room for four, with the block
//               checkpoint's history, SC metadata and liveness captured per lane at
//               acceptance, and the outcome recorded in the checkpoint in the same
//               cycle. Training drains the queue one update per cycle: it reads its
//               rows from its own copy, registers them (forwarding the writes the read
//               could not see), computes and writes all copies a cycle later; ITTAGE
//               trains an indirect update when it leaves the queue. (Prediction-time
//               metadata saved per block, as BOOM/XiangShan do, would avoid the third
//               copy but trains tight loops from stale counters; the read-modify-write
//               keeps every update exact.)
// Interface   : lookup in, prediction out; branch update, retire and repair in; S3 RAS
//               action out.
// Note        : Every lookup reads one row per table in the same cycle;
//               training reads use the third table copy.
// =====================================================================
module neo_bpu #(
    // wait this many cycles before training, 0 = at once (wrong path branch can be killed first)
    parameter int MIN_TRAIN_AGE          = 0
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

    // ========== Lookup / Prediction ==========
    input  logic                                         lookup_valid_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_req_t       lookup_bits_i[0:1],
    output logic                                         lookup_ready_o[0:1],
    output logic                                         prediction_valid_o[0:1],
    output neo_contract_types_pkg::neo_prediction_t      prediction_bits_o[0:1],
    input  logic                                         prediction_ready_i[0:1],

    // ========== Update / Retire / Repair ==========
    input  logic                                         update_valid_i[0:3],
    input  neo_contract_types_pkg::neo_branch_update_t   update_bits_i[0:3],
    output logic                                         update_ready_o[0:3],
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         repair_valid_i,
    input  neo_contract_types_pkg::neo_frontend_repair_t repair_bits_i,
    output logic                                         repair_ready_o,

    // ========== S3 RAS Action ==========
    // S1 return stack support (neo_smt_sched S1_RAS): the hart's speculative return-stack position, and the C-stage
    // action of every accepted live block (its lookup tag, low bits, and the kind of its selected transfer, 0 if none)
    output logic [3:0]                                   s1_ras_ssp_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         action_valid_o[0:1],
    output logic [1:0]                                   action_hart_o[0:1],
    output logic [5:0]                                   action_tag_o[0:1],
    output logic [3:0]                                   action_kind_o[0:1],
    // a call action's return-stack position and return address (the S1 stack's s3-confirmed copy)
    output logic [3:0]                                   action_push_pos_o[0:1],
    output logic [63:0]                                  action_ra_o[0:1]
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_predictor_pkg::*;

    localparam int ROWS     = 512; //每個array
    localparam int NT       = 8;   // tagged tables
    localparam int NW       = 4;   // BTB way
    localparam int TC       = 2;   // copy 0, 1 : lookup lanes, copy 2 : training
    localparam int UQ       = 16;  // update queue
    localparam int ALT_ROWS = 128;
    localparam int ITN      = 4;   // ITTAGE tables
    localparam int ITR      = 128;
    localparam int ITW      = 81;
    localparam int UW       = $clog2(UQ);
    // ----- array number -----
    localparam int M_TGT0   = 0;   // 4 x 64  : BTB target of each way
    localparam int M_REST   = 4;   // 1 x 128 : rest of the 4 ways, bit 31 of way 0..2 is the PLRU
    localparam int M_TAGE0  = 5;   // 8 x 128 : 4 x 24, low 16 is the TAGE entry and [21:16] is the SC counter
    localparam int M_BIM    = 13;  // 1 x 64  : 16 bimodal counters, and SC bias of the 4 ways from bit 32
    localparam int NM       = 14;

    typedef struct packed {
        logic        valid;
        logic [19:0] tag;
        logic [3:0]  off;
        logic [3:0]  kind;
        logic        indirect;
        logic        tslot;     // direct jump inside the same line
        logic [63:0] target;
    } btb_t;

    // TAGE entry (16 bits) : [15] valid, [14:5] tag, [4:2] counter, [1:0] useful
    // ITTAGE entry (81 bits) : [80:79] useful, [78:77] confidence, [76:65] tag, [64] valid, [63:0] target

    // ========== Tables ==========
    logic                 guard_done;
    logic                 sweep_q;                  // reset : write all rows once
    logic [8:0]           sweep_row_q;
    logic [1:0]           rd_hart[0:TC];
    logic [63:0]          rd_va[0:TC];
    logic [GHW-1:0]       rd_hist[0:TC];
    logic                 rd_en[0:TC][0:NM-1];
    logic [8:0]           rd_addr[0:TC][0:NM-1];
    logic [127:0]         q[0:TC][0:NM-1];
    logic                 wr_en[0:NM-1];
    logic [8:0]           wr_addr[0:NM-1];
    logic [127:0]         wr_data[0:NM-1];
    // same row is read and written : read is off, take the write data
    logic                 fw_q[0:TC-1][0:NM-1];
    logic [127:0]         fw_data_q[0:TC-1][0:NM-1];
    logic [127:0]         bq[0:TC-1][0:NM-1];
    // ========== Pipeline ==========
    logic                 killed_in[0:1];
    logic                 a_take[0:1];
    logic [GHW-1:0]       look_ph[0:1];
    // ----- B -----
    logic                 b_v_q[0:1];
    neo_fetch_req_t       b_q[0:1];
    logic [GHW-1:0]       b_ph_q[0:1];
    logic [9:0]           b_pre_q[0:1][0:NT-1];     // tag without the branch offset
    logic                 b_live[0:1];
    logic                 b_free[0:1];
    logic                 b_hold[0:1];              // keep the table output
    btb_t                 b_e[0:1][0:NW-1];
    logic [NT-1:0]        b_hit[0:1][0:NW-1];
    logic [2:0]           b_ctr[0:1][0:NW-1][0:NT-1];
    logic [1:0]           b_use[0:1][0:NW-1][0:NT-1];
    logic [1:0]           b_bc[0:1][0:NW-1];
    logic [5:0]           b_sc[0:1][0:NW-1][0:4];
    // ----- M -----
    logic                 m_v_q[0:1];
    neo_fetch_req_t       m_q[0:1];
    logic [GHW-1:0]       m_ph_q[0:1];
    btb_t                 m_e_q[0:1][0:NW-1];
    logic [NT-1:0]        m_hit_q[0:1][0:NW-1];
    logic [2:0]           m_ctr_q[0:1][0:NW-1][0:NT-1];
    logic [1:0]           m_use_q[0:1][0:NW-1][0:NT-1];
    logic [1:0]           m_bc_q[0:1][0:NW-1];
    logic [5:0]           m_sc_q[0:1][0:NW-1][0:4];
    logic                 m_live[0:1];
    logic                 m_free[0:1];
    logic                 m_cand[0:1][0:NW-1];      // way is inside this block
    logic                 m_tage[0:1][0:NW-1];
    logic signed [6:0]    m_tw[0:1][0:NW-1];
    logic signed [9:0]    m_sum[0:1][0:NW-1];
    sc_meta_t             m_scm[0:1][0:NW-1];
    logic [NW-1:0]        m_it_way[0:1];            // first indirect branch
    logic [3:0]           m_it_off[0:1];
    logic [63:0]          m_it_target[0:1];
    // ----- C -----
    logic                 c_v_q[0:1];
    neo_fetch_req_t       c_q[0:1];
    logic [GHW-1:0]       c_ph_q[0:1];
    btb_t                 c_e_q[0:1][0:NW-1];
    logic                 c_cand_q[0:1][0:NW-1];
    sc_meta_t             c_scm_q[0:1][0:NW-1];
    logic [NW-1:0]        c_it_way_q[0:1];
    logic [3:0]           c_it_off_q[0:1];
    logic [63:0]          c_it_target_q[0:1];
    logic                 c_ith_q[0:1];             // ITTAGE has a target
    logic [63:0]          c_itt_q[0:1];
    logic                 c_tage_q[0:1][0:NW-1];    // these 4 are only for TB
    logic signed [9:0]    c_sum_q[0:1][0:NW-1];
    logic signed [6:0]    c_tw_q[0:1][0:NW-1];
    logic [5:0]           c_thr_q[0:1];
    logic                 c_live[0:1];
    logic                 c_free[0:1];
    logic                 fire2[0:1];
    logic                 cand_c[0:1][0:NW-1];
    logic                 dir_c[0:1][0:NW-1];
    logic [NW-1:0]        first_c[0:1];
    neo_prediction_t      pred_c[0:1];
    // ----- output, 2 entries for each lane -----
    logic [1:0]           out_n_q[0:1];
    neo_prediction_t      ob_q[0:1][0:1];
    logic                 out_v_q[0:1];
    neo_prediction_t      out_q[0:1];
    logic                 out_wait[0:1];
    logic                 out_cut[0:1];             // offer it in the same cycle
    logic                 out_pop[0:1];
    logic                 out_push[0:1];
    logic [NEO_HARTS-1:0] occupied;
    logic [NEO_HARTS-1:0] blocked;
    // ========== History ==========
    logic [GHW-1:0]       ghr_q[0:NEO_HARTS-1];
    logic [63:0]          ras_top[0:1];
    logic                 ras_nonempty[0:1];
    logic                 history_ready[0:1];
    logic                 history_stale[0:1];
    logic                 history_repair_ready;
    logic [15:0]          history_token[0:1];
    logic [3:0][3:0]      history_sc_off[0:1];
    logic [3:0][4:0]      history_sc_way[0:1];
    logic [15:0][4:0]     history_sc_meta[0:1];
    logic                 history_action[0:1];
    logic [3:0]           history_action_kind[0:1];
    logic [63:0]          history_action_pc[0:1];
    logic [NEO_HARTS-1:0] history_busy;
    logic [NEO_HARTS-1:0] history_record_block;
    logic [GHW-1:0]       probe_training_history[0:3];
    sc_meta_t             probe_training_meta[0:3];
    logic                 probe_update_live[0:3];
    logic                 probe_direct[0:3];
    logic                 probe_known[0:3];
    // ========== Update ==========
    logic                 fast_update[0:3];         // no training needed
    logic                 pending_row[0:3];
    logic                 may_alloc[0:3];
    logic                 upd_kill[0:3];
    logic                 upd_push[0:3];
    logic [1:0]           upd_rank[0:3];
    logic [2:0]           upd_count;
    logic                 update_fire;
    logic                 target_in_line[0:3];
    int                   upd_lane;
    logic [GHW-1:0]       training_history;
    sc_meta_t             training_meta;
    // ----- queue -----
    logic [UW:0]          uq_cnt_q;
    logic [UW-1:0]        uq_head_q;
    logic [UW-1:0]        uq_tail_q;
    logic [UW-1:0]        uq_at[0:3];
    logic [UQ-1:0]        uq_valid_q;
    neo_branch_update_t   uq_u_q[0:UQ-1];
    logic [GHW-1:0]       uq_hist_q[0:UQ-1];
    sc_meta_t             uq_meta_q[0:UQ-1];
    logic                 uq_live_q[0:UQ-1];
    logic [4:0]           uq_age_q[0:UQ-1];
    logic [8:0]           uq_row_q[0:UQ-1];         // BTB row
    logic                 uq_alloc_q[0:UQ-1];       // may take a new BTB way
    logic                 uq_local_q[0:UQ-1];       // target is in the same line
    logic                 t_claim;
    logic                 training_busy;
    // ========== Train ==========
    // ----- T2 : row comes -----
    logic                 t2_v_q;
    logic                 t2_live_q;
    logic                 t2_alloc_q;
    logic                 t2_local_q;
    neo_branch_update_t   t2_u_q;
    logic [GHW-1:0]       t2_hist_q;
    sc_meta_t             t2_meta_q;
    logic [8:0]           t2_addr_q[0:NM-1];
    logic [127:0]         trow_d[0:NM-1];
    logic                 lw_v_q[0:NM-1];           // last write
    logic [8:0]           lw_addr_q[0:NM-1];
    logic [127:0]         lw_data_q[0:NM-1];
    // ----- T3 : new row -----
    logic                 t3_v_q;
    logic                 t3_live_q;
    logic                 t3_alloc_q;
    logic                 t3_local_q;
    neo_branch_update_t   t3_u_q;
    logic [GHW-1:0]       t3_hist_q;
    sc_meta_t             t3_meta_q;
    logic [8:0]           t3_addr_q[0:NM-1];
    logic [127:0]         trow_q[0:NM-1];
    logic [127:0]         trow[0:NM-1];
    logic [1:0]           t3_h;
    logic [3:0]           t3_off;
    logic                 t3_go;
    logic                 t3_cond;                  // conditional branch
    logic                 t3_tage;                  // and it has a BTB way
    // ----- BTB -----
    btb_t                 te[0:NW-1];
    logic [2:0]           t3_tree;
    logic [NW-1:0]        same_line;
    logic [NW-1:0]        direct_ways;
    logic [NW-1:0]        last_direct;
    logic                 incoming_direct;
    logic                 stable_miss;
    logic                 alloc_btb;
    int                   train_hit;
    int                   train_way;
    int                   train_slot;
    btb_t                 t3_new_btb;
    logic [2:0]           t3_new_tree;
    // ----- TAGE -----
    logic [9:0]           t3_tag[0:NT-1];
    logic [15:0]          t3_ent[0:NT-1][0:NW-1];
    logic [15:0]          t3_ent_d[0:NT-1][0:NW-1];
    int                   t3_hit[0:NT-1];           // which entry, -1 = miss
    int                   t3_victim[0:NT-1];        // -1 = no room
    logic [15:0]          t3_own[0:NT-1];
    int                   prov;
    int                   alt;
    logic                 prov_pred;
    logic                 alt_pred;
    logic                 selected_tage;
    logic [2:0]           prov_ctr;
    logic [1:0]           prov_use;
    logic                 prov_weak;
    logic [1:0]           bim;
    logic                 base;
    logic [NT-1:0]        t3_alloc_t;
    logic                 t3_age;
    logic                 train_alt_valid;
    logic                 train_alt_base;
    logic [3:0]           use_alt_q[0:NEO_HARTS-1][0:ALT_ROWS-1];   // >= 8 : base is better than a new entry
    // ----- SC -----
    logic [5:0]           t3_sc[0:4];
    logic [5:0]           t3_sc_d[0:4];
    sc_meta_t             t3_sc_meta;
    logic                 t_thr_down;
    logic                 t_thr_up;
    logic [5:0]           threshold_q[0:NEO_HARTS-1];
    // ========== ITTAGE ==========
    logic                 it_rd_en[0:TC];
    logic [6:0]           it_rd_addr[0:TC][0:ITN-1];
    logic [ITW-1:0]       it_q[0:TC][0:ITN-1];
    logic                 it_wr_en[0:ITN-1];
    logic [6:0]           it_wr_addr[0:ITN-1];
    logic [ITW-1:0]       it_wr_data[0:ITN-1];
    logic                 it_fw_q[0:TC-1][0:ITN-1];
    logic [ITW-1:0]       it_fw_data_q[0:TC-1][0:ITN-1];
    logic [ITW-1:0]       itq[0:TC-1][0:ITN-1];
    // ----- lookup -----
    logic [11:0]          b_itag_q[0:1][0:ITN-1];
    logic [ITN-1:0]       b_ith[0:1];
    logic [ITN-1:0]       m_ith_q[0:1];
    logic [1:0]           m_itc_q[0:1][0:ITN-1];
    logic [63:0]          m_itt_q[0:1][0:ITN-1];
    logic                 m_ith[0:1];
    logic [63:0]          m_itt[0:1];
    // ----- train -----
    neo_branch_update_t   acc_u;
    logic                 it_train_valid;
    logic [63:0]          it_fallback_proxy;
    logic                 it_t2_v_q;
    logic [63:0]          it_t2_fb_q;
    logic [6:0]           it_t2_addr_q[0:ITN-1];
    logic                 it_lw_v_q[0:ITN-1];
    logic [6:0]           it_lw_addr_q[0:ITN-1];
    logic [ITW-1:0]       it_lw_data_q[0:ITN-1];
    logic [ITW-1:0]       it_trow_d[0:ITN-1];
    logic                 it_t3_v_q;
    logic [63:0]          it_t3_fb_q;
    logic [6:0]           it_t3_addr_q[0:ITN-1];
    logic [ITW-1:0]       it_trow_q[0:ITN-1];
    int                   it_prov;
    int                   it_alloc;
    logic [63:0]          it_alt_target;
    logic                 it_wrong;

    // ========== Index / Tag ==========
    // history length of each table
    function automatic int hl(input int t);
        case (t)
            0:       return 4;
            1:       return 7;
            2:       return 13;
            3:       return 24;
            4:       return 43;
            5:       return 78;
            6:       return 141;
            default: return 256;
        endcase
    endfunction

    function automatic logic [8:0] line_idx(input logic [1:0] h, input logic [63:0] va);
        return va[13:5] ^ va[22:14] ^ {h, h, h, h, h[0]};
    endfunction

    function automatic logic [19:0] btb_tag(input logic [1:0] h, input logic [63:0] va);
        return {h, va[31:14]};
    endfunction

    function automatic logic [8:0] tg_idx(input int t, input logic [1:0] h, input logic [63:0] va, input logic [GHW-1:0] g);
        logic [8:0] r;
        r = line_idx(h, va) ^ 9'(t * 9'h0a7);
        for (int i = 0; i < GHW; i++) if(i < hl(t)) r[i%9] ^= g[i];
        return r;
    endfunction

    // history is folded twice, 10 and 9 bits
    function automatic logic [9:0] tg_pre(input int t, input logic [63:0] va, input logic [GHW-1:0] g);
        logic [9:0] r;
        r = va[14:5] ^ va[24:15] ^ {va[30:25], 4'b0} ^ {va[10:5], 4'b0};
        for (int i = 0; i < GHW; i++)
            if(i < hl(t)) begin
                r[i%10]    ^= g[i];
                r[(i%9)+1] ^= g[i];
            end
        return r;
    endfunction

    function automatic logic [9:0] tg_tag(input logic [9:0] pre, input logic [3:0] off);
        return pre ^ {3'b0, off, 3'b0} ^ {6'b0, off};
    endfunction

    function automatic logic [6:0] alt_index(input logic [63:0] pc);
        return pc[7:1] ^ pc[14:8];
    endfunction

    // SC counter 1..4 is in the odd tables, 0 = none
    function automatic int sc_term(input int t);
        return (t[0])? t / 2 + 1 : 0;
    endfunction

    function automatic int it_len(input int t);
        case (t)
            0:       return 4;
            1:       return 16;
            2:       return 32;
            default: return 64;
        endcase
    endfunction

    function automatic logic [6:0] it_idx(input int t, input logic [1:0] h, input logic [63:0] va, input logic [63:0] g);
        logic [4:0] f;
        f = va[9:5] ^ va[14:10] ^ va[19:15];
        for (int i = 0; i < 64; i++) if(i < it_len(t)) f[i%5] ^= g[i];
        return {h, f};
    endfunction

    function automatic logic [11:0] it_tag(input int t, input logic [63:0] va, input logic [63:0] g);
        logic [11:0] f;
        f = va[16:5] ^ va[28:17] ^ va[40:29];
        for (int i = 0; i < 64; i++) if(i < it_len(t)) f[(i*5)%12] ^= g[i];
        return f;
    endfunction

    // ========== BTB Row ==========
    function automatic btb_t row_btb(input logic [63:0] target, input logic [31:0] rest);
        btb_t e;
        e.valid    = rest[0];
        e.tag      = rest[20:1];
        e.off      = rest[24:21];
        e.kind     = rest[28:25];
        e.indirect = rest[29];
        e.tslot    = rest[30];
        e.target   = target;
        return e;
    endfunction

    function automatic logic [31:0] btb_rest(input btb_t e);
        return {1'b0, e.tslot, e.indirect, e.kind, e.off, e.tag, e.valid};
    endfunction

    // bytes that must be in the block. Split branch at offset 15 only needs its first half
    function automatic int need_bytes(input btb_t e);
        return (e.kind[3] || e.off == 4'd15)? 2 : 4;
    endfunction

    function automatic logic simple_direct(input logic [3:0] kind, input logic indirect);
        return !indirect && kind[2:0] == 3'd1;
    endfunction

    function automatic int plru_victim(input logic [2:0] tree);
        return (tree[0])? (tree[2] ? 3 : 2) : (tree[1] ? 1 : 0);
    endfunction

    function automatic logic [2:0] plru_touch(input logic [2:0] tree, input int way);
        logic [2:0] next_tree;
        next_tree    = tree;
        next_tree[0] = !way[1];
        if(way[1]) next_tree[2] = !way[0];
        else       next_tree[1] = !way[0];
        return next_tree;
    endfunction

    // ========== Counters ==========
    function automatic logic signed [9:0] sc_sum(input logic [5:0] c[0:4]);
        logic signed [7:0] term[0:4];
        for (int k = 0; k < 5; k++) term[k] = (8'($signed(c[k])) <<< 1) + 8'sd1;
        return neo_rtl_pkg::sum5_10(10'(term[0]), 10'(term[1]), 10'(term[2]), 10'(term[3]), 10'(term[4]));
    endfunction

    function automatic logic [5:0] sat6(input logic [5:0] c, input logic up);
        if(up) return ($signed(c) < 31)? c + 6'd1 : c;
        return ($signed(c) > -32)? c - 6'd1 : c;
    endfunction

    function automatic logic [2:0] sat3(input logic [2:0] c, input logic up);
        if(up) return (c != 7)? c + 3'd1 : c;
        return (c != 0)? c - 3'd1 : c;
    endfunction

    function automatic logic [1:0] sat2(input logic [1:0] c, input logic up);
        if(up) return (c != 3)? c + 2'd1 : c;
        return (c != 0)? c - 2'd1 : c;
    endfunction

    // ========== Table Arrays ==========
    for (genvar c = 0; c <= TC; c++) begin : g_copy
        for (genvar m = 0; m < NM; m++) begin : g_array
            localparam int MW = (m == M_REST || (m >= M_TAGE0 && m < M_BIM))? 128 : 64;
            if(MW == 64) assign q[c][m][127:64] = '0;
            neo_sram_1r1w #(
                .WORDS  (ROWS),
                .DATA_W (MW)
            ) u_ram (
                .clk_i,
                .read_i        (rd_en[c][m] && !(wr_en[m] && rd_addr[c][m] == wr_addr[m])),
                .write_i       (wr_en[m]),
                .read_addr_i   (rd_addr[c][m]),
                .write_addr_i  (wr_addr[m]),
                .data_i        (wr_data[m][MW-1:0]),
                .byte_enable_i ({MW/8{1'b1}}),
                .data_o        (q[c][m][MW-1:0])
            );
        end
    end

    for (genvar c = 0; c <= TC; c++) begin : g_it_copy
        for (genvar t = 0; t < ITN; t++) begin : g_table
            neo_sram_1r1w #(
                .WORDS  (ITR),
                .DATA_W (ITW)
            ) u_ram (
                .clk_i,
                .read_i        (it_rd_en[c] && !(it_wr_en[t] && it_rd_addr[c][t] == it_wr_addr[t])),
                .write_i       (it_wr_en[t]),
                .read_addr_i   (it_rd_addr[c][t]),
                .write_addr_i  (it_wr_addr[t]),
                .data_i        (it_wr_data[t]),
                .byte_enable_i ({(ITW+7)/8{1'b1}}),
                .data_o        (it_q[c][t])
            );
        end
    end

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o (guard_done)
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

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            sweep_q     <= 1;
            sweep_row_q <= 0;
        end
        else if(sweep_q && guard_done) begin
            sweep_q     <= sweep_row_q != 9'(ROWS - 1);
            sweep_row_q <= sweep_row_q + 9'd1;
        end
    end

    assign init_done_o = guard_done && !sweep_q;

    // ========== History ==========
    neo_bpu_history u_history (
        .clk_i,
        .rst_ni,
        .lookup_valid_i           (a_take),
        .lookup_i                 (lookup_bits_i),
        .lookup_history_o         (look_ph),
        .request_i                (c_q),
        .take_i                   (fire2),
        .query_history_i          (c_ph_q),
        .sc_way_off_i             (history_sc_off),
        .sc_way_meta_i            (history_sc_way),
        .action_taken_i           (history_action),
        .action_kind_i            (history_action_kind),
        .action_pc_i              (history_action_pc),
        .ready_o                  (history_ready),
        .stale_o                  (history_stale),
        .token_o                  (history_token),
        .ghr_o                    (ghr_q),
        .ras_top_o                (ras_top),
        .ras_nonempty_o           (ras_nonempty),
        .update_valid_i           (1'b0),
        .update_i                 (neo_branch_update_t'('0)),
        .record_valid_i           (upd_push),
        .update_live_o            (),
        .training_history_o       (),
        .training_meta_o          (),
        .retire_valid_i,
        .retire_bits_i,
        .repair_valid_i           (repair_valid_i && init_done_o),
        .repair_ready_o           (history_repair_ready),
        .repair_i                 (repair_bits_i),
        .flush_valid_i            (ctrl_flush_valid_i),
        .flush_i                  (ctrl_flush_i),
        .busy_o                   (history_busy),
        .epoch_o                  (),
        .epoch_valid_o            (),
        .ras_ssp_o                (s1_ras_ssp_o),
        .push_pos_o               (action_push_pos_o),
        .record_block_o           (history_record_block),
        .training_probe_i         (update_bits_i),
        .training_probe_live_o    (probe_update_live),
        .training_probe_direct_o  (probe_direct),
        .training_probe_known_o   (probe_known),
        .training_probe_history_o (probe_training_history),
        .training_probe_meta_o    (probe_training_meta)
    );

    assign repair_ready_o = init_done_o && history_repair_ready;

    // ========== A : Read ==========
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            rd_hart[p]  = lookup_bits_i[p].hart;
            rd_va[p]    = lookup_bits_i[p].va;
            rd_hist[p]  = look_ph[p];
            it_rd_en[p] = a_take[p];
        end
        // training copy reads the queue head
        rd_hart[TC]  = uq_u_q[uq_head_q].id.hart;
        rd_va[TC]    = uq_u_q[uq_head_q].pc;
        rd_hist[TC]  = uq_hist_q[uq_head_q];
        it_rd_en[TC] = t_claim;
    end

    always_comb begin
        for (int c = 0; c <= TC; c++) begin
            for (int m = 0; m < NM; m++) begin
                rd_en[c][m]   = it_rd_en[c];
                rd_addr[c][m] = (m < M_TAGE0 || m == M_BIM)? line_idx(rd_hart[c], rd_va[c]) :
                    tg_idx(m - M_TAGE0, rd_hart[c], rd_va[c], rd_hist[c]);
            end
            for (int t = 0; t < ITN; t++) it_rd_addr[c][t] = it_idx(t, rd_hart[c], rd_va[c], rd_hist[c][63:0]);
        end
    end

    // quiesce does not stop this, or the scheduler can not drain its offer
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            killed_in[p]      = ctrl_flush_valid_i[lookup_bits_i[p].hart];
            lookup_ready_o[p] = init_done_o && (killed_in[p] || b_free[p]);
            // same hart : keep the order
            if(p == 1 && lookup_valid_i[0] && lookup_bits_i[0].hart == lookup_bits_i[1].hart && !lookup_ready_o[0]) lookup_ready_o[p] = 0;
            a_take[p] = lookup_valid_i[p] && lookup_ready_o[p] && !killed_in[p];
        end
    end

    // ----- forward the write -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < TC; p++)
                for (int m = 0; m < NM; m++) begin
                    fw_q[p][m]      <= 0;
                    fw_data_q[p][m] <= '0;
                end
        else
            for (int p = 0; p < TC; p++)
                for (int m = 0; m < NM; m++)
                    if(!b_hold[p]) begin
                        fw_q[p][m] <= rd_en[p][m] && wr_en[m] && rd_addr[p][m] == wr_addr[m];
                        if(rd_en[p][m] && wr_en[m] && rd_addr[p][m] == wr_addr[m]) fw_data_q[p][m] <= wr_data[m];
                    end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < TC; p++)
                for (int t = 0; t < ITN; t++) begin
                    it_fw_q[p][t]      <= 0;
                    it_fw_data_q[p][t] <= '0;
                end
        else
            for (int p = 0; p < TC; p++)
                for (int t = 0; t < ITN; t++)
                    if(!b_hold[p]) begin
                        it_fw_q[p][t] <= it_rd_en[p] && it_wr_en[t] && it_rd_addr[p][t] == it_wr_addr[t];
                        if(it_rd_en[p] && it_wr_en[t] && it_rd_addr[p][t] == it_wr_addr[t]) it_fw_data_q[p][t] <= it_wr_data[t];
                    end
    end

    always_comb begin
        for (int p = 0; p < TC; p++) begin
            for (int m = 0; m < NM; m++) bq[p][m] = (fw_q[p][m])? fw_data_q[p][m] : q[p][m];
            for (int t = 0; t < ITN; t++) itq[p][t] = (it_fw_q[p][t])? it_fw_data_q[p][t] : it_q[p][t];
        end
    end

    // ========== Pipeline Control ==========
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            b_live[p] = b_v_q[p] && !ctrl_flush_valid_i[b_q[p].hart];
            m_live[p] = m_v_q[p] && !ctrl_flush_valid_i[m_q[p].hart];
            c_live[p] = c_v_q[p] && !ctrl_flush_valid_i[c_q[p].hart];
        end
    end

    // one hart goes in order
    always_comb begin
        logic older;
        int   o;
        for (int p = 0; p < 2; p++) begin
            o     = 1 - p;
            older = 0;
            if(b_live[o] && b_q[o].hart == c_q[p].hart && seq_younger(c_q[p].tag, b_q[o].tag)) older = 1;
            if(m_live[o] && m_q[o].hart == c_q[p].hart && seq_younger(c_q[p].tag, m_q[o].tag)) older = 1;
            if(c_live[o] && c_q[o].hart == c_q[p].hart && seq_younger(c_q[p].tag, c_q[o].tag) && (p == 0 || !fire2[0])) older = 1;
            fire2[p] = c_live[p] && !older && history_ready[p] && out_n_q[p] != 2'd2;
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            c_free[p] = !c_v_q[p] || !c_live[p] || fire2[p];
            m_free[p] = !m_v_q[p] || !m_live[p] || c_free[p];
            b_hold[p] = b_live[p] && !m_free[p];
            b_free[p] = !b_hold[p];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                b_v_q[p] <= 0;
                m_v_q[p] <= 0;
                c_v_q[p] <= 0;
            end
        else
            for (int p = 0; p < 2; p++) begin
                if(a_take[p])                      b_v_q[p] <= 1;
                else if(m_free[p] || !b_live[p]) b_v_q[p] <= 0;
                if(b_live[p] && m_free[p])         m_v_q[p] <= 1;
                else if(c_free[p] || !m_live[p]) m_v_q[p] <= 0;
                if(m_live[p] && c_free[p])        c_v_q[p] <= 1;
                else if(fire2[p] || !c_live[p])   c_v_q[p] <= 0;
            end
    end

    // ========== B : Tag Compare ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                b_q[p]    <= '0;
                b_ph_q[p] <= 0;
                for (int t = 0; t < NT; t++) b_pre_q[p][t] <= 0;
                for (int t = 0; t < ITN; t++) b_itag_q[p][t] <= '0;
            end
        else
            for (int p = 0; p < 2; p++)
                if(a_take[p]) begin
                    b_q[p]    <= lookup_bits_i[p];
                    b_ph_q[p] <= look_ph[p];
                    for (int t = 0; t < NT; t++) b_pre_q[p][t] <= tg_pre(t, lookup_bits_i[p].va, look_ph[p]);
                    for (int t = 0; t < ITN; t++) b_itag_q[p][t] <= it_tag(t, lookup_bits_i[p].va, look_ph[p][63:0]);
                end
    end

    always_comb begin
        for (int p = 0; p < 2; p++)
            for (int w = 0; w < NW; w++) begin
                b_e[p][w]  = row_btb(bq[p][M_TGT0+w][63:0], bq[p][M_REST][32*w+:32]);
                b_bc[p][w] = bq[p][M_BIM][2*int'(b_e[p][w].off)+:2];
            end
    end

    // a branch can be in any of the 4 entries, but only one, so AND-OR is enough
    always_comb begin
        logic [15:0] ent;
        logic        hit;
        for (int p = 0; p < 2; p++)
            for (int w = 0; w < NW; w++)
                for (int t = 0; t < NT; t++) begin
                    b_hit[p][w][t] = 0;
                    b_ctr[p][w][t] = 0;
                    b_use[p][w][t] = 0;
                    for (int k = 0; k < NW; k++) begin
                        ent = bq[p][M_TAGE0+t][24*k+:16];
                        hit = ent[15] && ent[14:5] == tg_tag(b_pre_q[p][t], b_e[p][w].off);
                        b_hit[p][w][t] |= hit;
                        b_ctr[p][w][t] |= (hit)? ent[4:2] : 3'd0;
                        b_use[p][w][t] |= (hit)? ent[1:0] : 2'd0;
                    end
                end
    end

    always_comb begin
        for (int p = 0; p < 2; p++)
            for (int w = 0; w < NW; w++) begin
                b_sc[p][w][0] = bq[p][M_BIM][32+8*w+:6];
                for (int t = 0; t < NT; t++) if(sc_term(t) != 0) b_sc[p][w][sc_term(t)] = bq[p][M_TAGE0+t][24*w+16+:6];
            end
    end

    always_comb begin
        for (int p = 0; p < 2; p++)
            for (int t = 0; t < ITN; t++) b_ith[p][t] = itq[p][t][64] && itq[p][t][76:65] == b_itag_q[p][t];
    end

    // ========== M : Provider / SC ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                m_q[p]    <= '0;
                m_ph_q[p] <= 0;
                for (int w = 0; w < NW; w++) begin
                    m_e_q[p][w]   <= '0;
                    m_hit_q[p][w] <= '0;
                    m_bc_q[p][w]  <= 0;
                    for (int t = 0; t < NT; t++) begin
                        m_ctr_q[p][w][t] <= 0;
                        m_use_q[p][w][t] <= 0;
                    end
                    for (int k = 0; k < 5; k++) m_sc_q[p][w][k] <= 0;
                end
            end
        else
            for (int p = 0; p < 2; p++)
                if(b_live[p] && m_free[p]) begin
                    m_q[p]    <= b_q[p];
                    m_ph_q[p] <= b_ph_q[p];
                    for (int w = 0; w < NW; w++) begin
                        m_e_q[p][w]   <= b_e[p][w];
                        m_hit_q[p][w] <= b_hit[p][w];
                        m_bc_q[p][w]  <= b_bc[p][w];
                        for (int t = 0; t < NT; t++) begin
                            m_ctr_q[p][w][t] <= b_ctr[p][w][t];
                            m_use_q[p][w][t] <= b_use[p][w][t];
                        end
                        for (int k = 0; k < 5; k++) m_sc_q[p][w][k] <= b_sc[p][w][k];
                    end
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                m_ith_q[p] <= '0;
                for (int t = 0; t < ITN; t++) begin
                    m_itc_q[p][t] <= '0;
                    m_itt_q[p][t] <= '0;
                end
            end
        else
            for (int p = 0; p < 2; p++)
                if(b_live[p] && m_free[p]) begin
                    m_ith_q[p] <= b_ith[p];
                    for (int t = 0; t < ITN; t++) begin
                        m_itc_q[p][t] <= itq[p][t][78:77];
                        m_itt_q[p][t] <= itq[p][t][63:0];
                    end
                end
    end

    // way has a branch inside this block
    always_comb begin
        logic [3:0] start;
        logic [5:0] nhw;
        for (int p = 0; p < 2; p++) begin
            start = m_q[p].va[4:1];
            nhw   = {1'b0, m_q[p].bytes[5:1]} + {5'b0, m_q[p].bytes[0]};
            for (int w = 0; w < NW; w++)
                m_cand[p][w] = m_e_q[p][w].valid && m_e_q[p][w].tag == btb_tag(m_q[p].hart, m_q[p].va) && m_e_q[p][w].off >= start &&
                    ({2'b0, m_e_q[p][w].off} < {2'b0, start} + nhw) &&
                    (2 * (int'(m_e_q[p][w].off) - int'(start)) + need_bytes(m_e_q[p][w]) <= int'(m_q[p].bytes));
        end
    end

    // longest hit is the provider, none -> bimodal. New entry can be weak, use_alt says use the bimodal
    always_comb begin
        int   prv;
        logic use_base;
        for (int p = 0; p < 2; p++)
            for (int w = 0; w < NW; w++) begin
                prv = -1;
                for (int t = 0; t < NT; t++) if(m_hit_q[p][w][t]) prv = t;
                use_base = prv < 0 || (m_use_q[p][w][prv[2:0]] == 0 && (m_ctr_q[p][w][prv[2:0]] inside {3'd3, 3'd4}) &&
                    use_alt_q[m_q[p].hart][alt_index({m_q[p].va[63:5], m_e_q[p][w].off, 1'b0})][3]);
                m_tage[p][w] = (use_base)? m_bc_q[p][w][1] : m_ctr_q[p][w][prv[2:0]][2];
                m_tw[p][w]   = (use_base)? sc_base_weight(m_bc_q[p][w]) : sc_tage_weight(m_ctr_q[p][w][prv[2:0]]);
                m_sum[p][w]  = sc_sum(m_sc_q[p][w]);
                m_scm[p][w]  = sc_select_w(m_sum[p][w], m_tage[p][w], m_tw[p][w], threshold_q[m_q[p].hart]);
            end
    end

    // BTB target of the first indirect branch
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            m_it_off[p]    = '0;
            m_it_target[p] = '0;
            for (int w = 0; w < NW; w++) begin
                m_it_way[p][w] = m_cand[p][w] && m_e_q[p][w].indirect;
                for (int v = 0; v < NW; v++)
                    if(v != w && m_cand[p][v] && m_e_q[p][v].indirect && m_e_q[p][v].off < m_e_q[p][w].off) m_it_way[p][w] = 0;
                m_it_off[p]    |= m_e_q[p][w].off & {4{m_it_way[p][w]}};
                m_it_target[p] |= m_e_q[p][w].target & {64{m_it_way[p][w]}};
            end
        end
    end

    // ITTAGE : longest hit if it has confidence, else the next one
    always_comb begin
        logic [ITN-1:0] first;
        logic [ITN-1:0] second;
        logic [ITN-1:0] sel;
        logic           sure;
        for (int p = 0; p < 2; p++) begin
            sure = 0;
            for (int t = 0; t < ITN; t++) begin
                first[t]  = m_ith_q[p][t] && (m_ith_q[p] >> (t+1)) == 0;
                second[t] = m_ith_q[p][t] && $countones(m_ith_q[p] >> (t+1)) == 1;
                sure     |= first[t] && (|m_itc_q[p][t]);
            end
            sel      = (sure)? first : second;
            m_ith[p] = |sel;
            m_itt[p] = '0;
            for (int t = 0; t < ITN; t++) m_itt[p] |= m_itt_q[p][t] & {64{sel[t]}};
        end
    end

    // ========== C : Select ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                c_q[p]    <= '0;
                c_ph_q[p] <= 0;
                for (int w = 0; w < NW; w++) begin
                    c_e_q[p][w]    <= '0;
                    c_cand_q[p][w] <= 0;
                    c_scm_q[p][w]  <= '0;
                end
            end
        else
            for (int p = 0; p < 2; p++)
                if(m_live[p] && c_free[p]) begin
                    c_q[p]    <= m_q[p];
                    c_ph_q[p] <= m_ph_q[p];
                    for (int w = 0; w < NW; w++) begin
                        c_e_q[p][w]    <= m_e_q[p][w];
                        c_cand_q[p][w] <= m_cand[p][w];
                        c_scm_q[p][w]  <= m_scm[p][w];
                    end
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                c_it_way_q[p]    <= '0;
                c_it_off_q[p]    <= '0;
                c_it_target_q[p] <= '0;
                c_ith_q[p]       <= 0;
                c_itt_q[p]       <= '0;
            end
        else
            for (int p = 0; p < 2; p++)
                if(m_live[p] && c_free[p]) begin
                    c_it_way_q[p]    <= m_it_way[p];
                    c_it_off_q[p]    <= m_it_off[p];
                    c_it_target_q[p] <= m_it_target[p];
                    c_ith_q[p]       <= m_ith[p];
                    c_itt_q[p]       <= m_itt[p];
                end
    end

    // only for TB
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                c_thr_q[p] <= 0;
                for (int w = 0; w < NW; w++) begin
                    c_tage_q[p][w] <= 0;
                    c_sum_q[p][w]  <= 0;
                    c_tw_q[p][w]   <= 0;
                end
            end
        else
            for (int p = 0; p < 2; p++)
                if(m_live[p] && c_free[p]) begin
                    c_thr_q[p] <= threshold_q[m_q[p].hart];
                    for (int w = 0; w < NW; w++) begin
                        c_tage_q[p][w] <= m_tage[p][w];
                        c_sum_q[p][w]  <= m_sum[p][w];
                        c_tw_q[p][w]   <= m_tw[p][w];
                    end
                end
    end

    // ----- direction -----
    always_comb begin
        for (int p = 0; p < 2; p++)
            for (int w = 0; w < NW; w++) begin
                cand_c[p][w] = c_cand_q[p][w];
                dir_c[p][w]  = cand_c[p][w];
                if(cand_c[p][w] && c_e_q[p][w].kind[2:0] == 0)
                    dir_c[p][w] = (c_scm_q[p][w].used)? c_scm_q[p][w].sc : c_scm_q[p][w].tage;
            end
    end

    // first taken one
    always_comb begin
        logic [NW-1:0] ahead[0:NW-1];
        for (int p = 0; p < 2; p++) begin
            for (int v = 0; v < NW; v++) ahead[v] = '0;
            for (int v = 0; v < NW; v++)
                for (int w = v + 1; w < NW; w++) begin
                    ahead[v][w] = c_e_q[p][v].off < c_e_q[p][w].off;
                    ahead[w][v] = !ahead[v][w];
                end
            for (int w = 0; w < NW; w++) begin
                first_c[p][w] = cand_c[p][w] && dir_c[p][w];
                for (int v = 0; v < NW; v++) if(v != w && cand_c[p][v] && dir_c[p][v] && ahead[v][w]) first_c[p][w] = 0;
            end
        end
    end

    // ----- prediction -----
    // target : return stack > ITTAGE > BTB
    always_comb begin
        btb_t        sel;
        logic        taken;
        logic [63:0] target;
        for (int p = 0; p < 2; p++) begin
            sel   = '0;
            for (int w = 0; w < NW; w++) sel |= c_e_q[p][w] & {$bits(btb_t){first_c[p][w]}};
            taken = |first_c[p];
            if(!taken)                                                                     target = 64'b0;
            else if((sel.kind[2:0] == 3'd3 || sel.kind[2:0] == 3'd5) && ras_nonempty[p]) target = ras_top[p];
            else if(!sel.indirect)                                                         target = sel.target;
            else                                                                           target = (c_ith_q[p])? c_itt_q[p] : c_it_target_q[p];
            pred_c[p]                          = '0;
            pred_c[p].request                  = c_q[p];
            pred_c[p].request.predicted_taken  = taken;
            pred_c[p].request.taken_halfword   = (taken)? sel.off - c_q[p].va[4:1] : 4'b0;
            pred_c[p].request.predicted_target = target;
            pred_c[p].request.split_head       = taken && !sel.kind[3] && sel.off == 4'd15;
            pred_c[p].request.history_token    = history_token[p];
            pred_c[p].taken                    = taken;
            pred_c[p].history_token            = history_token[p];
            pred_c[p].next_pc                  = (taken)? target : c_q[p].va + 64'(c_q[p].bytes);
            for (int w = 0; w < NW; w++) if(cand_c[p][w]) pred_c[p].branch_mask[c_e_q[p][w].off] = 1;
        end
    end

    // ----- to history -----
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            history_action[p]      = |first_c[p];
            history_action_kind[p] = '0;
            history_action_pc[p]   = '0;
            for (int w = 0; w < NW; w++) begin
                history_action_kind[p] |= c_e_q[p][w].kind & {4{first_c[p][w]}};
                history_action_pc[p]   |= {c_q[p].va[63:5], c_e_q[p][w].off, 1'b0} & {64{first_c[p][w]}};
            end
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            history_sc_meta[p] = 0;
            history_sc_way[p]  = 0;
            for (int w = 0; w < NW; w++) begin
                history_sc_off[p][w] = c_e_q[p][w].off;
                if(cand_c[p][w] && c_e_q[p][w].kind[2:0] == 0) begin
                    history_sc_meta[p][c_e_q[p][w].off] = c_scm_q[p][w];
                    history_sc_way[p][w]                = c_scm_q[p][w];
                end
            end
        end
    end

    // S3 action for the S1 return stack
    for (genvar p = 0; p < 2; p++) begin : g_action
        assign action_valid_o[p] = fire2[p] && !history_stale[p];
        assign action_hart_o[p]  = c_q[p].hart;
        assign action_tag_o[p]   = c_q[p].tag[5:0];
        assign action_kind_o[p]  = (history_action[p])? history_action_kind[p] : 4'b0;
        assign action_ra_o[p]    = history_action_pc[p] + (history_action_kind[p][3] ? 64'd2 : 64'd4);
    end

    // ========== Output ==========
    // fire only looks at the buffer count, FTQ ready does not come back to the BPU
    for (genvar p = 0; p < 2; p++) begin : g_out_head
        assign out_v_q[p] = out_n_q[p] != 0;
        assign out_q[p]   = ob_q[p][0];
    end

    // lane 0 waits if lane 1 still has an older one of the same hart
    always_comb begin
        neo_fetch_req_t first;
        first       = (out_v_q[0])? out_q[0].request : pred_c[0].request;
        out_wait[0] = 0;
        out_wait[1] = 0;
        for (int e = 0; e < 2; e++)
            if(e < int'(out_n_q[1]) && ob_q[1][e].request.hart == first.hart && seq_younger(first.tag, ob_q[1][e].request.tag))
                out_wait[0] = 1;
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            out_cut[p]            = fire2[p] && out_n_q[p] == 0 && !out_wait[p];
            prediction_valid_o[p] = (out_v_q[p] && !out_wait[p]) || out_cut[p];
            if(!prediction_valid_o[p]) prediction_bits_o[p] = '0;
            else                       prediction_bits_o[p] = (out_v_q[p])? out_q[p] : pred_c[p];
            out_pop[p]            = prediction_valid_o[p] && out_v_q[p] && prediction_ready_i[p];
            out_push[p]           = fire2[p] && !(out_cut[p] && prediction_ready_i[p]);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) out_n_q[p] <= 0;
        else
            for (int p = 0; p < 2; p++) out_n_q[p] <= out_n_q[p] - 2'(out_pop[p]) + 2'(out_push[p]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        logic [1:0] n;
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                ob_q[p][0] <= '0;
                ob_q[p][1] <= '0;
            end
        else
            for (int p = 0; p < 2; p++) begin
                n = out_n_q[p] - 2'(out_pop[p]);
                if(out_pop[p])  ob_q[p][0]    <= ob_q[p][1];
                if(out_push[p]) ob_q[p][n[0]] <= pred_c[p];
            end
    end

    always_comb begin
        occupied = '0;
        blocked  = '0;
        for (int p = 0; p < 2; p++) begin
            if(b_v_q[p]) occupied[b_q[p].hart] = 1;
            if(m_v_q[p]) occupied[m_q[p].hart] = 1;
            if(c_v_q[p]) occupied[c_q[p].hart] = 1;
            for (int e = 0; e < 2; e++)
                if(e < int'(out_n_q[p])) begin
                    occupied[ob_q[p][e].request.hart] = 1;
                    if(ctrl_flush_valid_i[ob_q[p][e].request.hart]) blocked[ob_q[p][e].request.hart] = 1;
                end
        end
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~occupied & ~history_busy & {NEO_HARTS{!training_busy && !sweep_q}};

    // ========== Update : Accept ==========
    // RAS / known branch and predicted right -> no training. But not if someone may change this BTB row
    always_comb begin
        logic [8:0] row;
        for (int l = 0; l < 4; l++) begin
            row            = line_idx(update_bits_i[l].id.hart, update_bits_i[l].pc);
            may_alloc[l]   = update_bits_i[l].mispredict || !probe_update_live[l] ||
                ((update_bits_i[l].taken || update_bits_i[l].kind[2:0] != 0) && !probe_known[l]);
            pending_row[l] = (t2_v_q && t2_alloc_q && t2_addr_q[0] == row) || (t3_v_q && t3_alloc_q && t3_addr_q[0] == row);
            for (int e = 0; e < UQ; e++) if(uq_valid_q[e] && uq_alloc_q[e] && uq_row_q[e] == row) pending_row[l] = 1;
            fast_update[l] = !pending_row[l] && !history_record_block[update_bits_i[l].id.hart] &&
                (probe_direct[l] || (probe_known[l] && update_bits_i[l].kind[2:0] == 3'd3 && update_bits_i[l].indirect &&
                update_bits_i[l].taken && !update_bits_i[l].mispredict));
        end
    end

    // take all 4 if there is room for 4. Flushed one is taken and dropped
    always_comb begin
        logic room;
        room = int'(uq_cnt_q) <= UQ - 4;
        for (int l = 0; l < 4; l++) begin
            upd_kill[l] = update_valid_i[l] &&
                killed(update_bits_i[l].id, ctrl_flush_i[update_bits_i[l].id.hart], ctrl_flush_valid_i[update_bits_i[l].id.hart]);
            upd_push[l] = init_done_o && update_valid_i[l] && !upd_kill[l] && !fast_update[l] && room &&
                (!history_record_block[update_bits_i[l].id.hart] || !probe_update_live[l]);
            update_ready_o[l] = init_done_o && (upd_kill[l] || fast_update[l] || upd_push[l]);
        end
    end

    // ----- order in the queue -----
    // direct jumps of the same line go by age, others go by lane
    always_comb begin
        logic [3:0] push;
        logic [3:0] direct_push;
        logic [3:0] earlier[0:3];
        logic [3:0] ahead;
        logic       p_first;
        logic       other_line;
        logic       compete;
        other_line = 0;
        compete    = 0;
        for (int l = 0; l < 4; l++) begin
            push[l]           = upd_push[l];
            target_in_line[l] = update_bits_i[l].pc[63:5] == update_bits_i[l].target[63:5];
            direct_push[l]    = upd_push[l] && target_in_line[l] && simple_direct(update_bits_i[l].kind, update_bits_i[l].indirect);
            earlier[l]        = '0;
        end
        for (int l = 0; l < 4; l++)
            for (int p = l + 1; p < 4; p++) begin
                p_first       = seq_younger(update_bits_i[l].id.seq, update_bits_i[p].id.seq);
                earlier[l][p] = p_first;
                earlier[p][l] = !p_first;
                if(push[p] && push[l] &&
                   (update_bits_i[p].id.hart != update_bits_i[l].id.hart || update_bits_i[p].pc[63:5] != update_bits_i[l].pc[63:5]))
                    other_line = 1;
                if(direct_push[p] && direct_push[l] && update_bits_i[p].pc[4:1] != update_bits_i[l].pc[4:1]) compete = 1;
            end
        upd_lane = -1;
        for (int l = 0; l < 4; l++) begin
            ahead       = (other_line || !compete)? (4'hf >> (4-l)) : earlier[l];
            upd_rank[l] = 2'($countones(ahead & push));
            if(upd_push[l] && upd_rank[l] == 0) upd_lane = l;
        end
        upd_count   = 3'($countones(push));
        update_fire = |push;
    end

    // only for TB
    assign training_history = (upd_lane >= 0)? probe_training_history[upd_lane[1:0]] : '0;
    assign training_meta    = (upd_lane >= 0)? probe_training_meta[upd_lane[1:0]] : sc_meta_t'('0);

    // ========== Update : Queue ==========
    assign t_claim = init_done_o && uq_cnt_q != 0 &&
        (MIN_TRAIN_AGE == 0 || !uq_live_q[uq_head_q] || int'(uq_age_q[uq_head_q]) >= MIN_TRAIN_AGE);
    assign training_busy = uq_cnt_q != 0 || t2_v_q || t3_v_q;
    for (genvar l = 0; l < 4; l++) assign uq_at[l] = uq_tail_q + UW'(upd_rank[l]);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            uq_head_q <= 0;
            uq_tail_q <= 0;
            uq_cnt_q  <= 0;
        end
        else begin
            if(t_claim) uq_head_q <= uq_head_q + 1'b1;
            uq_tail_q <= uq_tail_q + UW'(upd_count);
            uq_cnt_q  <= uq_cnt_q + (UW+1)'(upd_count) - (UW+1)'(t_claim);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) uq_valid_q <= '0;
        else begin
            for (int l = 0; l < 4; l++) if(upd_push[l]) uq_valid_q[uq_at[l]] <= 1;
            if(t_claim) uq_valid_q[uq_head_q] <= 0;
        end
    end

    // flush can be only one cycle, so kill it right now
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < UQ; e++) uq_live_q[e] <= 0;
        else begin
            for (int e = 0; e < UQ; e++)
                if(killed(uq_u_q[e].id, ctrl_flush_i[uq_u_q[e].id.hart], ctrl_flush_valid_i[uq_u_q[e].id.hart])) uq_live_q[e] <= 0;
            for (int l = 0; l < 4; l++) if(upd_push[l]) uq_live_q[uq_at[l]] <= probe_update_live[l];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < UQ; e++) uq_age_q[e] <= 0;
        else begin
            for (int e = 0; e < UQ; e++) if(uq_age_q[e] != 5'd31) uq_age_q[e] <= uq_age_q[e] + 5'd1;
            for (int l = 0; l < 4; l++) if(upd_push[l]) uq_age_q[uq_at[l]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < UQ; e++) begin
                uq_u_q[e]     <= '0;
                uq_hist_q[e]  <= 0;
                uq_meta_q[e]  <= '0;
                uq_row_q[e]   <= '0;
                uq_alloc_q[e] <= 0;
                uq_local_q[e] <= 0;
            end
        else
            for (int l = 0; l < 4; l++)
                if(upd_push[l]) begin
                    uq_u_q[uq_at[l]]     <= update_bits_i[l];
                    uq_hist_q[uq_at[l]]  <= probe_training_history[l];
                    uq_meta_q[uq_at[l]]  <= probe_training_meta[l];
                    uq_row_q[uq_at[l]]   <= line_idx(update_bits_i[l].id.hart, update_bits_i[l].pc);
                    uq_alloc_q[uq_at[l]] <= may_alloc[l];
                    uq_local_q[uq_at[l]] <= target_in_line[l];
                end
    end

    // ========== Train : T2 ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) t2_v_q <= 0;
        else        t2_v_q <= t_claim;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            t2_u_q     <= '0;
            t2_live_q  <= 0;
            t2_alloc_q <= 0;
            t2_local_q <= 0;
            t2_hist_q  <= 0;
            t2_meta_q  <= '0;
            for (int m = 0; m < NM; m++) t2_addr_q[m] <= 0;
        end
        else if(t_claim) begin
            t2_u_q     <= uq_u_q[uq_head_q];
            t2_live_q  <= uq_live_q[uq_head_q] && !killed(uq_u_q[uq_head_q].id, ctrl_flush_i[uq_u_q[uq_head_q].id.hart],
                ctrl_flush_valid_i[uq_u_q[uq_head_q].id.hart]);
            t2_alloc_q <= uq_alloc_q[uq_head_q];
            t2_local_q <= uq_local_q[uq_head_q];
            t2_hist_q  <= uq_hist_q[uq_head_q];
            t2_meta_q  <= uq_meta_q[uq_head_q];
            for (int m = 0; m < NM; m++) t2_addr_q[m] <= rd_addr[TC][m];
        end
    end

    // read can not see the write of this cycle and the last one
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < NM; m++) begin
                lw_v_q[m]    <= 0;
                lw_addr_q[m] <= 0;
                lw_data_q[m] <= 0;
            end
        else
            for (int m = 0; m < NM; m++) begin
                lw_v_q[m]    <= wr_en[m];
                lw_addr_q[m] <= wr_addr[m];
                lw_data_q[m] <= wr_data[m];
            end
    end

    always_comb begin
        for (int m = 0; m < NM; m++) begin
            if(wr_en[m] && wr_addr[m] == t2_addr_q[m])            trow_d[m] = wr_data[m];
            else if(lw_v_q[m] && lw_addr_q[m] == t2_addr_q[m]) trow_d[m] = lw_data_q[m];
            else                                                    trow_d[m] = q[TC][m];
        end
    end

    // ========== Train : T3 ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) t3_v_q <= 0;
        else        t3_v_q <= t2_v_q;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            t3_u_q     <= '0;
            t3_live_q  <= 0;
            t3_alloc_q <= 0;
            t3_local_q <= 0;
            t3_hist_q  <= 0;
            t3_meta_q  <= '0;
            for (int m = 0; m < NM; m++) begin
                t3_addr_q[m] <= 0;
                trow_q[m]    <= 0;
            end
        end
        else if(t2_v_q) begin
            t3_u_q     <= t2_u_q;
            t3_live_q  <= t2_live_q && !killed(t2_u_q.id, ctrl_flush_i[t2_u_q.id.hart], ctrl_flush_valid_i[t2_u_q.id.hart]);
            t3_alloc_q <= t2_alloc_q;
            t3_local_q <= t2_local_q;
            t3_hist_q  <= t2_hist_q;
            t3_meta_q  <= t2_meta_q;
            for (int m = 0; m < NM; m++) begin
                t3_addr_q[m] <= t2_addr_q[m];
                trow_q[m]    <= trow_d[m];
            end
        end
    end

    assign trow    = trow_q;
    assign t3_h    = t3_u_q.id.hart;
    assign t3_off  = t3_u_q.pc[4:1];
    assign t3_go   = t3_v_q && t3_live_q && !killed(t3_u_q.id, ctrl_flush_i[t3_h], ctrl_flush_valid_i[t3_h]);
    assign t3_cond = t3_go && t3_u_q.kind[2:0] == 0;
    assign t3_tage = t3_cond && alloc_btb;

    // ----- BTB way -----
    always_comb begin
        for (int w = 0; w < NW; w++) begin
            te[w]          = row_btb(trow[M_TGT0+w][63:0], trow[M_REST][32*w+:32]);
            same_line[w]   = te[w].valid && te[w].tag == btb_tag(t3_h, t3_u_q.pc);
            direct_ways[w] = simple_direct(te[w].kind, te[w].indirect) && te[w].tslot;
        end
        t3_tree         = {trow[M_REST][95], trow[M_REST][63], trow[M_REST][31]};
        incoming_direct = simple_direct(t3_u_q.kind, t3_u_q.indirect);
    end

    // Row is full of this line : decode can fix a direct jump inside the line by itself,
    // so only keep the first ones of them, and replace the last one
    always_comb begin
        logic later;
        logic ahead;
        train_hit = -1;
        for (int w = 0; w < NW; w++) if(same_line[w] && te[w].off == t3_off) train_hit = w;
        ahead = 0;
        for (int w = 0; w < NW; w++) begin
            later = 0;
            for (int v = 0; v < NW; v++)
                if(direct_ways[v] && (te[v].off > te[w].off || (te[v].off == te[w].off && v > w))) later = 1;
            last_direct[w] = direct_ways[w] && !later;
            if(last_direct[w] && t3_off < te[w].off) ahead = 1;
        end
        stable_miss = train_hit < 0 && (&same_line) && $countones(direct_ways) >= 2 && (!incoming_direct || t3_local_q);
        // last direct > hit > free > PLRU
        train_way = plru_victim(t3_tree);
        for (int w = NW - 1; w >= 0; w--) if(!te[w].valid) train_way = w;
        if(train_hit >= 0) train_way = train_hit;
        for (int w = 0; w < NW; w++) if(stable_miss && last_direct[w]) train_way = w;
        if(stable_miss && incoming_direct) alloc_btb = ahead;
        else                                alloc_btb = train_hit >= 0 || t3_u_q.taken || t3_u_q.kind[2:0] != 0;
        train_slot = (alloc_btb && t3_u_q.kind[2:0] == 0)? train_way : -1;
    end

    always_comb begin
        t3_new_btb.valid    = 1;
        t3_new_btb.tag      = btb_tag(t3_h, t3_u_q.pc);
        t3_new_btb.off      = t3_off;
        t3_new_btb.kind     = t3_u_q.kind;
        t3_new_btb.indirect = t3_u_q.indirect;
        t3_new_btb.tslot    = incoming_direct && t3_local_q;
        t3_new_btb.target   = t3_u_q.target;
        t3_new_tree         = plru_touch(t3_tree, train_way);
    end

    // ----- TAGE read -----
    // victim : invalid first, then not useful
    always_comb begin
        for (int t = 0; t < NT; t++) begin
            t3_tag[t]    = tg_tag(tg_pre(t, t3_u_q.pc, t3_hist_q), t3_off);
            t3_hit[t]    = -1;
            t3_victim[t] = -1;
            for (int k = 0; k < NW; k++) t3_ent[t][k] = trow[M_TAGE0+t][24*k+:16];
            for (int k = NW - 1; k >= 0; k--) if(t3_ent[t][k][15] && t3_ent[t][k][14:5] == t3_tag[t]) t3_hit[t] = k;
            for (int k = NW - 1; k >= 0; k--) if(t3_ent[t][k][15] && t3_ent[t][k][1:0] == 0) t3_victim[t] = k;
            for (int k = NW - 1; k >= 0; k--) if(!t3_ent[t][k][15]) t3_victim[t] = k;
            t3_own[t] = (t3_hit[t] >= 0)? t3_ent[t][t3_hit[t]] : 16'd0;
        end
    end

    // two longest hits
    always_comb begin
        prov = -1;
        alt  = -1;
        for (int t = 0; t < NT; t++)
            if(t3_hit[t] >= 0) begin
                alt  = prov;
                prov = t;
            end
        bim           = trow[M_BIM][2*int'(t3_off)+:2];
        base          = bim[1];
        prov_ctr      = (prov >= 0)? t3_own[prov[2:0]][4:2] : 3'd0;
        prov_use      = (prov >= 0)? t3_own[prov[2:0]][1:0] : 2'd0;
        prov_pred     = (prov >= 0)? prov_ctr[2] : base;
        alt_pred      = (alt >= 0)? t3_own[alt[2:0]][4] : base;
        prov_weak     = prov >= 0 && prov_use == 0 && (prov_ctr inside {3'd3, 3'd4});
        selected_tage = (prov_weak && use_alt_q[t3_h][alt_index(t3_u_q.pc)][3])? base : prov_pred;
    end

    // Wrong -> new entry in up to 2 longer tables. The second one never goes to the longest table.
    // No room -> make them all less useful
    always_comb begin
        logic [1:0] done;
        logic       need;
        need       = prov_pred != t3_u_q.taken && selected_tage != t3_u_q.taken;
        done       = 0;
        t3_alloc_t = '0;
        for (int t = 0; t < NT; t++)
            if(need && t > prov && done < 2'd2 && !(done == 1 && t == NT - 1) && t3_victim[t] >= 0) begin
                t3_alloc_t[t] = 1;
                done          = done + 2'd1;
            end
        t3_age = need && done == 0;
    end

    // ----- TAGE write -----
    always_comb begin
        for (int t = 0; t < NT; t++)
            for (int k = 0; k < NW; k++) begin
                t3_ent_d[t][k] = t3_ent[t][k];
                if(t3_alloc_t[t] && k == t3_victim[t]) t3_ent_d[t][k] = {1'b1, t3_tag[t], t3_u_q.taken ? 3'd4 : 3'd3, 2'b0};
                else if(t == prov && k == t3_hit[t]) begin
                    t3_ent_d[t][k][4:2] = sat3(prov_ctr, t3_u_q.taken);
                    if(prov_pred != alt_pred) t3_ent_d[t][k][1:0] = sat2(prov_use, prov_pred == t3_u_q.taken);
                end
                else if(t == alt && k == t3_hit[t] && prov_use == 0) t3_ent_d[t][k][4:2] = sat3(t3_ent[t][k][4:2], t3_u_q.taken);
                else if(t3_age && t > prov && t3_ent[t][k][15] && t3_ent[t][k][1:0] != 0)
                    t3_ent_d[t][k][1:0] = t3_ent[t][k][1:0] - 2'd1;
            end
    end

    // ----- SC -----
    always_comb begin
        t3_sc[0] = trow[M_BIM][32+8*train_way+:6];
        for (int t = 0; t < NT; t++) if(sc_term(t) != 0) t3_sc[sc_term(t)] = trow[M_TAGE0+t][24*train_way+16+:6];
        // use what it was at prediction, if we have it
        t3_sc_meta = t3_meta_q.valid ? t3_meta_q : sc_select_w(sc_sum(t3_sc), prov_pred,
            prov >= 0 ? sc_tage_weight(prov_ctr) : sc_base_weight(bim), threshold_q[t3_h]);
        for (int k = 0; k < 5; k++)
            t3_sc_d[k] = (t3_sc_meta.sc != t3_u_q.taken || t3_sc_meta.low_conf)? sat6(t3_sc[k], t3_u_q.taken) : t3_sc[k];
        t_thr_down = t3_tage && t3_sc_meta.valid && t3_sc_meta.tage != t3_sc_meta.sc && t3_sc_meta.sc == t3_u_q.taken && !t3_sc_meta.used;
        t_thr_up   = t3_tage && t3_sc_meta.valid && t3_sc_meta.tage != t3_sc_meta.sc && t3_sc_meta.sc != t3_u_q.taken && t3_sc_meta.used;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) threshold_q[h] <= 24;
        else if(t_thr_down && threshold_q[t3_h] > 8)  threshold_q[t3_h] <= threshold_q[t3_h] - 6'd1;
        else if(t_thr_up && threshold_q[t3_h] < 63) threshold_q[t3_h] <= threshold_q[t3_h] + 6'd1;
    end

    // ----- use_alt -----
    // only count when the weak provider and the base are different
    assign train_alt_valid = t3_tage && prov_weak && prov_pred != base;
    assign train_alt_base  = base == t3_u_q.taken;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < ALT_ROWS; i++) use_alt_q[h][i] <= 4'd8;
        else if(train_alt_valid && train_alt_base && use_alt_q[t3_h][alt_index(t3_u_q.pc)] != 15)
            use_alt_q[t3_h][alt_index(t3_u_q.pc)] <= use_alt_q[t3_h][alt_index(t3_u_q.pc)] + 4'd1;
        else if(train_alt_valid && !train_alt_base && use_alt_q[t3_h][alt_index(t3_u_q.pc)] != 0)
            use_alt_q[t3_h][alt_index(t3_u_q.pc)] <= use_alt_q[t3_h][alt_index(t3_u_q.pc)] - 4'd1;
    end

    // ========== Table Write ==========
    always_comb begin
        for (int m = 0; m < NM; m++) begin
            wr_en[m]   = 0;
            wr_addr[m] = t3_addr_q[m];
            wr_data[m] = trow[m];
        end
        // ----- BTB -----
        if(t3_go && alloc_btb) begin
            wr_en[M_TGT0+train_way]              = 1;
            wr_data[M_TGT0+train_way]            = 128'(t3_new_btb.target);
            wr_en[M_REST]                        = 1;
            wr_data[M_REST][32*train_way+:32] = btb_rest(t3_new_btb);
            wr_data[M_REST][31]                  = t3_new_tree[0];
            wr_data[M_REST][63]                  = t3_new_tree[1];
            wr_data[M_REST][95]                  = t3_new_tree[2];
            wr_data[M_REST][127]                 = 0;
        end
        // ----- bimodal -----
        // provider is good enough, then do not change it
        if(t3_cond) begin
            wr_en[M_BIM] = 1;
            if(!(t3_tage && prov >= 0 && (prov_use != 0 || alt >= 0)))
                wr_data[M_BIM][2*int'(t3_off)+:2] = sat2(bim, t3_u_q.taken);
        end
        if(t3_tage) wr_data[M_BIM][32+8*train_way+:8] = {{2{t3_sc_d[0][5]}}, t3_sc_d[0]};
        // ----- TAGE / SC -----
        if(t3_tage)
            for (int t = 0; t < NT; t++) begin
                wr_en[M_TAGE0+t] = 1;
                for (int k = 0; k < NW; k++) wr_data[M_TAGE0+t][24*k+:16] = t3_ent_d[t][k];
                wr_data[M_TAGE0+t][24*train_way+16+:8] = (sc_term(t) != 0)? {{2{t3_sc_d[sc_term(t)][5]}}, t3_sc_d[sc_term(t)]} : 8'b0;
            end
        // ----- reset -----
        if(sweep_q)
            for (int m = 0; m < NM; m++) begin
                wr_en[m]   = 1;
                wr_addr[m] = sweep_row_q;
                wr_data[m] = (m == M_BIM)? 128'h5555_5555 : 128'b0;
            end
    end

    // ========== ITTAGE Train ==========
    // only taken indirect branch. BTB target is not known here : predicted right means it was the same
    always_comb begin
        acc_u             = uq_u_q[uq_head_q];
        it_train_valid    = init_done_o && uq_cnt_q != 0 && uq_live_q[uq_head_q] && acc_u.indirect && acc_u.taken &&
            !killed(acc_u.id, ctrl_flush_i[acc_u.id.hart], ctrl_flush_valid_i[acc_u.id.hart]);
        it_fallback_proxy = (acc_u.mispredict)? ~acc_u.target : acc_u.target;
    end

    // ----- T2 -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) it_t2_v_q <= 0;
        else        it_t2_v_q <= t_claim && it_train_valid;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            it_t2_fb_q <= '0;
            for (int t = 0; t < ITN; t++) it_t2_addr_q[t] <= '0;
        end
        else if(t_claim) begin
            it_t2_fb_q <= it_fallback_proxy;
            for (int t = 0; t < ITN; t++) it_t2_addr_q[t] <= it_rd_addr[TC][t];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int t = 0; t < ITN; t++) begin
                it_lw_v_q[t]    <= 0;
                it_lw_addr_q[t] <= '0;
                it_lw_data_q[t] <= '0;
            end
        else
            for (int t = 0; t < ITN; t++) begin
                it_lw_v_q[t]    <= it_wr_en[t];
                it_lw_addr_q[t] <= it_wr_addr[t];
                it_lw_data_q[t] <= it_wr_data[t];
            end
    end

    always_comb begin
        for (int t = 0; t < ITN; t++) begin
            if(it_wr_en[t] && it_wr_addr[t] == it_t2_addr_q[t])            it_trow_d[t] = it_wr_data[t];
            else if(it_lw_v_q[t] && it_lw_addr_q[t] == it_t2_addr_q[t]) it_trow_d[t] = it_lw_data_q[t];
            else                                                             it_trow_d[t] = it_q[TC][t];
        end
    end

    // ----- T3 -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) it_t3_v_q <= 0;
        else        it_t3_v_q <= it_t2_v_q && !killed(t2_u_q.id, ctrl_flush_i[t2_u_q.id.hart], ctrl_flush_valid_i[t2_u_q.id.hart]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            it_t3_fb_q <= '0;
            for (int t = 0; t < ITN; t++) begin
                it_t3_addr_q[t] <= '0;
                it_trow_q[t]    <= '0;
            end
        end
        else begin
            it_t3_fb_q <= it_t2_fb_q;
            for (int t = 0; t < ITN; t++) begin
                it_t3_addr_q[t] <= it_t2_addr_q[t];
                it_trow_q[t]    <= it_trow_d[t];
            end
        end
    end

    always_comb begin
        logic [ITN-1:0] hit;
        logic [63:0]    pred;
        int             second;
        it_prov  = -1;
        second   = -1;
        it_alloc = -1;
        for (int t = 0; t < ITN; t++) begin
            hit[t] = it_trow_q[t][64] && it_trow_q[t][76:65] == it_tag(t, t3_u_q.pc, t3_hist_q[63:0]);
            if(hit[t]) it_prov = t;
        end
        for (int t = 0; t < ITN; t++) if(hit[t] && t < it_prov) second = t;
        for (int t = ITN - 1; t >= 0; t--) if(t > it_prov && (!it_trow_q[t][64] || it_trow_q[t][80:79] == 0)) it_alloc = t;
        it_alt_target = (second >= 0)? it_trow_q[second][63:0] : it_t3_fb_q;
        pred          = (it_prov >= 0 && it_trow_q[it_prov][78:77] != 0)? it_trow_q[it_prov][63:0] : it_alt_target;
        it_wrong      = pred != t3_u_q.target;
    end

    always_comb begin
        logic same;
        for (int t = 0; t < ITN; t++) begin
            same          = it_trow_q[t][63:0] == t3_u_q.target;
            it_wr_en[t]   = 0;
            it_wr_addr[t] = it_t3_addr_q[t];
            it_wr_data[t] = it_trow_q[t];
            if(sweep_q) begin
                it_wr_en[t]   = 1;
                it_wr_addr[t] = sweep_row_q[6:0];
                it_wr_data[t] = '0;
            end
            else if(it_t3_v_q && t == it_prov) begin
                it_wr_en[t]          = 1;
                it_wr_data[t][78:77] = sat2(it_trow_q[t][78:77], same);
                if(it_trow_q[t][63:0] != it_alt_target) it_wr_data[t][80:79] = sat2(it_trow_q[t][80:79], same);
                if(it_trow_q[t][78:77] == 0 && !same) begin // no confidence and wrong, change it
                    it_wr_data[t][63:0]  = t3_u_q.target;
                    it_wr_data[t][80:79] = 0;
                end
            end
            else if(it_t3_v_q && it_wrong && t == it_alloc) begin
                it_wr_en[t]   = 1;
                it_wr_data[t] = {2'b00, 2'b00, it_tag(t, t3_u_q.pc, t3_hist_q[63:0]), 1'b1, t3_u_q.target};
            end
            else if(it_t3_v_q && it_wrong && it_alloc < 0 && t > it_prov && it_trow_q[t][80:79] != 0) begin
                it_wr_en[t]          = 1;
                it_wr_data[t][80:79] = it_trow_q[t][80:79] - 2'd1;
            end
        end
    end

`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_bpu_checks.svh"

    always @(posedge clk_i)
        if(rst_ni && init_done_o) begin
            for (int p = 0; p < 2; p++)
                if(c_live[p])
                    assert ($onehot0(first_c[p]) && $onehot0(c_it_way_q[p])) else $fatal(1, "BPU selected multiple candidates");
            for (int p = 0; p < 2; p++)
                for (int w = 0; w < NW; w++)
                    for (int v = w + 1; v < NW; v++)
                        if(m_live[p])
                            assert (!(m_e_q[p][w].valid && m_e_q[p][v].valid && m_e_q[p][w].tag == m_e_q[p][v].tag &&
                                m_e_q[p][w].off == m_e_q[p][v].off))
                            else $fatal(1, "BPU duplicate BTB tag/offset");
        end
`endif

    always @(posedge clk_i)
        if(rst_ni)
            for (int p = 0; p < 2; p++)
                assert (!(b_hold[p] && rd_en[p][0])) else $fatal(1, "BPU table read while a held lookup needs the outputs");
`endif

endmodule
