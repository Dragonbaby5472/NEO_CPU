// =====================================================================
// File        : neo_decode8.sv
// Author      : Neo Tsai
// Description : Eight-wide decoder: two four-instruction groups per cycle from up to
//               two harts. Three stages:
//               F  capture    A fetch fragment is written into its hart's four-cell
//               input ring. READY depends only on that buffer's registered occupancy,
//               so the instruction-cache output reaches a register before any decode
//               logic looks at it. fragment_capacity exports the same registered
//               occupancy for the shared normal/direct ifetch reservation; it never
//               includes a same-cycle P pop. P  predecode  Up to two fragments
//               globally: two harts or two ordered fragments of one hart. A parallel
//               prefix network finds the instruction starts, the BTB prediction is
//               checked against the real instruction under it, and the complete
//               instructions are compacted by rank and rotated into the hart's
//               instruction queue. The second parser precomputes three carry cases in
//               parallel; the first result selects only the final append variant. Each
//               payload remains in its native hart bank. No serial parser or extra
//               stage. Wrong predictions are repaired here, so the queue only holds
//               the predicted stream and nothing in it is canceled by a backend flush
//               or an identity-qualified local block cut. A 32-bit instruction
//               crossing a fragment waits in a per-hart carry. D  decode     The heads
//               of up to two harts' queues are read (banked: a small row mux and a
//               bank rotation), split into groups, expanded, decoded and registered on
//               the output lanes. PACK=1: one hart's eight lanes are the first eight
//               queue entries across predicted-taken branches (at most two per cycle,
//               the target FIFO's two read ports), group 0 the first four and group 1
//               the rest; a group may hold a taken branch in the middle. Every lane's
//               PC is its segment base (queue-head PC or the first/second target) plus
//               the bytes since the segment start. PACK=0 (default): groups end at
//               predicted-taken branches.
//               D readiness and checkpoint tokens are stored per IQ entry before D.
//               Two input-F metadata queries, local F metadata registers and two
//               accepted s3 broadcasts replace a full FTQ verdict bus. A local cut
//               gates final P/D writes independently of verdict liveness; held output
//               offers remain immutable.
//               Every choice (which hart predecodes, which hart decodes, how many
//               instructions a group takes) is made from registered state. The late
//               inputs - a flush, the consumer's READY - only gate the final register
//               updates.
//               PCs are not stored per instruction: a hart's queue head carries one PC
//               and the stream is contiguous except at predicted-taken branches, whose
//               targets wait in a small per-hart target FIFO.
// Interface   : fetch fragments in, decoded groups out; repair, patch-fail, block-done
//               and CBM writes out to the FTQ / scheduler.
// Note        : Three stages (F capture, D decode, S send).
// =====================================================================
module neo_decode8 #(
    parameter int QD              = 32,  // instruction-queue entries per hart (power of two, at least 32: one fragment writes up to 17)
    parameter int TQ              = 8  // predicted-target FIFO entries per hart (power of two)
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

    // ========== Fragment In ==========
    input  logic                                              fragment_valid_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_rsp_t            fragment_bits_i[0:1],
    output logic                                              fragment_ready_o[0:1],

    // ========== Decoded Out ==========
    output logic                                              decoded_valid_o[0:1],
    output neo_contract_types_pkg::neo_decode_group_t         decoded_bits_o[0:1],
    input  logic                                              decoded_ready_i[0:1],

    // ========== Repair ==========
    output logic                                              repair_valid_o,
    output neo_contract_types_pkg::neo_frontend_repair_t      repair_bits_o,
    input  logic                                              repair_ready_i,

    // ========== FTQ Verdict / Block Cut ==========
    output logic [2:0]                                        fragment_capacity_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_fetch_cut_t            block_cut_i,
    output neo_contract_types_pkg::neo_fetch_block_t          verdict_query_o[0:1],
    input  neo_contract_types_pkg::neo_fetch_verdict_t        verdict_i[0:1],
    input  logic                                              verdict_update_valid_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_verdict_update_t verdict_update_bits_i[0:1],

    // ========== Patch Fail / Block Done ==========
    output logic                                              patch_fail_valid_o,
    output neo_contract_types_pkg::neo_fetch_block_t          patch_fail_bits_o,
    input  logic                                              patch_fail_ready_i,
    output logic                                              block_done_valid_o[0:7],
    output neo_contract_types_pkg::neo_fetch_block_t          block_done_bits_o[0:7],
    output logic                                              empty_block_valid_o[0:1],
    output neo_contract_types_pkg::neo_fetch_empty_t          empty_block_bits_o[0:1],

    // ========== CBM Write ==========
    // conditional-branch halfwords of each committed fragment, by line position (the BPU's direction-history masks)
    output logic                                              cbm_write_valid_o[0:1],
    output logic [1:0]                                        cbm_write_hart_o[0:1],
    output logic [63:0]                                       cbm_write_va_o[0:1],
    output logic [15:0]                                       cbm_write_cover_o[0:1],
    output logic [15:0]                                       cbm_write_mask_o[0:1]
);
    import neo_contract_types_pkg::*;
    import neo_decode_pkg::*;
    import neo_rtl_pkg::*;

    localparam int QW = $clog2(QD);
    localparam int TW = $clog2(TQ);

    // one instruction in the queue
    typedef struct packed {
        logic [31:0] raw;
        logic        rvc;
        logic        ready_;        // s3 checked this block, D can use it
        logic [15:0] hist;          // FTQ history token
        logic        ptk;           // predicted taken, target is in the target FIFO
        logic        ser;           // serializing, ends the group
        logic [20:0] block_ticket;
        logic [15:0] transaction_;
        logic        eof_;          // last one of its block
        logic        flt;           // fetch fault, see fault_q
    } entry_t;

    // state before a fragment
    typedef struct packed {
        logic        carry_valid;   // low half of a 32-bit instruction is waiting
        logic        carry_pred;    // and it is a predicted branch
        logic        carry_ready;
        logic        started;
        logic        expect_tail;
        logic        halt;
        logic        skip;
        logic [15:0] carry_hw;
        logic [15:0] carry_hist;
        logic [15:0] carry_transaction;
        logic [15:0] epoch;
        logic [20:0] carry_block;
        logic [63:0] carry_target;
        logic [63:0] tail;
        logic [63:0] skip_pc;
    } p_context_t;

    typedef struct packed {
        entry_t [16:0] entries;
        logic [4:0]    count_;
        logic [4:0]    index_;
        logic [15:0]   generation;
        logic          stale;
        logic          contiguous;
        logic          push_target;
        logic          need_repair;
        logic          fault_;
        logic          carry_valid;
        logic          carry_pred;
        logic          prefix_consumed;
        logic          empty_;      // block has no instruction of its own
        logic [15:0]   carry_hw;
        logic [63:0]   tail_next;
        logic [63:0]   target;
        logic [63:0]   cut_pc;
        logic [63:0]   new_pc;
        neo_fault_t    fault;
        logic [15:0]   cbm_cover;   // halfwords of the line we have seen
        logic [15:0]   cbm_mask;    // conditional branch starts here
    } p_result_t;

    // ========== F : Fragment Ring ==========
    // 4 cells for each hart
    neo_fetch_rsp_t       f_q[0:NEO_HARTS-1][0:3];
    neo_fetch_verdict_t   fm_q[0:NEO_HARTS-1][0:3];
    logic [3:0]           flive_q[0:NEO_HARTS-1];
    logic [3:0]           flive_d[0:NEO_HARTS-1];
    logic [1:0]           fh_q[0:NEO_HARTS-1];
    logic [1:0]           fh_d[0:NEO_HARTS-1];
    logic [1:0]           ft_q[0:NEO_HARTS-1];
    logic [1:0]           ft_d[0:NEO_HARTS-1];
    logic [2:0]           fspan_q[0:NEO_HARTS-1];
    logic [2:0]           fspan_d[0:NEO_HARTS-1];
    // two oldest live cells
    logic [2:0]           ibn_q[0:NEO_HARTS-1];
    logic [1:0]           fpos[0:NEO_HARTS-1][0:1];
    logic [2:0]           foff[0:NEO_HARTS-1][0:1];
    neo_fetch_rsp_t       ib0_q[0:NEO_HARTS-1];
    neo_fetch_rsp_t       ib1_q[0:NEO_HARTS-1];
    neo_fetch_verdict_t   im0[0:NEO_HARTS-1];
    neo_fetch_verdict_t   im1[0:NEO_HARTS-1];
    logic [1:0]           fpop[0:NEO_HARTS-1];
    logic                 fw_v[0:1];
    logic [1:0]           fw_h[0:1];
    logic [1:0]           fw_a[0:1];
    neo_fetch_rsp_t       fw_bits[0:1];
    neo_fetch_verdict_t   fw_meta[0:1];
    // ========== P : Predecode ==========
    p_context_t           pctx[0:NEO_HARTS-1];
    p_result_t            pfirst[0:NEO_HARTS-1];
    p_result_t            psecond[0:NEO_HARTS-1][0:2];          // 0 no carry, 1 carry, 2 predicted carry
    logic [1:0]           second_case[0:NEO_HARTS-1];
    entry_t               pnative[0:NEO_HARTS-1][0:3][0:QD-1];  // 0 first, 1..3 second
    logic [QD-1:0]        pnative_mask[0:NEO_HARTS-1][0:3];
    logic [NEO_HARTS-1:0] eligible;
    logic                 pd_v[0:1];
    logic [1:0]           pd_hart[0:1];
    logic                 pd_second[0:1];                       // lane 1 is the second fragment of the same hart
    p_result_t            p_res[0:1];
    neo_fetch_rsp_t       p_frag[0:1];
    neo_fetch_verdict_t   p_meta[0:1];
    logic                 p_cut_killed[0:1];
    logic                 p_patch_hold[0:1];                    // block gets a patch now, parse it next cycle
    logic                 pd_commit[0:1];
    logic                 pd_pop[0:1];
    logic                 pd_push[0:1];
    logic                 p_repair[0:1];
    logic [TW-1:0]        pd_tindex[0:1];
    logic [1:0]           prr_q;
    // ========== Instruction Queue ==========
    entry_t               q_q[0:NEO_HARTS-1][0:QD-1];
    logic [QW-1:0]        qh_q[0:NEO_HARTS-1];
    logic [QW:0]          qn_q[0:NEO_HARTS-1];
    logic [QW:0]          qn_cut[0:NEO_HARTS-1];                // after the block cut
    logic [QW:0]          qn_d[0:NEO_HARTS-1];
    logic [63:0]          tq_q[0:NEO_HARTS-1][0:TQ-1];          // predicted targets
    logic [TW-1:0]        th_q[0:NEO_HARTS-1];
    logic [TW:0]          tn_q[0:NEO_HARTS-1];
    logic [TW:0]          tn_cut[0:NEO_HARTS-1];
    logic [TW:0]          tn_d[0:NEO_HARTS-1];
    // ========== Stream State ==========
    logic [15:0]          epoch_q[0:NEO_HARTS-1];
    logic [63:0]          tail_q[0:NEO_HARTS-1];                // PC of the next fragment
    logic [63:0]          pch_q[0:NEO_HARTS-1];                 // PC of the queue head
    logic [31:0]          seq_q[0:NEO_HARTS-1];
    logic                 started_q[0:NEO_HARTS-1];
    logic                 expect_tail_q[0:NEO_HARTS-1];
    logic                 halt_q[0:NEO_HARTS-1];
    neo_fault_t           fault_q[0:NEO_HARTS-1];
    logic [20:0]          pblock_q[0:NEO_HARTS-1];              // last block P took
    // ----- carry -----
    logic                 cv_q[0:NEO_HARTS-1];
    logic                 cv_p[0:NEO_HARTS-1];                  // after cut and P
    logic                 cpred_q[0:NEO_HARTS-1];
    logic                 cready_q[0:NEO_HARTS-1];
    logic [15:0]          chw_q[0:NEO_HARTS-1];
    logic [15:0]          chist_q[0:NEO_HARTS-1];
    logic [63:0]          ctarget_q[0:NEO_HARTS-1];
    logic [15:0]          ctransaction_q[0:NEO_HARTS-1];
    logic [20:0]          cblock_q[0:NEO_HARTS-1];
    logic [20:0]          cblock_d[0:NEO_HARTS-1];
    // ----- replay -----
    // first halfword of this block was used by the carry before it, do not run it twice
    logic                 prefix_q[0:NEO_HARTS-1][0:31];
    logic [15:0]          prefix_gen_q[0:NEO_HARTS-1][0:31];
    logic                 skip_q[0:NEO_HARTS-1];
    logic                 skip_cut[0:NEO_HARTS-1];              // after the block cut
    logic [63:0]          skip_pc_q[0:NEO_HARTS-1];
    // ----- block cut -----
    logic                 d_cut_killed[0:NEO_HARTS-1];
    logic                 cut_commit[0:NEO_HARTS-1];            // cuts blocks P already took
    logic                 cut_carry[0:NEO_HARTS-1];
    logic                 cut_skip[0:NEO_HARTS-1];
    // ========== D : Decode ==========
    entry_t               win[0:NEO_HARTS-1][0:7];              // first 8 in the queue
    logic [63:0]          lpc[0:NEO_HARTS-1][0:8];              // PC of each lane, 8 = after lane 7
    logic [1:0]           npk[0:NEO_HARTS-1][0:8];              // taken branches before this lane
    logic [NEO_HARTS-1:0] have;
    int                   g0n[0:NEO_HARTS-1];                   // size of group 0 / 1
    int                   g1n[0:NEO_HARTS-1];
    logic                 contok[0:NEO_HARTS-1];                // group 1 can follow group 0
    logic                 l1only;
    logic                 p0v;
    logic                 p1v;
    logic                 p1cont;                               // both lanes from one hart
    logic [1:0]           ha;
    logic [1:0]           h1;
    logic [1:0]           drr_q;
    logic                 load[0:1];
    logic [1:0]           load_h[0:1];
    int                   load_first[0:1];
    int                   load_n[0:1];
    int                   deq[0:NEO_HARTS-1];
    neo_decode_group_t    dec_group[0:1];
    neo_decode_group_t    out_q[0:1];
    logic                 ov_q[0:1];
    logic                 stall_q[0:1];
    // ========== Repair / Patch Fail ==========
    neo_frontend_repair_t repair_q;
    logic                 repair_qv;
    logic                 patch_fail_qv;
    logic                 patch_fail_dv;
    neo_fetch_block_t     patch_fail_q;
    neo_fetch_block_t     patch_fail_d;
    logic [NEO_HARTS-1:0] occupied;

    // ========== Helpers ==========
    function automatic logic [20:0] ticket(input neo_fetch_rsp_t f);
        return {f.request.ftq_gen, f.request.ftq_idx};
    endfunction

    // s3 checked it already
    function automatic logic checked(input neo_fetch_verdict_t m, input neo_fetch_rsp_t f);
        return m.valid && m.generation == f.request.ftq_gen && m.same;
    endfunction

    // s3 result for this block comes now
    function automatic logic upd_hit(input int v, input int h, input logic [20:0] t);
        return verdict_update_valid_i[v] && verdict_update_bits_i[v].block.hart == 2'(h) &&
            {verdict_update_bits_i[v].block.generation, verdict_update_bits_i[v].block.index} == t;
    endfunction

    function automatic logic upd_plain(input int v);
        return !verdict_update_bits_i[v].patch;
    endfunction

    function automatic entry_t upd_entry(input entry_t e, input int h);
        upd_entry = e;
        for (int v = 0; v < 2; v++)
            if(upd_hit(v, h, e.block_ticket) && upd_plain(v)) begin
                upd_entry.ready_ = 1;
                upd_entry.hist   = verdict_update_bits_i[v].history_token;
            end
    endfunction

    // s3 changes the prediction, but the bytes are still good
    function automatic neo_fetch_rsp_t apply_patch(input neo_fetch_rsp_t f, input logic taken, input logic [3:0] hw,
                                                   input logic [63:0] target, input logic [15:0] token);
        apply_patch                          = f;
        apply_patch.request.predicted_taken  = taken;
        apply_patch.request.taken_halfword   = hw;
        apply_patch.request.predicted_target = target;
        apply_patch.request.split_head       = 0;
        apply_patch.request.history_token    = token;
    endfunction

    function automatic logic serial(input logic [31:0] x, input logic rvc);
        if(rvc) return x[15:0] == 16'h9002; // C.EBREAK
        return x[6:0] inside {7'h73, 7'h0f, 7'h2f} || (x[6:0] == 7'h57 && x[14:12] == 3'd7) ||
            (x[6:0] inside {7'h07, 7'h27} && x[14:12] inside {3'd0, 3'd5, 3'd6, 3'd7});
    endfunction

    function automatic logic is_branch(input logic [6:0] op);
        return op inside {7'h63, 7'h67, 7'h6f};
    endfunction

    function automatic logic [1:0] rr_pick(input logic [3:0] mask, input logic [1:0] start, output logic found);
        found   = 0;
        rr_pick = start;
        for (int o = 3; o >= 0; o--)
            if(mask[$unsigned(2'((int'(start)+o)%4))]) begin
                found   = 1;
                rr_pick = 2'((int'(start) + o) % 4);
            end
    endfunction

    // up to 4. Stops after an "end" one, and before a not ready one
    function automatic int group_len(input int avail, input logic [3:0] last, input logic [3:0] wait_);
        int n;
        n = (avail > 4)? 4 : avail;
        for (int k = 3; k >= 0; k--) if(last[k] && k + 1 < n) n = k + 1;
        for (int k = 3; k >= 0; k--) if(wait_[k] && k < n) n = k;
        return n;
    endfunction

    // ========== Predecode Function ==========
    // one fragment -> up to 17 instructions (0 is the carried one)
    function automatic p_result_t predecode_fragment(input neo_fetch_rsp_t f, input neo_fetch_verdict_t meta_, input p_context_t ctx_);
        p_result_t   r;
        logic [63:0] va;
        int          nb;            // bytes
        int          prefix;        // good bytes
        int          nhw;
        logic        fault_frag;
        logic [15:0] hw[0:16];
        logic [15:0] lng;
        logic [15:0] st;            // instruction starts here
        logic [1:0]  pf[0:15];
        logic [1:0]  a;
        logic [1:0]  b;
        logic        carry_done;
        logic        carry_wait;
        logic        skip_first;
        logic [16:0] posv;
        entry_t      pos[0:16];
        logic [4:0]  rank[0:17];
        entry_t      slot[0:16];
        entry_t      fault_entry;
        int          t;             // predicted halfword
        int          lim;           // keep positions < lim
        int          ptk_pos;
        int          nins;
        int          n;
        logic [32:0] x;
        logic        drop_fault;
        logic        fe;
        logic        need_rep;
        logic        pred_carry;
        logic        carry_out;
        r           = '0;
        a           = '0;
        b           = '0;
        x           = '0;
        fault_entry = '0;

        // ----- bytes -----
        va     = f.request.va;
        nb     = int'(f.request.bytes);
        prefix = nb;
        for (int i = 31; i >= 0; i--) if(i < nb && !f.byte_valid[i]) prefix = i;
        nhw          = prefix / 2;
        fault_frag   = f.fault.valid || f.status != NEO_STATUS_OK || prefix < nb;
        r.stale      = !f.request.ftq_valid || !meta_.valid || meta_.generation != f.request.ftq_gen ||
            f.status == NEO_STATUS_CANCELED || (f.request.tail && !ctx_.expect_tail) || ctx_.halt;
        r.contiguous = !ctx_.started || va == ctx_.tail;

        // ----- instruction starts -----
        // st[i+1] = !(st[i] && long[i]), 4 level prefix for both start cases
        for (int i = 0; i < 16; i++) begin
            hw[i]  = f.data[16*i+:16];
            lng[i] = hw[i][1:0] == 2'b11;
            pf[i]  = {!lng[i], 1'b1};
        end
        hw[16] = '0;
        for (int lv = 1; lv <= 4; lv++)
            for (int i = 15; i >= 0; i--)
                if(i >= (1 << (lv - 1))) begin
                    a     = pf[i];
                    b     = pf[i-(1<<(lv-1))];
                    pf[i] = {a[b[1]], a[b[0]]};
                end
        skip_first = ctx_.skip && va == ctx_.skip_pc;
        st[0]      = !ctx_.carry_valid && !skip_first;
        for (int i = 1; i < 16; i++) st[i] = (st[0])? pf[i-1][1] : pf[i-1][0];

        // ----- position 0 : carry + first halfword -----
        carry_done          = ctx_.carry_valid && nhw >= 1;
        carry_wait          = ctx_.carry_valid && !carry_done;
        r.prefix_consumed   = (carry_done && ctx_.carry_block != ticket(f)) || skip_first;
        r.generation        = f.request.ftq_gen;
        r.index_            = f.request.ftq_idx;
        posv[0]             = carry_done;
        pos[0]              = '0;
        pos[0].raw          = {hw[0], ctx_.carry_hw};
        pos[0].hist         = ctx_.carry_hist;
        pos[0].ready_       = ctx_.carry_ready;
        pos[0].block_ticket = ctx_.carry_block;
        pos[0].eof_         = 1;
        pos[0].transaction_ = ctx_.carry_transaction;
        // ----- position i+1 : starts at halfword i -----
        for (int i = 0; i < 16; i++) begin
            posv[i+1]             = st[i] && (lng[i] ? i + 1 < nhw : i < nhw);
            pos[i+1]              = '0;
            pos[i+1].raw          = (lng[i])? {hw[i+1], hw[i]} : {16'b0, hw[i]};
            pos[i+1].rvc          = !lng[i];
            pos[i+1].hist         = meta_.history_token;
            pos[i+1].ready_       = checked(meta_, f);
            pos[i+1].block_ticket = ticket(f);
            pos[i+1].transaction_ = f.request.recovery_transaction;
        end
        for (int p = 0; p < 17; p++) pos[p].ser = serial(pos[p].raw, pos[p].rvc);

        // ----- branch mask of the line -----
        // start is enough, a split branch still belongs to this line
        for (int i = 0; i < 16; i++)
            if(i < nhw && int'(va[4:1]) + i < 16) begin
                r.cbm_cover[int'(va[4:1])+i] = 1;
                if(st[i] && (lng[i] ? hw[i][6:0] == 7'h63 : hw[i][1:0] == 2'b01 && hw[i][15:14] == 2'b11))
                    r.cbm_mask[int'(va[4:1])+i] = 1;
            end

        // ----- check the prediction with the real instruction -----
        t           = int'(f.request.taken_halfword);
        lim         = 17;
        ptk_pos     = -1;
        drop_fault  = 0;
        need_rep    = 0;
        pred_carry  = 0;
        r.target    = f.request.predicted_target;
        r.tail_next = va + 64'(nb);
        carry_out   = !fault_frag && nhw >= 1 && st[$unsigned(4'(nhw-1))] && lng[$unsigned(4'(nhw-1))];
        if(ctx_.carry_valid && ctx_.carry_pred) begin
            // second half of a predicted 32-bit branch, nothing after it is used
            if(carry_done) begin
                lim        = 1;
                drop_fault = 1;
                carry_out  = 0;
                if(is_branch(pos[0].raw[6:0])) begin
                    ptk_pos     = 0;
                    r.target    = ctx_.carry_target;
                    r.tail_next = ctx_.carry_target;
                end
                else begin // not a branch, wrong hit
                    need_rep = 1;
                    r.cut_pc = va - 64'd2;
                    r.new_pc = va + 64'd2;
                end
            end
        end
        else if(f.request.predicted_taken && ctx_.carry_valid && t == 0) begin
            // on the high half of the carried one
            if(carry_done) begin
                need_rep = 1;
                r.cut_pc = va - 64'd2;
                r.new_pc = va + 64'd2;
                lim      = 1;
            end
        end
        else if(f.request.predicted_taken && st[t[3:0]]) begin
            if(lng[t[3:0]] && t + 1 == nhw && !fault_frag) begin
                // last halfword : rest comes with the tail fragment, else the prediction is old
                if(f.request.split_head) begin
                    pred_carry = 1;
                    lim        = t + 1;
                end
                else begin
                    need_rep = 1;
                    r.cut_pc = va + 64'(2 * t);
                    r.new_pc = va + 64'(nb);
                end
            end
            else if(lng[t[3:0]] ? t + 1 < nhw : t < nhw) begin
                x   = (lng[t[3:0]])? {1'b0, hw[$unsigned(5'(t+1))], hw[t[4:0]]} : expand_c(hw[t[4:0]]);
                lim = t + 2;
                if(!x[32] && is_branch(x[6:0])) begin
                    ptk_pos     = t + 1;
                    drop_fault  = 1;
                    carry_out   = 0;
                    r.tail_next = f.request.predicted_target;
                end
                else begin // not a branch : keep it, refetch after it
                    need_rep = 1;
                    r.cut_pc = va + 64'(2 * t);
                    r.new_pc = va + 64'(2 * t + (lng[t[3:0]] ? 4 : 2));
                end
            end
        end
        else if(f.request.predicted_taken && t < nhw) begin
            // on the high half of the one at t-1
            need_rep = 1;
            r.cut_pc = va + 64'(2 * t - 2);
            r.new_pc = va + 64'(2 * t + 2);
            lim      = t + 1;
        end
        if(need_rep && lim != 17) begin
            drop_fault = 1;
            carry_out  = 0;
        end
        if(need_rep) r.tail_next = r.new_pc;

        // ----- pack -----
        rank[0] = 0;
        for (int p = 0; p < 17; p++) rank[p+1] = rank[p] + 5'(posv[p]);
        nins = int'(rank[lim[4:0]]);
        fe   = fault_frag && !drop_fault;
        n    = nins + int'(fe);
        fault_entry.flt          = 1;
        fault_entry.eof_         = 1;
        fault_entry.ready_       = (carry_wait)? ctx_.carry_ready : checked(meta_, f);
        fault_entry.block_ticket = (carry_wait)? ctx_.carry_block : ticket(f);
        fault_entry.transaction_ = (carry_wait)? ctx_.carry_transaction : f.request.recovery_transaction;
        fault_entry.hist         = (carry_wait)? ctx_.carry_hist : meta_.history_token;
        for (int i = 0; i < 17; i++) begin
            slot[i] = '0;
            for (int p = i; p < 17; p++)
                if(posv[p] && int'(rank[p]) == i) begin
                    slot[i]     = pos[p];
                    slot[i].ptk = p == ptk_pos;
                end
            if(fe && i == nins) slot[i] = fault_entry;
        end

        // ----- end of block -----
        // a crossing instruction belongs to the block of its first byte
        if(!carry_out && !pred_carry && !f.request.tail)
            for (int i = 0; i < 17; i++) if(i == n - 1 && slot[i].block_ticket == ticket(f)) slot[i].eof_ = 1;
        r.empty_ = !carry_out && !pred_carry;
        for (int i = 0; i < 17; i++) if(i < n && slot[i].block_ticket == ticket(f)) r.empty_ = 0;

        // ----- result -----
        for (int i = 0; i < 17; i++) r.entries[i] = slot[i];
        r.count_      = 5'(n);
        r.push_target = ptk_pos >= 0;
        r.need_repair = need_rep;
        r.fault_      = fe;
        r.fault       = f.fault;
        if(fe && !f.fault.valid) begin
            r.fault       = '0;
            r.fault.valid = 1;
            r.fault.cause = 1;
            r.fault.tval  = va + 64'(prefix);
        end
        r.carry_valid = carry_out || pred_carry;
        r.carry_pred  = pred_carry;
        r.carry_hw    = (pred_carry)? hw[t[4:0]] : hw[$unsigned(5'(nhw > 0 ? nhw - 1 : 0))];
        return r;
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
        .blocked_i     (occupied),
        .ack_o         (ctrl_flush_ack_o)
    );

    // ========== F : Capture ==========
    // ready only looks at registers. Same hart on both lanes needs 2 cells
    for (genvar h = 0; h < NEO_HARTS; h++) assign fragment_capacity_o[h] = 3'd4 - fspan_q[h];

    always_comb begin
        fragment_ready_o[0] = init_done_o && fragment_capacity_o[fragment_bits_i[0].request.hart] != 0;
        if(fragment_valid_i[0] && fragment_bits_i[0].request.hart == fragment_bits_i[1].request.hart)
            fragment_ready_o[1] = fragment_ready_o[0] && fragment_capacity_o[fragment_bits_i[1].request.hart] >= 2;
        else
            fragment_ready_o[1] = init_done_o && fragment_capacity_o[fragment_bits_i[1].request.hart] != 0;
    end

    // ask the FTQ at the same time as the SRAM data
    for (genvar p = 0; p < 2; p++)
        assign verdict_query_o[p] = {fragment_bits_i[p].request.hart, fragment_bits_i[p].request.ftq_idx, fragment_bits_i[p].request.ftq_gen};

    always_comb begin
        logic second;
        for (int p = 0; p < 2; p++) begin
            fw_h[p] = fragment_bits_i[p].request.hart;
            second  = p == 1 && fragment_valid_i[0] && fragment_bits_i[0].request.hart == fw_h[p];
            fw_a[p] = ft_q[fw_h[p]] + 2'(second);
            fw_v[p] = fragment_valid_i[p] && fragment_ready_o[p] && !ctrl_flush_valid_i[fw_h[p]] &&
                !(block_cut_i.valid && fetch_cut_contains(fragment_bits_i[p].request, block_cut_i));
        end
    end

    // s3 result of this cycle is newer than the FTQ read
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            fw_bits[p] = fragment_bits_i[p];
            fw_meta[p] = verdict_i[p];
            if(verdict_i[p].valid && verdict_i[p].generation == fragment_bits_i[p].request.ftq_gen && verdict_i[p].patch)
                fw_bits[p] = apply_patch(fragment_bits_i[p], verdict_i[p].patch_taken, verdict_i[p].patch_halfword,
                    verdict_i[p].patch_target, verdict_i[p].history_token);
            for (int v = 0; v < 2; v++)
                if(upd_hit(v, int'(fw_h[p]), ticket(fragment_bits_i[p]))) begin
                    fw_meta[p].valid         = 1;
                    fw_meta[p].same          = 1;
                    fw_meta[p].generation    = fragment_bits_i[p].request.ftq_gen;
                    fw_meta[p].history_token = verdict_update_bits_i[v].history_token;
                    if(!upd_plain(v))
                        fw_bits[p] = apply_patch(fragment_bits_i[p], verdict_update_bits_i[v].patch_taken,
                            verdict_update_bits_i[v].patch_halfword, verdict_update_bits_i[v].patch_target,
                            verdict_update_bits_i[v].history_token);
                end
        end
    end

    always_ff @(posedge clk_i) begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 4; k++)
                for (int v = 0; v < 2; v++)
                    if(flive_q[h][k] && upd_hit(v, h, ticket(f_q[h][k])) && !upd_plain(v))
                        f_q[h][k] <= apply_patch(f_q[h][k], verdict_update_bits_i[v].patch_taken,
                            verdict_update_bits_i[v].patch_halfword, verdict_update_bits_i[v].patch_target,
                            verdict_update_bits_i[v].history_token);
        for (int p = 0; p < 2; p++) if(fw_v[p]) f_q[fw_h[p]][fw_a[p]] <= fw_bits[p];
    end

    always_ff @(posedge clk_i) begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 4; k++)
                for (int v = 0; v < 2; v++)
                    if(flive_q[h][k] && upd_hit(v, h, ticket(f_q[h][k]))) begin
                        fm_q[h][k].valid         <= 1;
                        fm_q[h][k].same          <= 1;
                        fm_q[h][k].generation    <= f_q[h][k].request.ftq_gen;
                        fm_q[h][k].history_token <= verdict_update_bits_i[v].history_token;
                    end
        for (int p = 0; p < 2; p++) if(fw_v[p]) fm_q[fw_h[p]][fw_a[p]] <= fw_meta[p];
    end

    // ========== F : Ring ==========
    // a cut only clears live bits, so there can be holes
    always_comb begin
        int n;
        for (int h = 0; h < NEO_HARTS; h++) begin
            n = 0;
            for (int i = 0; i < 2; i++) begin
                fpos[h][i] = fh_q[h];
                foff[h][i] = 0;
            end
            for (int k = 0; k < 4; k++)
                if(k < int'(fspan_q[h]) && flive_q[h][2'(fh_q[h]+k)]) begin
                    if(n < 2) begin
                        fpos[h][n] = 2'(fh_q[h] + k);
                        foff[h][n] = 3'(k);
                    end
                    n++;
                end
            ibn_q[h] = 3'(n);
            ib0_q[h] = f_q[h][fpos[h][0]];
            ib1_q[h] = f_q[h][fpos[h][1]];
            im0[h]   = fm_q[h][fpos[h][0]];
            im1[h]   = fm_q[h][fpos[h][1]];
        end
    end

    always_comb begin
        int advance;    // cells left behind, with holes
        int extend;     // cells written
        int span;
        int last;
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(fpop[h] == 2)       advance = int'(foff[h][1]) + 1;
            else if(fpop[h] == 1)  advance = int'(foff[h][0]) + 1;
            else if(ibn_q[h] != 0) advance = int'(foff[h][0]);
            else                   advance = int'(fspan_q[h]);
            extend = 0;
            for (int p = 0; p < 2; p++)
                if(fw_v[p] && fw_h[p] == 2'(h) && int'(2'(fw_a[p] - ft_q[h])) + 1 > extend) extend = int'(2'(fw_a[p] - ft_q[h])) + 1;
            flive_d[h] = flive_q[h];
            for (int k = 0; k < 4; k++) if(k < advance) flive_d[h][2'(fh_q[h]+k)] = 0;
            for (int k = 0; k < 2; k++) if(k < extend) flive_d[h][2'(ft_q[h]+k)] = 0;
            for (int p = 0; p < 2; p++) if(fw_v[p] && fw_h[p] == 2'(h)) flive_d[h][fw_a[p]] = 1;
            for (int k = 0; k < 4; k++)
                if(block_cut_i.valid && flive_q[h][k] && fetch_cut_contains(f_q[h][k].request, block_cut_i)) flive_d[h][k] = 0;
            fh_d[h] = fh_q[h] + 2'(advance);
            span    = int'(fspan_q[h]) - advance + extend;
            last    = -1;
            for (int k = 0; k < 4; k++) if(k < span && flive_d[h][2'(fh_d[h]+k)]) last = k;
            fspan_d[h] = 3'(last + 1);
            ft_d[h]    = fh_d[h] + 2'(last + 1);
            if(ctrl_flush_valid_i[h]) begin
                flive_d[h] = 0;
                fspan_d[h] = 0;
                fh_d[h]    = ft_q[h];
                ft_d[h]    = ft_q[h];
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                flive_q[h] <= 0;
                fspan_q[h] <= 0;
                fh_q[h]    <= 0;
                ft_q[h]    <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                flive_q[h] <= flive_d[h];
                fspan_q[h] <= fspan_d[h];
                fh_q[h]    <= fh_d[h];
                ft_q[h]    <= ft_d[h];
            end
    end

    // ========== P : Parse ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            pctx[h].carry_valid       = cv_q[h];
            pctx[h].carry_pred        = cpred_q[h];
            pctx[h].carry_ready       = cready_q[h];
            pctx[h].carry_hw          = chw_q[h];
            pctx[h].carry_hist        = chist_q[h];
            pctx[h].carry_block       = cblock_q[h];
            pctx[h].carry_transaction = ctransaction_q[h];
            pctx[h].carry_target      = ctarget_q[h];
            pctx[h].epoch             = epoch_q[h];
            pctx[h].started           = started_q[h];
            pctx[h].tail              = tail_q[h];
            pctx[h].expect_tail       = expect_tail_q[h];
            pctx[h].halt              = halt_q[h];
            pctx[h].skip              = skip_q[h];
            pctx[h].skip_pc           = skip_pc_q[h];
        end
    end

    // second fragment : do all 3 carry cases, the first result only picks one
    always_comb begin
        p_context_t c;
        int         last_half;
        for (int h = 0; h < NEO_HARTS; h++) begin
            pfirst[h] = '0;
            if(ibn_q[h] != 0) pfirst[h] = predecode_fragment(ib0_q[h], im0[h], pctx[h]);
            last_half = int'(ib0_q[h].request.bytes) / 2 - 1;
            if(last_half < 0) last_half = 0;
            for (int v = 0; v < 3; v++) begin
                c                   = pctx[h];
                c.started           = 1;
                c.tail              = ib1_q[h].request.va;
                c.halt              = 0;
                c.skip              = 0;
                c.carry_valid       = v != 0;
                c.carry_pred        = v == 2;
                c.carry_hw          = (v == 2)? ib0_q[h].data[16*ib0_q[h].request.taken_halfword+:16] : ib0_q[h].data[16*last_half+:16];
                c.carry_hist        = im0[h].history_token;
                c.carry_ready       = checked(im0[h], ib0_q[h]);
                c.carry_block       = ticket(ib0_q[h]);
                c.carry_transaction = ib0_q[h].request.recovery_transaction;
                c.carry_target      = ib0_q[h].request.predicted_target;
                c.expect_tail       = v == 2 || (expect_tail_q[h] && !ib0_q[h].request.tail);
                psecond[h][v]       = '0;
                if(ibn_q[h] > 1) psecond[h][v] = predecode_fragment(ib1_q[h], im1[h], c);
            end
            if(pfirst[h].carry_pred)       second_case[h] = 2;
            else if(pfirst[h].carry_valid) second_case[h] = 1;
            else                           second_case[h] = 0;
        end
    end

    // rotate to the queue tail inside each hart, picks only gate the write
    always_comb begin
        p_result_t a;
        int        tail;
        int        pos;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int r = 0; r < 4; r++) begin
                a    = (r == 0)? pfirst[h] : psecond[h][r-1];
                tail = (int'(qh_q[h]) + int'(qn_q[h]) + (r == 0 ? 0 : int'(pfirst[h].count_))) % QD;
                for (int e = 0; e < QD; e++) begin
                    pos                   = (e - tail + QD) % QD;
                    pnative[h][r][e]      = upd_entry((pos < 17)? a.entries[pos] : entry_t'(0), h);
                    pnative_mask[h][r][e] = pos < int'(a.count_);
                end
            end
    end

    // ========== P : Pick ==========
    // two harts, or two fragments of one hart
    always_comb begin
        logic [NEO_HARTS-1:0] rest;
        logic                 other;
        p_result_t            a;
        p_result_t            b;
        logic [1:0]           h;
        for (int i = 0; i < NEO_HARTS; i++)
            eligible[i] = ibn_q[i] != 0 && (pfirst[i].stale ||
                (int'(qn_q[i]) + int'(pfirst[i].count_) <= QD && int'(tn_q[i]) + int'(pfirst[i].push_target) <= TQ));
        pd_hart[0] = rr_pick(4'(eligible), prr_q, pd_v[0]);
        rest       = eligible;
        rest[pd_hart[0]] = 0;
        pd_hart[1] = rr_pick(4'(rest), neo_hart_next(pd_hart[0]), other);
        pd_v[1]    = pd_v[0] && other;
        h          = pd_hart[0];
        a          = pfirst[h];
        b          = psecond[h][second_case[h]];
        if(pd_v[0] && !other && ibn_q[h] > 1 && !a.stale && !a.need_repair && !a.fault_ && !b.stale &&
           ib1_q[h].request.va == a.tail_next && int'(qn_q[h]) + int'(a.count_) + int'(b.count_) <= QD &&
           int'(tn_q[h]) + int'(a.push_target) + int'(b.push_target) <= TQ) begin
            pd_hart[1] = pd_hart[0];
            pd_v[1]    = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       prr_q <= 0;
        else if(pd_v[0]) prr_q <= neo_hart_next(pd_hart[0]);
    end

    always_comb begin
        pd_second[0] = 0;
        pd_second[1] = pd_v[0] && pd_hart[0] == pd_hart[1];
        for (int l = 0; l < 2; l++) begin
            p_res[l]  = (pd_second[l])? psecond[pd_hart[l]][second_case[pd_hart[l]]] : pfirst[pd_hart[l]];
            p_frag[l] = (pd_second[l])? ib1_q[pd_hart[l]] : ib0_q[pd_hart[l]];
            p_meta[l] = (pd_second[l])? im1[pd_hart[l]] : im0[pd_hart[l]];
        end
    end

    // ========== P : Commit ==========
    always_comb begin
        logic go;
        for (int l = 0; l < 2; l++) begin
            p_cut_killed[l] = block_cut_i.valid && fetch_cut_contains(p_frag[l].request, block_cut_i);
            p_patch_hold[l] = 0;
            for (int v = 0; v < 2; v++) if(upd_hit(v, int'(pd_hart[l]), ticket(p_frag[l])) && !upd_plain(v)) p_patch_hold[l] = 1;
            go = pd_v[l] && !ctrl_flush_valid_i[pd_hart[l]] && !p_cut_killed[l] && !p_patch_hold[l] &&
                !(pd_second[l] && !pd_commit[0]);
            // only one repair can wait
            pd_commit[l] = go && !p_res[l].stale && p_res[l].contiguous &&
                !(p_res[l].need_repair && (repair_qv || (l == 1 && p_repair[0])));
            pd_pop[l]    = go && (p_res[l].stale || pd_commit[l]);
            pd_push[l]   = pd_commit[l] && p_res[l].push_target;
            p_repair[l]  = pd_commit[l] && p_res[l].need_repair;
            pd_tindex[l] = TW'(int'(th_q[pd_hart[l]]) + int'(tn_q[pd_hart[l]]) +
                (pd_second[l] ? int'(pfirst[pd_hart[l]].push_target) : 0));
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            fpop[h] = 0;
            for (int l = 0; l < 2; l++) if(pd_pop[l] && pd_hart[l] == 2'(h)) fpop[h]++;
        end
    end

    // branch mask for the BPU
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            cbm_write_valid_o[l] = pd_commit[l] && !p_res[l].fault_ && !p_frag[l].request.tail;
            cbm_write_hart_o[l]  = pd_hart[l];
            cbm_write_va_o[l]    = p_frag[l].request.va;
            cbm_write_cover_o[l] = p_res[l].cbm_cover;
            cbm_write_mask_o[l]  = p_res[l].cbm_mask;
        end
    end

    // no instruction will tell the FTQ that this block is done, so tell it here.
    // Tail uses the ticket of its head, not a block
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            empty_block_valid_o[l] = pd_pop[l] && p_frag[l].request.ftq_valid && !p_frag[l].request.tail &&
                (p_res[l].stale || p_res[l].empty_);
            empty_block_bits_o[l]  = '0;
            if(empty_block_valid_o[l]) begin
                empty_block_bits_o[l].block       = '{pd_hart[l], p_frag[l].request.ftq_idx, p_frag[l].request.ftq_gen};
                empty_block_bits_o[l].wait_repair = !p_res[l].stale && p_res[l].need_repair;
            end
        end
    end

    // ========== Repair ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                          repair_qv <= 0;
        else if(p_repair[0] || p_repair[1]) repair_qv <= 1;
        else if(repair_ready_i)              repair_qv <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) repair_q <= '0;
        else
            for (int l = 0; l < 2; l++)
                if(p_repair[l]) begin
                    repair_q               <= '0;
                    repair_q.hart          <= pd_hart[l];
                    repair_q.from_tag      <= p_frag[l].request.tag;
                    repair_q.ftq_valid     <= p_frag[l].request.ftq_valid;
                    repair_q.ftq_idx       <= p_frag[l].request.ftq_idx;
                    repair_q.ftq_gen       <= p_frag[l].request.ftq_gen;
                    repair_q.history_token <= p_frag[l].request.history_token;
                    repair_q.cut_pc        <= p_res[l].cut_pc;
                    repair_q.keep_block    <= 1;
                    repair_q.new_pc        <= p_res[l].new_pc;
                    repair_q.new_epoch     <= epoch_q[pd_hart[l]] + 16'd1;
                end
    end

    assign repair_valid_o = repair_qv;
    assign repair_bits_o  = (repair_qv)? repair_q : '0;

    // ========== Patch Fail ==========
    // P already took this block with the old prediction -> FTQ has to refetch it
    always_comb begin
        logic [20:0] age;
        logic [1:0]  h;
        patch_fail_dv = patch_fail_qv && !patch_fail_ready_i;
        patch_fail_d  = patch_fail_q;
        for (int v = 0; v < 2; v++) begin
            h   = verdict_update_bits_i[v].block.hart;
            age = pblock_q[h] - {verdict_update_bits_i[v].block.generation, verdict_update_bits_i[v].block.index};
            if(verdict_update_valid_i[v] && !upd_plain(v) && started_q[h] && !age[20] && !ctrl_flush_valid_i[h]) begin
                patch_fail_dv = 1;
                patch_fail_d  = verdict_update_bits_i[v].block;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            patch_fail_qv <= 0;
            patch_fail_q  <= '0;
        end
        else begin
            patch_fail_qv <= patch_fail_dv;
            patch_fail_q  <= patch_fail_d;
        end
    end

    assign patch_fail_valid_o = patch_fail_qv;
    assign patch_fail_bits_o  = patch_fail_q;

    // ========== Block Cut ==========
    for (genvar h = 0; h < NEO_HARTS; h++) assign d_cut_killed[h] = block_cut_i.valid && block_cut_i.hart == 2'(h);

    // The skip is for the first block of a replay. If the cut does not reach blocks P took, that block
    // still comes back, so keep the skip
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            cut_commit[h] = d_cut_killed[h] && started_q[h] && fetch_ticket_cut(2'(h), pblock_q[h], block_cut_i);
            cut_carry[h]  = d_cut_killed[h] && cv_q[h] && fetch_ticket_cut(2'(h), cblock_q[h], block_cut_i);
            cut_skip[h]   = d_cut_killed[h] && (!skip_q[h] || cut_commit[h]);
            skip_cut[h]   = skip_q[h];
            if(cut_skip[h])
                skip_cut[h] = prefix_q[h][block_cut_i.first[4:0]] && prefix_gen_q[h][block_cut_i.first[4:0]] == block_cut_i.first[20:5] &&
                    block_cut_i.restart_pc == block_cut_i.first_pc;
        end
    end

    // keep the older ones in the queue
    always_comb begin
        int     keep;
        int     targets;
        logic   stop;
        entry_t e;
        for (int h = 0; h < NEO_HARTS; h++) begin
            keep    = 0;
            targets = 0;
            stop    = 0;
            for (int n = 0; n < QD; n++) begin
                e = q_q[h][$unsigned(QW'(qh_q[h]+n))];
                if(n < int'(qn_q[h])) begin
                    if(fetch_ticket_cut(2'(h), e.block_ticket, block_cut_i)) stop = 1;
                    if(!stop) begin
                        keep++;
                        targets += int'(e.ptk);
                    end
                end
            end
            qn_cut[h] = (d_cut_killed[h])? (QW+1)'(keep) : qn_q[h];
            tn_cut[h] = (d_cut_killed[h])? (TW+1)'(targets) : tn_q[h];
        end
    end

    // ========== Stream State ==========
    // order in one cycle : block cut -> P -> D -> flush, later one wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) epoch_q[h] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++) if(d_cut_killed[h]) epoch_q[h] <= block_cut_i.epoch;
            for (int l = 0; l < 2; l++) if(p_repair[l]) epoch_q[pd_hart[l]] <= epoch_q[pd_hart[l]] + 16'd1;
            for (int h = 0; h < NEO_HARTS; h++) if(ctrl_flush_valid_i[h]) epoch_q[h] <= ctrl_flush_i[h].fetch_epoch;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) tail_q[h] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++) if(cut_commit[h]) tail_q[h] <= block_cut_i.restart_pc;
            for (int l = 0; l < 2; l++) if(pd_commit[l]) tail_q[pd_hart[l]] <= p_res[l].tail_next;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) pch_q[h] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++)
                if(cut_commit[h] && qn_cut[h] == 0) pch_q[h] <= block_cut_i.restart_pc + (skip_cut[h] ? 64'd2 : 64'd0);
            for (int l = 0; l < 2; l++)
                if(pd_commit[l] && !started_q[pd_hart[l]] && !pd_second[l]) pch_q[pd_hart[l]] <= p_frag[l].request.va;
            for (int h = 0; h < NEO_HARTS; h++) if(deq[h] != 0) pch_q[h] <= lpc[h][deq[h] > 8 ? 8 : deq[h]];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) started_q[h] <= 0;
        else begin
            for (int l = 0; l < 2; l++) if(pd_commit[l]) started_q[pd_hart[l]] <= 1;
            for (int h = 0; h < NEO_HARTS; h++) if(ctrl_flush_valid_i[h]) started_q[h] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) expect_tail_q[h] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++) if(cut_carry[h]) expect_tail_q[h] <= 0;
            for (int l = 0; l < 2; l++) begin
                if(pd_commit[l] && p_res[l].carry_pred)                                     expect_tail_q[pd_hart[l]] <= 1;
                else if(pd_commit[l] && (p_frag[l].request.tail || p_res[l].need_repair)) expect_tail_q[pd_hart[l]] <= 0;
            end
            for (int h = 0; h < NEO_HARTS; h++) if(ctrl_flush_valid_i[h]) expect_tail_q[h] <= 0;
        end
    end

    // after a fault nothing more is decoded
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) halt_q[h] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++) if(d_cut_killed[h]) halt_q[h] <= 0;
            for (int l = 0; l < 2; l++) if(pd_commit[l] && p_res[l].fault_) halt_q[pd_hart[l]] <= 1;
            for (int h = 0; h < NEO_HARTS; h++) if(ctrl_flush_valid_i[h]) halt_q[h] <= 0;
        end
    end

    always_ff @(posedge clk_i) begin
        for (int l = 0; l < 2; l++) if(pd_commit[l] && p_res[l].fault_) fault_q[pd_hart[l]] <= p_res[l].fault;
    end

    always_ff @(posedge clk_i) begin
        for (int l = 0; l < 2; l++) if(pd_commit[l]) pblock_q[pd_hart[l]] <= ticket(p_frag[l]);
    end

    // ========== Carry ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            cv_p[h]     = cv_q[h] && !cut_carry[h];
            cblock_d[h] = cblock_q[h];
            for (int l = 0; l < 2; l++)
                if(pd_commit[l] && pd_hart[l] == 2'(h)) begin
                    cv_p[h]     = p_res[l].carry_valid;
                    cblock_d[h] = ticket(p_frag[l]);
                end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) cv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) cv_q[h] <= cv_p[h] && !ctrl_flush_valid_i[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) cpred_q[h] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++) if(cut_carry[h]) cpred_q[h] <= 0;
            for (int l = 0; l < 2; l++) if(pd_commit[l]) cpred_q[pd_hart[l]] <= p_res[l].carry_pred;
            for (int h = 0; h < NEO_HARTS; h++) if(ctrl_flush_valid_i[h]) cpred_q[h] <= 0;
        end
    end

    // s3 result can come while the carry waits
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) cready_q[h] <= 0;
        else begin
            for (int l = 0; l < 2; l++) if(pd_commit[l]) cready_q[pd_hart[l]] <= checked(p_meta[l], p_frag[l]);
            for (int h = 0; h < NEO_HARTS; h++)
                for (int v = 0; v < 2; v++) if(cv_p[h] && upd_hit(v, h, cblock_d[h]) && upd_plain(v)) cready_q[h] <= 1;
        end
    end

    always_ff @(posedge clk_i) begin
        for (int l = 0; l < 2; l++) if(pd_commit[l]) chist_q[pd_hart[l]] <= p_meta[l].history_token;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int v = 0; v < 2; v++)
                if(cv_p[h] && upd_hit(v, h, cblock_d[h]) && upd_plain(v)) chist_q[h] <= verdict_update_bits_i[v].history_token;
    end

    always_ff @(posedge clk_i) begin
        for (int h = 0; h < NEO_HARTS; h++) cblock_q[h] <= cblock_d[h];
        for (int l = 0; l < 2; l++)
            if(pd_commit[l]) begin
                chw_q[pd_hart[l]]          <= p_res[l].carry_hw;
                ctarget_q[pd_hart[l]]      <= p_frag[l].request.predicted_target;
                ctransaction_q[pd_hart[l]] <= p_frag[l].request.recovery_transaction;
            end
    end

    // ========== Skip ==========
    // first commit after a cut is the replay itself, then the skip is done
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) skip_q[h] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++) skip_q[h] <= skip_cut[h];
            for (int l = 0; l < 2; l++) if(pd_commit[l] && skip_q[pd_hart[l]] && !d_cut_killed[pd_hart[l]]) skip_q[pd_hart[l]] <= 0;
            for (int h = 0; h < NEO_HARTS; h++) if(ctrl_flush_valid_i[h]) skip_q[h] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) skip_pc_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(cut_skip[h]) skip_pc_q[h] <= block_cut_i.restart_pc;
    end

    // tail does not own the record of its head
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 32; i++) begin
                    prefix_q[h][i]     <= 0;
                    prefix_gen_q[h][i] <= 0;
                end
        else
            for (int l = 0; l < 2; l++)
                if(pd_commit[l] && !p_frag[l].request.tail) begin
                    prefix_q[pd_hart[l]][p_frag[l].request.ftq_idx]     <= p_res[l].prefix_consumed;
                    prefix_gen_q[pd_hart[l]][p_frag[l].request.ftq_idx] <= p_frag[l].request.ftq_gen;
                end
    end

    // ========== Queue Write ==========
    always_ff @(posedge clk_i) begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int e = 0; e < QD; e++)
                for (int v = 0; v < 2; v++)
                    if(upd_hit(v, h, q_q[h][e].block_ticket) && upd_plain(v)) begin
                        q_q[h][e].ready_ <= 1;
                        q_q[h][e].hist   <= verdict_update_bits_i[v].history_token;
                    end
        for (int h = 0; h < NEO_HARTS; h++)
            for (int l = 0; l < 2; l++)
                for (int r = 0; r < 4; r++)
                    for (int e = 0; e < QD; e++)
                        if(pd_commit[l] && pd_hart[l] == 2'(h) && r == ((pd_second[l])? int'(second_case[h]) + 1 : 0) && pnative_mask[h][r][e])
                            q_q[h][e] <= pnative[h][r][e];
    end

    always_ff @(posedge clk_i) begin
        for (int l = 0; l < 2; l++) if(pd_push[l]) tq_q[pd_hart[l]][pd_tindex[l]] <= p_res[l].target;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            qn_d[h] = qn_cut[h] - (QW+1)'(deq[h]);
            tn_d[h] = tn_cut[h] - (TW+1)'(npk[h][deq[h] > 8 ? 8 : deq[h]]);
            for (int l = 0; l < 2; l++)
                if(pd_commit[l] && pd_hart[l] == 2'(h)) begin
                    qn_d[h] = qn_d[h] + (QW+1)'(p_res[l].count_);
                    tn_d[h] = tn_d[h] + (TW+1)'(p_res[l].push_target);
                end
            if(ctrl_flush_valid_i[h]) begin
                qn_d[h] = 0;
                tn_d[h] = 0;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                qn_q[h] <= 0;
                tn_q[h] <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                qn_q[h] <= qn_d[h];
                tn_q[h] <= tn_d[h];
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                qh_q[h] <= 0;
                th_q[h] <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                qh_q[h] <= qh_q[h] + QW'(deq[h]);
                th_q[h] <= th_q[h] + TW'(npk[h][deq[h] > 8 ? 8 : deq[h]]);
            end
    end

    // ========== D : Window ==========
    // 8 banks, small row mux and then rotate
    always_comb begin
        entry_t        bank[0:7];
        logic [QW-4:0] row;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int b = 0; b < 8; b++) begin
                row     = qh_q[h][QW-1:3] + ((3'(b) < qh_q[h][2:0])? 1'b1 : 1'b0);
                bank[b] = q_q[h][$unsigned(5'(int'(row)*8+b))];
            end
            for (int k = 0; k < 8; k++) win[h][k] = bank[$unsigned(3'((int'(qh_q[h][2:0])+k)%8))];
        end
    end

    // PC = start of the segment (head PC or a target) + bytes after it
    always_comb begin
        int            seg;
        int            seg_start;
        logic [TW-1:0] ti;
        logic [5:0]    off[0:8];
        for (int h = 0; h < NEO_HARTS; h++) begin
            seg       = 0;
            seg_start = 0;
            off[0]    = 0;
            for (int k = 0; k < 8; k++) off[k+1] = off[k] + (win[h][k].rvc ? 6'd2 : 6'd4);
            for (int k = 0; k <= 8; k++) begin
                ti        = th_q[h] + TW'(seg) - TW'(1);
                npk[h][k] = 2'(seg);
                lpc[h][k] = (seg == 0 ? pch_q[h] : tq_q[h][ti]) + 64'(off[k] - off[seg_start]);
                if(k < 8 && win[h][k].ptk && seg < 2) begin
                    seg++;
                    seg_start = k + 1;
                end
            end
        end
    end

    // ========== D : Group Size ==========
    // group ends at serializing, predicted taken or fault. Group 1 follows a full group 0 or a taken branch
    always_comb begin
        int         avail;
        int         i;
        logic [3:0] last;
        logic [3:0] wait_;
        logic       stop;
        logic       taken;
        for (int h = 0; h < NEO_HARTS; h++) begin
            have[h] = qn_q[h] != 0 && win[h][0].ready_;
            avail   = (int'(qn_q[h]) > 8)? 8 : int'(qn_q[h]);
            for (int k = 0; k < 4; k++) begin
                last[k]  = win[h][k].ser || win[h][k].ptk || win[h][k].flt;
                wait_[k] = !win[h][k].ready_;
            end
            g0n[h] = group_len(avail, last, wait_);
            stop   = 0;
            taken  = 0;
            for (int k = 0; k < 4; k++) begin
                if(k < g0n[h] && (win[h][k].ser || win[h][k].flt)) stop = 1;
                if(k == g0n[h] - 1) taken = win[h][k].ptk;
            end
            for (int k = 0; k < 4; k++) begin
                i        = k + g0n[h];
                last[k]  = i < 8 && (win[h][$unsigned(3'(i))].ser || win[h][$unsigned(3'(i))].ptk || win[h][$unsigned(3'(i))].flt);
                wait_[k] = i < 8 && !win[h][$unsigned(3'(i))].ready_;
            end
            g1n[h]    = group_len(avail - g0n[h], last, wait_);
            contok[h] = !stop && avail > g0n[h] && (g0n[h] == 4 || taken) && g1n[h] != 0;
        end
    end

    // ========== D : Pick Hart ==========
    // Lane 0 is always the older group of a hart. If lane 1 is held, lane 0 looks for another hart first
    // (a hart that refills itself again and again would take all turns)
    always_comb begin
        logic [NEO_HARTS-1:0] avoid;
        logic [NEO_HARTS-1:0] m;
        l1only = ov_q[0] && stall_q[0];
        avoid  = 0;
        if(ov_q[1] && stall_q[1]) avoid[out_q[1].hart] = 1;
        ha = rr_pick(4'(have & ~avoid), drr_q, p0v);
        if(!p0v && (|(have & avoid))) begin
            ha  = out_q[1].hart;
            p0v = have[ha];
        end
        if(l1only) begin
            if(!(|(have & ~(4'b1 << out_q[0].hart)))) begin
                ha  = out_q[0].hart;
                p0v = have[ha];
            end
            else p0v = 0;
        end
        // short group 1 gives its lane to another hart
        p1cont = p0v && contok[ha] && (g1n[ha] == 4 || !(|(have & ~(4'b1 << ha))));
        m      = have;
        if(p0v)    m[ha] = 0;
        if(l1only) m[out_q[0].hart] = 0;
        h1 = rr_pick(4'(m), p0v ? neo_hart_next(ha) : drr_q, p1v);
        if(p1cont) begin
            h1  = ha;
            p1v = 1;
        end
    end

    // flush, cut and ready only gate the register
    always_comb begin
        load[0]       = p0v && (!ov_q[0] || decoded_ready_i[0]) && !(ov_q[1] && !decoded_ready_i[1] && out_q[1].hart == ha) &&
            !ctrl_flush_valid_i[ha] && !d_cut_killed[ha];
        load[1]       = p1v && (!ov_q[1] || decoded_ready_i[1]) && (!p1cont || load[0]) && !ctrl_flush_valid_i[h1] && !d_cut_killed[h1];
        load_h[0]     = ha;
        load_h[1]     = h1;
        load_first[0] = 0;
        load_first[1] = (p1cont)? g0n[h1] : 0;
        load_n[0]     = g0n[ha];
        load_n[1]     = (p1cont)? g1n[h1] : g0n[h1];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       drr_q <= 0;
        else if(load[1]) drr_q <= neo_hart_next(h1);
        else if(load[0]) drr_q <= neo_hart_next(ha);
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            deq[h] = 0;
            for (int p = 0; p < 2; p++) if(load[p] && load_h[p] == 2'(h)) deq[h] += load_n[p];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) seq_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                seq_q[h] <= seq_q[h] + 32'(load[0] && load_h[0] == 2'(h)) + 32'(load[1] && load_h[1] == 2'(h));
    end

    // ========== D : Decode ==========
    always_comb begin
        entry_t       e;
        logic [32:0]  x;
        neo_decoded_t d;
        int           i;
        for (int p = 0; p < 2; p++) begin
            dec_group[p]                      = '0;
            dec_group[p].hart                 = load_h[p];
            dec_group[p].epoch                = epoch_q[load_h[p]];
            dec_group[p].group_seq            = seq_q[load_h[p]] + ((p == 1 && p1cont)? 32'd1 : 32'd0);
            dec_group[p].count                = 3'(load_n[p]);
            dec_group[p].recovery_transaction = win[load_h[p]][load_first[p]].transaction_;
            for (int n = 0; n < 4; n++) begin
                i = load_first[p] + n;
                e = win[load_h[p]][$unsigned(3'(i < 8 ? i : 7))];
                x = (e.rvc)? expand_c(e.raw[15:0]) : {1'b0, e.raw};
                d = decode32(x[31:0], lpc[load_h[p]][i < 8 ? i : 8], e.rvc ? 3'd2 : 3'd4);
                d.history_token     = e.hist;
                d.predicted_next_pc = lpc[load_h[p]][i + 1 < 9 ? i + 1 : 8];
                if(x[32]) begin // illegal compressed
                    d.fault.valid = 1;
                    d.fault.cause = 2;
                    d.fault.tval  = {48'b0, e.raw[15:0]};
                    d.src_used    = 0;
                    d.dst_count   = 0;
                end
                if(e.flt) begin
                    d.fault       = fault_q[load_h[p]];
                    d.src_used    = 0;
                    d.dst_count   = 0;
                    d.serializing = 0;
                end
                if(n < load_n[p]) dec_group[p].insn[n] = d;
            end
        end
    end

    // last instruction of a block leaves -> FTQ entry is free
    always_comb begin
        entry_t e;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                e = win[load_h[p]][$unsigned(3'(load_first[p] + n < 8 ? load_first[p] + n : 7))];
                block_done_valid_o[p*4+n] = load[p] && n < load_n[p] && e.eof_;
                block_done_bits_o[p*4+n]  = '0;
                if(block_done_valid_o[p*4+n]) block_done_bits_o[p*4+n] = '{load_h[p], e.block_ticket[4:0], e.block_ticket[20:5]};
            end
    end

    // ========== Output ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                ov_q[p]    <= 0;
                stall_q[p] <= 0;
            end
        else
            for (int p = 0; p < 2; p++) begin
                if(load[p])                 ov_q[p] <= 1;
                else if(decoded_ready_i[p]) ov_q[p] <= 0;
                stall_q[p] <= ov_q[p] && !decoded_ready_i[p];
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) out_q[p] <= '0;
        else
            for (int p = 0; p < 2; p++) if(load[p]) out_q[p] <= dec_group[p];
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            decoded_valid_o[p] = ov_q[p];
            decoded_bits_o[p]  = (ov_q[p])? out_q[p] : '0;
        end
    end

    // ========== Quiesce ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            occupied[h] = ibn_q[h] != 0 || qn_q[h] != 0 || cv_q[h] || (repair_qv && int'(repair_q.hart) == h);
        for (int p = 0; p < 2; p++) if(ov_q[p]) occupied[out_q[p].hart] = 1;
    end

    always_comb begin
        ctrl_quiescent_o = ctrl_quiesce_req_i & ~occupied;
        for (int p = 0; p < 2; p++) if(fragment_valid_i[p]) ctrl_quiescent_o[fragment_bits_i[p].request.hart] = 0;
    end

`ifndef SYNTHESIS
    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_check
        assert property (@(posedge clk_i) disable iff (!rst_ni) int'(qn_q[h]) <= QD && int'(tn_q[h]) <= TQ && int'(fspan_q[h]) <= 4)
            else $fatal(1, "decode queue occupancy h=%0d instructions=%0d targets=%0d", h, qn_q[h], tn_q[h]);
    end

    initial assert (QD >= 32 && (QD & (QD - 1)) == 0 && TQ >= 2 && (TQ & (TQ - 1)) == 0);

    // FTQ has only one patch, a second fail would be lost
    always @(posedge clk_i)
        if(rst_ni && patch_fail_qv && !patch_fail_ready_i)
            for (int v = 0; v < 2; v++)
                if(verdict_update_valid_i[v] && !upd_plain(v) && patch_fail_d != patch_fail_q)
                    $fatal(1, "decode: second R1 patch failure while one is pending");

`ifdef NEO_RTL_ASSERTIONS
    `include "neo_decode8_checks.svh"
`endif
`endif

endmodule
