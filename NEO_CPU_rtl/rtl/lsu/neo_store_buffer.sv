// =====================================================================
// File        : neo_store_buffer.sv
// Author      : Neo Tsai
// Description : Committed Store buffer (CSB): 32 entries per hart, program order,
//               never cancelled by flush.
//               * enqueue (2 lanes) coalesces into the hart's youngest not-yet-issued
//               entry when it covers the same 16-byte chunk and attributes; it never
//               merges across an issued entry, so order is kept.
//               * write (2 lanes) issues each hart's entries in program order from an
//               issue pointer. NOUT = 1: only the head is outstanding and RETRY/STALE
//               reissue it. NOUT > 1 (non-blocking drain, 2026-12-09): up to NOUT
//               writes per hart are outstanding. The L1D accepts a hart's writes in
//               issue order (a hart never has an unaccepted write on the other lane)
//               and keeps acceptance order per line (a write to a line with an MSHR
//               waits behind it), so only writes to different lines complete out of
//               order, which RVWMO allows (FENCE, atomics and Device accesses wait for
//               empty_o). A response marks its entry done; the head retires when done.
//               The L1D answers writes only OK or FAULT; a RETRY/STALE would rewind
//               the issue pointer, which is exact only for NOUT = 1.
//               * forward answers are evaluated when the request is accepted, from the
//               entries present at that instant (youngest entry wins per byte). An
//               entry that has been issued stays present until the cache has
//               acknowledged the write, so a load that reads the cache in the same
//               cycle as its forward request never misses a store.
//               * HINT_AHEAD > 0 (store prefetch): each plain cacheable entry is
//               announced once (hint_*, registered, one per cycle, round robin over
//               harts) when it comes within HINT_AHEAD entries behind its hart's head;
//               an entry on the line the hart announced last is skipped. Writes drain
//               one per hart at a time, so a line evicted since its store retired
//               would otherwise miss in series; the hint lets the L1D fetch it while
//               the writes ahead of it drain. A hint has no effect on order or
//               correctness (the L1D may drop it).
// Interface   : enqueue x2, write x2 to the L1D, write responses x2, forward x4, empty
//               per hart, store hints, machine errors.
// Note        : Write tag = {hart, entry}: tag[6:5] hart, tag[4:0] entry.
//               Flush is acknowledged at once: committed stores are never
//               removed.
// =====================================================================
module neo_store_buffer #(
    parameter int HINT_AHEAD = 4,
    // NOUT = 2 with TAIL_HOLD: Embench -3.4% geo, no program worse than +0.34% (NOUT = 4: -3.2%, wikisort +1.8%)
    parameter int NOUT       = 4,
    // AHEAD_WAIT > 0: an entry behind the head issues only while the head's write has waited at least AHEAD_WAIT cycles
    // (a miss); an L1D-hit drain stays one write at a time, so stores keep coalescing into the waiting tail
    parameter int AHEAD_WAIT = 0,
    // AHEAD_WAIT > 0 and AHEAD_CNT > 0: entries behind the head also issue while the hart holds at least AHEAD_CNT entries
    // (the drain is falling behind)
    parameter int AHEAD_CNT  = 0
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

    // ========== Enqueue ==========
    input  logic                                         enqueue_valid_i[0:1],
    input  neo_contract_types_pkg::neo_data_write_req_t  enqueue_bits_i[0:1],
    output logic                                         enqueue_ready_o[0:1],

    // ========== Write / Response ==========
    output logic                                         write_valid_o[0:1],
    output neo_contract_types_pkg::neo_data_write_req_t  write_bits_o[0:1],
    input  logic                                         write_ready_i[0:1],
    input  logic                                         response_valid_i[0:1],
    input  neo_contract_types_pkg::neo_data_rsp_t        response_bits_i[0:1],
    output logic                                         response_ready_o[0:1],

    // ========== Forward ==========
    input  logic                                         forward_valid_i[0:3],
    input  neo_contract_types_pkg::neo_forward_req_t     forward_bits_i[0:3],
    output logic                                         forward_ready_o[0:3],
    output logic                                         forwarded_valid_o[0:3],
    output neo_contract_types_pkg::neo_forward_rsp_t     forwarded_bits_o[0:3],
    input  logic                                         forwarded_ready_i[0:3],

    // ========== Empty / Hint ==========
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] empty_o,
    output logic                                         hint_valid_o,
    output logic [49:0]                                  hint_line_o,
    output logic [1:0]                                   hint_hart_o,
    output logic                                         machine_error_valid_o[0:1],
    output neo_contract_types_pkg::neo_machine_error_t   machine_error_bits_o[0:1]
);
    // TAIL_HOLD: an entry behind the head issues only when a younger entry exists, so the youngest one stays open for
    // merging while older writes are in flight (a loop storing the same word drains as one write per L1D round trip,
    // like NOUT=1). The head itself always issues at once.

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int DEPTH = 32; //per hart

    // ========== Entries ==========
    logic [51:0]          pa_q[0:NEO_HARTS-1][0:DEPTH-1];
    logic [127:0]         data_q[0:NEO_HARTS-1][0:DEPTH-1];
    logic [15:0]          be_q[0:NEO_HARTS-1][0:DEPTH-1];
    logic [7:0]           attr_q[0:NEO_HARTS-1][0:DEPTH-1];
    neo_uop_id_t          id_q[0:NEO_HARTS-1][0:DEPTH-1];
    logic                 iss_q[0:NEO_HARTS-1][0:DEPTH-1];  //write is sent
    logic                 done_q[0:NEO_HARTS-1][0:DEPTH-1]; //write is answered

    // ========== Pointers ==========
    logic [4:0]           head_q[0:NEO_HARTS-1];
    logic [4:0]           tail_q[0:NEO_HARTS-1];
    logic [5:0]           ni_q[0:NEO_HARTS-1];              //entries from the head already issued (next one = head + ni)
    logic [5:0]           cnt_q[0:NEO_HARTS-1];
    logic [3:0]           nout_q[0:NEO_HARTS-1];            //writes in flight
    logic [3:0]           hw_q[0:NEO_HARTS-1];              //how long the head's write is waiting (max 15)
    logic [NEO_HARTS-1:0] hadv;                             //head retires now (done, or answered OK/FAULT now)
    logic [5:0]           ni_base[0:NEO_HARTS-1];
    logic [1:0]           new_n[0:NEO_HARTS-1];             //how many this cycle
    logic [1:0]           iss_n[0:NEO_HARTS-1];
    logic [1:0]           rsp_n[0:NEO_HARTS-1];

    // ========== Enqueue ==========
    logic [1:0]           enq_h[0:1];
    logic                 enq_behind;                       //lane 0 goes to the same hart
    logic                 enq_extra[0:1];                   //lane 0 took a new slot of this hart
    logic [4:0]           last_i[0:1];                      //youngest entry
    logic                 last_open[0:1];                   //it is not issued, not issuing
    logic                 last_same[0:1];                   //same chunk
    logic                 enq_ok[0:1];
    logic                 enq_merge[0:1];
    logic                 enq_new[0:1];
    logic [4:0]           enq_slot[0:1];

    // ========== Issue ==========
    logic                 can_issue[0:NEO_HARTS-1];
    logic                 other_wait[0:1][0:NEO_HARTS-1];   //write of this hart is stuck on the other lane
    logic                 issue_fire[0:1];
    logic [1:0]           issue_h[0:1];
    logic [4:0]           issue_i[0:1];
    neo_data_write_req_t  issue_req[0:1];
    logic                 ov_q[0:1];
    neo_data_write_req_t  oreq_q[0:1];
    logic [1:0]           rr_q;

    // ========== Response ==========
    logic                 rsp_fire[0:1];
    logic                 rsp_ok[0:1];                      //OK, FAULT or FATAL : the entry is finished
    logic [1:0]           rsp_h[0:1];
    logic [4:0]           rsp_i[0:1];

    // ========== Forward ==========
    logic                 fwd_take[0:3];
    logic                 fv_q[0:3];
    neo_forward_rsp_t     fq_q[0:3];
    logic [NEO_HARTS-1:0] busy_h;

    // ========== Store Prefetch Hint ==========
    //hn_q : next entry to announce is head + hn (head+1 .. head+hn-1 are done)
    logic [3:0]           hn_q[0:NEO_HARTS-1];
    logic [3:0]           hn_base[0:NEO_HARTS-1];
    logic [49:0]          hlast_q[0:NEO_HARTS-1];           //last line of this hart
    logic                 hlv_q[0:NEO_HARTS-1];
    logic                 hv_q;
    logic [49:0]          hline_q;
    logic [1:0]           hh_q;
    logic [1:0]           hrr_q;
    logic                 hsel;
    logic [1:0]           hs;
    logic [4:0]           hidx;
    logic [49:0]          hline;
    logic                 hok;                              //cacheable and a new line

    //youngest entry wins, per byte
    function automatic neo_forward_rsp_t lookup(input neo_forward_req_t q);
        neo_forward_rsp_t r;
        logic [1:0]       h;
        r    = '0;
        r.id = q.id;
        h    = q.id.arch.hart;
        for (int b = 0; b < 16; b++) begin
            logic [31:0] match_;
            logic [31:0] younger_half;
            logic [31:0] winner;
            logic [31:0] prefix[0:5];
            for (int i = 0; i < DEPTH; i++) begin
                logic [4:0] position_;
                position_ = 5'(i) - head_q[h];
                match_[i] = q.byte_enable[b] && {1'b0,position_} < cnt_q[h] && !done_q[h][i] &&
                    pa_q[h][i] == q.pa[55:4] && be_q[h][i][b];
                // entries below head are later in the circular order
                younger_half[i] = match_[i] && 5'(i) < head_q[h];
            end
            prefix[0] = (|younger_half)? younger_half : match_;
            for (int level = 0; level < 5; level++)
                prefix[level+1] = prefix[level] | (prefix[level] >> (1 << level));
            winner          = prefix[0] & ~(prefix[5] >> 1); //highest bit
            r.byte_valid[b] = |winner;
            for (int i = 0; i < DEPTH; i++)
                r.data[b*8+:8] |= data_q[h][i][b*8+:8] & {8{winner[i]}};
        end
        return r;
    endfunction

    // ========== Issue ==========
    // Each hart in program order, up to NOUT in flight. A hart with a write stuck on the other lane waits,
    // because L1D accepts in issue order.
    always_comb begin
        logic tail_hold;
        logic ahead_wait;
        for (int h = 0; h < NEO_HARTS; h++) begin
            tail_hold    = ni_q[h] != 0 && int'(ni_q[h]) + 1 >= int'(cnt_q[h]);
            ahead_wait   = AHEAD_WAIT != 0 && ni_q[h] != 0 && int'(hw_q[h]) < AHEAD_WAIT &&
                !(AHEAD_CNT > 0 && int'(cnt_q[h]) >= AHEAD_CNT);
            can_issue[h] = ni_q[h] < cnt_q[h] && int'(nout_q[h]) < NOUT && !tail_hold && !ahead_wait;
        end
    end

    always_comb begin
        for (int o = 0; o < 2; o++)
            for (int h = 0; h < NEO_HARTS; h++)
                other_wait[o][h] = ov_q[1-o] && !write_ready_i[1-o] && oreq_q[1-o].id.arch.hart == 2'(h);
    end

    //round robin over harts, lane 1 takes another hart
    always_comb begin
        logic [1:0] h;
        for (int o = 0; o < 2; o++) begin
            issue_fire[o] = 0;
            issue_h[o]    = 0;
            for (int k = 0; k < NEO_HARTS; k++) begin
                h = 2'((int'(rr_q) + k) % NEO_HARTS);
                if((!ov_q[o] || write_ready_i[o]) && !issue_fire[o] && can_issue[h] && !other_wait[o][h] &&
                   !(o == 1 && issue_fire[0] && issue_h[0] == h)) begin
                    issue_fire[o] = 1;
                    issue_h[o]    = h;
                end
            end
        end
    end

    //tag = {hart, entry}
    always_comb begin
        for (int o = 0; o < 2; o++) begin
            issue_i[o]               = head_q[issue_h[o]] + ni_q[issue_h[o]][4:0];
            issue_req[o]             = '0;
            issue_req[o].tag         = {25'b0, issue_h[o], issue_i[o]};
            issue_req[o].id          = id_q[issue_h[o]][issue_i[o]];
            issue_req[o].pa          = {pa_q[issue_h[o]][issue_i[o]], 4'b0};
            issue_req[o].data        = data_q[issue_h[o]][issue_i[o]];
            issue_req[o].byte_enable = be_q[issue_h[o]][issue_i[o]];
            issue_req[o].attributes  = attr_q[issue_h[o]][issue_i[o]];
            issue_req[o].committed   = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int o = 0; o < 2; o++) ov_q[o] <= 0;
        else
            for (int o = 0; o < 2; o++) begin
                if(issue_fire[o])         ov_q[o] <= 1;
                else if(write_ready_i[o]) ov_q[o] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int o = 0; o < 2; o++) oreq_q[o] <= '0;
        else
            for (int o = 0; o < 2; o++) if(issue_fire[o]) oreq_q[o] <= issue_req[o];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rr_q <= 0;
        else if(issue_fire[1]) rr_q <= neo_hart_next(issue_h[1]);
        else if(issue_fire[0]) rr_q <= neo_hart_next(issue_h[0]);
    end

    always_comb begin
        for (int o = 0; o < 2; o++) begin
            write_valid_o[o] = ov_q[o];
            write_bits_o[o]  = (ov_q[o])? oreq_q[o] : '0;
        end
    end

    // ========== Write Response ==========
    always_comb begin
        for (int o = 0; o < 2; o++) begin
            response_ready_o[o] = init_done_o;
            rsp_fire[o]         = response_valid_i[o] && response_ready_o[o];
            rsp_ok[o]           = response_bits_i[o].status inside {NEO_STATUS_OK, NEO_STATUS_FAULT, NEO_STATUS_FATAL};
            rsp_h[o]            = response_bits_i[o].tag[6:5];
            rsp_i[o]            = response_bits_i[o].tag[4:0];
        end
    end

    always_comb begin
        for (int o = 0; o < 2; o++) begin
            machine_error_valid_o[o] = rsp_fire[o] && response_bits_i[o].status inside {NEO_STATUS_FAULT, NEO_STATUS_FATAL};
            machine_error_bits_o[o]  = '0;
            if(machine_error_valid_o[o]) begin
                machine_error_bits_o[o].valid    = 1;
                machine_error_bits_o[o].source   = 0;
                machine_error_bits_o[o].id_valid = 1;
                machine_error_bits_o[o].id       = id_q[rsp_h[o]][rsp_i[o]];
                machine_error_bits_o[o].pa       = {pa_q[rsp_h[o]][rsp_i[o]], 4'b0};
                machine_error_bits_o[o].status   = response_bits_i[o].status;
            end
        end
    end

    always_comb begin
        logic head_done;
        for (int h = 0; h < NEO_HARTS; h++) begin
            head_done = done_q[h][head_q[h]];
            for (int o = 0; o < 2; o++)
                if(rsp_fire[o] && rsp_ok[o] && rsp_h[o] == 2'(h) && rsp_i[o] == head_q[h]) head_done = 1;
            hadv[h] = cnt_q[h] != 0 && head_done;
        end
    end

    // ========== Enqueue ==========
    always_comb begin
        for (int l = 0; l < 2; l++) enq_h[l] = enqueue_bits_i[l].id.arch.hart;
    end

    //can the youngest entry take more bytes ?
    always_comb begin
        logic issuing;
        for (int l = 0; l < 2; l++) begin
            last_i[l] = tail_q[enq_h[l]] - 5'd1;
            issuing   = ((issue_fire[0] && issue_h[0] == enq_h[l]) || (issue_fire[1] && issue_h[1] == enq_h[l])) &&
                ni_q[enq_h[l]] == cnt_q[enq_h[l]] - 6'd1;
            last_open[l] = cnt_q[enq_h[l]] >= 6'd2 && !iss_q[enq_h[l]][last_i[l]] && !issuing;
            last_same[l] = pa_q[enq_h[l]][last_i[l]] == enqueue_bits_i[l].pa[55:4] &&
                attr_q[enq_h[l]][last_i[l]] == enqueue_bits_i[l].attributes;
        end
    end

    //lane 1 only looks at lane 0 for space, it does not merge into it
    always_comb begin
        enq_merge[0] = last_open[0] && last_same[0];
        enq_extra[0] = 0;
        enq_ok[0]    = enqueue_valid_i[0] && init_done_o && (enq_merge[0] || int'(cnt_q[enq_h[0]]) < DEPTH);
        enq_behind   = enq_ok[0] && enq_h[0] == enq_h[1];
        enq_merge[1] = last_open[1] && last_same[1] && !enq_behind;
        enq_extra[1] = enq_behind && !enq_merge[0];
        enq_ok[1]    = enqueue_valid_i[1] && init_done_o &&
            (enq_merge[1] || int'(cnt_q[enq_h[1]]) + int'(enq_extra[1]) < DEPTH);
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            enqueue_ready_o[l] = enq_ok[l];
            enq_new[l]         = enq_ok[l] && !enq_merge[l];
            enq_slot[l]        = (enq_merge[l])? last_i[l] : tail_q[enq_h[l]] + 5'(enq_extra[l]);
        end
    end

    // ========== Entries ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) begin
                    pa_q[h][i]   <= '0;
                    attr_q[h][i] <= '0;
                    id_q[h][i]   <= '0;
                end
        end
        else begin
            for (int l = 0; l < 2; l++)
                if(enq_new[l]) begin
                    pa_q[enq_h[l]][enq_slot[l]]   <= enqueue_bits_i[l].pa[55:4];
                    attr_q[enq_h[l]][enq_slot[l]] <= enqueue_bits_i[l].attributes;
                    id_q[enq_h[l]][enq_slot[l]]   <= enqueue_bits_i[l].id;
                end
        end
    end

    //merge writes only the enabled bytes
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) data_q[h][i] <= '0;
        end
        else begin
            for (int l = 0; l < 2; l++)
                for (int b = 0; b < 16; b++)
                    if(enq_new[l] || (enq_ok[l] && enqueue_bits_i[l].byte_enable[b]))
                        data_q[enq_h[l]][enq_slot[l]][b*8+:8] <= enqueue_bits_i[l].data[b*8+:8];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) be_q[h][i] <= '0;
        end
        else begin
            for (int l = 0; l < 2; l++) begin
                if(enq_new[l]) be_q[enq_h[l]][enq_slot[l]] <= enqueue_bits_i[l].byte_enable;
                else if(enq_ok[l])
                    be_q[enq_h[l]][enq_slot[l]] <= be_q[enq_h[l]][enq_slot[l]] | enqueue_bits_i[l].byte_enable;
            end
        end
    end

    //order of the ifs matters, later one wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) iss_q[h][i] <= 0;
        end
        else begin
            for (int o = 0; o < 2; o++) if(rsp_fire[o] && !rsp_ok[o]) iss_q[rsp_h[o]][rsp_i[o]] <= 0;
            for (int h = 0; h < NEO_HARTS; h++) if(hadv[h]) iss_q[h][head_q[h]] <= 0;
            for (int l = 0; l < 2; l++) if(enq_new[l]) iss_q[enq_h[l]][enq_slot[l]] <= 0;
            for (int o = 0; o < 2; o++) if(issue_fire[o]) iss_q[issue_h[o]][issue_i[o]] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < DEPTH; i++) done_q[h][i] <= 0;
        end
        else begin
            for (int o = 0; o < 2; o++) if(rsp_fire[o] && rsp_ok[o]) done_q[rsp_h[o]][rsp_i[o]] <= 1;
            for (int h = 0; h < NEO_HARTS; h++) if(hadv[h]) done_q[h][head_q[h]] <= 0;
        end
    end

    // ========== Pointers ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            new_n[h] = 2'(enq_new[0] && enq_h[0] == 2'(h)) + 2'(enq_new[1] && enq_h[1] == 2'(h));
            iss_n[h] = 2'(issue_fire[0] && issue_h[0] == 2'(h)) + 2'(issue_fire[1] && issue_h[1] == 2'(h));
            rsp_n[h] = 2'(rsp_fire[0] && rsp_h[0] == 2'(h)) + 2'(rsp_fire[1] && rsp_h[1] == 2'(h));
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) head_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(hadv[h]) head_q[h] <= head_q[h] + 5'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) tail_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) tail_q[h] <= tail_q[h] + 5'(new_n[h]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) cnt_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) cnt_q[h] <= cnt_q[h] - 6'(hadv[h]) + 6'(new_n[h]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) nout_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) nout_q[h] <= nout_q[h] - 4'(rsp_n[h]) + 4'(iss_n[h]);
    end

    //RETRY/STALE goes back to that entry (L1D never does it to a write now)
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            ni_base[h] = ni_q[h];
            for (int o = 0; o < 2; o++)
                if(rsp_fire[o] && !rsp_ok[o] && rsp_h[o] == 2'(h)) ni_base[h] = {1'b0, rsp_i[o] - head_q[h]};
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) ni_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) ni_q[h] <= ni_base[h] - 6'(hadv[h]) + 6'(iss_n[h]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) hw_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(hadv[h] || cnt_q[h] == 0 || !iss_q[h][head_q[h]] || done_q[h][head_q[h]]) hw_q[h] <= 4'd0;
                else if(hw_q[h] != 4'hf)                                                     hw_q[h] <= hw_q[h] + 4'd1;
            end
    end

    // ========== Forward ==========
    // Looked up when the request is taken. An issued entry stays until the cache answers, so a load that reads
    // the cache in the same cycle never misses a store.
    always_comb begin
        for (int f = 0; f < 4; f++) begin
            forward_ready_o[f]   = init_done_o && (!fv_q[f] || forwarded_ready_i[f]);
            fwd_take[f]          = forward_valid_i[f] && forward_ready_o[f];
            forwarded_valid_o[f] = fv_q[f];
            forwarded_bits_o[f]  = (fv_q[f])? fq_q[f] : '0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < 4; f++) fv_q[f] <= 0;
        else
            for (int f = 0; f < 4; f++) begin
                if(fwd_take[f])               fv_q[f] <= 1;
                else if(forwarded_ready_i[f]) fv_q[f] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < 4; f++) fq_q[f] <= '0;
        else
            for (int f = 0; f < 4; f++) if(fwd_take[f]) fq_q[f] <= lookup(forward_bits_i[f]);
    end

    // ========== Store Prefetch Hint ==========
    always_comb begin
        logic [1:0] h;
        hsel = 0;
        hs   = 0;
        for (int k = 0; k < NEO_HARTS; k++) begin
            h = 2'((int'(hrr_q) + k) % NEO_HARTS);
            if(!hsel && HINT_AHEAD > 0 && {2'b0, hn_q[h]} < cnt_q[h] && int'(hn_q[h]) <= HINT_AHEAD) begin
                hsel = 1;
                hs   = h;
            end
        end
    end

    assign hidx  = head_q[hs] + 5'(hn_q[hs]);
    assign hline = pa_q[hs][hidx][51:2];
    assign hok   = attr_q[hs][hidx] == 8'd0 && !(hlv_q[hs] && hlast_q[hs] == hline);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) hv_q <= 0;
        else if(HINT_AHEAD > 0) hv_q <= hsel && hok;
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && HINT_AHEAD > 0) begin
            hline_q <= hline;
            hh_q    <= hs;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) hrr_q <= 0;
        else if(HINT_AHEAD > 0 && hsel) hrr_q <= neo_hart_next(hs);
    end

    //head moves one, so the distance is one less (at least 1)
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            hn_base[h] = hn_q[h] - 4'(hadv[h]);
            if(hn_base[h] == 0) hn_base[h] = 4'd1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) hn_q[h] <= 4'd1;
        else if(HINT_AHEAD > 0)
            for (int h = 0; h < NEO_HARTS; h++) hn_q[h] <= hn_base[h] + 4'(hsel && hs == 2'(h));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) hlv_q[h] <= 0;
        else if(HINT_AHEAD > 0 && hsel && hok) hlv_q[hs] <= 1;
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && HINT_AHEAD > 0 && hsel && hok) hlast_q[hs] <= hline;
    end

    assign hint_valid_o = HINT_AHEAD > 0 && hv_q;
    assign hint_line_o  = hline_q;
    assign hint_hart_o  = hh_q;

    // ========== Status ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) empty_o[h] = cnt_q[h] == 0 && nout_q[h] == 0;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            busy_h[h] = !empty_o[h];
            for (int o = 0; o < 2; o++) if(ov_q[o] && oreq_q[o].id.arch.hart == 2'(h)) busy_h[h] = 1;
            for (int f = 0; f < 4; f++) if(fv_q[f] && fq_q[f].id.arch.hart == 2'(h)) busy_h[h] = 1;
        end
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy_h;
    //committed stores are never flushed, ack at once
    assign ctrl_flush_ack_o = ctrl_flush_valid_i;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_store_buffer_checks.svh"
`endif
`endif

endmodule
