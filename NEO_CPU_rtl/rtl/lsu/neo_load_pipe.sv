// =====================================================================
// File        : neo_load_pipe.sv
// Author      : Neo Tsai
// Description : Load pipe: four loads in flight. Per load: translate -> launched (to
//               the load queue, with pa/byte_enable) -> forward query -> cache read
//               -> merge (forwarded bytes win) -> sign/zero extension -> result. The
//               forward query is always accepted before the cache read is offered, so
//               a Store that leaves the committed-store buffer after the query is
//               already visible to the read (see neo_store_buffer). A forward answer
//               with wait_unknown (older Store with unknown address or data pending),
//               or a cache RETRY/STALE, makes the pipe repeat query and read after a
//               short delay. Non-zero PMA goes to device_candidate (no cache read, no
//               speculation). Killed loads finish their outstanding external requests
//               and are then dropped silently. A cache read taken while the slot's
//               forward query or launch is still waiting marks the slot early_q: its
//               answer is thrown away and the query and read are repeated.
//               Memory dependence (store sets): a load renamed with
//               mdp_wait does not launch while its predicted store (mdp_ssn) has no
//               address in the store queue (mdp_noa_i), for at most 63 cycles (missing
//               data: the forward retry).
// Interface   : memory op in, translation, L1D read, forward query, load queue launch,
//               result, device candidate, MDP inputs.
// Note        : Slot index is the tag for translation and read (tag[1:0]).
// =====================================================================
module neo_load_pipe (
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

    // ========== Memory Op ==========
    input  logic                                         memory_valid_i,
    input  neo_contract_types_pkg::neo_mem_op_t          memory_bits_i,
    output logic                                         memory_ready_o,

    // ========== Translation ==========
    output logic                                         translation_valid_o,
    output neo_contract_types_pkg::neo_tlb_req_t         translation_bits_o,
    input  logic                                         translation_ready_i,
    input  logic                                         translated_valid_i,
    input  neo_contract_types_pkg::neo_tlb_rsp_t         translated_bits_i,
    output logic                                         translated_ready_o,

    // ========== Cache Read ==========
    output logic                                         read_valid_o,
    output neo_contract_types_pkg::neo_data_read_req_t   read_bits_o,
    input  logic                                         read_ready_i,
    input  logic                                         read_response_valid_i,
    input  neo_contract_types_pkg::neo_data_rsp_t        read_response_bits_i,
    output logic                                         read_response_ready_o,

    // ========== Forward Query ==========
    output logic                                         forward_valid_o,
    output neo_contract_types_pkg::neo_forward_req_t     forward_bits_o,
    input  logic                                         forward_ready_i,
    input  logic                                         forwarded_valid_i,
    input  neo_contract_types_pkg::neo_forward_rsp_t     forwarded_bits_i,
    output logic                                         forwarded_ready_o,

    // ========== Result / Device / Launch ==========
    output logic                                         result_valid_o,
    output neo_contract_types_pkg::neo_result_t          result_bits_o,
    input  logic                                         result_ready_i,
    output logic                                         device_candidate_valid_o,
    output neo_contract_types_pkg::neo_mem_op_t          device_candidate_bits_o,
    input  logic                                         device_candidate_ready_i,
    output logic                                         launched_valid_o,
    output neo_contract_types_pkg::neo_mem_op_t          launched_bits_o,
    input  logic                                         launched_ready_i,

    // ========== Memory Dependence ==========
    // per hart: the oldest unresolved store address, and memory-order violations (wait-table training)
    // MDP: per hart and store sequence number, the store's address is not in the store queue yet
    input  logic [63:0]                                  mdp_noa_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // per hart: the youngest live load held here (for the load unit's deadlock breaker)
    output logic                                         young_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_mem_op_t          young_op_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [2:0]                                   free_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int N = 4;
    localparam logic [3:0] S_FREE = 0, S_TR = 1, S_TRW = 2, S_LAUNCH = 3, S_FWD = 4, S_FWDW = 5,
        S_RD = 6, S_WAIT = 7, S_RES = 8, S_DEV = 9, S_LAUNCHW = 10; //LAUNCHW 最後加的

    // ========== Slots ==========
    logic [3:0]       st_q[0:N-1];
    neo_mem_op_t      op_q[0:N-1];
    logic [55:0]      pa_q[0:N-1];
    logic [7:0]       pma_q[0:N-1];
    neo_fault_t       fault_q[0:N-1];
    logic             dead_q[0:N-1];
    // crosses a 16-byte chunk : two parts
    logic             split_q[0:N-1];
    logic             part_q[0:N-1];
    logic             launch_second_q[0:N-1];
    logic [3:0]       tr_byte_q[0:N-1];
    logic [55:0]      pa2_q[0:N-1];
    logic [127:0]     first_q[0:N-1];
    // data
    logic [127:0]     rd_q[0:N-1];
    neo_forward_rsp_t fw_q[0:N-1];
    logic             gotrd_q[0:N-1];
    logic             gotfw_q[0:N-1];
    logic             rdfault_q[0:N-1];
    logic             rdretry_q[0:N-1];
    logic             early_q[0:N-1];     // read went before the query, do it again
    logic [2:0]       wait_q[0:N-1];
    // memory dependence / renaming
    logic             pred_q[0:N-1];
    logic [5:0]       hold_q[0:N-1];
    logic             mmdev_q[0:N-1];     // renamed load, but the memory is device / NC -> fail
    // request is outside, not back yet
    logic             trout_q[0:N-1];
    logic             rdout_q[0:N-1];
    logic             fwout_q[0:N-1];
    // ========== Output Registers ==========
    logic               tv_q;
    logic               lv_q;
    logic               fv_q;
    logic               rdv_q;
    logic               rsv_q;
    logic               dvv_q;
    neo_tlb_req_t       treq_q;
    neo_mem_op_t        lreq_q;
    neo_forward_req_t   freq_q;
    neo_data_read_req_t rreq_q;
    neo_result_t        res_q;
    neo_mem_op_t        dev_q;
    logic [1:0]         l_slot_q;
    logic [1:0]         f_slot_q;
    // ========== Slot Status ==========
    logic               killed_s[0:N-1];
    logic               blocked_s[0:N-1];
    logic [N-1:0]       ahead[0:N-1];     // ahead[i][j] : slot j goes before slot i
    logic               both_back[0:N-1]; // read and forward answers are here
    logic               again[0:N-1];
    logic               half[0:N-1];      // first part done
    logic               release_[0:N-1];
    // ========== Picks ==========
    // *_pick : -1 = none, *_go : register loads now, *_s : slot
    int                 free_slot;
    logic               new_go;
    logic [1:0]         new_s;
    logic               new_split;
    int                 tr_pick;
    logic               tr_go;
    logic [1:0]         tr_s;
    int                 launch_pick;
    logic               launch_go;
    logic [1:0]         launch_s;
    logic               launch_taken;
    int                 fwd_pick;
    logic               fwd_go;
    logic [1:0]         fwd_s;
    logic               fwd_taken;
    int                 read_pick;
    logic               read_go;
    logic [1:0]         read_s;
    logic               read_taken;
    logic [1:0]         rreq_s;
    logic               read_early;
    int                 res_pick;
    logic               res_free;
    logic               res_go;
    logic [1:0]         res_s;
    int                 dev_pick;
    logic               dev_free;
    logic               dev_go;
    logic [1:0]         dev_s;
    neo_mem_op_t        launch_op;
    neo_forward_req_t   fwd_req;
    neo_data_read_req_t read_req;
    neo_mem_op_t        dev_op;
    // ========== Answers ==========
    logic [1:0]         td_s;
    logic               td_live;
    logic               td_retry;
    logic               td_fault;
    logic               td_misalign;
    logic               td_ok;
    logic               td_more;          // split : next byte
    neo_fault_t         td_fault_bits;
    logic [1:0]         rr_s;
    logic               rr_fault;
    neo_fault_t         rr_fault_bits;
    logic [127:0]       res_merged;
    logic [255:0]       res_both;
    neo_result_t        res_next;
    // ========== Quiesce ==========
    logic                 off_v[0:5];
    logic [1:0]           off_h[0:5];
    logic [NEO_HARTS-1:0] busy_h;
    logic [NEO_HARTS-1:0] blocked_h;

    function automatic logic [63:0] extend(input neo_mem_op_t op, input logic [55:0] pa,
                                           input logic [127:0] chunk);
        logic [127:0] sh;
        logic [63:0]  v;
        sh = chunk >> (8 * int'(pa[3:0]));
        case (op.op.mem_size)
            0: v = (op.op.mem_signed)? {{56{sh[7]}}, sh[7:0]} : {56'b0, sh[7:0]};
            1: v = (op.op.mem_signed)? {{48{sh[15]}}, sh[15:0]} : {48'b0, sh[15:0]};
            2: v = (op.op.mem_signed)? {{32{sh[31]}}, sh[31:0]} : {32'b0, sh[31:0]};
            default: v = sh[63:0];
        endcase
        return v;
    endfunction

    function automatic neo_result_t make_result(input neo_mem_op_t op, input neo_status_t s,
                                                input logic [63:0] data, input neo_fault_t f);
        neo_result_t r;
        r                        = '0;
        r.id                     = op.op.id;
        r.id.part                = 0;
        r.dst                    = op.op.dst;
        r.status                 = s;
        r.last_part              = 1;
        r.architectural_terminal = 1;
        r.next_pc_valid          = 1;
        r.next_pc                = op.op.pc + 64'(op.op.length_bytes);
        r.fault                  = f;
        r.data[63:0]             = data;
        // renamed load : value must be the same as its source, else RETRY and load queue replays it
        if(s == NEO_STATUS_OK && !f.valid && op.op.mdp_mr == 2'd2 && data != op.data[63:0]) r.status = NEO_STATUS_RETRY;
        if(r.status == NEO_STATUS_OK && !f.valid && op.op.dst.valid) r.byte_enable = 32'hff;
        return r;
    endfunction

    // The slot that nobody is ahead of. ahead must be a total order : with slot order across harts (2026-12-17 fix)
    // three slots of two harts could beat each other in a circle, and nothing was ever picked.
    function automatic int oldest(input logic [N-1:0] want, input logic [N-1:0] ahead_[0:N-1]);
        int s;
        s = -1;
        for (int i = N - 1; i >= 0; i--) if(want[i] && !(|(want & ahead_[i]))) s = i;
        return s;
    endfunction

    function automatic logic [15:0] mask_of(input neo_mem_op_t op, input logic [55:0] pa);
        return 16'((17'd1 << (1 << int'(op.op.mem_size))) - 17'd1) << int'(pa[3:0]);
    endfunction

    function automatic logic [15:0] part_mask(input neo_mem_op_t m, input logic [55:0] pa,
                                              input logic second);
        int n;
        n = (1 << int'(m.op.mem_size)) - (16 - int'(m.va[3:0]));
        return (second)? 16'((17'd1 << n) - 1) : mask_of(m, pa);
    endfunction

    function automatic logic [127:0] merge_bytes(input logic [127:0] d, input neo_forward_rsp_t f);
        logic [127:0] r;
        r = d;
        for (int b = 0; b < 16; b++) if(f.byte_valid[b]) r[b*8+:8] = f.data[b*8+:8];
        return r;
    endfunction

    function automatic neo_tlb_req_t tr_req(input neo_mem_op_t m, input logic [3:0] byte_,
                                            input logic split, input int slot);
        neo_tlb_req_t q;
        q                = '0;
        q.tag            = 32'(slot);
        q.id             = m.op.id;
        q.hart           = m.op.id.arch.hart;
        q.va             = m.va + 64'(byte_);
        q.access         = 2'd1;
        q.size           = (split)? 3'd0 : m.op.mem_size;
        q.drain_on_flush = 1;
        q.hv             = is_hlsv(m.op.insn);
        q.hx             = is_hlvx(m.op.insn);
        return q;
    endfunction

    // answers are always taken
    assign translated_ready_o    = 1;
    assign read_response_ready_o = 1;
    assign forwarded_ready_o     = 1;

    // ========== Slot Status ==========
    always_comb begin
        for (int i = 0; i < N; i++)
            killed_s[i] = killed_harts(op_q[i].op.id.arch, ctrl_flush_i, ctrl_flush_valid_i);
    end

    // same hart : older first (young one may retry for the data of the old one). Else small hart first
    always_comb begin
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) begin
                if(j == i) ahead[i][j] = 0;
                else if(op_q[j].op.id.arch.hart == op_q[i].op.id.arch.hart)
                    ahead[i][j] = seq_younger(op_q[i].op.id.arch.seq, op_q[j].op.id.arch.seq);
                else ahead[i][j] = op_q[j].op.id.arch.hart < op_q[i].op.id.arch.hart;
            end
    end

    // MDP : wait for the predicted store address, 63 cycles at most
    always_comb begin
        for (int i = 0; i < N; i++)
            blocked_s[i] = pred_q[i] && hold_q[i] != 6'd63 && mdp_noa_i[op_q[i].op.id.arch.hart][op_q[i].op.mdp_ssn];
    end

    always_comb begin
        for (int i = 0; i < N; i++) begin
            both_back[i] = st_q[i] == S_WAIT && gotrd_q[i] && gotfw_q[i] && !fwout_q[i] && !rdout_q[i];
            again[i]     = both_back[i] && !rdfault_q[i] && (rdretry_q[i] || fw_q[i].wait_unknown || early_q[i]);
            half[i]      = both_back[i] && !rdfault_q[i] && !again[i] && split_q[i] && !part_q[i];
        end
    end

    // killed load : free only when nothing outside still has its slot number
    always_comb begin
        for (int i = 0; i < N; i++)
            release_[i] = dead_q[i] && st_q[i] != S_FREE && !trout_q[i] && !rdout_q[i] && !fwout_q[i] &&
                !(tv_q && int'(treq_q.tag) == i) && !(lv_q && int'(l_slot_q) == i) &&
                !(fv_q && int'(f_slot_q) == i) && !(rdv_q && int'(rreq_q.tag) == i);
    end

    // ========== New Load ==========
    always_comb begin
        free_slot = -1;
        for (int i = N - 1; i >= 0; i--) if(st_q[i] == S_FREE) free_slot = i;
    end

    assign memory_ready_o = init_done_o && free_slot >= 0;
    assign new_go         = memory_valid_i && memory_ready_o;
    assign new_s          = free_slot[1:0];
    assign new_split      = int'(memory_bits_i.va[3:0]) + (1 << int'(memory_bits_i.op.mem_size)) > 16;

    always_comb begin
        free_o = 0;
        for (int i = 0; i < N; i++) if(st_q[i] == S_FREE) free_o = free_o + 1'b1;
    end

    // ========== Translation ==========
    always_comb begin
        logic [N-1:0] want;
        for (int i = 0; i < N; i++) want[i] = st_q[i] == S_TR && !dead_q[i];
        tr_pick = oldest(want, ahead);
    end

    assign tr_go = (!tv_q || translation_ready_i) && tr_pick >= 0;
    assign tr_s  = tr_pick[1:0];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                  tv_q <= 0;
        else if(tr_go)               tv_q <= 1;
        else if(translation_ready_i) tv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)    treq_q <= '0;
        else if(tr_go) treq_q <= tr_req(op_q[tr_s], tr_byte_q[tr_s], split_q[tr_s], tr_pick);
    end

    assign translation_valid_o = tv_q;
    assign translation_bits_o  = (tv_q)? treq_q : '0;

    // answer : retry > fault > misaligned device > ok
    always_comb begin
        neo_tlb_rsp_t r;
        logic [63:0]  low;
        logic         err;
        r           = translated_bits_i;
        td_s        = r.tag[1:0];
        td_live     = translated_valid_i && !dead_q[td_s];
        td_retry    = td_live && (r.status == NEO_STATUS_RETRY || r.status == NEO_STATUS_STALE);
        err         = r.fault.valid || r.status != NEO_STATUS_OK;
        low         = op_q[td_s].va & ((64'd1 << op_q[td_s].op.mem_size) - 64'd1);
        td_fault    = td_live && !td_retry && err;
        td_misalign = td_live && !td_retry && !err && r.pma != 0 && low != 64'd0;
        td_ok       = td_live && !td_retry && !err && !td_misalign;
        td_more     = td_ok && split_q[td_s] && int'(tr_byte_q[td_s]) + 1 < (1 << int'(op_q[td_s].op.mem_size));
    end

    always_comb begin
        td_fault_bits = '0;
        if(td_misalign) begin
            td_fault_bits.valid = 1;
            td_fault_bits.cause = 4;
            td_fault_bits.tval  = op_q[td_s].va;
        end
        else begin
            td_fault_bits = translated_bits_i.fault;
            if(!translated_bits_i.fault.valid) begin
                td_fault_bits.valid = 1;
                td_fault_bits.cause = 5;
                td_fault_bits.tval  = op_q[td_s].va + 64'(tr_byte_q[td_s]);
            end
        end
    end

    // ========== Launch (load queue) ==========
    always_comb begin
        logic [N-1:0] want;
        for (int i = 0; i < N; i++) want[i] = st_q[i] == S_LAUNCH && !dead_q[i] && !blocked_s[i];
        launch_pick = oldest(want, ahead);
    end

    assign launch_taken = lv_q && launched_ready_i;
    assign launch_go    = (!lv_q || launched_ready_i) && launch_pick >= 0;
    assign launch_s     = launch_pick[1:0];

    always_comb begin
        launch_op             = op_q[launch_s];
        launch_op.pa          = (launch_second_q[launch_s])? pa2_q[launch_s] : pa_q[launch_s];
        launch_op.byte_enable = part_mask(op_q[launch_s], pa_q[launch_s], launch_second_q[launch_s]);
        launch_op.attributes  = pma_q[launch_s];
        if(launch_second_q[launch_s]) launch_op.op.id.part = 16'd2;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)               lv_q <= 0;
        else if(launch_go)        lv_q <= 1;
        else if(launched_ready_i) lv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            lreq_q   <= '0;
            l_slot_q <= 0;
        end
        else if(launch_go) begin
            lreq_q   <= launch_op;
            l_slot_q <= launch_s;
        end
    end

    assign launched_valid_o = lv_q;
    assign launched_bits_o  = (lv_q)? lreq_q : '0;

    // ========== Forward Query ==========
    // query goes before the read, so a store that leaves the buffer after it is already visible to the read
    always_comb begin
        logic [N-1:0] want;
        for (int i = 0; i < N; i++) want[i] = st_q[i] == S_FWD && !dead_q[i] && wait_q[i] == 0;
        fwd_pick = oldest(want, ahead);
    end

    assign fwd_taken = fv_q && forward_ready_i;
    assign fwd_go    = (!fv_q || forward_ready_i) && fwd_pick >= 0;
    assign fwd_s     = fwd_pick[1:0];

    always_comb begin
        fwd_req             = '0;
        fwd_req.id          = op_q[fwd_s].op.id;
        fwd_req.pa          = (part_q[fwd_s])? pa2_q[fwd_s] : {pa_q[fwd_s][55:4], 4'b0};
        fwd_req.byte_enable = part_mask(op_q[fwd_s], pa_q[fwd_s], part_q[fwd_s]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)              fv_q <= 0;
        else if(fwd_go)          fv_q <= 1;
        else if(forward_ready_i) fv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            freq_q   <= '0;
            f_slot_q <= 0;
        end
        else if(fwd_go) begin
            freq_q   <= fwd_req;
            f_slot_q <= fwd_s;
        end
    end

    assign forward_valid_o = fv_q;
    assign forward_bits_o  = (fv_q)? freq_q : '0;

    // ========== Cache Read ==========
    always_comb begin
        logic [N-1:0] want;
        for (int i = 0; i < N; i++) want[i] = st_q[i] == S_RD && !dead_q[i] && !(lv_q && int'(l_slot_q) == i);
        read_pick = oldest(want, ahead);
    end

    assign read_taken = rdv_q && read_ready_i;
    assign read_go    = (!rdv_q || read_ready_i) && read_pick >= 0;
    assign read_s     = read_pick[1:0];
    assign rreq_s     = rreq_q.tag[1:0];
    // its own query / launch still waits : this answer may miss a store
    assign read_early = read_taken && ((fv_q && f_slot_q == rreq_s && !forward_ready_i) ||
        (lv_q && l_slot_q == rreq_s && !launched_ready_i));

    // tag[24], [23:16] : L1D uses the VA hash to train its micro-tag
    always_comb begin
        read_req             = '0;
        read_req.tag         = 32'(read_pick);
        read_req.tag[24]     = 1;
        read_req.tag[23:16]  = utag_hash(part_q[read_s] ? {op_q[read_s].va[63:4], 4'b0} + 64'd16 : op_q[read_s].va);
        read_req.id          = op_q[read_s].op.id;
        read_req.pa          = (part_q[read_s])? pa2_q[read_s] : {pa_q[read_s][55:4], 4'b0};
        read_req.size        = 3'd4;
        read_req.attributes  = pma_q[read_s];
        read_req.speculative = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)           rdv_q <= 0;
        else if(read_go)      rdv_q <= 1;
        else if(read_ready_i) rdv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      rreq_q <= '0;
        else if(read_go) rreq_q <= read_req;
    end

    assign read_valid_o = rdv_q;
    assign read_bits_o  = (rdv_q)? rreq_q : '0;

    assign rr_s     = read_response_bits_i.tag[1:0];
    assign rr_fault = read_response_valid_i && read_response_bits_i.status == NEO_STATUS_FAULT;

    always_comb begin
        rr_fault_bits = read_response_bits_i.fault;
        if(!read_response_bits_i.fault.valid) begin
            rr_fault_bits.valid = 1;
            rr_fault_bits.cause = 5;
            rr_fault_bits.tval  = op_q[rr_s].va;
        end
    end

    // ========== Result ==========
    always_comb begin
        res_pick = -1;
        for (int i = N - 1; i >= 0; i--) if(st_q[i] == S_RES) res_pick = i;
    end

    // killed on this edge : do not load it, flush ack already saw the empty register (2026-12-17 fix)
    assign res_free = (!rsv_q || result_ready_i) && res_pick >= 0;
    assign res_s    = res_pick[1:0];
    assign res_go   = res_free && !dead_q[res_s] && !killed_s[res_s];

    always_comb begin
        res_merged = (gotfw_q[res_s])? merge_bytes(rd_q[res_s], fw_q[res_s]) : rd_q[res_s];
        res_both   = {res_merged, first_q[res_s]} >> (8 * int'(op_q[res_s].va[3:0]));
    end

    always_comb begin
        logic [63:0] data;
        if(split_q[res_s]) data = extend(op_q[res_s], 56'b0, res_both[127:0]);
        else               data = extend(op_q[res_s], pa_q[res_s], res_merged);
        if(fault_q[res_s].valid) res_next = make_result(op_q[res_s], NEO_STATUS_FAULT, 64'b0, fault_q[res_s]);
        else if(mmdev_q[res_s])  res_next = make_result(op_q[res_s], NEO_STATUS_RETRY, 64'b0, neo_fault_t'('0));
        else                     res_next = make_result(op_q[res_s], NEO_STATUS_OK, data, neo_fault_t'('0));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)             rsv_q <= 0;
        else if(res_go)         rsv_q <= 1;
        else if(result_ready_i) rsv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)     res_q <= '0;
        else if(res_go) res_q <= res_next;
    end

    assign result_valid_o = rsv_q;
    assign result_bits_o  = (rsv_q)? res_q : '0;

    // ========== Device Candidate ==========
    always_comb begin
        dev_pick = -1;
        for (int i = N - 1; i >= 0; i--) if(st_q[i] == S_DEV) dev_pick = i;
    end

    assign dev_free = (!dvv_q || device_candidate_ready_i) && dev_pick >= 0;
    assign dev_s    = dev_pick[1:0];
    assign dev_go   = dev_free && !dead_q[dev_s] && !killed_s[dev_s];

    always_comb begin
        dev_op             = op_q[dev_s];
        dev_op.pa          = pa_q[dev_s];
        dev_op.attributes  = pma_q[dev_s];
        dev_op.byte_enable = mask_of(op_q[dev_s], pa_q[dev_s]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                       dvv_q <= 0;
        else if(dev_go)                   dvv_q <= 1;
        else if(device_candidate_ready_i) dvv_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)     dev_q <= '0;
        else if(dev_go) dev_q <= dev_op;
    end

    assign device_candidate_valid_o = dvv_q;
    assign device_candidate_bits_o  = (dvv_q)? dev_q : '0;

    // ========== State ==========
    // TR -> TRW -> LAUNCH -> LAUNCHW -> FWD -> FWDW -> RD -> WAIT -> RES. Later one wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) st_q[i] <= S_FREE;
        else begin
            if(new_go) st_q[new_s] <= (memory_bits_i.fault.valid)? S_RES : S_TR;
            // translation
            if(tr_go)                           st_q[tr_s] <= S_TRW;
            if(td_retry || td_more)             st_q[td_s] <= S_TR;
            else if(td_fault || td_misalign)    st_q[td_s] <= S_RES;
            else if(td_ok && translated_bits_i.pma == 0) st_q[td_s] <= S_LAUNCH;
            else if(td_ok)                      st_q[td_s] <= (op_q[td_s].op.mdp_mr == 2'd2)? S_RES : S_DEV;
            // load queue, forward, read
            if(launch_taken && st_q[l_slot_q] == S_LAUNCHW)
                st_q[l_slot_q] <= (split_q[l_slot_q] && !launch_second_q[l_slot_q])? S_LAUNCH : S_FWD;
            if(launch_go)                             st_q[launch_s] <= S_LAUNCHW;
            if(fwd_taken && st_q[f_slot_q] == S_FWDW) st_q[f_slot_q] <= S_RD;
            if(fwd_go)                                st_q[fwd_s]    <= S_FWDW;
            if(read_go)                               st_q[read_s]   <= S_WAIT;
            // finish
            for (int i = 0; i < N; i++) begin
                if(both_back[i]) st_q[i] <= (again[i] || half[i])? S_FWD : S_RES;
                if(release_[i])  st_q[i] <= S_FREE;
            end
            if(res_free) st_q[res_s] <= S_FREE;
            if(dev_free) st_q[dev_s] <= S_FREE;
        end
    end

    // ========== Slot Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) begin
                op_q[i]    <= '0;
                split_q[i] <= 0;
                pred_q[i]  <= 0;
            end
        else if(new_go) begin
            op_q[new_s]    <= memory_bits_i;
            split_q[new_s] <= new_split;
            pred_q[new_s]  <= memory_bits_i.op.mdp_wait;
        end
    end

    // killed : keep the slot, wait for the outside answers
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) dead_q[i] <= 0;
        else begin
            for (int i = 0; i < N; i++) if(st_q[i] != S_FREE && killed_s[i]) dead_q[i] <= 1;
            if(new_go) dead_q[new_s] <= killed_harts(memory_bits_i.op.id.arch, ctrl_flush_i, ctrl_flush_valid_i);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) hold_q[i] <= 0;
        else begin
            if(new_go) hold_q[new_s] <= 0;
            for (int i = 0; i < N; i++)
                if(blocked_s[i] && st_q[i] inside {S_TR, S_TRW, S_LAUNCH}) hold_q[i] <= hold_q[i] + 1'b1;
        end
    end

    // read fault is the last one
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) fault_q[i] <= '0;
        else begin
            if(new_go)                  fault_q[new_s] <= memory_bits_i.fault;
            if(td_fault || td_misalign) fault_q[td_s]  <= td_fault_bits;
            if(rr_fault)                fault_q[rr_s]  <= rr_fault_bits;
        end
    end

    // ========== Address Registers ==========
    // split load : translate byte by byte, pa = first byte, pa2 = first byte of the next chunk
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) pa_q[i] <= '0;
        else begin
            if(new_go && memory_bits_i.fault.valid) pa_q[new_s] <= memory_bits_i.pa;
            if(td_ok && tr_byte_q[td_s] == 0)       pa_q[td_s]  <= translated_bits_i.pa;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) pma_q[i] <= 0;
        else if(td_ok && tr_byte_q[td_s] == 0) pma_q[td_s] <= translated_bits_i.pma;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) pa2_q[i] <= 0;
        else if(td_ok && split_q[td_s] && int'(tr_byte_q[td_s]) == 16 - int'(op_q[td_s].va[3:0]))
            pa2_q[td_s] <= translated_bits_i.pa;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) tr_byte_q[i] <= 0;
        else begin
            if(new_go)       tr_byte_q[new_s] <= 0;
            if(td_retry)     tr_byte_q[td_s]  <= 0;
            else if(td_more) tr_byte_q[td_s]  <= tr_byte_q[td_s] + 1'b1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) mmdev_q[i] <= 0;
        else begin
            if(new_go)            mmdev_q[new_s] <= 0;
            if(td_ok && !td_more) mmdev_q[td_s]  <= translated_bits_i.pma != 0 && op_q[td_s].op.mdp_mr == 2'd2;
        end
    end

    // ========== Split Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) launch_second_q[i] <= 0;
        else begin
            if(new_go) launch_second_q[new_s] <= 0;
            if(launch_taken && st_q[l_slot_q] == S_LAUNCHW && split_q[l_slot_q]) launch_second_q[l_slot_q] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) part_q[i] <= 0;
        else begin
            if(new_go) part_q[new_s] <= 0;
            for (int i = 0; i < N; i++) if(half[i]) part_q[i] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) first_q[i] <= 0;
        else
            for (int i = 0; i < N; i++) if(half[i]) first_q[i] <= merge_bytes(rd_q[i], fw_q[i]);
    end

    // ========== Outside Flags ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) trout_q[i] <= 0;
        else begin
            if(new_go)             trout_q[new_s] <= 0;
            if(tr_go)              trout_q[tr_s]  <= 1;
            if(translated_valid_i) trout_q[td_s]  <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) rdout_q[i] <= 0;
        else begin
            if(new_go)                rdout_q[new_s]  <= 0;
            if(read_go)               rdout_q[read_s] <= 1;
            if(read_response_valid_i) rdout_q[rr_s]   <= 0;
        end
    end

    // forward answer has no slot number, compare the id
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) fwout_q[i] <= 0;
        else begin
            if(new_go)    fwout_q[new_s]    <= 0;
            if(fwd_taken) fwout_q[f_slot_q] <= 1;
            for (int i = 0; i < N; i++)
                if(forwarded_valid_i && fwout_q[i] && op_q[i].op.id == forwarded_bits_i.id) fwout_q[i] <= 0;
        end
    end

    // ========== Answer Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) fw_q[i] <= '0;
        else
            for (int i = 0; i < N; i++)
                if(forwarded_valid_i && fwout_q[i] && op_q[i].op.id == forwarded_bits_i.id) fw_q[i] <= forwarded_bits_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) gotfw_q[i] <= 0;
        else begin
            if(new_go) gotfw_q[new_s] <= 0;
            if(fwd_go) gotfw_q[fwd_s] <= 0;
            for (int i = 0; i < N; i++)
                if(forwarded_valid_i && fwout_q[i] && op_q[i].op.id == forwarded_bits_i.id) gotfw_q[i] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) rd_q[i] <= '0;
        else if(read_response_valid_i) rd_q[rr_s] <= read_response_bits_i.data;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) gotrd_q[i] <= 0;
        else begin
            if(new_go)                gotrd_q[new_s] <= 0;
            if(fwd_go)                gotrd_q[fwd_s] <= 0;
            if(read_response_valid_i) gotrd_q[rr_s]  <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) begin
                rdfault_q[i] <= 0;
                rdretry_q[i] <= 0;
            end
        else begin
            if(fwd_go) begin
                rdfault_q[fwd_s] <= 0;
                rdretry_q[fwd_s] <= 0;
            end
            if(read_response_valid_i) begin
                rdfault_q[rr_s] <= rr_fault;
                rdretry_q[rr_s] <= read_response_bits_i.status
                    inside {NEO_STATUS_RETRY, NEO_STATUS_STALE, NEO_STATUS_CANCELED};
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) early_q[i] <= 0;
        else begin
            if(fwd_go)     early_q[fwd_s]  <= 0;
            if(read_early) early_q[rreq_s] <= 1;
        end
    end

    // store data unknown : ask again soon, else wait longer
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < N; i++) wait_q[i] <= 0;
        else begin
            if(new_go) wait_q[new_s] <= 0;
            for (int i = 0; i < N; i++) begin
                if(again[i])            wait_q[i] <= (fw_q[i].wait_unknown && !rdretry_q[i])? 3'd1 : 3'd4;
                else if(wait_q[i] != 0) wait_q[i] <= wait_q[i] - 3'd1;
            end
        end
    end

    // ========== Youngest Load ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            young_valid_o[h] = 0;
            young_op_o[h]    = '0;
            for (int i = 0; i < N; i++)
                if(st_q[i] != S_FREE && !dead_q[i] && op_q[i].op.id.arch.hart == 2'(h) && !killed_s[i] &&
                   (!young_valid_o[h] || seq_younger(op_q[i].op.id.arch.seq, young_op_o[h].op.id.arch.seq))) begin
                    young_valid_o[h] = 1;
                    young_op_o[h]    = op_q[i];
                end
        end
    end

    // ========== Init / Quiesce / Flush ==========
    always_comb begin
        off_v[0] = tv_q;
        off_v[1] = lv_q;
        off_v[2] = fv_q;
        off_v[3] = rdv_q;
        off_v[4] = rsv_q;
        off_v[5] = dvv_q;
        off_h[0] = treq_q.hart;
        off_h[1] = lreq_q.op.id.arch.hart;
        off_h[2] = freq_q.id.arch.hart;
        off_h[3] = rreq_q.id.arch.hart;
        off_h[4] = res_q.id.arch.hart;
        off_h[5] = dev_q.op.id.arch.hart;
    end

    always_comb begin
        busy_h = '0;
        for (int i = 0; i < N; i++) if(st_q[i] != S_FREE) busy_h[op_q[i].op.id.arch.hart] = 1;
        for (int o = 0; o < 6; o++) if(off_v[o]) busy_h[off_h[o]] = 1;
    end

    // no flush ack while an output register still has this hart
    always_comb begin
        blocked_h = '0;
        for (int o = 0; o < 6; o++) if(off_v[o] && ctrl_flush_valid_i[off_h[o]]) blocked_h[off_h[o]] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy_h;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked_h),
        .ack_o     (ctrl_flush_ack_o)
    );
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_load_pipe_checks.svh"
`endif
`endif

endmodule
