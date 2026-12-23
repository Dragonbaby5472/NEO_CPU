// =====================================================================
// File        : neo_rob.sv
// Author      : Neo Tsai
// Description : Reorder buffer: 16 banks x 32 rows (512 slots) of head entries, per
//               hart an order queue and a 16-entry head cache that feeds commit. Slots
//               are taken from a registered allocation window by the rename
//               publication, completions are written per bank, a flush frees killed
//               slots by a sweep (or a fast tail reset when the cut entry is found).
//               NCP completion inputs: 16 from the execution complex, plus 2 when the
//               FP cluster reports its FPR-destination results directly (neo_cpu_tile,
//               NCP = 18); block TBs that leave NCP at its default use 16.
//               RETIRE_BYPASS (2026-12-07, retire latency R1): a completion written
//               into its bank also updates the head-cache copy of that entry (same
//               slot and generation) on the same edge, so the commit stage sees it
//               done one cycle earlier instead of after a head-cache refresh read of
//               the bank.
//               FIFO_BYPASS (R2): a completion that arrives at an empty input FIFO
//               competes for its bank in the same cycle and is pushed only when its
//               bank did not take it (one cycle less from the completion port to the
//               bank).
// Interface   : publish x2, completion xNCP, head windows x2 to commit, retire x2,
//               allocation window x32.
// Note        : g_completion_fifo 的 count_o 沒接
// =====================================================================
module neo_rob #(parameter int NCP = 16) (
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

    // ========== Publish / Complete / Retire ==========
    input  logic                                         publish_valid_i[0:1],
    input  neo_contract_types_pkg::neo_rename_publish_t  publish_bits_i[0:1],
    input  logic                                         complete_valid_i[0:NCP-1],
    input  neo_contract_types_pkg::neo_completion_t      complete_bits_i[0:NCP-1],
    output logic                                         complete_ready_o[0:NCP-1],
    output neo_contract_types_pkg::neo_head_window_t     heads_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // allocation window: the first two free rows of each bank (index k*16+bank), registered; rename takes slots from it
    // and the publication that carries them is the allocation
    output neo_contract_types_pkg::neo_rob_slot_t        window_o[0:31]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int CW = $bits(neo_completion_t);
    localparam int CPW = $clog2(NCP);
    typedef struct packed {
        logic [8:0]  slot;
        logic [15:0] generation;
    } order_ref_t;

    // ========== Storage ==========
    //slot = {row 5b, bank 4b}
    // Sixteen independent 32-row metadata banks: one completion update and two
    // explicit head-cache reads per bank, rather than a centralized 512-entry CAM.
    neo_head_entry_t      entry_q[0:15][0:31];
    logic [31:0]          free_q[0:15];
    logic [31:0]          free_d[0:15];
    logic [31:0]          published_q[0:15];
    logic [31:0]          published_d[0:15];
    logic [15:0]          generation_q[0:15][0:31];         //next gen per slot
    // A mispredicted branch completes before its recovery cut is installed: it is not done until both happened (in
    // either order), so nothing younger can retire on the wrong path. wait: its completion arrived; cut: a flush with
    // this entry as its cut is (or was) visible.
    logic [31:0]          rw_wait_q[0:15];
    logic [31:0]          rw_cut_q[0:15];
    // Fast flush: each slot's position in its hart's order queue. In the first flush cycle the cut instruction's position
    // sets the hart's tail and count; the sweep then only frees the killed slots, and a new path (younger than the
    // fence) may publish meanwhile. Without a usable cut entry the sweep finalizes the tail as before.
    logic [8:0]           pos_q[0:15][0:31];
    logic [NEO_HARTS-1:0] fast_q;
    logic [NEO_HARTS-1:0] fast_d;

    // ========== Order Queue ==========
    order_ref_t           order_q[0:NEO_HARTS-1][0:7][0:63];
    logic [8:0]           head_q[0:NEO_HARTS-1];            //order queue ptr
    logic [8:0]           tail_q[0:NEO_HARTS-1];
    logic [8:0]           head_d[0:NEO_HARTS-1];
    logic [8:0]           tail_d[0:NEO_HARTS-1];
    logic [9:0]           count_q[0:NEO_HARTS-1];           //0~512
    logic [9:0]           count_d[0:NEO_HARTS-1];
    logic [8:0]           tail_base[0:NEO_HARTS-1];         //before publish
    logic [9:0]           count_base[0:NEO_HARTS-1];

    // ========== Window ==========
    neo_rob_slot_t        window_q[0:31];
    neo_rob_slot_t        window_d[0:31];
    logic [31:0]          taken[0:15];
    logic [31:0]          avail[0:15];

    // ========== Publish ==========
    logic                 pub_fire[0:1];
    logic [1:0]           pub_hart[0:1];
    logic [3:0]           pub_bank[0:1][0:3];
    logic [4:0]           pub_row[0:1][0:3];
    logic                 pub_hit[0:1][0:3];                //this uop is written
    int                   pub_offset[0:1];                  //lane 1 goes after lane 0
    logic [8:0]           pub_pos[0:1][0:3];

    // ========== Completion ==========
    logic                 complete_valid[0:NCP-1];
    logic                 complete_ready[0:NCP-1];
    logic                 complete_space[0:NCP-1];
    neo_completion_t      completion[0:NCP-1];
    logic [CW-1:0]        complete_data[0:NCP-1];
    logic [CPW-1:0]       complete_rr_q[0:15];
    int                   selected_completion[0:15];        //-1 = none
    // per bank: the completion applied this cycle (bw_v), its row, generation and done value
    logic                 bw_v[0:15];
    logic [4:0]           bw_row[0:15];
    logic [15:0]          bw_gen[0:15];
    logic                 bw_done[0:15];
    logic                 bw_kill[0:15];
    logic                 bw_redirect[0:15];                //mispredict, must wait its cut
    neo_completion_t      bw_c[0:15];
    logic [6:0]           completion_live_q[0:NEO_HARTS-1]; //completion still in fifo
    logic [6:0]           completion_live_d[0:NEO_HARTS-1];

    // ========== Head Cache ==========
    neo_head_entry_t      cache_q[0:NEO_HARTS-1][0:15];
    logic [15:0]          cache_valid_q[0:NEO_HARTS-1];
    order_ref_t           requested_ref[0:NEO_HARTS-1][0:15];
    logic                 cache_same[0:NEO_HARTS-1][0:15];  //cache holds the wanted entry
    logic                 cache_need[0:NEO_HARTS-1][0:15];  //read it (again)
    logic                 cache_write[0:NEO_HARTS-1][0:15];
    neo_head_entry_t      cache_data[0:NEO_HARTS-1][0:15];
    int                   shift[0:NEO_HARTS-1];             //how many retired
    logic                 next_v[0:NEO_HARTS-1][0:15];      //after shift
    neo_head_entry_t      next_e[0:NEO_HARTS-1][0:15];
    logic                 next_done[0:NEO_HARTS-1][0:15];   //completion hits it now
    logic [1:0]           head_rr_q[0:15];
    logic [3:0]           head_local_rr_q[0:15][0:NEO_HARTS-1];
    int                   head_last_local[0:15][0:NEO_HARTS-1];
    int                   local_choice[0:15][0:NEO_HARTS-1][0:1];
    int                   refill_h[0:15][0:1];              //-1 = none
    int                   refill_k[0:15][0:1];

    // ========== Flush / Retire ==========
    logic                 cut_hit[0:NEO_HARTS-1];
    logic [3:0]           cut_b[0:NEO_HARTS-1];
    logic [4:0]           cut_r[0:NEO_HARTS-1];
    logic [8:0]           cut_dist[0:NEO_HARTS-1];          //cut to head
    logic [8:0]           head_slot[0:NEO_HARTS-1];
    logic                 fast_try[0:NEO_HARTS-1];          //first flush cycle
    logic                 fast_cut[0:NEO_HARTS-1];          //cut entry is in the queue
    logic                 fast_empty[0:NEO_HARTS-1];        //cut is already retired, kill all
    logic                 retire_ok[0:NEO_HARTS-1];
    logic                 sweep_q[0:NEO_HARTS-1];
    logic [3:0]           sweep_phase_q[0:NEO_HARTS-1];
    logic                 sweep_start[0:NEO_HARTS-1];
    logic                 sweep_run[0:NEO_HARTS-1];
    logic                 sweep_end[0:NEO_HARTS-1];
    logic                 sweep_fix[0:NEO_HARTS-1];         //no fast flush, tail is fixed here
    logic [31:0]          sweep_kill[0:NEO_HARTS-1][0:15];
    logic [6:0]           removed_q[0:NEO_HARTS-1][0:15];
    logic [9:0]           removed_total[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] ack_q;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );
    assign ctrl_flush_ack_o = ack_q;

    // ========== Helpers ==========
    // the bank update a completion makes (shared by the bank write and the head-cache bypass)
    function automatic neo_head_entry_t apply_completion(input neo_head_entry_t e, input neo_completion_t c,
                                                         input logic done_v);
        neo_head_entry_t x;
        x = e;
        if(c.kind == NEO_COMPLETION_KIND_PREPARED && c.status == NEO_STATUS_OK) begin
            x.head_ready = c.head_ready;
            x.needs_head = e.needs_head || c.needs_head;
            if(c.needs_head) x.head_op = c.head_operation;
        end
        if(c.kind == NEO_COMPLETION_KIND_TERMINAL && c.status inside {NEO_STATUS_OK, NEO_STATUS_FAULT}) begin
            x.done   = done_v;
            x.fault  = c.fault;
            x.fflags = c.fflags;
            x.vxsat  = c.vxsat;
            if(c.next_pc_valid) begin
                x.next_pc         = c.next_pc;
                x.predictor.taken = c.branch_taken;
            end
            x.vector_state_valid = c.vector_state_valid;
            x.vstart             = c.vstart;
            x.update_vl          = c.update_vl;
            x.new_vl             = c.new_vl;
        end
        return x;
    endfunction

    function automatic neo_head_op_t operation(input neo_uop_t op);
        case (op.fu)
            NEO_FU_STA, NEO_FU_STD: return NEO_HEAD_OP_STORE;
            NEO_FU_AMO: return NEO_HEAD_OP_AMO;
            NEO_FU_FENCE: return (op.insn[14:12] == 1)? NEO_HEAD_OP_FENCE_I : NEO_HEAD_OP_FENCE;
            NEO_FU_SYSTEM: begin
                if(op.insn == 32'h10500073) return NEO_HEAD_OP_WFI;
                if(op.insn[31:20] inside {12'h302, 12'h102, 12'h202}) return NEO_HEAD_OP_XRET;
                if(op.insn[31:25] inside {7'h09, 7'h0b, 7'h11, 7'h31}) return NEO_HEAD_OP_SFENCE;
                return NEO_HEAD_OP_CSR; // 7'h0c too: Svinval ordering, not WFI
            end
            default: return NEO_HEAD_OP_CSR;
        endcase
    endfunction

    //entry of a new uop
    function automatic neo_head_entry_t new_entry(input neo_uop_t op, input neo_fault_t fault, input logic eliminated);
        neo_head_entry_t e;
        e                         = '0;
        e.id                      = op.id.arch;
        e.pc                      = op.pc;
        e.next_pc                 = op.pc + {61'b0, op.length_bytes};
        e.predictor.history_token = op.history_token;
        e.predictor.branch        = op.fu == NEO_FU_BR;
        e.predictor.kind          = neo_predictor_pkg::branch_kind(op.insn, op.length_bytes);
        e.needs_head              = op.head_only;
        e.head_op                 = operation(op);
        e.fault                   = fault;
        e.done                    = fault.valid || eliminated;
        return e;
    endfunction

    // A publish is taken while its hart is not flushing, or, after a fast flush reset its tail, when it is a new path.
    function automatic logic publish_ok(input int p);
        logic [1:0] h;
        h = publish_bits_i[p].uops[0].id.arch.hart;
        return !ctrl_flush_valid_i[h] ||
            (fast_q[h] && !killed(publish_bits_i[p].uops[0].id.arch, ctrl_flush_i[h], 1'b1));
    endfunction

    function automatic logic cut_now(input logic [1:0] h, input logic [3:0] b, input logic [4:0] r);
        return cut_hit[h] && cut_b[h] == b && cut_r[h] == r;
    endfunction

    // ========== Publish ==========
    // A publication allocates the ROB slots it carries (taken from the window)
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            pub_hart[p] = publish_bits_i[p].uops[0].id.arch.hart;
            pub_fire[p] = publish_valid_i[p] && publish_ok(p);
        end
    end

    always_comb begin
        pub_offset[0] = 0;
        pub_offset[1] = (pub_fire[0] && pub_hart[0] == pub_hart[1])? int'(publish_bits_i[0].count) : 0;
    end

    always_comb begin
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                pub_hit[p][n]  = pub_fire[p] && n < int'(publish_bits_i[p].count);
                pub_bank[p][n] = publish_bits_i[p].uops[n].id.arch.rob_slot[3:0];
                pub_row[p][n]  = publish_bits_i[p].uops[n].id.arch.rob_slot[8:4];
                pub_pos[p][n]  = 9'((int'(tail_q[pub_hart[p]]) + pub_offset[p] + n) % 512);
            end
    end

    // ========== Completion FIFO ==========
    for (genvar p = 0; p < NCP; p++) begin : g_completion_fifo
        logic            fifo_v;
        logic            direct;
        neo_completion_t fifo_c;
        neo_rv_fifo #(
            .WIDTH (CW),
            .DEPTH (4)
        ) u_fifo (
            .clk_i,
            .rst_ni,
            .push_valid_i (complete_valid_i[p] && init_done_o && !(direct && complete_ready[p])),
            .push_ready_o (complete_space[p]),
            .push_bits_i  (complete_bits_i[p]),
            .pop_valid_o  (fifo_v),
            .pop_ready_i  (complete_ready[p] && !direct),
            .pop_bits_o   (complete_data[p]),
            .count_o      () //not use
        );
        assign fifo_c              = neo_completion_t'(complete_data[p]);
        // the input itself is the FIFO head while the FIFO is empty
        assign direct              = !fifo_v && complete_valid_i[p] && init_done_o && complete_space[p];
        assign complete_valid[p]   = fifo_v || direct;
        assign completion[p]       = (direct)? complete_bits_i[p] : fifo_c;
        assign complete_ready_o[p] = init_done_o && complete_space[p];
    end

    // ========== Completion Pick ==========
    //one per bank, rr
    always_comb begin
        int p;
        for (int b = 0; b < 16; b++) begin
            selected_completion[b] = -1;
            for (int off = 0; off < NCP; off++) begin
                p = (int'(complete_rr_q[b]) + off) % NCP;
                if(selected_completion[b] < 0 && complete_valid[p[CPW-1:0]] &&
                   completion[p[CPW-1:0]].id.arch.rob_slot[3:0] == 4'(b)) selected_completion[b] = p;
            end
        end
    end

    always_comb begin
        for (int p = 0; p < NCP; p++) complete_ready[p] = 0;
        for (int b = 0; b < 16; b++) if(selected_completion[b] >= 0) complete_ready[selected_completion[b][CPW-1:0]] = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int b = 0; b < 16; b++) complete_rr_q[b] <= 0;
        else
            for (int b = 0; b < 16; b++)
                if(selected_completion[b] >= 0) complete_rr_q[b] <= CPW'((selected_completion[b] + 1) % NCP);
    end

    // ========== Completion Check ==========
    always_comb begin
        for (int b = 0; b < 16; b++) begin
            bw_c[b]   = (selected_completion[b] >= 0)? completion[selected_completion[b][CPW-1:0]] : '0;
            bw_row[b] = bw_c[b].id.arch.rob_slot[8:4];
            bw_gen[b] = bw_c[b].id.arch.rob_gen;
        end
    end

    always_comb begin
        for (int b = 0; b < 16; b++) begin
            bw_kill[b] = killed(bw_c[b].id.arch, ctrl_flush_i[bw_c[b].id.arch.hart], ctrl_flush_valid_i[bw_c[b].id.arch.hart]);
            bw_v[b]    = selected_completion[b] >= 0 && published_q[b][bw_row[b]] &&
                entry_q[b][bw_row[b]].id == bw_c[b].id.arch && !entry_q[b][bw_row[b]].done && !bw_kill[b];
        end
    end

    always_comb begin
        for (int b = 0; b < 16; b++) begin
            bw_redirect[b] = bw_c[b].redirect_wait && bw_c[b].status == NEO_STATUS_OK;
            bw_done[b]     = selected_completion[b] >= 0 && (!bw_redirect[b] || rw_cut_q[b][bw_row[b]] ||
                             cut_now(bw_c[b].id.arch.hart, 4'(b), bw_row[b]));
        end
    end

    //for quiesce
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            completion_live_d[h] = completion_live_q[h];
            for (int p = 0; p < NCP; p++) begin
                if(complete_valid_i[p] && complete_ready_o[p] && init_done_o && complete_bits_i[p].id.arch.hart == 2'(h))
                    completion_live_d[h]++;
                if(complete_valid[p] && complete_ready[p] && completion[p].id.arch.hart == 2'(h)) completion_live_d[h]--;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) completion_live_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) completion_live_q[h] <= completion_live_d[h];
    end

    // ========== Flush Cut ==========
    // the entry at a visible flush's cut slot is that cut instruction
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            cut_b[h]   = ctrl_flush_i[h].cut_slot[3:0];
            cut_r[h]   = ctrl_flush_i[h].cut_slot[8:4];
            cut_hit[h] = ctrl_flush_valid_i[h] && published_q[cut_b[h]][cut_r[h]] &&
                entry_q[cut_b[h]][cut_r[h]].id.hart == 2'(h) &&
                entry_q[cut_b[h]][cut_r[h]].id.seq == ctrl_flush_i[h].cut_seq;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            cut_dist[h]  = pos_q[cut_b[h]][cut_r[h]] - head_q[h];
            head_slot[h] = order_q[h][head_q[h][2:0]][head_q[h][8:3]].slot;
        end
    end

    // fast_empty: the cut already retired (an interrupt taken after the last retired instruction while the
    // head was not ready): every entry is younger, so all are killed and the tail returns to the head.
    // Without this, the slow sweep would drop the new path's first publications (rename reopens
    // during the flush); the sweep still frees the killed slots.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            fast_try[h]   = ctrl_flush_valid_i[h] && !ack_q[h] && !sweep_q[h] && !fast_q[h] && ctrl_flush_i[h].fence_valid;
            fast_cut[h]   = fast_try[h] && cut_hit[h] && 10'(cut_dist[h]) < count_q[h];
            fast_empty[h] = fast_try[h] && !fast_cut[h] && !ctrl_flush_i[h].kill_equal &&
                (count_q[h] == 0 || seq_younger(entry_q[head_slot[h][3:0]][head_slot[h][8:4]].id.seq, ctrl_flush_i[h].cut_seq));
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) fast_d[h] = ctrl_flush_valid_i[h] && (fast_q[h] || fast_cut[h] || fast_empty[h]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) fast_q <= 0;
        else        fast_q <= fast_d;
    end

    // ========== Sweep ==========
    // Eight entries per bank and phase: four phases cover the 32 entries of a bank (was 4 x 8 phases).
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            sweep_start[h] = ctrl_flush_valid_i[h] && !ack_q[h] && !sweep_q[h];
            sweep_run[h]   = sweep_q[h] && sweep_phase_q[h] < 4;
            sweep_end[h]   = sweep_q[h] && sweep_phase_q[h] >= 4;
            sweep_fix[h]   = sweep_q[h] && sweep_phase_q[h] == 4 && !fast_q[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int b = 0; b < 16; b++)
                for (int r = 0; r < 32; r++)
                    sweep_kill[h][b][r] = sweep_run[h] && int'(sweep_phase_q[h]) == r / 8 && published_q[b][r] &&
                        killed(entry_q[b][r].id, ctrl_flush_i[h], 1'(1));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) sweep_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(sweep_start[h])    sweep_q[h] <= 1;
                else if(sweep_end[h]) sweep_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) sweep_phase_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(sweep_start[h])    sweep_phase_q[h] <= 0;
                else if(sweep_run[h]) sweep_phase_q[h] <= sweep_phase_q[h] + 1'b1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ack_q <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(sweep_end[h])                ack_q[h] <= 1;
                else if(!ctrl_flush_valid_i[h]) ack_q[h] <= 0;
            end
    end

    //how many are killed, add up
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int b = 0; b < 16; b++) removed_q[h][b] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int b = 0; b < 16; b++) begin
                    if(sweep_start[h])    removed_q[h][b] <= 0;
                    else if(sweep_run[h]) removed_q[h][b] <= removed_q[h][b] + 7'($countones(sweep_kill[h][b]));
                end
    end

    always_comb begin
        logic [9:0] tree[1:31];
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int b = 0; b < 16; b++) tree[16+b] = {3'b0, removed_q[h][b]};
            for (int n = 15; n > 0; n--) tree[n] = tree[2*n] + tree[2*n+1];
            removed_total[h] = tree[1];
        end
    end

    // ========== Head / Tail / Count ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            retire_ok[h] = retire_valid_i[h] && !ctrl_flush_valid_i[h] && !sweep_q[h];
            head_d[h]    = (retire_ok[h])? head_q[h] + 9'(retire_bits_i[h].count) : head_q[h];
        end
    end

    //only one of them happens
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(fast_cut[h])             count_base[h] = 10'(cut_dist[h]) + 10'(!ctrl_flush_i[h].kill_equal);
            else if(fast_empty[h])      count_base[h] = 0;
            else if(retire_ok[h])       count_base[h] = count_q[h] - 10'(retire_bits_i[h].count);
            else if(sweep_fix[h])       count_base[h] = count_q[h] - removed_total[h];
            else                        count_base[h] = count_q[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(fast_cut[h])             tail_base[h] = head_q[h] + 9'(cut_dist[h]) + 9'(!ctrl_flush_i[h].kill_equal);
            else if(fast_empty[h])      tail_base[h] = head_q[h];
            else if(sweep_fix[h])       tail_base[h] = tail_q[h] - 9'(removed_total[h]);
            else                        tail_base[h] = tail_q[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            count_d[h] = count_base[h];
            tail_d[h]  = tail_base[h];
            for (int p = 0; p < 2; p++)
                if(pub_fire[p] && pub_hart[p] == 2'(h)) begin
                    count_d[h] += 10'(publish_bits_i[p].count);
                    tail_d[h]  += 9'(publish_bits_i[p].count);
                end
        end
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
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) count_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) count_q[h] <= count_d[h];
    end

    // ========== Free / Published ==========
    //publish is last, it wins
    always_comb begin
        for (int b = 0; b < 16; b++) begin
            free_d[b]      = free_q[b];
            published_d[b] = published_q[b];
        end
        for (int h = 0; h < NEO_HARTS; h++)
            for (int n = 0; n < 8; n++)
                if(retire_ok[h] && n < int'(retire_bits_i[h].count)) begin
                    free_d[retire_bits_i[h].id[n].rob_slot[3:0]][retire_bits_i[h].id[n].rob_slot[8:4]]      = 1;
                    published_d[retire_bits_i[h].id[n].rob_slot[3:0]][retire_bits_i[h].id[n].rob_slot[8:4]] = 0;
                end
        for (int h = 0; h < NEO_HARTS; h++)
            for (int b = 0; b < 16; b++) begin
                free_d[b]      |= sweep_kill[h][b];
                published_d[b] &= ~sweep_kill[h][b];
            end
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                if(pub_hit[p][n]) begin
                    free_d[pub_bank[p][n]][pub_row[p][n]]      = 0;
                    published_d[pub_bank[p][n]][pub_row[p][n]] = 1;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int b = 0; b < 16; b++) free_q[b] <= '1;
        else        for (int b = 0; b < 16; b++) free_q[b] <= free_d[b];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int b = 0; b < 16; b++) published_q[b] <= '0;
        else        for (int b = 0; b < 16; b++) published_q[b] <= published_d[b];
    end

    // ========== Window ==========
    // Window: the first two free rows of each bank, without this cycle's publications. Rename skips the slots it
    // took in the previous cycle (they are published in this one).
    always_comb begin
        for (int b = 0; b < 16; b++) taken[b] = 0;
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) if(pub_hit[p][n]) taken[pub_bank[p][n]][pub_row[p][n]] = 1;
    end

    always_comb begin
        for (int b = 0; b < 16; b++) avail[b] = free_q[b] & ~taken[b];
    end

    always_comb begin
        int first, second;
        for (int b = 0; b < 16; b++) begin
            first          = -1;
            second         = -1;
            window_d[b]    = '0;
            window_d[16+b] = '0;
            for (int r = 0; r < 32; r++) begin
                if(avail[b][r] && first >= 0 && second < 0) second = r;
                if(avail[b][r] && first < 0)                first  = r;
            end
            if(first >= 0)  window_d[b]    = '{valid: 1, slot: {5'(first), 4'(b)}, generation: generation_q[b][first[4:0]] + 1'b1};
            if(second >= 0) window_d[16+b] = '{valid: 1, slot: {5'(second), 4'(b)}, generation: generation_q[b][second[4:0]] + 1'b1};
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int k = 0; k < 32; k++) window_q[k] <= '0;
        else        for (int k = 0; k < 32; k++) window_q[k] <= window_d[k];
    end

    for (genvar k = 0; k < 32; k++) assign window_o[k] = (init_done_o)? window_q[k] : '0;

    // ========== Head Cache Check ==========
    always_comb begin
        int position;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 16; k++) begin
                position            = (int'(head_q[h]) + k) % 512;
                requested_ref[h][k] = order_q[h][$unsigned(3'(position%8))][$unsigned(6'(position/8))];
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 16; k++) begin
                cache_same[h][k] = cache_valid_q[h][k] && cache_q[h][k].id.rob_slot == requested_ref[h][k].slot &&
                    cache_q[h][k].id.rob_gen == requested_ref[h][k].generation;
                cache_need[h][k] = k < int'(count_q[h]) && !ctrl_flush_valid_i[h] && !sweep_q[h] &&
                    !(cache_same[h][k] && cache_q[h][k].done);
            end
    end

    //show from the oldest, stop at first miss
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            heads_o[h]      = '0;
            heads_o[h].hart = 2'(h);
            for (int k = 0; k < 8; k++)
                if(k < int'(count_q[h]) && heads_o[h].count == 4'(k) && cache_same[h][k] &&
                   !ctrl_flush_valid_i[h] && !sweep_q[h]) begin
                    heads_o[h].entry[k] = cache_q[h][k];
                    heads_o[h].count    = 4'(k + 1);
                end
        end
    end

    // ========== Head Cache Refill ==========
    // Hierarchical selectors: four independent 16-candidate local selectors,
    // then a per-hart arbiter. No 64-way dependent selection chain.
    //first two of each hart
    always_comb begin
        int local_taken, k;
        for (int b = 0; b < 16; b++)
            for (int h = 0; h < NEO_HARTS; h++) begin
                local_taken           = 0;
                local_choice[b][h][0] = -1;
                local_choice[b][h][1] = -1;
                for (int off = 0; off < 16; off++) begin
                    k = (int'(head_local_rr_q[b][h]) + off) % 16;
                    if(local_taken < 2 && cache_need[h][k[3:0]] && requested_ref[h][k[3:0]].slot[3:0] == 4'(b)) begin
                        local_choice[b][h][local_taken[0:0]] = k;
                        local_taken++;
                    end
                end
            end
    end

    //bank reads two
    always_comb begin
        int bank_taken, h;
        for (int b = 0; b < 16; b++) begin
            bank_taken = 0;
            for (int p = 0; p < 2; p++) begin
                refill_h[b][p] = -1;
                refill_k[b][p] = 0;
            end
            for (int i = 0; i < NEO_HARTS; i++) head_last_local[b][i] = -1;
            for (int off = 0; off < NEO_HARTS; off++) begin
                h = (int'(head_rr_q[b]) + off) % NEO_HARTS;
                for (int p = 0; p < 2; p++)
                    if(bank_taken < 2 && local_choice[b][h[1:0]][p] >= 0) begin
                        refill_h[b][bank_taken[0:0]] = h;
                        refill_k[b][bank_taken[0:0]] = local_choice[b][h[1:0]][p];
                        head_last_local[b][h[1:0]]   = local_choice[b][h[1:0]][p];
                        bank_taken++;
                    end
            end
        end
    end

    always_comb begin
        order_ref_t want;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 16; k++) begin
                cache_write[h][k] = 0;
                cache_data[h][k]  = '0;
            end
        for (int b = 0; b < 16; b++)
            for (int p = 0; p < 2; p++) begin
                want = requested_ref[refill_h[b][p][1:0]][refill_k[b][p][3:0]];
                if(refill_h[b][p] >= 0 && published_q[b][want.slot[8:4]] &&
                   entry_q[b][want.slot[8:4]].id.rob_gen == want.generation) begin
                    cache_write[refill_h[b][p][1:0]][refill_k[b][p][3:0]] = 1;
                    cache_data[refill_h[b][p][1:0]][refill_k[b][p][3:0]]  = entry_q[b][want.slot[8:4]];
                end
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int b = 0; b < 16; b++) head_rr_q[b] <= 0;
        else        for (int b = 0; b < 16; b++) head_rr_q[b] <= head_rr_q[b] + 1'b1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int b = 0; b < 16; b++) for (int h = 0; h < NEO_HARTS; h++) head_local_rr_q[b][h] <= 0;
        else
            for (int b = 0; b < 16; b++)
                for (int h = 0; h < NEO_HARTS; h++)
                    if(head_last_local[b][h] >= 0) head_local_rr_q[b][h] <= 4'(head_last_local[b][h] + 1);
    end

    // ========== Head Cache Update ==========
    //shift by retire count, new data first
    always_comb begin
        int source;
        for (int h = 0; h < NEO_HARTS; h++) begin
            shift[h] = (retire_valid_i[h])? int'(retire_bits_i[h].count) : 0;
            for (int k = 0; k < 16; k++) begin
                source       = k + shift[h];
                next_v[h][k] = source < 16 && (cache_write[h][source[3:0]] || cache_valid_q[h][source[3:0]]);
                next_e[h][k] = (cache_write[h][source[3:0]])? cache_data[h][source[3:0]] : cache_q[h][source[3:0]];
            end
        end
    end

    //completion comes in the same cycle, do not miss it
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 16; k++)
                next_done[h][k] = next_v[h][k] && bw_v[next_e[h][k].id.rob_slot[3:0]] &&
                    bw_row[next_e[h][k].id.rob_slot[3:0]] == next_e[h][k].id.rob_slot[8:4] &&
                    bw_gen[next_e[h][k].id.rob_slot[3:0]] == next_e[h][k].id.rob_gen;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) cache_valid_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < 16; k++) cache_valid_q[h][k] <= next_v[h][k] && !sweep_start[h];
    end

    //no reset, valid is enough
    always_ff @(posedge clk_i) begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 16; k++)
                if(rst_ni && k + shift[h] < 16)
                    cache_q[h][k] <= (next_done[h][k])? apply_completion(next_e[h][k], bw_c[next_e[h][k].id.rob_slot[3:0]],
                                                                         bw_done[next_e[h][k].id.rob_slot[3:0]]) : next_e[h][k];
    end

    // ========== Entry ==========
    //no reset, published is enough. Order: completion -> cut -> publish
    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            for (int b = 0; b < 16; b++)
                if(bw_v[b]) entry_q[b][bw_row[b]] <= apply_completion(entry_q[b][bw_row[b]], bw_c[b], bw_done[b]);
            for (int h = 0; h < NEO_HARTS; h++)
                if(cut_hit[h] && rw_wait_q[cut_b[h]][cut_r[h]]) entry_q[cut_b[h]][cut_r[h]].done <= 1;
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++)
                    if(pub_hit[p][n])
                        entry_q[pub_bank[p][n]][pub_row[p][n]] <=
                            new_entry(publish_bits_i[p].uops[n], publish_bits_i[p].fault[n], publish_bits_i[p].eliminated[n]);
        end
    end

    //completion came, cut not yet
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int b = 0; b < 16; b++) rw_wait_q[b] <= '0;
        else begin
            for (int b = 0; b < 16; b++)
                if(bw_v[b] && bw_redirect[b] && bw_c[b].kind == NEO_COMPLETION_KIND_TERMINAL) rw_wait_q[b][bw_row[b]] <= 1;
            for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) if(pub_hit[p][n]) rw_wait_q[pub_bank[p][n]][pub_row[p][n]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int b = 0; b < 16; b++) rw_cut_q[b] <= '0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++) if(cut_hit[h]) rw_cut_q[cut_b[h]][cut_r[h]] <= 1;
            for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) if(pub_hit[p][n]) rw_cut_q[pub_bank[p][n]][pub_row[p][n]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int b = 0; b < 16; b++) for (int r = 0; r < 32; r++) generation_q[b][r] <= 0;
        else
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++)
                    if(pub_hit[p][n]) generation_q[pub_bank[p][n]][pub_row[p][n]] <= publish_bits_i[p].uops[n].id.arch.rob_gen;
    end

    // ========== Order ==========
    //no reset
    always_ff @(posedge clk_i) begin
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) if(rst_ni && pub_hit[p][n]) pos_q[pub_bank[p][n]][pub_row[p][n]] <= pub_pos[p][n];
    end

    always_ff @(posedge clk_i) begin
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                if(rst_ni && pub_hit[p][n])
                    order_q[pub_hart[p]][pub_pos[p][n][2:0]][pub_pos[p][n][8:3]] <=
                        '{slot: publish_bits_i[p].uops[n].id.arch.rob_slot, generation: publish_bits_i[p].uops[n].id.arch.rob_gen};
    end

    // ========== Quiesce ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && count_q[h] == 0 && completion_live_q[h] == 0 && !sweep_q[h];
    end
`ifndef SYNTHESIS
    // ========== Checks ==========
    // The fast tail reset must agree with the sweep's count of killed entries (plus what a new path published meanwhile).
    logic [9:0] chk_old_q[0:NEO_HARTS-1];
    logic [9:0] chk_fast_q[0:NEO_HARTS-1];
    logic [9:0] chk_new_q[0:NEO_HARTS-1];
    always @(posedge clk_i)
        if(rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(fast_d[h] && !fast_q[h]) begin
                    chk_old_q[h]  <= count_q[h];
                    chk_fast_q[h] <= count_d[h];
                    chk_new_q[h]  <= 0;
                end
                else if(fast_q[h]) chk_new_q[h] <= chk_new_q[h] + (count_d[h] - count_q[h]);
                if(fast_q[h] && sweep_q[h] && sweep_phase_q[h] == 4)
                    assert (chk_old_q[h] - removed_total[h] == chk_fast_q[h])
                    else $fatal(1, "ROB fast flush: hart %0d kept %0d entries, the sweep removed %0d of %0d", h, chk_fast_q[h],
                                removed_total[h], chk_old_q[h]);
            end
`endif

`ifndef SYNTHESIS

    always @(posedge clk_i)
        if(rst_ni && init_done_o && ctrl_flush_valid_i == 0) begin
            int published_count, ordered_count;
            bit sweeping;
            published_count = 0;
            ordered_count   = 0;
            sweeping        = 0;
            for (int b = 0; b < 16; b++) begin
                assert ((free_q[b] & published_q[b]) == 0)
                else $fatal(1, "ROB published slot on free list");
                published_count += $countones(published_q[b]);
            end
            for (int h = 0; h < NEO_HARTS; h++) begin
                ordered_count += int'(count_q[h]);
                sweeping |= sweep_q[h];
            end
            if(!sweeping)
                assert (ordered_count == published_count && published_count <= 512)
                else $fatal(1, "ROB order/resource conservation");
        end
    for (genvar h = 0; h < NEO_HARTS; h++) begin
        assert property (@(posedge clk_i) disable iff (!rst_ni) count_q[h] <= 512);
        for (genvar n = 0; n < 8; n++) begin
            // A faulting vector instruction retires with its completed prefix.
            assert property (@(posedge clk_i) disable iff (!rst_ni)
                retire_valid_i[h] && n < int'(retire_bits_i[h].count) |->
                !ctrl_flush_valid_i[h] && retire_bits_i[h].count <= heads_o[h].count &&
                retire_bits_i[h].id[n] == heads_o[h].entry[n].id && heads_o[h].entry[n].done &&
                (!heads_o[h].entry[n].fault.valid ||
                 (heads_o[h].entry[n].vector_state_valid && heads_o[h].entry[n].vstart != 0)));
        end
    end
    // A publication carries slots from the window: free, with the next generation, never the same slot twice.
    for (genvar p = 0; p < 2; p++) begin
        assert property (@(posedge clk_i) disable iff (!rst_ni) publish_valid_i[p] |->
            !ctrl_flush_valid_i[publish_bits_i[p].uops[0].id.arch.hart] || fast_q[publish_bits_i[p].uops[0].id.arch.hart]);
        for (genvar n = 0; n < 4; n++) begin
            assert property (@(posedge clk_i) disable iff (!rst_ni)
                publish_valid_i[p] && n < int'(publish_bits_i[p].count) |->
                free_q[publish_bits_i[p].uops[n].id.arch.rob_slot[3:0]][publish_bits_i[p].uops[n].id.arch.rob_slot[8:4]] &&
                publish_bits_i[p].uops[n].id.arch.rob_gen ==
                    generation_q[publish_bits_i[p].uops[n].id.arch.rob_slot[3:0]][publish_bits_i[p].uops[n].id.arch.rob_slot[8:4]] + 1'b1);
            for (genvar m = 0; m < 4; m++)
                if(p == 1 || m > n)
                    assert property (@(posedge clk_i) disable iff (!rst_ni)
                        publish_valid_i[p] && publish_valid_i[0] && n < int'(publish_bits_i[p].count) &&
                        m < int'(publish_bits_i[0].count) |->
                        publish_bits_i[p].uops[n].id.arch.rob_slot != publish_bits_i[0].uops[m].id.arch.rob_slot);
        end
    end
    for (genvar p = 0; p < NCP; p++) begin
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            complete_valid_i[p] && complete_ready_o[p] |-> complete_bits_i[p].kind != NEO_COMPLETION_KIND_PART);
        // A FAULT terminal must carry its trap; without fault.valid the entry would retire as if it succeeded.
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            complete_valid_i[p] && complete_ready_o[p] && complete_bits_i[p].kind == NEO_COMPLETION_KIND_TERMINAL &&
            complete_bits_i[p].status == NEO_STATUS_FAULT |-> complete_bits_i[p].fault.valid);
    end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_rob_checks.svh"
`endif
`endif

endmodule
