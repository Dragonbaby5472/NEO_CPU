// =====================================================================
// File        : neo_fp_cluster.sv
// Author      : Neo Tsai
// Description : Scalar FP: scheduler, pipes, divider and the FPR.
//               Queues : 4 issue queues, an entry keeps its operand values.
//                        q0 FMA0, q1 FMA1, q2 FADD/MISC/DIV, q3 store data.
//                        An FMA goes to the FMA queue with more free entries.
//               Units  : 0 1 FMA, 2 FADD, 3 MISC (fixed latency), 4 divider.
//                        A pipe issues only when its result has a free slot, so a
//                        pipe never stalls.
//               A source gets its value from the first one of these:
//               1. wake ahead : the pipe tells its dst early. The source is B0 for
//                               one cycle (take pipe last stage), then B1 for one
//                               cycle (take pipe result register), then captured.
//               2. capture    : load return or divider result, same cycle.
//               3. FPR read   : producer finished before we came. RETRY = not
//                               written yet, try again or wait for the write.
//               Late add : an FMA can issue one cycle before its addend is ready,
//                          the pipe takes the addend in the multiply stage (BA).
//               Result : every unit has 8 slots. slot = FREE -> WRITE (FPR write) ->
//                        WAIT_ACK -> READY -> FREE. An OK result can be reported
//                        before the write ack comes (done_q).
//               FPR write port : 0 FMA0, 1 FMA1, 2 other units, 3 load / vector.
//                        A load may also borrow port 1 or 2 when it is idle.
//               Dependent latency : FMA/FMUL 4, FADD/FSUB/FCVT 3, MISC 2.
// Interface   : dispatch from rename (4 lanes), system inject, load returns, two
//               result lanes, store data, vector FPR read / write / ack ports.
// Note        : 12/12/20/20 是跑過 1M slice 選的大小
// =====================================================================
module neo_fp_cluster #(
    // entries of each queue: FMA0, FMA1, FADD/MISC/DIV, store data
    parameter int QS0              = 12,
    parameter int QS1              = 12,
    parameter int QS2              = 20,
    parameter int QS3              = 20
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== From Rename ==========
    input  logic                                         publish_valid_i[0:1],
    input  neo_contract_types_pkg::neo_rename_publish_t  publish_bits_i[0:1],
    // up to 4 new uops per cycle, rename counts the free entries
    input  logic                                         dispatch_valid_i[0:3],
    input  neo_contract_types_pkg::neo_uop_t             dispatch_bits_i[0:3],
    output logic [5:0]                                   dispatch_free_o,
    // free entries per class {store data, FADD/MISC/DIV, FMA}, max 63
    output logic [17:0]                                  fp_class_free_o,
    // ========== System Inject / Loads / Results / Store ==========
    input  logic                                         inject_valid_i[0:7],
    output logic                                         inject_ready_o[0:7],
    input  neo_contract_types_pkg::neo_scalar_exec_t     inject_bits_i[0:7],
    input  logic                                         load_valid_i[0:3],
    output logic                                         load_ready_o[0:3],
    input  neo_contract_types_pkg::neo_result_t          load_bits_i[0:3],
    output logic                                         result_valid_o[0:1],
    input  logic                                         result_ready_i[0:1],
    output neo_contract_types_pkg::neo_result_t          result_bits_o[0:1],
    output logic                                         store_valid_o,
    input  logic                                         store_ready_i,
    output neo_contract_types_pkg::neo_mem_op_t          store_bits_o,
    // ========== Vector Unit FPR Access ==========
    input  logic                                         vread_valid_i[0:5],
    input  neo_contract_types_pkg::neo_rf_read_req_t     vread_bits_i[0:5],
    output logic                                         vread_ready_o[0:5],
    output logic                                         vresp_valid_o[0:5],
    output neo_contract_types_pkg::neo_rf_read_rsp_t     vresp_bits_o[0:5],
    input  logic                                         vresp_ready_i[0:5],
    input  logic                                         vwrite_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_result_t          vwrite_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         vwrite_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         vack_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_completion_t      vack_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         vack_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1]
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // ========== Local Params ==========
    localparam int IQ_DEPTH = QS0 + QS1 + QS2 + QS3;
    localparam int IQ_IDX_W = (IQ_DEPTH > 1)? $clog2(IQ_DEPTH) : 1;
    localparam int QB1 = QS0;            //first entry of queue 1 2 3
    localparam int QB2 = QS0 + QS1;
    localparam int QB3 = QS0 + QS1 + QS2;
    localparam int RPW = IQ_IDX_W - 1;   //a read lane sees only the even or the odd entries
    localparam int GW = 29 - IQ_IDX_W;   //gen bits in a read tag {1, gen, entry, source}
    localparam int NU = 5;               //units
    localparam int NF = 4;               //fixed latency pipes
    localparam int DIVU = 4;             //divider
    localparam int NP = 6;               //picks: 5 units + store data
    localparam int STDP = 5;
    localparam int NC = 5;               //captures: 4 loads + divider
    localparam int RS = 8;               //result slots per unit
    localparam int NR = NU * RS;
    localparam int NA = 4 + NEO_HARTS;   //port 3 users: 4 loads + vector write of each hart
    localparam int EW = $bits(neo_vector_exec_t);
    localparam int RW = $bits(neo_result_t);

    // ========== Types ==========
    typedef struct packed {
        logic             vec;
        neo_rf_read_req_t q;
    } route_t;
    typedef enum logic [1:0] {
        FREE,     //slot free
        WRITE,    //wait for the FPR write port
        WAIT_ACK, //write sent, wait ack
        READY     //wait for the result lane
    } state_t;

    // ========== Issue Queue ==========
    logic             iq_v[0:IQ_DEPTH-1];
    neo_uop_t         iq[0:IQ_DEPTH-1];
    logic [23:0]      gen[0:IQ_DEPTH-1];                 //+1 for every new uop, an old read reply does not match
    logic             iq_kill[0:IQ_DEPTH-1];             //uop is flushed
    logic             iq_leave[0:IQ_DEPTH-1];            //issued
    logic [3:0]       iq_enter[0:IQ_DEPTH-1];            //new uop from intake k
    logic [1:0]       hart_rr;

    // ========== Source State ==========
    logic [2:0]       got[0:IQ_DEPTH-1];                 //value is in operands
    logic [2:0]       bq0[0:IQ_DEPTH-1];                 //value is in the pipe last stage
    logic [2:0]       bq1[0:IQ_DEPTH-1];                 //value is in the pipe result register
    logic [2:0][1:0]  bq_u[0:IQ_DEPTH-1];                //which pipe
    logic             bqa[0:IQ_DEPTH-1];                 //late add: addend is one cycle before B0
    logic             bqa_u[0:IQ_DEPTH-1];
    logic [63:0]      operands[0:IQ_DEPTH-1][0:2];
    logic [2:0]       rdy[0:IQ_DEPTH-1];
    logic [63:0]      opval[0:IQ_DEPTH-1][0:2];
    logic             wake_hit[0:IQ_DEPTH-1][0:2];
    logic [1:0]       wake_u[0:IQ_DEPTH-1][0:2];
    logic             early_hit[0:IQ_DEPTH-1];
    logic             early_u[0:IQ_DEPTH-1];
    logic             cap_hit[0:IQ_DEPTH-1][0:2];
    logic [63:0]      cap_val[0:IQ_DEPTH-1][0:2];

    // ========== FPR Read ==========
    logic [511:0]     frdy_q;                            //FPR is written, only a hint
    logic [2:0]       pending[0:IQ_DEPTH-1];             //read is out
    logic [2:0]       retry_wait_q[0:IQ_DEPTH-1];        //too many RETRY, wait for the write
    logic [2:0][1:0]  retry_count_q[0:IQ_DEPTH-1];
    logic [2:0]       written_since_read_q[0:IQ_DEPTH-1];
    logic [2:0]       operand_written[0:IQ_DEPTH-1];
    logic [2:0]       operand_prewake[0:IQ_DEPTH-1];
    logic [3:0]       fpr_write_accepted_q;
    neo_phys_ref_t    fpr_write_dst_q[0:3];
    logic [2:0]       read_want[0:IQ_DEPTH-1];
    logic             read_go[0:5];                      //lane r reads source r%3 of even (0~2) / odd (3~5) entries
    logic [IQ_DEPTH-1:0] read_cand[0:5];
    logic [IQ_DEPTH-1:0] read_upper[0:5];
    logic [IQ_DEPTH-1:0] read_sel[0:5];
    logic [RPW-1:0]   read_pick[0:5];
    logic [RPW-1:0]   read_rr_q[0:5];
    logic             read_pick_valid[0:5];
    logic [2:0]       read_sent[0:IQ_DEPTH-1];
    logic             cqv[0:5];
    logic             cqr[0:5];
    neo_rf_read_req_t cq[0:5];
    neo_rf_read_req_t cq_next[0:5];
    logic             rqv[0:7];
    logic             rqr[0:7];
    logic             rsv[0:7];
    logic             rsr[0:7];
    neo_rf_read_req_t rqb[0:7];
    neo_rf_read_rsp_t rsb[0:7];
    logic             route_v[0:7];
    logic             route_r[0:7];
    route_t           route[0:7];
    logic             meta_v[0:7];
    logic             meta_r[0:7];
    logic             meta_vec[0:7];
    // read reply to an entry
    logic [IQ_IDX_W-1:0] reply_e[0:7];
    logic [1:0]       reply_s[0:7];
    logic             reply_v[0:7];
    logic [2:0]       reply_any[0:IQ_DEPTH-1];
    logic [2:0]       reply_ok[0:IQ_DEPTH-1];
    logic [2:0]       reply_retry[0:IQ_DEPTH-1];
    logic [63:0]      reply_val[0:IQ_DEPTH-1][0:2];

    // ========== Age ==========
    logic [IQ_DEPTH-1:0] age_q[0:IQ_DEPTH-1];            //[i][j] : j is older than i
    logic [IQ_DEPTH-1:0] age_d[0:IQ_DEPTH-1];
    logic [IQ_DEPTH-1:0] older_[0:IQ_DEPTH-1];           //[i][j] : j goes before i
    logic [IQ_DEPTH-1:0] age_write;
    logic [IQ_DEPTH-1:0] age_slot[0:3];
    logic [1:0]       age_new_old[0:3][0:IQ_DEPTH-1];
    logic [1:0]       age_new_new[0:3][0:3];

    // ========== Issue ==========
    logic [IQ_DEPTH-1:0] pick_cand[0:NP-1];
    logic [IQ_DEPTH-1:0] pick_sel[0:NP-1];
    int               picks[0:NP-1];                     //entry, -1 none
    logic             issue_go[0:NP-1];                  //the picked entry leaves
    logic [3:0]       nfree[0:NU-1];
    logic             cred_ok[0:NF-1];
    logic             ev[0:NU-1];                        //unit issue
    logic             er[0:NU-1];
    neo_vector_exec_t eb[0:NU-1];
    logic             ev_late[0:1];
    logic             ev_lu[0:1];
    // system inject
    logic [7:0]       inj_kill;
    logic [7:0]       inj_cand;
    logic [7:0]       inj_oh;
    logic             inj_v;
    logic [2:0]       inj_idx;
    int               inj_class;
    int               inj_unit;
    logic             inj_pref;                          //inject lost last time, goes first now
    logic [2:0]       inj_rr;
    logic             use_inj;

    // ========== Pipes ==========
    logic             pwe_v[0:NF-1];                     //late add wake
    neo_phys_ref_t    pwe_dst[0:NF-1];
    logic             pw_v[0:NF-1];                      //wake ahead
    neo_phys_ref_t    pw_dst[0:NF-1];
    logic             pb0_v[0:NF-1];                     //last stage
    neo_phys_ref_t    pb0_dst[0:NF-1];
    logic [63:0]      pb0_data[0:NF-1];
    logic             pb1_v[0:NF-1];                     //result register
    logic [63:0]      pb1_data[0:NF-1];
    logic [63:0]      late_src[0:1];
    logic [NEO_HARTS-1:0] pbusy[0:NF-1];
    logic [NEO_HARTS-1:0] pipe_busy;
    logic [2:0]       pinfl[0:NF-1];
    logic             uv[0:NU-1];                        //unit result
    logic             ur[0:NU-1];
    neo_result_t      ub[0:NU-1];
    // divider
    logic             dxv;
    logic             dxr;
    neo_vector_exec_t dxb;
    logic             div_init;
    logic [NEO_HARTS-1:0] div_quiet;
    logic [NEO_HARTS-1:0] div_ack;
    logic [NEO_HARTS-1:0] unit_quiesce;

    // ========== Load / Capture ==========
    logic [1:0]       box[0:511];                        //load size of the FPR: 1 word, 2 half
    logic             lv[0:3];
    logic             lr[0:3];
    neo_result_t      lb[0:3];
    neo_result_t      boxed[0:3];
    logic [1:0]       lc[0:3];
    logic             lc_any;
    logic             cap_v[0:NC-1];
    neo_phys_ref_t    cap_dst[0:NC-1];
    logic [63:0]      cap_data[0:NC-1];

    // ========== Store Data ==========
    logic             spush;
    logic             sspace;
    neo_mem_op_t      sb;
    logic             st_v_q[0:1];
    logic             st_dead_q[0:1];
    logic             st_rd_q;
    logic             st_wr_q;
    logic             st_pop;
    neo_mem_op_t      st_q[0:1];

    // ========== Result Slot ==========
    state_t           state[0:NU-1][0:RS-1];
    neo_result_t      res[0:NU-1][0:RS-1];
    logic             done_q[0:NU-1][0:RS-1];            //already reported, only the ack is left
    logic             res_kill[0:NU-1][0:RS-1];
    neo_result_t      new_res[0:NU-1];
    logic             new_write[0:NU-1];                 //new result writes the FPR
    int               free_s[0:NU-1];
    logic             slot_new[0:NU-1][0:RS-1];
    logic             slot_ack[0:NU-1][0:RS-1];
    logic             slot_out[0:NU-1][0:RS-1];
    logic [NEO_HARTS-1:0] wpend;                         //reported result still writes the FPR
    // result lanes
    logic [NR-1:0]    out_cand;
    logic [NR-1:0]    out_oh[0:1];
    logic             opush[0:1];
    logic             ospace[0:1];
    neo_result_t      ob[0:1];
    int               op[0:1];
    int               oi[0:1];
    logic [5:0]       out_rr;

    // ========== FPR Write ==========
    logic             wv[0:3];
    logic             wr[0:3];
    neo_result_t      wb[0:3];
    logic             av[0:3];                           //write ack
    logic             ar[0:3];
    neo_write_ack_t   ab[0:3];
    logic             write_req[0:NU-1][0:RS-1];
    int               write_u[0:2];
    int               write_s[0:2];
    logic             offer[0:2];                        //slot now on port w
    logic [2:0]       offer_u[0:2];
    logic [2:0]       offer_s[0:2];
    logic             port_next[0:2];                    //port w can take another slot
    logic [4:0]       w2_rr;
    // port 3
    int               aux;                               //0~3 load, 4~ vector write
    logic [NA-1:0]    aux_req;
    logic [2:0]       aux_rr;
    logic [2:0]       aux_sel;
    logic             aux_lock;
    logic             amv;
    logic             amr;
    logic [2:0]       amb;
    // borrow port 1 2 for a load
    int               bor_held[0:2];
    int               bsel[0:2];
    logic [1:0]       bor_sel[1:2];
    logic             bor_lock[1:2];
    logic [NEO_HARTS-1:0] vec_busy;
    logic [NEO_HARTS-1:0] vav;
    neo_completion_t  vab[0:NEO_HARTS-1];

    // ========== Intake ==========
    logic             lane_acc[0:3];
    logic             in_v[0:3];
    logic [1:0]       in_lane[0:3];
    neo_uop_t         in_bits[0:3];
    int               in_cls[0:3];
    int               in_q[0:3];
    int               iq_free[0:3];
    int               intake[0:3];                       //entry of new uop k, -1 none
    logic             lane_lost;
    logic             in_none[0:3][0:2];                 //source needs no FPR
    logic             in_got[0:3][0:2];
    logic             in_b0[0:3][0:2];
    logic             in_b1[0:3][0:2];
    logic [1:0]       in_u[0:3][0:2];
    logic [63:0]      in_data[0:3][0:2];
    logic             in_early[0:3];
    logic             in_early_u[0:3];
    int               free_total;
    int               class_free[0:2];

    // ========== Alloc / Control ==========
    logic             alloc_v[0:7];
    neo_phys_ref_t    alloc[0:7];
    neo_uop_t         alloc_op[0:7];
    logic [1:0]       alloc_box[0:7];
    logic             rf_init;
    logic [NEO_HARTS-1:0] rf_quiet;
    logic [NEO_HARTS-1:0] rf_ack;
    logic [NEO_HARTS-1:0] blocked;
    logic [NEO_HARTS-1:0] own_ack;
    logic [NEO_HARTS-1:0] held_dead;                     //killed work is still here
    logic [8:0]       live[0:NEO_HARTS-1];               //uops inside
    logic [8:0]       live_inc[0:NEO_HARTS-1];
    logic [8:0]       live_dec[0:NEO_HARTS-1];

    // ========== Helpers ==========
    function automatic logic dead(input neo_arch_id_t id);
        return killed_harts(id, ctrl_flush_i, ctrl_flush_valid_i);
    endfunction

    // 0 FMA/FMUL, 2 FADD/FSUB/FCVT/FROUND, 3 MISC, 4 FDIV/FSQRT, 5 store data
    function automatic int fpclass(input neo_uop_t q);
        logic [4:0] f5;
        f5 = q.insn[31:27];
        if(q.fu == NEO_FU_STD) return STDP;
        if(q.insn[6:0] inside {7'h43, 7'h47, 7'h4b, 7'h4f}) return 0;
        if(q.insn[6:0] == 7'h53) begin
            if(f5 == 5'd2) return 0;
            if(f5 inside {5'd0, 5'd1, 5'd8, 5'd26}) return 2;
            if(f5 inside {5'd3, 5'd11}) return DIVU;
        end
        return 3;
    endfunction

    //fused multiply add, the addend is source 2
    function automatic logic fused(input neo_uop_t u);
        return u.fu == NEO_FU_FP && u.insn[6:0] inside {7'h43, 7'h47, 7'h4b, 7'h4f};
    endfunction

    //queue of an entry
    function automatic int qof(input int e);
        return (e < QB1)? 0 : (e < QB2 ? 1 : (e < QB3 ? 2 : 3));
    endfunction

    //queue of a pick
    function automatic int qpick(input int p);
        return (p < 2)? p : (p == STDP ? 3 : 2);
    endfunction

    function automatic logic pick_class(input int p, input int c);
        return (p < 2)? c == 0 : c == p;
    endfunction

    //FPR write port of a unit
    function automatic int wport(input int u);
        return (u < 2)? u : 2;
    endfunction

    function automatic logic [IQ_DEPTH-1:0] firstn(input logic [IQ_DEPTH-1:0] m);
        logic [IQ_DEPTH-1:0] r;
        logic                seen;
        r    = '0;
        seen = 0;
        for (int i = 0; i < IQ_DEPTH; i++) begin
            r[i] = m[i] && !seen;
            seen |= m[i];
        end
        return r;
    endfunction

    function automatic int onehot_idx(input logic [IQ_DEPTH-1:0] m);
        int r;
        r = -1;
        for (int i = 0; i < IQ_DEPTH; i++) if(m[i]) r = i;
        return r;
    endfunction

    // round robin: first bit at or after start, else the first bit (x & -x, short path)
    function automatic logic [NR-1:0] rr_first_nr(input logic [NR-1:0] m, input logic [5:0] start);
        logic [NR-1:0] hi;
        hi = m & ~((NR'(1) << start) - NR'(1));
        return (|hi)? hi & (~hi + NR'(1)) : m & (~m + NR'(1));
    endfunction

    function automatic logic [7:0] rr_first8(input logic [7:0] m, input logic [2:0] start);
        logic [7:0] hi;
        hi = m & ~((8'(1) << start) - 8'(1));
        return (|hi)? hi & (~hi + 8'(1)) : m & (~m + 8'(1));
    endfunction

    //index of a one-hot vector, -1 when empty
    function automatic int oh_index_nr(input logic [NR-1:0] m);
        logic [5:0] r;
        r = '0;
        for (int i = 0; i < NR; i++) if(m[i]) r |= 6'(i);
        return (|m)? int'(r) : -1;
    endfunction

    //NaN boxing
    function automatic logic [63:0] boxdata(input logic [1:0] b, input logic [63:0] d);
        case (b)
            1: return {32'hffffffff, d[31:0]};
            2: return {48'hffffffffffff, d[15:0]};
            default: return d;
        endcase
    endfunction

    //good result that writes an FPR
    function automatic logic fpr_ok(input neo_result_t r);
        return r.status == NEO_STATUS_OK && r.dst.valid && r.dst.file == NEO_REGFILE_FPR;
    endfunction

    // ========== Control ==========
    assign init_done_o      = rf_init && div_init;
    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~blocked & rf_quiet & ~pipe_busy & div_quiet & ~wpend;
    assign ctrl_flush_ack_o = own_ack & rf_ack & div_ack;

    //killed by the flush of this cycle
    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++) iq_kill[e] = dead(iq[e].id.arch);
    end

    always_comb begin
        for (int u = 0; u < NU; u++)
            for (int s = 0; s < RS; s++) res_kill[u][s] = dead(res[u][s].id.arch);
    end

    always_comb begin
        for (int p = 0; p < 8; p++) inj_kill[p] = dead(inject_bits_i[p].op.id.arch);
    end

    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_quiesce
        assign unit_quiesce[h] = ctrl_quiesce_req_i[h] && live[h] == 0;
    end

    // a flush waits only for the killed work of its hart
    always_comb begin
        held_dead = '0;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int o = 0; o < 2; o++)
                if(result_valid_o[o] && !result_ready_i[o] && result_bits_o[o].id.arch.hart == 2'(h)) held_dead[h] = 1;
            for (int u = 0; u < NU; u++)
                for (int s = 0; s < RS; s++)
                    if(state[u][s] != FREE && res[u][s].id.arch.hart == 2'(h) && res_kill[u][s]) held_dead[h] = 1;
            for (int e = 0; e < IQ_DEPTH; e++)
                if(iq_v[e] && iq[e].id.arch.hart == 2'(h) && iq_kill[e]) held_dead[h] = 1;
        end
    end

    //a load port serves all harts, so a waiting load blocks all of them
    assign lc_any = lc[0] != 0 || lc[1] != 0 || lc[2] != 0 || lc[3] != 0;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            blocked[h] = held_dead[h] || lc_any || vec_busy[h] || vav[h] || (ctrl_flush_valid_i[h] && pipe_busy[h]);
    end

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (own_ack)
    );

    always_comb begin
        wpend = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int u = 0; u < NU; u++)
                for (int s = 0; s < RS; s++)
                    if(state[u][s] != FREE && done_q[u][s] && res[u][s].id.arch.hart == 2'(h)) wpend[h] = 1;
    end

    // ========== Live Count ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            live_inc[h] = '0;
            for (int l = 0; l < 4; l++)
                live_inc[h] += 9'(lane_acc[l] && dispatch_bits_i[l].id.arch.hart == 2'(h));
            for (int p = 0; p < 8; p++)
                live_inc[h] += 9'(inject_valid_i[p] && inject_ready_o[p] && !inj_kill[p] &&
                                  inject_bits_i[p].op.id.arch.hart == 2'(h));
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            live_dec[h] = '0;
            for (int e = 0; e < IQ_DEPTH; e++)
                live_dec[h] += 9'(iq_v[e] && iq_kill[e] && iq[e].id.arch.hart == 2'(h));
            for (int o = 0; o < 2; o++)
                live_dec[h] += 9'(result_valid_o[o] && result_ready_i[o] && result_bits_o[o].id.arch.hart == 2'(h));
            live_dec[h] += 9'(st_pop && st_q[st_rd_q].op.id.arch.hart == 2'(h));
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) live[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) live[h] <= live[h] + live_inc[h] - live_dec[h];
    end

    // ========== Rename Alloc ==========
    //2 publish x 4 uops
    always_comb begin
        for (int a = 0; a < 8; a++) begin
            alloc[a]   = publish_bits_i[a/4].new_dst[(a%4)*8];
            alloc_v[a] = publish_valid_i[a/4] && a % 4 < int'(publish_bits_i[a/4].count) &&
                !publish_bits_i[a/4].fault[a%4].valid && alloc[a].valid && alloc[a].file == NEO_REGFILE_FPR;
        end
    end

    //flw 1, flh 2, other 0
    always_comb begin
        for (int a = 0; a < 8; a++) begin
            alloc_op[a]  = publish_bits_i[a/4].uops[a%4];
            alloc_box[a] = 2'd0;
            if(alloc_op[a].insn[6:0] == 7'h07 && alloc_op[a].insn[14:12] == 2)      alloc_box[a] = 2'd1;
            else if(alloc_op[a].insn[6:0] == 7'h07 && alloc_op[a].insn[14:12] == 1) alloc_box[a] = 2'd2;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 512; i++) box[i] <= 0;
        else        for (int a = 0; a < 8; a++) if(alloc_v[a]) box[alloc[a].index] <= alloc_box[a];
    end

    //new owner wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) frdy_q <= '1;
        else begin
            for (int w = 0; w < 4; w++)
                if(av[w] && ar[w] && ab[w].status == NEO_STATUS_OK && ab[w].dst.file == NEO_REGFILE_FPR)
                    frdy_q[ab[w].dst.index] <= 1'b1;
            for (int a = 0; a < 8; a++) if(alloc_v[a]) frdy_q[alloc[a].index] <= 1'b0;
        end
    end

    // ========== Free Count ==========
    always_comb begin
        for (int q = 0; q < 4; q++) begin
            iq_free[q] = 0;
            for (int e = 0; e < IQ_DEPTH; e++) if(!iq_v[e] && qof(e) == q) iq_free[q]++;
        end
    end

    always_comb begin
        free_total = 0;
        for (int e = 0; e < IQ_DEPTH; e++) free_total += int'(!iq_v[e]);
    end

    assign class_free[0]   = iq_free[0] + iq_free[1];
    assign class_free[1]   = iq_free[2];
    assign class_free[2]   = iq_free[3];
    assign dispatch_free_o = (!init_done_o)? 6'd0 : 6'(free_total > 63 ? 63 : free_total);

    always_comb begin
        for (int c = 0; c < 3; c++)
            fp_class_free_o[c*6+:6] = (!init_done_o)? 6'd0 : 6'(class_free[c] > 63 ? 63 : class_free[c]);
    end

    // ========== Intake ==========
    always_comb begin
        for (int l = 0; l < 4; l++) lane_acc[l] = dispatch_valid_i[l] && init_done_o && !dead(dispatch_bits_i[l].id.arch);
    end

    //pack: new uop k = the k-th good lane
    always_comb begin
        int n;
        n = 0;
        for (int k = 0; k < 4; k++) begin
            in_v[k]    = 0;
            in_lane[k] = '0;
        end
        for (int l = 0; l < 4; l++)
            if(lane_acc[l]) begin
                in_v[n]    = 1;
                in_lane[n] = 2'(l);
                n++;
            end
    end

    always_comb begin
        for (int k = 0; k < 4; k++) in_bits[k] = (in_v[k])? dispatch_bits_i[in_lane[k]] : '0;
    end

    //queue and first free entry, one after another
    always_comb begin
        logic used[0:IQ_DEPTH-1];
        int   qfree[0:3];
        for (int e = 0; e < IQ_DEPTH; e++) used[e] = iq_v[e];
        for (int q = 0; q < 4; q++) qfree[q] = iq_free[q];
        for (int k = 0; k < 4; k++) begin
            intake[k] = -1;
            in_cls[k] = fpclass(in_bits[k]);
            in_q[k]   = (in_cls[k] == STDP)? 3 : (in_cls[k] < 2 ? (qfree[1] > qfree[0] ? 1 : 0) : 2);
            for (int e = 0; e < IQ_DEPTH; e++)
                if(in_v[k] && intake[k] < 0 && !used[e] && qof(e) == in_q[k]) intake[k] = e;
            if(intake[k] >= 0) begin
                qfree[in_q[k]]--;
                used[intake[k][IQ_IDX_W-1:0]] = 1;
            end
        end
    end

    //rename counts the free entries, so this must be 0
    always_comb begin
        lane_lost = 0;
        for (int k = 0; k < 4; k++) if(in_v[k] && intake[k] < 0) lane_lost = 1;
    end

    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++)
            for (int k = 0; k < 4; k++) iq_enter[e][k] = intake[k] == e;
    end

    // source of a new uop: the producer may finish in this cycle, catch it
    always_comb begin
        neo_phys_ref_t r_;
        for (int k = 0; k < 4; k++)
            for (int s = 0; s < 3; s++) begin
                r_            = in_bits[k].src[s];
                in_none[k][s] = !r_.valid || r_.file != NEO_REGFILE_FPR || (in_bits[k].fu == NEO_FU_STD && s != 1);
                in_got[k][s]  = in_none[k][s];
                in_data[k][s] = '0;
                in_b0[k][s]   = 0;
                in_b1[k][s]   = 0;
                in_u[k][s]    = '0;
                for (int c = 0; c < NC; c++)
                    if(!in_none[k][s] && cap_v[c] && cap_dst[c] == r_) begin
                        in_got[k][s]  = 1;
                        in_data[k][s] = cap_data[c];
                    end
                for (int u = 0; u < NF; u++)
                    if(!in_none[k][s] && pb1_v[u] && ub[u].dst == r_) begin
                        in_got[k][s]  = 1;
                        in_data[k][s] = pb1_data[u];
                    end
                //last stage now -> b1 next cycle, wake now -> b0 next cycle
                for (int u = 0; u < NF; u++) begin
                    if(!in_none[k][s] && pb0_v[u] && pb0_dst[u] == r_) begin
                        in_b1[k][s] = 1;
                        in_u[k][s]  = 2'(u);
                    end
                    if(!in_none[k][s] && pw_v[u] && pw_dst[u] == r_) begin
                        in_b0[k][s] = 1;
                        in_u[k][s]  = 2'(u);
                    end
                end
            end
    end

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            in_early[k]   = 0;
            in_early_u[k] = 0;
            for (int u = 0; u < 2; u++)
                if(!in_got[k][2] && pwe_v[u] && pwe_dst[u] == in_bits[k].src[2]) begin
                    in_early[k]   = 1;
                    in_early_u[k] = 1'(u);
                end
        end
    end

    // ========== Queue Entry ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) iq_v[e] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++) begin
                if(|iq_enter[e])                   iq_v[e] <= 1;
                else if(iq_kill[e] || iq_leave[e]) iq_v[e] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) iq[e] <= '0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int k = 0; k < 4; k++) if(iq_enter[e][k]) iq[e] <= in_bits[k];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) gen[e] <= 0;
        else        for (int e = 0; e < IQ_DEPTH; e++) if(|iq_enter[e]) gen[e] <= gen[e] + 24'd1;
    end

    // ========== Age ==========
    // same hart: age bit (set at enter, no seq compare at issue), other hart: round robin
    always_comb begin
        for (int i = 0; i < IQ_DEPTH; i++)
            for (int j = 0; j < IQ_DEPTH; j++)
                older_[i][j] = i != j && qof(i) == qof(j) && (iq[i].id.arch.hart == iq[j].id.arch.hart ? age_q[i][j] :
                    2'(iq[j].id.arch.hart-hart_rr) < 2'(iq[i].id.arch.hart-hart_rr));
    end

    always_comb begin
        age_write = '0;
        for (int k = 0; k < 4; k++) begin
            for (int i = 0; i < IQ_DEPTH; i++) age_slot[k][i] = iq_enter[i][k];
            age_write |= age_slot[k];
        end
    end

    //{new is older, old is older}
    always_comb begin
        for (int k = 0; k < 4; k++) begin
            for (int i = 0; i < IQ_DEPTH; i++)
                age_new_old[k][i] = {seq_younger(iq[i].id.arch.seq,in_bits[k].id.arch.seq),
                                    seq_younger(in_bits[k].id.arch.seq,iq[i].id.arch.seq)};
            for (int m = 0; m < 4; m++)
                age_new_new[k][m] = {seq_younger(in_bits[m].id.arch.seq,in_bits[k].id.arch.seq),
                                     seq_younger(in_bits[k].id.arch.seq,in_bits[m].id.arch.seq)};
        end
    end

    //same seq: lower entry is older
    always_comb begin
        logic before_;
        for (int i = 0; i < IQ_DEPTH; i++)
            for (int j = 0; j < IQ_DEPTH; j++) begin
                before_ = 0;
                for (int k = 0; k < 4; k++) begin
                    if(age_slot[k][i] && !age_write[j])
                        before_ |= age_new_old[k][j][0] || (!(|age_new_old[k][j]) && j < i);
                    if(age_slot[k][j] && !age_write[i])
                        before_ |= age_new_old[k][i][1] || (!(|age_new_old[k][i]) && j < i);
                    for (int m = 0; m < 4; m++)
                        if(age_slot[k][i] && age_slot[m][j])
                            before_ |= age_new_new[k][m][0] || (!(|age_new_new[k][m]) && j < i);
                end
                age_d[i][j] = i != j && before_;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < IQ_DEPTH; i++) age_q[i] <= '0;
        else
            for (int i = 0; i < IQ_DEPTH; i++)
                for (int j = 0; j < IQ_DEPTH; j++)
                    if(qof(i) == qof(j) && (age_write[i] || age_write[j])) age_q[i][j] <= age_d[i][j];
    end

    // ========== Source Ready ==========
    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++) rdy[e] = got[e] | bq0[e] | bq1[e];
    end

    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++)
            for (int s = 0; s < 3; s++)
                opval[e][s] = (got[e][s])? operands[e][s] : (bq0[e][s] ? pb0_data[bq_u[e][s]] : pb1_data[bq_u[e][s]]);
    end

    //pipe wake ahead
    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++)
            for (int s = 0; s < 3; s++) begin
                wake_hit[e][s] = 0;
                wake_u[e][s]   = '0;
                for (int u = 0; u < NF; u++)
                    if(pw_v[u] && pw_dst[u] == iq[e].src[s]) begin
                        wake_hit[e][s] = 1;
                        wake_u[e][s]   = 2'(u);
                    end
            end
    end

    //late add wake, only the 2 FMA pipes
    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++) begin
            early_hit[e] = 0;
            early_u[e]   = 0;
            for (int u = 0; u < 2; u++)
                if(pwe_v[u] && pwe_dst[u] == iq[e].src[2]) begin
                    early_hit[e] = 1;
                    early_u[e]   = 1'(u);
                end
        end
    end

    //load / divider
    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++)
            for (int s = 0; s < 3; s++) begin
                cap_hit[e][s] = 0;
                cap_val[e][s] = '0;
                for (int c = 0; c < NC; c++)
                    if(iq_v[e] && !got[e][s] && cap_v[c] && cap_dst[c] == iq[e].src[s]) begin
                        cap_hit[e][s] = 1;
                        cap_val[e][s] = cap_data[c];
                    end
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) got[e] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) begin
                    if(reply_ok[e][s] || (iq_v[e] && bq1[e][s]) || cap_hit[e][s]) got[e][s] <= 1;
                    for (int k = 0; k < 4; k++) if(iq_enter[e][k]) got[e][s] <= in_got[k][s];
                end
    end

    //last line wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) operands[e][s] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) begin
                    if(reply_ok[e][s])        operands[e][s] <= reply_val[e][s];
                    if(iq_v[e] && bq1[e][s])  operands[e][s] <= pb1_data[bq_u[e][s]];
                    if(cap_hit[e][s])         operands[e][s] <= cap_val[e][s];
                    for (int k = 0; k < 4; k++) if(iq_enter[e][k]) operands[e][s] <= in_data[k][s];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) bq0[e] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) begin
                    bq0[e][s] <= iq_v[e] && !rdy[e][s] && wake_hit[e][s];
                    for (int k = 0; k < 4; k++) if(iq_enter[e][k]) bq0[e][s] <= !in_got[k][s] && in_b0[k][s];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) bq1[e] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) begin
                    bq1[e][s] <= iq_v[e] && bq0[e][s];
                    for (int k = 0; k < 4; k++) if(iq_enter[e][k]) bq1[e][s] <= !in_got[k][s] && in_b1[k][s];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) bq_u[e] <= '0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) begin
                    if(wake_hit[e][s]) bq_u[e][s] <= wake_u[e][s];
                    for (int k = 0; k < 4; k++) if(iq_enter[e][k]) bq_u[e][s] <= in_u[k][s];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) bqa[e] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++) begin
                bqa[e] <= iq_v[e] && fused(iq[e]) && !rdy[e][2] && early_hit[e];
                for (int k = 0; k < 4; k++) if(iq_enter[e][k]) bqa[e] <= in_early[k] && fused(in_bits[k]);
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) bqa_u[e] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++) begin
                if(early_hit[e]) bqa_u[e] <= early_u[e];
                for (int k = 0; k < 4; k++) if(iq_enter[e][k] && in_early[k]) bqa_u[e] <= in_early_u[k];
            end
    end

    // ========== FPR Read Retry ==========
    // a short producer gets some read tries, a long one waits for the write
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) fpr_write_accepted_q <= '0;
        else
            for (int w = 0; w < 4; w++)
                fpr_write_accepted_q[w] <= wv[w] && wr[w] && wb[w].status == NEO_STATUS_OK && wb[w].dst.file == NEO_REGFILE_FPR;
    end

    always_ff @(posedge clk_i) begin
        for (int w = 0; w < 4; w++) if(rst_ni && wv[w] && wr[w]) fpr_write_dst_q[w] <= wb[w].dst;
    end

    //index is enough to try a read early
    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++) begin
            operand_prewake[e] = '0;
            for (int s = 0; s < 3; s++)
                for (int w = 0; w < 4; w++)
                    operand_prewake[e][s] |= fpr_write_accepted_q[w] && fpr_write_dst_q[w].index == iq[e].src[s].index;
        end
    end

    //the source is written now
    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++) begin
            operand_written[e] = '0;
            for (int s = 0; s < 3; s++)
                for (int w = 0; w < 4; w++)
                    operand_written[e][s] |= iq_v[e] &&
                        ((fpr_write_accepted_q[w] && fpr_write_dst_q[w] == iq[e].src[s]) ||
                         (av[w] && ab[w].status == NEO_STATUS_OK && ab[w].dst.file == NEO_REGFILE_FPR && ab[w].dst == iq[e].src[s]));
        end
    end

    //RETRY after the last try, and no write came since the read
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) retry_wait_q[e] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) begin
                    if((|iq_enter[e]) || operand_written[e][s]) retry_wait_q[e][s] <= 0;
                    else if(reply_retry[e][s]) retry_wait_q[e][s] <= (&retry_count_q[e][s]) && !written_since_read_q[e][s];
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) retry_count_q[e] <= '0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) begin
                    if((|iq_enter[e]) || operand_written[e][s])           retry_count_q[e][s] <= 0;
                    else if(reply_retry[e][s] && !(&retry_count_q[e][s])) retry_count_q[e][s] <= retry_count_q[e][s] + 2'd1;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) written_since_read_q[e] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) begin
                    if(|iq_enter[e])               written_since_read_q[e][s] <= 0;
                    else if(operand_written[e][s]) written_since_read_q[e][s] <= 1;
                    else if(read_sent[e][s])       written_since_read_q[e][s] <= 0;
                end
    end

    // ========== FPR Read Request ==========
    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++)
            for (int s = 0; s < 3; s++)
                read_want[e][s] = iq_v[e] && !iq_kill[e] && !rdy[e][s] && !pending[e][s] &&
                    (!retry_wait_q[e][s] || operand_prewake[e][s]) &&
                    (iq[e].src[s].file != NEO_REGFILE_FPR || frdy_q[iq[e].src[s].index] || operand_prewake[e][s]);
    end

    always_comb begin
        for (int r = 0; r < 6; r++) read_go[r] = !cqv[r] || cqr[r];
    end

    always_comb begin
        for (int r = 0; r < 6; r++) begin
            read_cand[r]  = '0;
            read_upper[r] = '0;
            for (int k = 0; k < IQ_DEPTH / 2; k++) begin
                read_cand[r][k]  = read_go[r] && read_want[2*k+r/3][r%3];
                read_upper[r][k] = read_cand[r][k] && RPW'(k) >= read_rr_q[r];
            end
            read_sel[r]        = firstn((|read_upper[r]) ? read_upper[r] : read_cand[r]);
            read_pick_valid[r] = |read_sel[r];
        end
    end

    always_comb begin
        for (int r = 0; r < 6; r++) begin
            read_pick[r] = '0;
            for (int k = 0; k < IQ_DEPTH / 2; k++) read_pick[r] |= RPW'(k) & {RPW{read_sel[r][k]}};
        end
    end

    always_comb begin
        for (int r = 0; r < 6; r++) begin
            cq_next[r] = '0;
            for (int k = 0; k < IQ_DEPTH / 2; k++) begin
                cq_next[r].id                 |= iq[2*k+r/3].id & {$bits(neo_uop_id_t){read_sel[r][k]}};
                cq_next[r].physical           |= iq[2*k+r/3].src[r%3] & {$bits(neo_phys_ref_t){read_sel[r][k]}};
                cq_next[r].tag[30:IQ_IDX_W+2] |= gen[2*k+r/3][GW-1:0] & {GW{read_sel[r][k]}};
            end
            cq_next[r].tag[31]           = 1;
            cq_next[r].tag[IQ_IDX_W+1:0] = {read_pick[r], 1'(r/3), 2'(r%3)};
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int r = 0; r < 6; r++) cqv[r] <= 0;
        else        for (int r = 0; r < 6; r++) if(read_go[r]) cqv[r] <= read_pick_valid[r];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int r = 0; r < 6; r++) cq[r] <= '0;
        else        for (int r = 0; r < 6; r++) if(read_pick_valid[r]) cq[r] <= cq_next[r];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int r = 0; r < 6; r++) read_rr_q[r] <= '0;
        else        for (int r = 0; r < 6; r++) if(read_pick_valid[r]) read_rr_q[r] <= read_pick[r] + RPW'(1);
    end

    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++)
            for (int s = 0; s < 3; s++)
                read_sent[e][s] = read_pick_valid[(e%2)*3+s] && read_pick[(e%2)*3+s] == RPW'(e / 2);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < IQ_DEPTH; e++) pending[e] <= 0;
        else
            for (int e = 0; e < IQ_DEPTH; e++)
                for (int s = 0; s < 3; s++) begin
                    if((|iq_enter[e]) || reply_any[e][s]) pending[e][s] <= 0;
                    else if(read_sent[e][s])              pending[e][s] <= 1;
                end
    end

    // ========== FPR Read Lanes ==========
    // lane 0 1 scalar, 2~5 scalar or vector, 6 7 vector
    for (genvar r = 0; r < 8; r++) begin : g_read
        if(r >= 2 && r < 6) begin : g_shared
            route_t a;
            route_t b;
            always_comb begin
                a     = '0;
                a.q   = cq[r];
                b     = '0;
                b.vec = 1;
                b.q   = vread_bits_i[r-2];
            end
            neo_rv_mux2 #(
                .T (route_t)
            ) u_mux (
                .clk_i,
                .rst_ni,
                .a_valid_i (cqv[r]),
                .a_ready_o (cqr[r]),
                .a_bits_i  (a),
                .b_valid_i (vread_valid_i[r-2]),
                .b_ready_o (vread_ready_o[r-2]),
                .b_bits_i  (b),
                .valid_o   (route_v[r]),
                .ready_i   (route_r[r]),
                .bits_o    (route[r])
            );
        end
        else if(r < 2) begin : g_scalar
            assign route_v[r] = cqv[r];
            assign cqr[r]     = route_r[r];
            always_comb begin
                route[r]   = '0;
                route[r].q = cq[r];
            end
        end
        else begin : g_vec
            assign route_v[r]         = vread_valid_i[r-2];
            assign vread_ready_o[r-2] = route_r[r];
            always_comb begin
                route[r]     = '0;
                route[r].vec = 1;
                route[r].q   = vread_bits_i[r-2];
            end
        end
        assign rqv[r]     = route_v[r];
        assign rqb[r]     = route[r].q;
        assign route_r[r] = rqr[r];
        //remember who asked
        neo_rv_fifo #(
            .WIDTH (1),
            .DEPTH (4)
        ) u_meta (
            .clk_i,
            .rst_ni,
            .push_valid_i (rqv[r] && rqr[r]),
            .push_ready_o (),
            .push_bits_i  (route[r].vec),
            .pop_valid_o  (meta_v[r]),
            .pop_ready_i  (meta_r[r]),
            .pop_bits_o   (meta_vec[r]),
            .count_o      ()
        );
        if(r >= 2) begin : g_reply
            assign rsr[r]             = meta_v[r] && (!meta_vec[r] || vresp_ready_i[r-2]);
            assign vresp_valid_o[r-2] = rsv[r] && meta_v[r] && meta_vec[r];
            assign vresp_bits_o[r-2]  = rsb[r];
        end
        else begin : g_reply_scalar
            assign rsr[r] = meta_v[r];
        end
        assign meta_r[r] = rsv[r] && rsr[r];
    end

    // reply -> entry, check gen and register (entry may be reused)
    always_comb begin
        for (int r = 0; r < 8; r++) begin
            reply_e[r] = rsb[r].tag[IQ_IDX_W+1:2];
            reply_s[r] = rsb[r].tag[1:0];
            reply_v[r] = rsv[r] && rsr[r] && !meta_vec[r] && reply_s[r] < 3 && iq_v[reply_e[r]] &&
                gen[reply_e[r]][GW-1:0] == rsb[r].tag[30:IQ_IDX_W+2] && iq[reply_e[r]].src[reply_s[r]] == rsb[r].physical;
        end
    end

    always_comb begin
        logic hit_;
        for (int e = 0; e < IQ_DEPTH; e++)
            for (int s = 0; s < 3; s++) begin
                reply_any[e][s]   = 0;
                reply_ok[e][s]    = 0;
                reply_retry[e][s] = 0;
                reply_val[e][s]   = '0;
                for (int r = 0; r < 8; r++) begin
                    hit_ = reply_v[r] && reply_e[r] == IQ_IDX_W'(e) && reply_s[r] == 2'(s);
                    reply_any[e][s]   |= hit_;
                    reply_ok[e][s]    |= hit_ && rsb[r].status == NEO_STATUS_OK;
                    reply_retry[e][s] |= hit_ && rsb[r].status == NEO_STATUS_RETRY;
                    if(hit_ && rsb[r].status == NEO_STATUS_OK) reply_val[e][s] = rsb[r].data[63:0];
                end
            end
    end

    // ========== FPR (8 bank 2R1W) ==========
    neo_vector_prf #(
        .FLUSH_DEAD_ONLY (1'b1)
    ) u_fpr (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o (rf_quiet),
        .init_done_o      (rf_init),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o (rf_ack),
        .allocate_valid_i (alloc_v),
        .allocate_bits_i  (alloc),
        .read_valid_i     (rqv),
        .read_bits_i      (rqb),
        .read_ready_o     (rqr),
        .response_valid_o (rsv),
        .response_bits_o  (rsb),
        .response_ready_i (rsr),
        .write_valid_i    (wv),
        .write_bits_i     (wb),
        .write_ready_o    (wr),
        .written_valid_o  (av),
        .written_bits_o   (ab),
        .written_ready_i  (ar)
    );

    // ========== System Inject ==========
    assign inj_cand = {inject_valid_i[7], inject_valid_i[6], inject_valid_i[5], inject_valid_i[4],
                       inject_valid_i[3], inject_valid_i[2], inject_valid_i[1], inject_valid_i[0]} & ~inj_kill;
    assign inj_oh   = rr_first8(inj_cand, inj_rr);
    assign inj_v    = |inj_oh;

    always_comb begin
        inj_idx = '0;
        for (int p = 0; p < 8; p++) if(inj_oh[p]) inj_idx |= 3'(p);
    end

    //only FMA0, FADD or MISC, other class goes to MISC
    assign inj_class = fpclass(inject_bits_i[inj_idx].op);
    assign inj_unit  = (!inj_v || inj_class > 3)? 3 : (inj_class == 1 ? 0 : inj_class);

    always_comb begin
        use_inj = 0;
        for (int p = 0; p < NF; p++)
            if(p == inj_unit && inj_v && cred_ok[p] && (picks[p] < 0 || inj_pref)) use_inj = 1;
    end

    //a killed one is taken and dropped
    always_comb begin
        for (int p = 0; p < 8; p++)
            inject_ready_o[p] = init_done_o && ((inject_valid_i[p] && inj_kill[p]) || (use_inj && inj_idx == 3'(p)));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                     inj_rr <= 0;
        else if(use_inj && init_done_o) inj_rr <= inj_idx + 3'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      inj_pref <= 0;
        else if(use_inj) inj_pref <= 0;
        else if(inj_v)   inj_pref <= 1;
    end

    // ========== Issue Pick ==========
    //results in the pipe also need a slot
    always_comb begin
        for (int u = 0; u < NU; u++) begin
            nfree[u] = '0;
            for (int s = 0; s < RS; s++) nfree[u] += 4'(state[u][s] == FREE);
        end
    end

    always_comb begin
        for (int u = 0; u < NF; u++) cred_ok[u] = nfree[u] > 4'(pinfl[u]);
    end

    // oldest ready one. Every pick has its own queue or class, two picks never take the same entry
    always_comb begin
        for (int p = 0; p < NP; p++) begin
            for (int e = 0; e < IQ_DEPTH; e++)
                pick_cand[p][e] = iq_v[e] && !iq_kill[e] && rdy[e][0] && rdy[e][1] && (rdy[e][2] || (p < 2 && bqa[e])) &&
                    qof(e) == qpick(p) && pick_class(p, fpclass(iq[e])) && (p >= NF || cred_ok[p]);
            for (int e = 0; e < IQ_DEPTH; e++)
                pick_sel[p][e] = pick_cand[p][e] && !(|(pick_cand[p] & older_[e]));
            picks[p] = onehot_idx(pick_sel[p]);
        end
    end

    always_comb begin
        for (int u = 0; u < NU; u++) ev[u] = init_done_o && (picks[u] >= 0 || (use_inj && u == inj_unit));
    end

    always_comb begin
        for (int u = 0; u < NU; u++) begin
            eb[u] = '0;
            if(use_inj && u == inj_unit) begin
                eb[u].op               = inject_bits_i[inj_idx].op;
                eb[u].operand[0][63:0] = inject_bits_i[inj_idx].operand[0];
            end
            else
                for (int e = 0; e < IQ_DEPTH; e++) begin
                    eb[u].op |= iq[e] & {$bits(neo_uop_t){pick_sel[u][e]}};
                    for (int s = 0; s < 3; s++) eb[u].operand[s][63:0] |= opval[e][s] & {64{pick_sel[u][e]}};
                end
            eb[u].rounding = eb[u].op.insn[14:12];
        end
    end

    //the addend comes later
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            ev_late[p] = 0;
            ev_lu[p]   = 0;
            for (int e = 0; e < IQ_DEPTH; e++)
                if(pick_sel[p][e] && !rdy[e][2]) begin
                    ev_late[p] = 1;
                    ev_lu[p]   = bqa_u[e];
                end
            if(use_inj && p == inj_unit) ev_late[p] = 0;
        end
    end

    always_comb begin
        for (int u = 0; u < NU; u++) issue_go[u] = ev[u] && er[u] && !(use_inj && u == inj_unit);
        issue_go[STDP] = spush && sspace;
    end

    always_comb begin
        for (int e = 0; e < IQ_DEPTH; e++) begin
            iq_leave[e] = 0;
            for (int p = 0; p < NP; p++) if(issue_go[p] && picks[p][IQ_IDX_W-1:0] == IQ_IDX_W'(e)) iq_leave[e] = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) hart_rr <= 0;
        else
            for (int u = 0; u < NU; u++)
                if(issue_go[u]) hart_rr <= neo_hart_next(iq[picks[u][IQ_IDX_W-1:0]].id.arch.hart);
    end

    // ========== Fixed Pipes ==========
    //0 1 FMA, 2 FADD, 3 MISC
    for (genvar p = 0; p < NF; p++) begin : g_pipe
        logic [63:0] opd_[0:2];
        for (genvar s = 0; s < 3; s++) begin : g_opd
            assign opd_[s] = eb[p].operand[s][63:0];
        end
        neo_fp_scalar_pipe #(
            .KIND     (p < 2 ? 0 : p - 1),
            .LATE_ADD (p < 2)
        ) u_pipe (
            .clk_i,
            .rst_ni,
            .ctrl_flush_i,
            .ctrl_flush_valid_i,
            .issue_valid_i      (ev[p]),
            .issue_op_i         (eb[p].op),
            .issue_operand_i    (opd_),
            .issue_late_i       (p < 2 ? ev_late[p % 2] : 1'b0),
            .issue_late_u_i     (p < 2 ? ev_lu[p % 2] : 1'b0),
            .late_data_i        (late_src),
            .wake_early_valid_o (pwe_v[p]),
            .wake_early_dst_o   (pwe_dst[p]),
            .wake_valid_o       (pw_v[p]),
            .wake_dst_o         (pw_dst[p]),
            .bypass0_valid_o    (pb0_v[p]),
            .bypass0_dst_o      (pb0_dst[p]),
            .bypass0_data_o     (pb0_data[p]),
            .result_valid_o     (uv[p]),
            .result_bits_o      (ub[p]),
            .busy_o             (pbusy[p]),
            .inflight_o         (pinfl[p])
        );
        assign er[p]       = 1'b1;
        assign pb1_v[p]    = uv[p] && fpr_ok(ub[p]);
        assign pb1_data[p] = ub[p].data[63:0];
    end

    //some tools do not take '{...} in a port, so use an array
    assign late_src[0] = pb1_data[0];
    assign late_src[1] = pb1_data[1];
    assign pipe_busy   = pbusy[0] | pbusy[1] | pbusy[2] | pbusy[3];

    // ========== Divider ==========
    neo_rv_fifo #(
        .WIDTH (EW),
        .DEPTH (2)
    ) u_div_fifo (
        .clk_i,
        .rst_ni,
        .push_valid_i (ev[DIVU]),
        .push_ready_o (er[DIVU]),
        .push_bits_i  (eb[DIVU]),
        .pop_valid_o  (dxv),
        .pop_ready_i  (dxr),
        .pop_bits_o   (dxb),
        .count_o      ()
    );
    neo_fp_divsqrt u_div (
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i (unit_quiesce),
        .ctrl_quiescent_o   (div_quiet),
        .init_done_o        (div_init),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o   (div_ack),
        .execute_valid_i    (dxv),
        .execute_bits_i     (dxb),
        .execute_ready_o    (dxr),
        .result_valid_o     (uv[DIVU]),
        .result_bits_o      (ub[DIVU]),
        .result_ready_i     (ur[DIVU])
    );

    // ========== Store Data ==========
    assign spush = init_done_o && picks[STDP] >= 0;

    always_comb begin
        sb = '0;
        if(picks[STDP] >= 0) begin
            sb.op          = iq[picks[STDP][IQ_IDX_W-1:0]];
            sb.data[63:0]  = opval[picks[STDP][IQ_IDX_W-1:0]][1];
            sb.op.mem_size = {1'b0, sb.op.mem_size[1:0]};
            sb.byte_enable = 16'hffff >> (16 - (1 << sb.op.mem_size));
        end
    end

    // 2 entry FIFO. A killed entry is marked dead and leaves without an offer, or the store queue gets a store that
    // never completes
    assign sspace        = !st_v_q[st_wr_q];
    assign store_valid_o = st_v_q[st_rd_q] && !st_dead_q[st_rd_q];
    assign store_bits_o  = st_q[st_rd_q];
    assign st_pop        = st_v_q[st_rd_q] && (st_dead_q[st_rd_q] || store_ready_i);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) st_v_q <= '{default: '0};
        else begin
            if(st_pop)          st_v_q[st_rd_q] <= 0;
            if(spush && sspace) st_v_q[st_wr_q] <= 1;
        end
    end

    //last line wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) st_dead_q <= '{default: '0};
        else begin
            for (int i = 0; i < 2; i++) if(st_v_q[i] && dead(st_q[i].op.id.arch)) st_dead_q[i] <= 1;
            if(st_pop)          st_dead_q[st_rd_q] <= 0;
            if(spush && sspace) st_dead_q[st_wr_q] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)     st_rd_q <= 0;
        else if(st_pop) st_rd_q <= !st_rd_q;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)              st_wr_q <= 0;
        else if(spush && sspace) st_wr_q <= !st_wr_q;
    end

    always_ff @(posedge clk_i) begin
        if(spush && sspace) st_q[st_wr_q] <= sb;
    end

    // ========== Load Returns ==========
    for (genvar h = 0; h < 4; h++) begin : g_load
        always_comb begin
            boxed[h]            = load_bits_i[h];
            boxed[h].data[63:0] = boxdata(box[load_bits_i[h].dst.index], load_bits_i[h].data[63:0]);
        end
        neo_rv_fifo #(
            .WIDTH (RW),
            .DEPTH (2)
        ) u_fifo (
            .clk_i,
            .rst_ni,
            .push_valid_i (load_valid_i[h]),
            .push_ready_o (load_ready_o[h]),
            .push_bits_i  (boxed[h]),
            .pop_valid_o  (lv[h]),
            .pop_ready_i  (lr[h]),
            .pop_bits_o   (lb[h]),
            .count_o      (lc[h])
        );
        assign cap_v[h]    = load_valid_i[h] && load_ready_o[h] && fpr_ok(load_bits_i[h]);
        assign cap_dst[h]  = load_bits_i[h].dst;
        assign cap_data[h] = boxed[h].data[63:0];
    end

    //divider result, when its slot takes it
    assign cap_v[DIVU]    = uv[DIVU] && ur[DIVU] && fpr_ok(ub[DIVU]) && !dead(ub[DIVU].id.arch);
    assign cap_dst[DIVU]  = ub[DIVU].dst;
    assign cap_data[DIVU] = ub[DIVU].data[63:0];

    // ========== Result Slot ==========
    always_comb begin
        for (int u = 0; u < NU; u++) begin
            free_s[u] = -1;
            for (int s = 0; s < RS; s++) if(state[u][s] == FREE && free_s[u] < 0) free_s[u] = s;
            ur[u] = free_s[u] >= 0;
        end
    end

    always_comb begin
        for (int u = 0; u < NU; u++) begin
            new_res[u] = ub[u];
            if(dead(ub[u].id.arch)) begin
                new_res[u].status      = NEO_STATUS_CANCELED;
                new_res[u].byte_enable = 0;
                new_res[u].fflags      = 0;
                new_res[u].fault       = '0;
            end
            new_write[u] = fpr_ok(new_res[u]) && !new_res[u].fault.valid;
        end
    end

    always_comb begin
        for (int u = 0; u < NU; u++)
            for (int s = 0; s < RS; s++) begin
                slot_new[u][s] = uv[u] && ur[u] && free_s[u] == s;
                slot_ack[u][s] = av[wport(u)] && ar[wport(u)] && state[u][s] == WAIT_ACK &&
                    res[u][s].id == ab[wport(u)].id && res[u][s].dst == ab[wport(u)].dst;
                slot_out[u][s] = out_oh[0][u*RS+s] || out_oh[1][u*RS+s];
            end
    end

    //last line wins. A reported slot is free after the ack
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int u = 0; u < NU; u++)
                for (int s = 0; s < RS; s++) state[u][s] <= FREE;
        else begin
            for (int u = 0; u < NU; u++)
                for (int s = 0; s < RS; s++) if(slot_new[u][s]) state[u][s] <= (new_write[u])? WRITE : READY;
            for (int w = 0; w < 3; w++) begin
                if(offer[w] && wr[w]) state[offer_u[w]][offer_s[w]] <= WAIT_ACK;
                for (int u = 0; u < NU; u++)
                    for (int s = 0; s < RS; s++)
                        if(wport(u) == w && slot_ack[u][s]) state[u][s] <= (done_q[u][s] || slot_out[u][s])? FREE : READY;
            end
            for (int u = 0; u < NU; u++)
                for (int s = 0; s < RS; s++) if(slot_out[u][s] && state[u][s] == READY) state[u][s] <= FREE;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int u = 0; u < NU; u++)
                for (int s = 0; s < RS; s++) res[u][s] <= '0;
        else
            for (int u = 0; u < NU; u++)
                for (int s = 0; s < RS; s++) begin
                    if(slot_new[u][s]) res[u][s]        <= new_res[u];
                    if(slot_ack[u][s]) res[u][s].status <= ab[wport(u)].status;
                    if(slot_ack[u][s] && ab[wport(u)].status != NEO_STATUS_OK) begin
                        res[u][s].byte_enable <= 0;
                        res[u][s].fflags      <= 0;
                    end
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int u = 0; u < NU; u++)
                for (int s = 0; s < RS; s++) done_q[u][s] <= 0;
        else
            for (int u = 0; u < NU; u++)
                for (int s = 0; s < RS; s++) begin
                    if(slot_out[u][s] && state[u][s] != READY) done_q[u][s] <= 1;
                    else if(slot_new[u][s])                    done_q[u][s] <= 0;
                end
    end

    // ========== Result Lanes ==========
    //READY, or an OK result that still writes (report early)
    always_comb begin
        for (int f = 0; f < NR; f++)
            out_cand[f] = state[f/RS][f%RS] == READY ||
                ((state[f/RS][f%RS] == WRITE || state[f/RS][f%RS] == WAIT_ACK) && !done_q[f/RS][f%RS] &&
                 res[f/RS][f%RS].status == NEO_STATUS_OK && !res_kill[f/RS][f%RS]);
    end

    assign out_oh[0] = (ospace[0])? rr_first_nr(out_cand, out_rr) : '0;
    assign out_oh[1] = (ospace[1])? rr_first_nr(out_cand & ~out_oh[0], out_rr) : '0;

    always_comb begin
        int f;
        for (int o = 0; o < 2; o++) begin
            f        = oh_index_nr(out_oh[o]);
            op[o]    = (f >= 0)? f / RS : -1;
            oi[o]    = (f >= 0)? f % RS : -1;
            opush[o] = |out_oh[o];
        end
    end

    always_comb begin
        for (int o = 0; o < 2; o++) begin
            ob[o] = '0;
            for (int g = 0; g < NR; g++) ob[o] |= res[g/RS][g%RS] & {RW{out_oh[o][g]}};
            if(ob[o].dst.file == NEO_REGFILE_FPR) ob[o].dst = '0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       out_rr <= 0;
        else if(opush[1]) out_rr <= 6'((op[1] * RS + oi[1] + 1) % (NU * RS));
        else if(opush[0]) out_rr <= 6'((op[0] * RS + oi[0] + 1) % (NU * RS));
    end

    for (genvar o = 0; o < 2; o++) begin : g_out
        neo_rv_fifo #(
            .WIDTH (RW),
            .DEPTH (2)
        ) u_fifo (
            .clk_i,
            .rst_ni,
            .push_valid_i (opush[o]),
            .push_ready_o (ospace[o]),
            .push_bits_i  (ob[o]),
            .pop_valid_o  (result_valid_o[o]),
            .pop_ready_i  (result_ready_i[o]),
            .pop_bits_o   (result_bits_o[o]),
            .count_o      ()
        );
    end

    // ========== FPR Write: Unit Slots ==========
    //slot wants to write and is not on the port now
    always_comb begin
        for (int u = 0; u < NU; u++)
            for (int s = 0; s < RS; s++)
                write_req[u][s] = state[u][s] == WRITE &&
                    !(offer[wport(u)] && int'(offer_u[wport(u)]) == u && int'(offer_s[wport(u)]) == s);
    end

    //port 0 1: first slot of its FMA. port 2: round robin over unit 2 3 4
    always_comb begin
        int f;
        for (int w = 0; w < 3; w++) begin
            write_u[w] = -1;
            write_s[w] = -1;
        end
        for (int w = 0; w < 2; w++)
            for (int s = 0; s < RS; s++)
                if(write_u[w] < 0 && write_req[w][s]) begin
                    write_u[w] = w;
                    write_s[w] = s;
                end
        for (int off = 0; off < 3 * RS; off++) begin
            f = (int'(w2_rr) + off) % (3 * RS);
            if(write_u[2] < 0 && write_req[2+f/RS][f%RS]) begin
                write_u[2] = 2 + f / RS;
                write_s[2] = f % RS;
            end
        end
    end

    //a borrowed write that waits keeps the port
    always_comb begin
        for (int w = 0; w < 3; w++) port_next[w] = (!offer[w] || wr[w]) && !(w > 0 && bsel[w] >= 0 && !wr[w]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int w = 0; w < 3; w++) offer[w] <= 0;
        else        for (int w = 0; w < 3; w++) if(port_next[w]) offer[w] <= write_u[w] >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int w = 0; w < 3; w++) begin
                offer_u[w] <= 0;
                offer_s[w] <= 0;
            end
        else
            for (int w = 0; w < 3; w++)
                if(port_next[w] && write_u[w] >= 0) begin
                    offer_u[w] <= 3'(write_u[w]);
                    offer_s[w] <= 3'(write_s[w]);
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                               w2_rr <= 0;
        else if(port_next[2] && write_u[2] >= 0) w2_rr <= 5'(((write_u[2] - 2) * RS + write_s[2] + 1) % (3 * RS));
    end

    // ========== FPR Write: Load / Vector ==========
    always_comb begin
        bor_held[0] = -1;
        for (int w = 1; w <= 2; w++) bor_held[w] = (bor_lock[w])? int'(bor_sel[w]) : -1;
    end

    //port 3
    always_comb begin
        for (int p = 0; p < 4; p++) aux_req[p] = lv[p] && p != bor_held[1] && p != bor_held[2];
        for (int h = 0; h < NEO_HARTS; h++) aux_req[4+h] = vwrite_valid_i[h] && !vec_busy[h];
    end

    always_comb begin
        int p;
        p   = 0;
        aux = (aux_lock)? int'(aux_sel) : -1;
        for (int off = 0; off < NA; off++) begin
            p = (int'(aux_rr) + off) % NA;
            if(!aux_lock && aux < 0 && aux_req[p]) aux = p;
        end
    end

    //idle port 2 then 1 takes the next waiting load
    always_comb begin
        int q;
        q = 0;
        for (int w = 0; w < 3; w++) bsel[w] = bor_held[w];
        for (int w = 2; w >= 1; w--)
            for (int k = 1; k < 4; k++) begin
                q = (int'(aux_rr) + k) % 4;
                if(!bor_lock[w] && !offer[w] && bsel[w] < 0 && lv[q] && q != aux && q != bsel[1] && q != bsel[2]) bsel[w] = q;
            end
    end

    always_comb begin
        for (int w = 0; w < 3; w++) wv[w] = offer[w] || bsel[w] >= 0;
        wv[3] = aux >= 0;
    end

    always_comb begin
        for (int w = 0; w < 4; w++) wb[w] = '0;
        for (int w = 0; w < 3; w++) begin
            if(bsel[w] >= 0)  wb[w] = lb[bsel[w][1:0]];
            else if(offer[w]) wb[w] = res[offer_u[w]][offer_s[w]];
        end
        if(aux >= 4)      wb[3] = vwrite_bits_i[$unsigned(2'(aux-4))];
        else if(aux >= 0) wb[3] = lb[aux[1:0]];
    end

    always_comb begin
        for (int h = 0; h < 4; h++) begin
            lr[h] = 0;
            for (int w = 1; w <= 2; w++) if(bsel[w] == h) lr[h] = wr[w];
            if(aux == h) lr[h] = wr[3];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) vwrite_ready_o[h] = aux == 4 + h && wr[3];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int w = 1; w <= 2; w++) bor_lock[w] <= 0;
        else        for (int w = 1; w <= 2; w++) bor_lock[w] <= bsel[w] >= 0 && !wr[w];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int w = 1; w <= 2; w++) bor_sel[w] <= 0;
        else        for (int w = 1; w <= 2; w++) if(bsel[w] >= 0) bor_sel[w] <= 2'(bsel[w]);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) aux_lock <= 0;
        else        aux_lock <= wv[3] && !wr[3];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)    aux_sel <= 0;
        else if(wv[3]) aux_sel <= 3'(aux);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)             aux_rr <= 0;
        else if(wv[3] && wr[3]) aux_rr <= 3'(aux + 1);
    end

    // ========== Write Ack / Vector Ack ==========
    //who used port 3: bit 2 = vector write, [1:0] hart
    neo_rv_fifo #(
        .WIDTH (3),
        .DEPTH (4)
    ) u_aux_meta (
        .clk_i,
        .rst_ni,
        .push_valid_i (wv[3] && wr[3]),
        .push_ready_o (),
        .push_bits_i  (3'(aux)),
        .pop_valid_o  (amv),
        .pop_ready_i  (amr),
        .pop_bits_o   (amb),
        .count_o      ()
    );
    assign ar[0] = 1;
    assign ar[1] = 1;
    assign ar[2] = 1;
    assign ar[3] = amv && (!amb[2] || !vav[amb[1:0]]);
    assign amr   = av[3] && ar[3];

    //one vector write per hart at a time
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) vec_busy <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(vav[h] && vack_ready_i[h])               vec_busy[h] <= 0;
                else if(wv[3] && wr[3] && aux == 4 + h) vec_busy[h] <= 1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) vav <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(amr && amb[2] && amb[1:0] == 2'(h)) vav[h] <= 1;
                else if(vack_ready_i[h])               vav[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) vab[h] <= '0;
        else if(amr && amb[2]) begin
            vab[amb[1:0]]        <= '0;
            vab[amb[1:0]].id     <= ab[3].id;
            vab[amb[1:0]].status <= ab[3].status;
            vab[amb[1:0]].kind   <= NEO_COMPLETION_KIND_PART;
        end
    end

    for (genvar h = 0; h < NEO_HARTS; h++) begin : g_vack
        assign vack_valid_o[h] = vav[h];
        assign vack_bits_o[h]  = (vav[h])? vab[h] : '0;
    end

`ifndef SYNTHESIS
    // ========== Debug (sim only) ==========
    // +dbgfp: events of every cycle, +fpiqstat: queue use
    if(1) begin : g_dbgfp
        bit dbg_on;
        longint unsigned dbg_cyc;
        longint unsigned st_cyc, st_full, st_lt4, st_wait;
        initial dbg_on = $test$plusargs("dbgfp");
        final if(dbg_on || $test$plusargs("fpiqstat"))
            $display("NEO_FPIQ cycles=%0d full=%0d lt4=%0d waiting_entries=%0d", st_cyc, st_full, st_lt4, st_wait);
        always @(posedge clk_i) if(rst_ni && init_done_o) begin
            st_cyc++;
            if(dispatch_free_o == 0) st_full++;
            if(dispatch_free_o < 4) st_lt4++;
            for (int e = 0; e < IQ_DEPTH; e++) if(iq_v[e]) st_wait++;
        end
        always @(posedge clk_i) if(rst_ni && dbg_on) begin
            dbg_cyc++;
            for (int l = 0; l < 4; l++)
                if(dispatch_valid_i[l])
                    $display("FPD %0d l%0d pc=%h s=%0d src=%0d,%0d,%0d free=%0d", dbg_cyc, l,
                             dispatch_bits_i[l].pc[15:0], dispatch_bits_i[l].id.arch.seq,
                                      dispatch_bits_i[l].src[0].valid ? int'(dispatch_bits_i[l].src[0].index) : -1,
                                      dispatch_bits_i[l].src[1].valid ? int'(dispatch_bits_i[l].src[1].index) : -1,
                                      dispatch_bits_i[l].src[2].valid ? int'(dispatch_bits_i[l].src[2].index) : -1, dispatch_free_o);
            for (int c = 0; c < NC; c++) if(cap_v[c]) $display("FPC %0d c%0d dst=%0d", dbg_cyc, c, cap_dst[c].index);
            for (int u = 0; u < NF; u++) if(pw_v[u]) $display("FPW %0d u%0d dst=%0d", dbg_cyc, u, pw_dst[u].index);
            for (int p = 0; p < NU; p++)
                if(issue_go[p])
                    $display("FPI %0d u%0d e%0d pc=%h s=%0d", dbg_cyc, p, picks[p], iq[picks[p][IQ_IDX_W-1:0]].pc[15:0],
                             iq[picks[p][IQ_IDX_W-1:0]].id.arch.seq);
            if(spush && sspace) $display("FPS %0d e%0d pc=%h", dbg_cyc, picks[STDP], iq[picks[STDP][IQ_IDX_W-1:0]].pc[15:0]);
            for (int r = 0; r < 8; r++)
                if(rsv[r] && rsr[r] && !meta_vec[r])
                    $display("FPR %0d r%0d e%0d s%0d st=%0d", dbg_cyc, r, rsb[r].tag[IQ_IDX_W+1:2], rsb[r].tag[1:0], rsb[r].status);
            for (int r = 0; r < 6; r++)
                if(read_pick_valid[r] && (!cqv[r] || cqr[r]))
                    $display("FPQ %0d r%0d e%0d", dbg_cyc, r, {read_pick[r], 1'(r/3)});
            if(wv[3] && wr[3]) $display("FPL %0d aux%0d dst=%0d", dbg_cyc, aux, wb[3].dst.index);
            for (int p = 0; p < NU; p++)
                if(uv[p] && ur[p]) $display("FPU %0d u%0d s=%0d dst=%0d", dbg_cyc, p, ub[p].id.arch.seq, ub[p].dst.index);
                else if(uv[p]) $display("FPUB %0d u%0d s=%0d", dbg_cyc, p, ub[p].id.arch.seq);
            for (int w = 0; w < 3; w++) begin
                if(wv[w] && wr[w]) $display("FPWA %0d w%0d s=%0d", dbg_cyc, w, wb[w].id.arch.seq);
                else if(wv[w]) $display("FPWB %0d w%0d s=%0d", dbg_cyc, w, wb[w].id.arch.seq);
                if(av[w] && ar[w]) $display("FPAK %0d w%0d s=%0d st=%0d", dbg_cyc, w, ab[w].id.arch.seq, ab[w].status);
            end
            for (int o = 0; o < 2; o++) begin
                if(opush[o]) $display("FPO %0d o%0d s=%0d", dbg_cyc, o, ob[o].id.arch.seq);
                if(result_valid_o[o] && result_ready_i[o]) $display("FPX %0d o%0d s=%0d", dbg_cyc, o, result_bits_o[o].id.arch.seq);
                else if(result_valid_o[o]) $display("FPXB %0d o%0d s=%0d", dbg_cyc, o, result_bits_o[o].id.arch.seq);
            end
            for (int h = 0; h < 4; h++)
                if(load_valid_i[h] && !load_ready_o[h]) $display("FPLB %0d h%0d", dbg_cyc, h);
        end
    end
    // ========== Checks (sim only) ==========
    initial assert (QS0 >= 2 && QS1 >= 2 && QS2 >= 2 && QS3 >= 2);
    assert property (@(posedge clk_i) disable iff (!rst_ni) !lane_lost)
    else $fatal(1, "FP issue queue enqueue without a free entry");
    for (genvar h = 0; h < NEO_HARTS; h++)
        assert property (@(posedge clk_i) disable iff (!rst_ni) live[h] < 256);
    // a reported result can only be flushed or stale, never fail
    for (genvar w = 0; w < 3; w++)
        assert property (@(posedge clk_i) disable iff (!rst_ni) av[w] && ar[w] |-> ab[w].status != NEO_STATUS_FAULT)
        else $fatal(1, "FP write fault on port %0d", w);
    // a slot never reports twice
    for (genvar o = 0; o < 2; o++)
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            opush[o] |-> !done_q[op[o]][oi[o][2:0]])
        else $fatal(1, "FP result reported twice");
    // a pipe result always has a slot
    for (genvar p = 0; p < NF; p++)
        assert property (@(posedge clk_i) disable iff (!rst_ni) uv[p] |-> ur[p])
        else $fatal(1, "FP pipe %0d result without a completion slot", p);
`endif

endmodule
