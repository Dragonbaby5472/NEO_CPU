// =====================================================================
// File        : neo_fp_divsqrt.sv
// Author      : Neo Tsai
// Description : Four independently occupied banks; all elements of a 256-bit part run
//               in parallel. A bank has precision-specialized radix-4 lanes and a held
//               response. The output reservation register prevents a new
//               completion/flush from changing an already offered response. Completion
//               order is tagged, not issue ordered.
//               FLUSH_DEAD_ONLY: a flush waits only for killed work (a running killed
//               bank aborts this cycle and its canceled response is held until
//               consumed), not for older surviving divides, which keep running after
//               the acknowledgment.
// Interface   : one vector / scalar FP op in, one result out (tagged, not in issue
//               order).
// Note        : 4 banks x 32 lanes of neo_divsqrt_lane; lane width follows
//               lane index (64 / 32 / 16 / 8).
//               FLUSH_DEAD_ONLY = 1: a flush waits only for killed work.
// =====================================================================
module neo_fp_divsqrt (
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

    // ========== Execute / Result ==========
    input  logic                                         execute_valid_i,
    input  neo_contract_types_pkg::neo_vector_exec_t     execute_bits_i,
    output logic                                         execute_ready_o,
    output logic                                         result_valid_o,
    output neo_contract_types_pkg::neo_result_t          result_bits_o,
    input  logic                                         result_ready_i
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_fp_math_pkg::*;

    localparam int BANKS = 4;

    typedef enum logic [1:0] {
        FREE,
        RUN,
        READY
    } bank_state_t;

    // ========== Banks ==========
    bank_state_t          state_q[0:BANKS-1];
    neo_vector_exec_t     req_q[0:BANKS-1];
    neo_result_t          result_q[0:BANKS-1];
    fp_answer_t           answers[0:BANKS-1][0:31];
    logic [31:0]          done[0:BANKS-1];
    logic [BANKS-1:0]     start;
    logic [BANKS-1:0]     dead;             // flushed
    logic [BANKS-1:0]     abort_bank;
    logic [BANKS-1:0]     finish;
    logic [BANKS-1:0]     offered;          // on the output now
    // ========== Decode ==========
    logic [31:0]          insn;
    logic [2:0]           vsew;
    logic                 scalar;
    logic                 integer_mode;
    logic                 sqrt_op;
    logic                 reverse;          // vfrdiv
    int                   width;
    int                   fmt;
    logic                 scalar_ok;
    logic                 integer_ok;
    logic                 vector_ok;
    logic                 vtype_ok;
    logic                 valid_op;
    logic [63:0]          a[0:31];
    logic [63:0]          b[0:31];
    logic [31:0]          enabled;
    logic                 take;
    neo_result_t          first_result;
    // ========== Pick ==========
    int                   alloc;
    int                   chosen;
    logic [1:0]           alloc_rr_q;
    logic [1:0]           offer_rr_q;
    logic [1:0]           offer_bank_q;
    logic                 offer_q;
    logic                 offer_go;
    // ========== Status ==========
    logic [NEO_HARTS-1:0] busy;
    logic [NEO_HARTS-1:0] blocked;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );

    // ========== Lanes ==========
    for (genvar bank = 0; bank < BANKS; bank++) begin : g_bank
        for (genvar lane = 0; lane < 32; lane++) begin : g_lane
            localparam int W = (lane % 8 == 0)? 64 : (lane % 4 == 0 ? 32 : (lane % 2 == 0 ? 16 : 8)); //lane寬度
            neo_divsqrt_lane #(
                .WIDTH (W)
            ) u_lane (
                .clk_i,
                .rst_ni,
                .start_i     (start[bank]),
                .abort_i     (abort_bank[bank]),
                .enable_i    (enabled[lane] && valid_op),
                .integer_i   (integer_mode),
                .sqrt_i      (sqrt_op),
                .remainder_i (insn[27]),
                .signed_i    (insn[26]),
                .fmt_i       (2'(fmt)),
                .width_i     (7'(width)),
                .rm_i        (execute_bits_i.rounding),
                .a_i         (a[lane]),
                .b_i         (b[lane]),
                .check_box_i (scalar),
                .done_o      (done[bank][lane]),
                .answer_o    (answers[bank][lane])
            );
        end
    end

    // ========== Decode ==========
    assign insn         = execute_bits_i.op.insn;
    assign vsew         = execute_bits_i.vtype[5:3];
    assign scalar       = execute_bits_i.op.fu == NEO_FU_FP;
    assign integer_mode = !scalar && (insn[14:12] inside {3'd2, 3'd6});
    assign reverse      = !scalar && !integer_mode && insn[31:26] == 33;
    assign sqrt_op      = (scalar)? insn[31:27] == 11 : (insn[31:26] == 19 && insn[19:15] == 0);

    // 0 : S, 1 : D, 2 : H
    always_comb begin
        if(scalar)         fmt = int'(insn[26:25]);
        else if(vsew == 1) fmt = 2;
        else if(vsew == 3) fmt = 1;
        else               fmt = 0;
    end

    assign width = (integer_mode)? (8 << int'(vsew)) : width_bits(fmt);

    assign scalar_ok  = insn[6:0] == 7'h53 && (insn[31:27] == 3 || (sqrt_op && insn[24:20] == 0));
    assign integer_ok = insn[31:26] inside {6'd32, 6'd33, 6'd34, 6'd35};
    assign vector_ok  = (insn[14:12] inside {3'd1, 3'd5}) && ((insn[31:26] inside {6'd32, 6'd33}) || sqrt_op);
    assign vtype_ok   = !execute_bits_i.vtype[63] && vsew <= 3 && execute_bits_i.vtype[2:0] != 4 &&
        (integer_mode || vsew != 0);

    always_comb begin
        if(integer_mode) valid_op = integer_ok;
        else if(scalar)  valid_op = scalar_ok;
        else             valid_op = vector_ok;
        valid_op &= fmt <= 2 && width <= 64 && (integer_mode || execute_bits_i.rounding <= 4) && (scalar || vtype_ok);
    end

    // every byte has a lane, only the lanes at an element start are enabled
    always_comb begin
        logic [63:0] first;
        logic [63:0] second;
        for (int l = 0; l < 32; l++) begin
            first  = 64'(execute_bits_i.operand[0] >> (l * 8));
            second = 64'(execute_bits_i.operand[1] >> (l * 8));
            if(!scalar && (insn[14:12] inside {3'd5, 3'd6})) first = execute_bits_i.operand[0][63:0];
            if(scalar) begin
                a[l] = execute_bits_i.operand[0][63:0];
                b[l] = execute_bits_i.operand[1][63:0];
            end
            else begin
                a[l] = (reverse)? first : second;
                b[l] = (reverse)? second : first;
            end
        end
    end

    always_comb begin
        for (int l = 0; l < 32; l++)
            enabled[l] = width <= 64 && ((l * 8) & (width - 1)) == 0 &&
                (scalar ? l == 0 : execute_bits_i.active_bytes[l]);
    end

    // ========== Start ==========
    always_comb begin
        int k;
        k     = 0;
        alloc = -1;
        for (int i = 0; i < BANKS; i++) begin
            k = (int'(alloc_rr_q) + i) % BANKS;
            if(alloc < 0 && state_q[k[1:0]] == FREE) alloc = k;
        end
    end

    assign execute_ready_o = init_done_o && alloc >= 0 && !ctrl_quiesce_req_i[execute_bits_i.op.id.arch.hart];
    assign take            = execute_valid_i && execute_ready_o;

    always_comb begin
        start = 0;
        if(take) start[alloc[1:0]] = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   alloc_rr_q <= 0;
        else if(take) alloc_rr_q <= alloc[1:0] + 2'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < BANKS; k++) req_q[k] <= '0;
        else
            for (int k = 0; k < BANKS; k++) if(start[k]) req_q[k] <= execute_bits_i;
    end

    // ========== Bank State ==========
    always_comb begin
        for (int k = 0; k < BANKS; k++) begin
            dead[k]       = killed(req_q[k].op.id.arch, ctrl_flush_i[req_q[k].op.id.arch.hart],
                ctrl_flush_valid_i[req_q[k].op.id.arch.hart]);
            abort_bank[k] = state_q[k] == RUN && dead[k];
            finish[k]     = state_q[k] == RUN && (dead[k] || &done[k]);
            offered[k]    = offer_q && offer_bank_q == 2'(k);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < BANKS; k++) state_q[k] <= FREE;
        else
            for (int k = 0; k < BANKS; k++) begin
                if(start[k])                           state_q[k] <= RUN;
                else if(finish[k])                     state_q[k] <= READY;
                else if(offered[k] && result_ready_i) state_q[k] <= FREE;
            end
    end

    // ========== Bank Result ==========
    always_comb begin
        first_result                        = '0;
        first_result.id                     = execute_bits_i.op.id;
        first_result.dst                    = execute_bits_i.op.dst;
        first_result.status                 = NEO_STATUS_OK;
        first_result.last_part              = execute_bits_i.op.last_part;
        first_result.architectural_terminal = scalar;
        first_result.data                   = (scalar)? 256'b0 : execute_bits_i.operand[2];
        if(!valid_op) begin
            first_result.status      = NEO_STATUS_FAULT;
            first_result.fault.valid = 1;
            first_result.fault.cause = 2;
            first_result.fault.tval  = 64'(insn);
        end
    end

    // put the lane answers into the register
    function automatic neo_result_t collect(input neo_result_t base, input neo_vector_exec_t q,
                                            input fp_answer_t ans[0:31]);
        neo_result_t r;
        int          w;
        int          e;     // element start byte
        r = base;
        w = 8 << int'(q.vtype[5:3]);
        e = 0;
        if(q.op.fu == NEO_FU_FP) begin
            r.data[63:0]  = boxed(ans[0].bits, int'(q.op.insn[26:25]));
            r.byte_enable = 32'hff;
            r.fflags      = ans[0].flags;
        end
        else
            for (int b = 0; b < 32; b++) begin
                e = b & ~(w / 8 - 1);
                if(q.active_bytes[e[4:0]] && q.active_bytes[b]) begin
                    r.data[b*8+:8]   = ans[e[4:0]].bits[(b-e)*8+:8];
                    r.byte_enable[b] = 1;
                end
                if(e == b && q.active_bytes[b]) r.fflags |= ans[b].flags;
            end
        return r;
    endfunction

    // flushed one stays and answers CANCELED
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < BANKS; k++) result_q[k] <= '0;
        else
            for (int k = 0; k < BANKS; k++) begin
                if(start[k]) result_q[k] <= first_result;
                else if(abort_bank[k]) begin
                    result_q[k].status <= NEO_STATUS_CANCELED;
                    result_q[k].fault  <= '0;
                end
                else if(finish[k] && result_q[k].status == NEO_STATUS_OK)
                    result_q[k] <= collect(result_q[k], req_q[k], answers[k]);
                else if(state_q[k] == READY && !offered[k] && dead[k]) begin
                    result_q[k].status      <= NEO_STATUS_CANCELED;
                    result_q[k].fault       <= '0;
                    result_q[k].byte_enable <= 0;
                    result_q[k].fflags      <= 0;
                end
            end
    end

    // ========== Offer ==========
    always_comb begin
        int k;
        k      = 0;
        chosen = -1;
        for (int i = 0; i < BANKS; i++) begin
            k = ((offer_q && result_ready_i ? int'(offer_bank_q) + 1 : int'(offer_rr_q)) + i) % BANKS;
            if(chosen < 0 && state_q[k[1:0]] == READY && !offered[k[1:0]]) chosen = k;
        end
    end

    assign offer_go = (!offer_q || result_ready_i) && chosen >= 0;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)             offer_q <= 0;
        else if(offer_go)       offer_q <= 1;
        else if(result_ready_i) offer_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       offer_bank_q <= 0;
        else if(offer_go) offer_bank_q <= 2'(chosen);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                        offer_rr_q <= 0;
        else if(offer_q && result_ready_i) offer_rr_q <= offer_bank_q + 1'b1;
    end

    assign result_valid_o = init_done_o && offer_q;
    assign result_bits_o  = (result_valid_o)? result_q[offer_bank_q] : '0;

    // ========== Quiesce / Flush ==========
    always_comb begin
        busy = 0;
        for (int k = 0; k < BANKS; k++) if(state_q[k] != FREE) busy[req_q[k].op.id.arch.hart] = 1;
        if(take) busy[execute_bits_i.op.id.arch.hart] = 1;
    end

    always_comb begin
        blocked = 0;
        for (int k = 0; k < BANKS; k++) if(state_q[k] != FREE && dead[k]) blocked[req_q[k].op.id.arch.hart] = 1;
        if(execute_valid_i) blocked[execute_bits_i.op.id.arch.hart] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy;
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_fp_divsqrt_checks.svh"
`endif
`endif

endmodule
