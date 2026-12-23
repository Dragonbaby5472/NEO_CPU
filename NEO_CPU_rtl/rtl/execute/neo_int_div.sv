// =====================================================================
// File        : neo_int_div.sv
// Author      : Neo Tsai
// Description : Radix four restoring division: 16 W / 32 XLEN iterations. No / or %
//               hardware. Three parallel subtracts remove a dependent
//               compare-then-subtract chain.
// Interface   : one execute op in, one result out; busy until the result leaves.
// Note        : Only state_q is reset; the data registers load on accept.
//               Divide by zero and signed overflow skip the iterations and
//               answer at once.
// =====================================================================
module neo_int_div (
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
    input  neo_contract_types_pkg::neo_scalar_exec_t     execute_bits_i,
    output logic                                         execute_ready_o,
    output logic                                         result_valid_o,
    output neo_contract_types_pkg::neo_result_t          result_bits_o,
    input  logic                                         result_ready_i
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    typedef enum logic [2:0] {
        IDLE,
        PREPARE,
        ITERATE,
        SIGN,
        OUTPUT
    } state_t;

    // ========== Input ==========
    neo_uop_t             op;
    logic                 word_op;
    logic                 signed_op;
    logic                 rem_op;
    logic                 illegal;
    logic                 kill_in;
    logic [63:0]          a;
    logic [63:0]          b;
    logic                 negative_a;
    logic                 negative_b;
    logic [63:0]          neg_a;            //-a
    logic [63:0]          neg_b;
    logic [63:0]          magnitude_a;      //abs value
    logic [63:0]          magnitude_b;
    logic                 overflow;         //min / -1
    logic                 skip;             //answer now, no iteration
    logic [63:0]          special;          //answer of skip
    neo_result_t          incoming;

    // ========== State ==========
    state_t               state_q;
    logic                 take;
    logic                 busy;
    logic                 kill;
    neo_result_t          meta_q;
    logic                 word_q;
    logic                 remainder_op_q;
    logic                 negative_q;       //sign of quotient
    logic                 negative_r_q;     //sign of remainder
    logic [5:0]           iterations_q;
    logic [63:0]          quotient_q;
    logic [65:0]          remainder_q;
    logic [63:0]          divisor_q;
    logic [65:0]          divisor2_q;       //2x
    logic [65:0]          divisor3_q;       //3x

    // ========== One Step ==========
    logic [65:0]          shifted_remainder;
    logic [66:0]          difference1;
    logic [66:0]          difference2;
    logic [66:0]          difference3;
    logic [1:0]           digit;
    logic [65:0]          next_remainder;

    // ========== Answer ==========
    logic [63:0]          selected_value;
    logic                 selected_neg;
    logic [63:0]          signed_value;
    logic [63:0]          answer;
    logic [NEO_HARTS-1:0] occupied;
    logic [NEO_HARTS-1:0] blocked;

    // ========== Decode ==========
    assign op        = execute_bits_i.op;
    assign word_op   = op.insn[6:0] == 7'h3b;
    assign signed_op = !op.insn[12];
    assign rem_op    = op.insn[13];
    assign illegal   = op.fu != NEO_FU_DIV || op.insn[31:25] != 7'd1 ||
        !(op.insn[6:0] inside {7'h33, 7'h3b}) || !op.insn[14];
    assign kill_in = killed(op.id.arch, ctrl_flush_i[op.id.arch.hart], ctrl_flush_valid_i[op.id.arch.hart]);

    assign a           = (word_op)? {32'b0, execute_bits_i.operand[0][31:0]} : execute_bits_i.operand[0];
    assign b           = (word_op)? {32'b0, execute_bits_i.operand[1][31:0]} : execute_bits_i.operand[1];
    assign negative_a  = signed_op && (word_op ? a[31] : a[63]);
    assign negative_b  = signed_op && (word_op ? b[31] : b[63]);
    assign neg_a       = ~a + 64'd1;
    assign neg_b       = ~b + 64'd1;
    assign magnitude_a = (!negative_a)? a : (word_op)? {32'b0, neg_a[31:0]} : neg_a;
    assign magnitude_b = (!negative_b)? b : (word_op)? {32'b0, neg_b[31:0]} : neg_b;

    // ISA special cases : div by 0 and overflow never trap
    assign overflow = signed_op && ((word_op)? (a == 64'h80000000 && b == 64'hffffffff) :
                                    (a == 64'h8000000000000000 && b == 64'hffffffffffffffff));
    assign skip    = illegal || kill_in || b == 0 || overflow;
    assign special = (rem_op)? (b == 0 ? a : 64'd0) : (b == 0 ? ~64'd0 : a);

    always_comb begin
        incoming                        = '0;
        incoming.id                     = op.id;
        incoming.dst                    = op.dst;
        incoming.status                 = NEO_STATUS_OK;
        incoming.byte_enable            = 32'hff;
        incoming.next_pc_valid          = 1;
        incoming.next_pc                = op.pc + 64'(op.length_bytes);
        incoming.architectural_terminal = 1;
        incoming.last_part              = op.last_part;
        if(skip) incoming.data[63:0] = (word_op)? sext32(special[31:0]) : special;
        if(kill_in) begin
            incoming.status      = NEO_STATUS_CANCELED;
            incoming.byte_enable = 0;
        end
        else if(illegal) begin
            incoming.status      = NEO_STATUS_FAULT;
            incoming.byte_enable = 0;
            incoming.fault.valid = 1;
            incoming.fault.cause = 2;
            incoming.fault.tval  = {32'b0, op.insn};
        end
    end

    // ========== State ==========
    assign take = execute_valid_i && execute_ready_o;
    assign busy = state_q inside {PREPARE, ITERATE, SIGN};
    assign kill = killed(meta_q.id.arch, ctrl_flush_i[meta_q.id.arch.hart], ctrl_flush_valid_i[meta_q.id.arch.hart]);

    // busy work can stop early, but a result already offered must not change
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) state_q <= IDLE;
        else if(busy && kill) state_q <= OUTPUT;
        else
            case (state_q)
                IDLE:    if(take) state_q <= (skip)? OUTPUT : PREPARE;
                PREPARE: state_q <= ITERATE;
                ITERATE: if(iterations_q == 1) state_q <= SIGN;
                SIGN:    state_q <= OUTPUT;
                OUTPUT:  if(result_ready_i) state_q <= IDLE;
                default: state_q <= IDLE;
            endcase
    end

    //data registers no reset
    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            if(busy && kill) begin
                meta_q.status      <= NEO_STATUS_CANCELED;
                meta_q.byte_enable <= 0;
                meta_q.fault       <= '0;
                meta_q.data        <= 0;
            end
            else if(take) meta_q <= incoming;
            else if(state_q == SIGN) meta_q.data[63:0] <= answer;
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && take) begin
            word_q         <= word_op;
            remainder_op_q <= rem_op;
            negative_q     <= negative_a ^ negative_b;
            negative_r_q   <= negative_a;
        end
    end

    //2 bit each time
    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            if(take) iterations_q <= (word_op)? 6'd16 : 6'd32;
            else if(state_q == ITERATE) iterations_q <= iterations_q - 1'b1;
        end
    end

    // ========== Divisor ==========
    always_ff @(posedge clk_i) begin
        if(rst_ni && take) divisor_q <= magnitude_b;
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && state_q == PREPARE) begin
            divisor2_q <= {1'b0, divisor_q, 1'b0};
            divisor3_q <= {2'b0, divisor_q} + {1'b0, divisor_q, 1'b0};
        end
    end

    // ========== One Step ==========
    // try 1x 2x 3x at the same time, take the biggest one that fits
    assign shifted_remainder = {remainder_q[63:0], quotient_q[63:62]};
    assign difference1       = {1'b0, shifted_remainder} - {3'b0, divisor_q};
    assign difference2       = {1'b0, shifted_remainder} - {1'b0, divisor2_q};
    assign difference3       = {1'b0, shifted_remainder} - {1'b0, divisor3_q};

    always_comb begin
        if(!difference3[66])      digit = 3;
        else if(!difference2[66]) digit = 2;
        else if(!difference1[66]) digit = 1;
        else                      digit = 0;
    end

    always_comb begin
        if(!difference3[66])      next_remainder = difference3[65:0];
        else if(!difference2[66]) next_remainder = difference2[65:0];
        else if(!difference1[66]) next_remainder = difference1[65:0];
        else                      next_remainder = shifted_remainder;
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            if(take) remainder_q <= 0;
            else if(state_q == ITERATE) remainder_q <= next_remainder;
        end
    end

    //dividend goes out from the top, digit comes in from the bottom
    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            if(take) quotient_q <= (word_op)? {magnitude_a[31:0], 32'b0} : magnitude_a;
            else if(state_q == ITERATE) quotient_q <= {quotient_q[61:0], digit};
        end
    end

    // ========== Answer ==========
    assign selected_value = (remainder_op_q)? remainder_q[63:0] : quotient_q;
    assign selected_neg   = (remainder_op_q)? negative_r_q : negative_q;
    assign signed_value   = (selected_neg)? (~selected_value + 64'd1) : selected_value; //補號
    assign answer         = (word_q)? sext32(signed_value[31:0]) : signed_value;

    // ========== Output / Status ==========
    assign execute_ready_o = init_done_o && state_q == IDLE;
    assign result_valid_o  = state_q == OUTPUT;
    assign result_bits_o   = (result_valid_o)? meta_q : '0;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) occupied[h] = state_q != IDLE && meta_q.id.arch.hart == 2'(h);
    end

    //flush must wait : killed but not marked canceled yet
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            blocked[h] = occupied[h] && kill && meta_q.status != NEO_STATUS_CANCELED;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && !occupied[h] &&
                !(execute_valid_i && op.id.arch.hart == 2'(h));
    end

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
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_int_div_checks.svh"
`endif
`endif

endmodule
