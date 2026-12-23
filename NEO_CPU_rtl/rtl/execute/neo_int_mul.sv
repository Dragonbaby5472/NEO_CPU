// =====================================================================
// File        : neo_int_mul.sv
// Author      : Neo Tsai
// Description : 3 arithmetic stages: radix-4 Booth rows, balanced CSA reduction, final
//               128-bit sum.
// Interface   : one execute op in, one result out after 3 stages.
// Note        : Only valid_q is reset; the data registers load with their
//               valid.
//               op: 0 MUL, 1 MULH, 2 MULHSU, 3 MULHU (W form: op 0 only).
// =====================================================================
module neo_int_mul (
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

    // ========== Input ==========
    logic [2:0]           op;           //funct3
    logic                 w_op;
    logic                 illegal;
    logic                 kill_in;
    neo_result_t          incoming;

    // ========== Pipe Control ==========
    logic [2:0]           valid_q;
    logic [2:0]           ready;
    logic [2:0]           load;         //stage takes a new one
    logic [2:0]           kill;         //the one in stage is flushed now
    neo_result_t          meta_q[0:2];
    logic                 word_q[0:1];
    logic                 high_q[0:1];

    // ========== Booth / CSA ==========
    // Booth uses the late EX bypass operand, multiply and carry start from registers in the next stages.
    logic                 sign_a;
    logic                 sign_b;
    logic [65:0]          multiplicand;
    logic [66:0]          multiplier;
    logic [65:0]          magnitude[0:32];
    logic [32:0]          negative;
    logic [65:0]          partial_q[0:32];
    logic [32:0]          correction_q; //+1 of the negative row
    logic [127:0]         csa[0:8][0:33];  //level x row
    logic [127:0]         sum_q;
    logic [127:0]         carry_q;
    logic [127:0]         product;
    logic [63:0]          answer;
    logic [NEO_HARTS-1:0] occupied;
    logic [NEO_HARTS-1:0] blocked;

    // 34 -> 23 -> 16 -> 11 -> 8 -> 6 -> 4 -> 3 -> 2 rows
    function automatic int csa_rows(input int level_);
        int n;
        n = 34;
        for (int s = 0; s < level_; s++) n = (n / 3) * 2 + n % 3;
        return n;
    endfunction

    // ========== Decode ==========
    assign op      = execute_bits_i.op.insn[14:12];
    assign w_op    = execute_bits_i.op.insn[6:0] == 7'h3b;
    assign illegal = execute_bits_i.op.fu != NEO_FU_MUL || execute_bits_i.op.insn[31:25] != 1 ||
        !(execute_bits_i.op.insn[6:0] inside {7'h33, 7'h3b}) || op > 3 || (w_op && op != 0);
    assign kill_in = killed(execute_bits_i.op.id.arch, ctrl_flush_i[execute_bits_i.op.id.arch.hart],
                            ctrl_flush_valid_i[execute_bits_i.op.id.arch.hart]);

    always_comb begin
        incoming                        = '0;
        incoming.id                     = execute_bits_i.op.id;
        incoming.dst                    = execute_bits_i.op.dst;
        incoming.status                 = NEO_STATUS_OK;
        incoming.byte_enable            = 32'hff;
        incoming.architectural_terminal = 1;
        incoming.last_part              = execute_bits_i.op.last_part;
        incoming.next_pc_valid          = 1;
        incoming.next_pc                = execute_bits_i.op.pc + {61'b0, execute_bits_i.op.length_bytes};
        if(kill_in) begin
            incoming.status      = NEO_STATUS_CANCELED;
            incoming.byte_enable = '0;
        end
        else if(illegal) begin
            incoming.status      = NEO_STATUS_FAULT;
            incoming.byte_enable = '0;
            incoming.fault.valid = 1;
            incoming.fault.cause = 2;
            incoming.fault.tval  = {32'b0, execute_bits_i.op.insn};
        end
    end

    // ========== Pipe Control ==========
    assign ready[2] = !valid_q[2] || result_ready_i;
    assign ready[1] = !valid_q[1] || ready[2];
    assign ready[0] = !valid_q[0] || ready[1];

    assign load[0] = ready[0] && execute_valid_i && init_done_o;
    assign load[1] = ready[1] && valid_q[0];
    assign load[2] = ready[2] && valid_q[1];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) valid_q <= '0;
        else begin
            if(ready[0]) valid_q[0] <= execute_valid_i && init_done_o;
            if(ready[1]) valid_q[1] <= valid_q[0];
            if(ready[2]) valid_q[2] <= valid_q[1];
        end
    end

    always_comb begin
        for (int s = 0; s < 3; s++)
            kill[s] = killed(meta_q[s].id.arch, ctrl_flush_i[meta_q[s].id.arch.hart],
                             ctrl_flush_valid_i[meta_q[s].id.arch.hart]);
    end

    //no reset, valid_q says if it is useful
    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            if(load[0]) meta_q[0] <= incoming;
            if(load[1]) meta_q[1] <= meta_q[0];
            if(load[2]) begin
                meta_q[2]            <= meta_q[1];
                meta_q[2].data[63:0] <= answer;
            end
            // killed on the way
            for (int s = 1; s < 3; s++)
                if(load[s] && kill[s-1]) begin
                    meta_q[s].status      <= NEO_STATUS_CANCELED;
                    meta_q[s].byte_enable <= '0;
                    meta_q[s].fault       <= '0;
                end
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            if(load[0]) word_q[0] <= w_op;
            if(load[1]) word_q[1] <= word_q[0];
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            if(load[0]) high_q[0] <= op != 0;
            if(load[1]) high_q[1] <= high_q[0];
        end
    end

    // ========== Stage 1 : Booth ==========
    assign sign_a       = (op == 1 || op == 2) && execute_bits_i.operand[0][63];
    assign sign_b       = op == 1 && execute_bits_i.operand[1][63];
    assign multiplicand = {{2{sign_a}}, execute_bits_i.operand[0]};
    assign multiplier   = {{2{sign_b}}, execute_bits_i.operand[1], 1'b0};

    //0, 1x or 2x
    always_comb begin
        for (int n = 0; n < 33; n++)
            case (multiplier[2*n+:3])
                3'b001, 3'b010, 3'b101, 3'b110: magnitude[n] = multiplicand;
                3'b011, 3'b100: magnitude[n] = multiplicand << 1;
                default: magnitude[n] = '0;
            endcase
    end

    always_comb begin
        for (int n = 0; n < 33; n++) negative[n] = multiplier[2*n+:3] inside {3'b100, 3'b101, 3'b110};
    end

    // the +1 of negation goes into CSA as one more row, so no adder here
    always_ff @(posedge clk_i) begin
        if(rst_ni && load[0])
            for (int n = 0; n < 33; n++) partial_q[n] <= magnitude[n] ^ {66{negative[n]}};
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && load[0]) correction_q <= negative;
    end

    // ========== Stage 2 : CSA ==========
    for (genvar n = 0; n < 33; n++) begin : g_booth_row
        assign csa[0][n] = {{62{partial_q[n][65]}}, partial_q[n]} << (2*n);
    end
    for (genvar b = 0; b < 128; b++) begin : g_correction
        if(b <= 64 && b % 2 == 0) begin : g_bit
            assign csa[0][33][b] = correction_q[b/2];
        end
        else begin : g_zero
            assign csa[0][33][b] = 1'b0;
        end
    end
    //every 3 rows -> 2 rows
    for (genvar level_ = 0; level_ < 8; level_++) begin : g_csa
        localparam int N = csa_rows(level_);
        localparam int NEXT_N = csa_rows(level_+1);
        for (genvar t = 0; t < N/3; t++) begin : g_compress
            assign csa[level_+1][2*t]   = csa[level_][3*t] ^ csa[level_][3*t+1] ^ csa[level_][3*t+2];
            assign csa[level_+1][2*t+1] = ((csa[level_][3*t] & csa[level_][3*t+1]) |
                (csa[level_][3*t] & csa[level_][3*t+2]) | (csa[level_][3*t+1] & csa[level_][3*t+2])) << 1;
        end
        for (genvar t = 0; t < N%3; t++) begin : g_pass
            assign csa[level_+1][(N/3)*2+t] = csa[level_][(N/3)*3+t];
        end
        for (genvar t = NEXT_N; t < 34; t++) begin : g_unused
            assign csa[level_+1][t] = '0;
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && load[1]) sum_q <= csa[8][0]; //剩2列
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && load[1]) carry_q <= csa[8][1];
    end

    // ========== Stage 3 : Add ==========
    assign product = sum_q + carry_q;
    assign answer  = (word_q[1])? sext32(product[31:0]) : (high_q[1])? product[127:64] : product[63:0];

    // ========== Output / Status ==========
    assign execute_ready_o = init_done_o && ready[0];
    assign result_valid_o  = valid_q[2];
    assign result_bits_o   = (valid_q[2])? meta_q[2] : '0;

    always_comb begin
        occupied = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < 3; s++)
                if(valid_q[s] && meta_q[s].id.arch.hart == 2'(h)) occupied[h] = 1;
    end

    //flush must wait : a killed one is not marked canceled yet
    always_comb begin
        blocked = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < 3; s++)
                if(valid_q[s] && kill[s] && meta_q[s].status != NEO_STATUS_CANCELED && meta_q[s].id.arch.hart == 2'(h))
                    blocked[h] = 1;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && !occupied[h] &&
                !(execute_valid_i && execute_bits_i.op.id.arch.hart == 2'(h));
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
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        result_valid_o && !result_ready_i |=> result_valid_o && $stable(result_bits_o));
`endif
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_int_mul_checks.svh"
`endif
`endif

endmodule
