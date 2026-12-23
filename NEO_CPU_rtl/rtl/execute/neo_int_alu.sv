// =====================================================================
// File        : neo_int_alu.sv
// Author      : Neo Tsai
// Description : Integer ALU: RV64I, Zba, Zbb, Zbs and Zicond operations plus branch
//               resolution with link value, one result register stage.
// Interface   : one execute op in, one result out after one register stage
//               (neo_result_pipe).
// Note        : RV64I + Zba / Zbb / Zbs / Zicond.
//               Branches are resolved here too and write the link value; the
//               redirect is built by the cluster.
// =====================================================================
module neo_int_alu (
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

    // ========== Signals ==========
    neo_uop_t             op;
    logic [63:0]          a;
    logic [63:0]          b;
    logic [63:0]          a_uw;         //low 32 bit of a, zero extend
    logic [5:0]           sh;
    logic [4:0]           wsh;          //shift of W op
    logic [31:0]          rolw;
    logic [31:0]          rorw;
    logic [63:0]          value;
    logic                 bad_op;
    logic                 is_br;
    neo_branch_outcome_t  br;
    logic [63:0]          link_pc;      //pc of next inst
    logic                 br_fault;
    logic                 int_fault;
    logic                 fault;
    logic                 kill;
    neo_result_t          calculated;
    logic                 pipe_ready;
    logic [NEO_HARTS-1:0] occupied;
    logic [NEO_HARTS-1:0] blocked;

    // ========== Functions ==========
    //6 steps, check the high half each time
    function automatic logic [6:0] clz64(input logic [63:0] x);
        logic [63:0] shifted;
        logic [6:0]  count;
        shifted = x;
        count   = '0;
        if(!(|shifted[63:32])) begin
            count[5] = 1;
            shifted  = shifted << 32;
        end
        if(!(|shifted[63:48])) begin
            count[4] = 1;
            shifted  = shifted << 16;
        end
        if(!(|shifted[63:56])) begin
            count[3] = 1;
            shifted  = shifted << 8;
        end
        if(!(|shifted[63:60])) begin
            count[2] = 1;
            shifted  = shifted << 4;
        end
        if(!(|shifted[63:62])) begin
            count[1] = 1;
            shifted  = shifted << 2;
        end
        count[0] = !shifted[63];
        return (x == '0)? 7'd64 : count;
    endfunction

    function automatic logic [6:0] ctz64(input logic [63:0] x);
        logic [63:0] reversed;
        for (int i = 0; i < 64; i++) reversed[i] = x[63-i];
        return clz64(reversed);
    endfunction

    //adder tree
    function automatic logic [6:0] pop64(input logic [63:0] x);
        logic [6:0] tree[1:127];
        for (int i = 0; i < 64; i++) tree[64+i] = {6'b0, x[i]};
        for (int i = 63; i > 0; i--) tree[i] = tree[2*i] + tree[2*i+1];
        return tree[1];
    endfunction

    // ========== Operands ==========
    assign op = execute_bits_i.op;
    assign a  = execute_bits_i.operand[0];
    //OP-IMM and OP-IMM-32 use imm
    assign b    = (op.insn[6:0] == 7'h13 || op.insn[6:0] == 7'h1b)? op.imm : execute_bits_i.operand[1];
    assign a_uw = {32'b0, a[31:0]};
    assign sh   = b[5:0];
    assign wsh  = b[4:0];
    assign rolw = (a[31:0] << wsh) | (a[31:0] >> (32 - int'(wsh)));
    assign rorw = (a[31:0] >> wsh) | (a[31:0] << (32 - int'(wsh)));

    // ========== Integer Op ==========
    //bad_op : op not in this list
    always_comb begin
        value  = '0;
        bad_op = 0;
        case (op.alu_op)
            // base
            NEO_ALU_OP_ADD:       value = a + b;
            NEO_ALU_OP_SUB:       value = a - b;
            NEO_ALU_OP_SLL:       value = a << sh;
            NEO_ALU_OP_SRL:       value = a >> sh;
            NEO_ALU_OP_SRA:       value = $signed(a) >>> sh;
            NEO_ALU_OP_AND:       value = a & b;
            NEO_ALU_OP_OR:        value = a | b;
            NEO_ALU_OP_XOR:       value = a ^ b;
            NEO_ALU_OP_SLT:       value = {63'b0, $signed(a) < $signed(b)};
            NEO_ALU_OP_SLTU:      value = {63'b0, a < b};
            NEO_ALU_OP_LUI:       value = op.imm;
            NEO_ALU_OP_AUIPC:     value = op.pc + op.imm;
            // W op
            NEO_ALU_OP_ADDW:      value = sext32(a[31:0] + b[31:0]);
            NEO_ALU_OP_SUBW:      value = sext32(a[31:0] - b[31:0]);
            NEO_ALU_OP_SLLW:      value = sext32(a[31:0] << wsh);
            NEO_ALU_OP_SRLW:      value = sext32(a[31:0] >> wsh);
            NEO_ALU_OP_SRAW:      value = sext32($signed(a[31:0]) >>> wsh);
            // Zba
            NEO_ALU_OP_SH1ADD:    value = (a << 1) + b;
            NEO_ALU_OP_SH2ADD:    value = (a << 2) + b;
            NEO_ALU_OP_SH3ADD:    value = (a << 3) + b;
            NEO_ALU_OP_ADD_UW:    value = a_uw + b;
            NEO_ALU_OP_SH1ADD_UW: value = (a_uw << 1) + b;
            NEO_ALU_OP_SH2ADD_UW: value = (a_uw << 2) + b;
            NEO_ALU_OP_SH3ADD_UW: value = (a_uw << 3) + b;
            NEO_ALU_OP_SLLI_UW:   value = a_uw << sh;
            // Zbb
            NEO_ALU_OP_ANDN:      value = a & ~b;
            NEO_ALU_OP_ORN:       value = a | ~b;
            NEO_ALU_OP_XNOR:      value = ~(a ^ b);
            NEO_ALU_OP_CLZ:       value = {57'b0, clz64(a)};
            NEO_ALU_OP_CTZ:       value = {57'b0, ctz64(a)};
            NEO_ALU_OP_CPOP:      value = {57'b0, pop64(a)};
            NEO_ALU_OP_CLZW:      value = (a[31:0] == '0)? 64'd32 : {57'b0, clz64({a[31:0], 32'b0})};
            NEO_ALU_OP_CTZW:      value = (a[31:0] == '0)? 64'd32 : {57'b0, ctz64(a_uw)};
            NEO_ALU_OP_CPOPW:     value = {57'b0, pop64(a_uw)};
            NEO_ALU_OP_MIN:       value = ($signed(a) < $signed(b))? a : b;
            NEO_ALU_OP_MAX:       value = ($signed(a) > $signed(b))? a : b;
            NEO_ALU_OP_MINU:      value = (a < b)? a : b;
            NEO_ALU_OP_MAXU:      value = (a > b)? a : b;
            NEO_ALU_OP_SEXT_B:    value = {{56{a[7]}}, a[7:0]};
            NEO_ALU_OP_SEXT_H:    value = {{48{a[15]}}, a[15:0]};
            NEO_ALU_OP_ZEXT_H:    value = {48'b0, a[15:0]};
            NEO_ALU_OP_ROL:       value = (a << sh) | (a >> (64 - int'(sh)));
            NEO_ALU_OP_ROR:       value = (a >> sh) | (a << (64 - int'(sh)));
            NEO_ALU_OP_ROLW:      value = sext32(rolw);
            NEO_ALU_OP_RORW:      value = sext32(rorw);
            NEO_ALU_OP_ORC_B:     for (int i = 0; i < 8; i++) value[i*8+:8] = {8{|a[i*8+:8]}};
            NEO_ALU_OP_REV8:      for (int i = 0; i < 8; i++) value[i*8+:8] = a[(7-i)*8+:8];
            // Zbs
            NEO_ALU_OP_BCLR:      value = a & ~(64'b1 << sh);
            NEO_ALU_OP_BEXT:      value = {63'b0, a[sh]};
            NEO_ALU_OP_BINV:      value = a ^ (64'b1 << sh);
            NEO_ALU_OP_BSET:      value = a | (64'b1 << sh);
            // Zicond
            NEO_ALU_OP_CZERO_EQZ: value = (b == 0)? 64'b0 : a;
            NEO_ALU_OP_CZERO_NEZ: value = (b != 0)? 64'b0 : a;
            default:              bad_op = 1;
        endcase
    end

    // ========== Branch ==========
    // branch is resolved here, the cluster builds the redirect from the same outcome
    assign is_br    = op.fu == NEO_FU_BR;
    assign br       = branch_outcome(op, a, execute_bits_i.operand[1]);
    assign link_pc  = op.pc + {61'b0, op.length_bytes};
    assign br_fault = br.illegal || (br.taken && br.target[0]);

    // ========== Result ==========
    assign int_fault = bad_op || op.fu != NEO_FU_INT;
    assign fault     = (is_br)? br_fault : int_fault;
    assign kill      = killed(op.id.arch, ctrl_flush_i[op.id.arch.hart], ctrl_flush_valid_i[op.id.arch.hart]);

    always_comb begin
        calculated                        = '0;
        calculated.id                     = op.id;
        calculated.dst                    = op.dst;
        calculated.data[63:0]             = (is_br)? link_pc : value;
        calculated.byte_enable            = (is_br && op.insn[6:0] == 7'h63)? 32'b0 : 32'hff; //Bxx no write
        calculated.architectural_terminal = 1;
        calculated.last_part              = op.last_part;
        calculated.next_pc_valid          = 1;
        calculated.next_pc                = (is_br)? br.successor : link_pc;
        calculated.branch_taken           = is_br && br.taken;
        calculated.status                 = NEO_STATUS_OK;
        // canceled > fault
        if(kill) begin
            calculated.status      = NEO_STATUS_CANCELED;
            calculated.byte_enable = '0;
        end
        else if(fault) begin
            calculated.status      = NEO_STATUS_FAULT;
            calculated.byte_enable = '0;
            calculated.fault.valid = 1;
            calculated.fault.cause = (is_br && !br.illegal)? 64'd0 : 64'd2; //0 misaligned, 2 illegal
            calculated.fault.tval  = (is_br && !br.illegal)? br.target : {32'b0, op.insn};
        end
    end

    // ========== Pipe ==========
    assign execute_ready_o = init_done_o && pipe_ready;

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

    neo_result_pipe #(
        .STAGES (1)
    ) u_pipe (
        .clk_i,
        .rst_ni,
        .flush_i         (ctrl_flush_i),
        .flush_valid_i   (ctrl_flush_valid_i),
        .valid_i         (execute_valid_i && init_done_o),
        .ready_o         (pipe_ready),
        .bits_i          (calculated),
        .valid_o         (result_valid_o),
        .ready_i         (result_ready_i),
        .bits_o          (result_bits_o),
        .occupied_o      (occupied),
        .flush_blocked_o (blocked)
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
    `include "neo_int_alu_checks.svh"
`endif
`endif

endmodule
