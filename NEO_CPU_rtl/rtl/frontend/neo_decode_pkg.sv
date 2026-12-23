// =====================================================================
// File        : neo_decode_pkg.sv
// Author      : Neo Tsai
// Description : Decode helpers shared by neo_decode8: instruction boundary finder for
//               a 32-byte window, R/I/S/B/J encoders, the RVC expander (expand_c) and
//               the 32-bit decoder (decode32).
// Note        : boundary_offsets finds the first eight instruction starts of
//               a 32-byte window with prefix levels, no serial chain.
// =====================================================================
package neo_decode_pkg;
    import neo_contract_types_pkg::*;

    // First eight 16/32-bit instruction starts in a 32-byte window. Composition
    // of the two-state (start/continuation) transitions is associative: four
    // prefix levels find all boundaries, and four sum levels rank them. There
    // is no eight-instruction serial length/offset chain.
    function automatic logic [7:0][4:0] boundary_offsets(input logic [15:0] long_hw);
        logic [1:0]      transition[0:4][0:15];
        logic [4:0]      rank_[0:4][0:15];
        logic [15:0]     start_;
        logic [7:0][4:0] result_;
        for (int i = 0; i < 16; i++) transition[0][i] = {1'b0, long_hw[i]};
        for (int level_ = 1; level_ <= 4; level_++)
            for (int i = 0; i < 16; i++) begin
                int         distance_;
                logic [1:0] a;
                logic [1:0] b;
                distance_ = 1 << (level_ - 1);
                a         = transition[level_-1][i];
                if(i >= distance_) begin
                    b                     = transition[level_-1][i-distance_];
                    transition[level_][i] = {a[b[1]], a[b[0]]};
                end
                else transition[level_][i] = a;
            end
        for (int i = 0; i < 16; i++) begin
            start_[i]   = (i == 0)? 1'b1 : !transition[4][i-1][0];
            rank_[0][i] = 5'(start_[i]);
        end
        for (int level_ = 1; level_ <= 4; level_++)
            for (int i = 0; i < 16; i++)
                rank_[level_][i] = rank_[level_-1][i] +
                    (i >= (1 << (level_ - 1)) ? rank_[level_-1][i-(1<<(level_-1))] : 5'd0);
        result_ = '0;
        for (int n = 0; n < 8; n++)
            for (int i = 0; i < 16; i++) if(start_[i] && rank_[4][i] == 5'(n + 1)) result_[n] |= 5'(i * 2);
        return result_;
    endfunction

    //enc_x給expand_c用
    function automatic logic [31:0] enc_i(input logic [6:0] opc, input logic [2:0] f3,
                                          input logic [4:0] rd, rs1, input logic [11:0] imm);
        return {imm, rs1, f3, rd, opc};
    endfunction

    function automatic logic [31:0] enc_r(input logic [6:0] opc, f7, input logic [2:0] f3,
                                          input logic [4:0] rd, rs1, rs2);
        return {f7, rs2, rs1, f3, rd, opc};
    endfunction

    function automatic logic [31:0] enc_s(input logic [2:0] f3, input logic [4:0] rs1, rs2,
                                          input logic [11:0] imm);
        return {imm[11:5], rs2, rs1, f3, imm[4:0], 7'h23};
    endfunction

    function automatic logic [31:0] enc_b(input logic [2:0] f3, input logic [4:0] rs1, rs2,
                                          input logic [12:0] imm);
        return {imm[12], imm[10:5], rs2, rs1, f3, imm[4:1], imm[11], 7'h63};
    endfunction

    function automatic logic [31:0] enc_j(input logic [4:0] rd, input logic [20:0] imm);
        return {imm[20], imm[10:1], imm[11], imm[19:12], rd, 7'h6f};
    endfunction
    // RV64 integer C plus the double-precision C.FLD/C.FSD/C.FLDSP/C.FSDSP (single-precision C.FLW/C.FSW are RV32 only).
    // Bit 32 distinguishes reserved encodings from legal NOP/HINT encodings.
    function automatic logic [32:0] expand_c(input logic [15:0] c);
        logic [31:0] x;
        logic        bad;
        logic [4:0]  rd;
        logic [4:0]  r1;
        logic [4:0]  r2;
        logic [11:0] imm;
        logic [20:0] jimm;
        logic [12:0] bimm;
        rd   = c[11:7];
        r1   = {2'b01, c[9:7]};
        r2   = {2'b01, c[4:2]};
        x    = 32'h00000013;
        bad  = 0;
        imm  = 0;
        jimm = 0;
        bimm = 0;
        case (c[1:0])
            0:
            case (c[15:13])
                0: begin  // ADDI4SPN
                    imm = {2'b0, c[10:7], c[12:11], c[5], c[6], 2'b0};
                    x   = enc_i(7'h13, 3'd0, r2, 5'd2, imm);
                    bad = imm == 0;
                end
                2: begin
                    imm = {5'b0, c[5], c[12:10], c[6], 2'b0};
                    x   = enc_i(7'h03, 3'd2, r2, r1, imm);
                end
                1: begin
                    imm = {4'b0, c[6:5], c[12:10], 3'b0};
                    x   = enc_i(7'h07, 3'd3, r2, r1, imm);
                end  // C.FLD
                3: begin
                    imm = {4'b0, c[6:5], c[12:10], 3'b0};
                    x   = enc_i(7'h03, 3'd3, r2, r1, imm);
                end
                5: begin
                    imm = {4'b0, c[6:5], c[12:10], 3'b0};
                    x   = {imm[11:5], r2, r1, 3'd3, imm[4:0], 7'h27};
                end  // C.FSD
                6: begin
                    imm = {5'b0, c[5], c[12:10], c[6], 2'b0};
                    x   = enc_s(3'd2, r1, r2, imm);
                end
                7: begin
                    imm = {4'b0, c[6:5], c[12:10], 3'b0};
                    x   = enc_s(3'd3, r1, r2, imm);
                end
                4:
                case (c[12:10])  // Zcb: C.LBU / C.LHU / C.LH / C.SB / C.SH
                    3'b000: begin
                        imm = {10'b0, c[5], c[6]};
                        x   = enc_i(7'h03, 3'd4, r2, r1, imm);
                    end
                    3'b001: begin
                        imm = {10'b0, c[5], 1'b0};
                        x   = enc_i(7'h03, c[6] ? 3'd1 : 3'd5, r2, r1, imm);
                    end
                    3'b010: begin
                        imm = {10'b0, c[5], c[6]};
                        x   = enc_s(3'd0, r1, r2, imm);
                    end
                    3'b011: begin
                        imm = {10'b0, c[5], 1'b0};
                        x   = enc_s(3'd1, r1, r2, imm);
                        bad = c[6];
                    end
                    default: bad = 1;
                endcase
                default: bad = 1;
            endcase
            1:
            case (c[15:13])
                0: begin
                    imm = {{6{c[12]}}, c[12], c[6:2]};
                    x   = enc_i(7'h13, 3'd0, rd, rd, imm);
                end
                1: begin
                    imm = {{6{c[12]}}, c[12], c[6:2]};
                    x   = enc_i(7'h1b, 3'd0, rd, rd, imm);
                    bad = rd == 0;
                end
                2: begin
                    imm = {{6{c[12]}}, c[12], c[6:2]};
                    x   = enc_i(7'h13, 3'd0, rd, 5'd0, imm);
                end
                3:
                if(rd == 2) begin
                    imm = {{2{c[12]}}, c[12], c[4:3], c[5], c[2], c[6], 4'b0};
                    x   = enc_i(7'h13, 3'd0, 5'd2, 5'd2, imm);
                    bad = imm == 0;
                end
                else if(rd[0] && {c[12], c[6:2]} == 0) begin
                    x   = 32'h00000013;  // Zcmop: C.MOP.n (rd = 1,3,..,15) is a NOP
                    bad = rd > 15;
                end
                else begin
                    x   = {{15{c[12]}}, c[6:2], rd, 7'h37};
                    bad = {c[12], c[6:2]} == 0;
                end
                4:
                case (c[11:10])
                    0: x = enc_i(7'h13, 3'd5, r1, r1, {6'b0, c[12], c[6:2]});
                    1: x = enc_i(7'h13, 3'd5, r1, r1, {6'b010000, c[12], c[6:2]});
                    2: x = enc_i(7'h13, 3'd7, r1, r1, {{6{c[12]}}, c[12], c[6:2]});
                    3:
                    if(!c[12])
                        case (c[6:5])
                            0: x = enc_r(7'h33, 7'h20, 3'd0, r1, r1, r2);
                            1: x = enc_r(7'h33, 7'd0, 3'd4, r1, r1, r2);
                            2: x = enc_r(7'h33, 7'd0, 3'd6, r1, r1, r2);
                            3: x = enc_r(7'h33, 7'd0, 3'd7, r1, r1, r2);
                        endcase
                    else
                        case (c[6:5])
                            0: x = enc_r(7'h3b, 7'h20, 3'd0, r1, r1, r2);
                            1: x = enc_r(7'h3b, 7'd0, 3'd0, r1, r1, r2);
                            2: x = enc_r(7'h33, 7'h01, 3'd0, r1, r1, r2);  // Zcb: C.MUL
                            3:
                            case (c[4:2])  // Zcb: unary operations on rd'
                                0: x = enc_i(7'h13, 3'd7, r1, r1, 12'h0ff);  // C.ZEXT.B
                                1: x = enc_i(7'h13, 3'd1, r1, r1, 12'h604);  // C.SEXT.B
                                2: x = enc_r(7'h3b, 7'h04, 3'd4, r1, r1, 5'd0);  // C.ZEXT.H
                                3: x = enc_i(7'h13, 3'd1, r1, r1, 12'h605);  // C.SEXT.H
                                4: x = enc_r(7'h3b, 7'h04, 3'd0, r1, r1, 5'd0);  // C.ZEXT.W (add.uw rd,rd,x0)
                                5: x = enc_i(7'h13, 3'd4, r1, r1, 12'hfff);  // C.NOT
                                default: bad = 1;
                            endcase
                        endcase
                endcase
                5: begin
                    jimm = {{9{c[12]}}, c[12], c[8], c[10:9], c[6], c[7], c[2], c[11], c[5:3], 1'b0};
                    x    = enc_j(5'd0, jimm);
                end
                6, 7: begin
                    bimm = {{4{c[12]}}, c[12], c[6:5], c[2], c[11:10], c[4:3], 1'b0};
                    x    = enc_b(c[13] ? 3'd1 : 3'd0, r1, 5'd0, bimm);
                end
            endcase
            2:
            case (c[15:13])
                0: x = enc_i(7'h13, 3'd1, rd, rd, {6'b0, c[12], c[6:2]});
                1: begin
                    imm = {3'b0, c[4:2], c[12], c[6:5], 3'b0};
                    x   = enc_i(7'h07, 3'd3, rd, 5'd2, imm);
                end  // C.FLDSP
                2: begin
                    imm = {4'b0, c[3:2], c[12], c[6:4], 2'b0};
                    x   = enc_i(7'h03, 3'd2, rd, 5'd2, imm);
                    bad = rd == 0;
                end
                3: begin
                    imm = {3'b0, c[4:2], c[12], c[6:5], 3'b0};
                    x   = enc_i(7'h03, 3'd3, rd, 5'd2, imm);
                    bad = rd == 0;
                end
                4:
                if(!c[12]) begin
                    if(c[6:2] == 0) begin
                        x   = enc_i(7'h67, 3'd0, 5'd0, rd, 12'd0);
                        bad = rd == 0;
                    end
                    else x = enc_r(7'h33, 7'd0, 3'd0, rd, 5'd0, c[6:2]);
                end
                else begin
                    if(c[6:2] == 0) x = (rd == 0)? 32'h00100073 : enc_i(7'h67, 3'd0, 5'd1, rd, 12'd0);
                    else x = enc_r(7'h33, 7'd0, 3'd0, rd, rd, c[6:2]);
                end
                5: begin
                    imm = {3'b0, c[9:7], c[12:10], 3'b0};
                    x   = {imm[11:5], c[6:2], 5'd2, 3'd3, imm[4:0], 7'h27};
                end  // C.FSDSP
                6: begin
                    imm = {4'b0, c[8:7], c[12:9], 2'b0};
                    x   = enc_s(3'd2, 5'd2, c[6:2], imm);
                end
                7: begin
                    imm = {3'b0, c[9:7], c[12:10], 3'b0};
                    x   = enc_s(3'd3, 5'd2, c[6:2], imm);
                end
                default: bad = 1;
            endcase
            default: bad = 1;
        endcase
        return {bad, x};
    endfunction

    function automatic neo_decoded_t decode32(input logic [31:0] x, input logic [63:0] pc,
                                              input logic [2:0] length_bytes);
        neo_decoded_t d;
        logic         bad;
        logic         word_op;
        logic [6:0]   opc;
        logic [6:0]   f7;
        logic [2:0]   f3;
        d                   = '0;
        d.pc                = pc;
        d.insn              = x;
        d.length_bytes      = length_bytes;
        d.predicted_next_pc = pc + 64'(length_bytes);
        d.fu                = NEO_FU_INT;
        d.dst_file          = NEO_REGFILE_GPR;
        d.arch_dst          = x[11:7];
        d.dst_count         = (x[11:7] != 0)? 4'd1 : 4'd0;
        d.arch_src[0]       = x[19:15];
        d.arch_src[1]       = x[24:20];
        d.src_file[0]       = NEO_REGFILE_GPR;
        d.src_file[1]       = NEO_REGFILE_GPR;
        bad                 = 0;
        opc                 = x[6:0];
        f3                  = x[14:12];
        f7                  = x[31:25];
        word_op             = opc inside {7'h1b, 7'h3b};
        case (opc)
            7'h37, 7'h17: begin
                d.imm    = {{32{x[31]}}, x[31:12], 12'b0};
                d.alu_op = (opc == 7'h37)? NEO_ALU_OP_LUI : NEO_ALU_OP_AUIPC;
            end
            7'h6f: begin
                d.fu  = NEO_FU_BR;
                d.imm = {{43{x[31]}}, x[31], x[19:12], x[20], x[30:21], 1'b0};
            end
            7'h67: begin
                d.fu       = NEO_FU_BR;
                d.src_used = 1;
                d.imm      = {{52{x[31]}}, x[31:20]};
                bad        = f3 != 0;
            end
            7'h63: begin
                d.fu        = NEO_FU_BR;
                d.src_used  = 3;
                d.dst_count = 0;
                d.imm       = {{51{x[31]}}, x[31], x[7], x[30:25], x[11:8], 1'b0};
                bad         = f3 inside {2, 3};
            end
            7'h13, 7'h1b: begin
                d.src_used = 1;
                d.imm      = {{52{x[31]}}, x[31:20]};
                case (f3)
                    0: d.alu_op = (word_op)? NEO_ALU_OP_ADDW : NEO_ALU_OP_ADD;
                    2: begin
                        d.alu_op = NEO_ALU_OP_SLT;
                        bad      = word_op;
                    end
                    3: begin
                        d.alu_op = NEO_ALU_OP_SLTU;
                        bad      = word_op;
                    end
                    4: begin
                        d.alu_op = NEO_ALU_OP_XOR;
                        bad      = word_op;
                    end
                    6: begin
                        d.alu_op = NEO_ALU_OP_OR;
                        bad      = word_op;
                    end
                    7: begin
                        d.alu_op = NEO_ALU_OP_AND;
                        bad      = word_op;
                    end
                    1: begin
                        d.alu_op = (word_op)? NEO_ALU_OP_SLLW : NEO_ALU_OP_SLL;
                        bad      = (word_op)? f7 != 0 : x[31:26] != 0;
                    end
                    5: begin
                        d.alu_op = (word_op)? (x[30] ? NEO_ALU_OP_SRAW : NEO_ALU_OP_SRLW) :
                            (x[30] ? NEO_ALU_OP_SRA : NEO_ALU_OP_SRL);
                        bad = (word_op)? !(f7 inside {0, 7'h20}) : !(x[31:26] inside {0, 6'h10});
                    end
                endcase
                // Zbb unary and rotate, Zbs immediate, Zba SLLI.UW.
                if(f3 == 1 && f7 == 7'h30 && x[24:20] inside {0, 1, 2}) begin
                    bad = 0;
                    case (x[24:20])
                        0: d.alu_op = (word_op)? NEO_ALU_OP_CLZW : NEO_ALU_OP_CLZ;
                        1: d.alu_op = (word_op)? NEO_ALU_OP_CTZW : NEO_ALU_OP_CTZ;
                        2: d.alu_op = (word_op)? NEO_ALU_OP_CPOPW : NEO_ALU_OP_CPOP;
                    endcase
                end
                if(!word_op && f3 == 1 && f7 == 7'h30 && x[24:20] inside {4, 5}) begin
                    bad      = 0;
                    d.alu_op = (x[20])? NEO_ALU_OP_SEXT_H : NEO_ALU_OP_SEXT_B;
                end
                if(f3 == 5 && (word_op ? f7 == 7'h30 : x[31:26] == 6'h18)) begin
                    bad      = 0;
                    d.alu_op = (word_op)? NEO_ALU_OP_RORW : NEO_ALU_OP_ROR;
                end
                if(!word_op && f3 == 5 && x[31:20] == 12'h287) begin
                    bad      = 0;
                    d.alu_op = NEO_ALU_OP_ORC_B;
                end
                if(!word_op && f3 == 5 && x[31:20] == 12'h6b8) begin
                    bad      = 0;
                    d.alu_op = NEO_ALU_OP_REV8;
                end
                if(!word_op && f3 inside {1, 5} && x[31:26] inside {6'h12, 6'h1a, 6'h0a}) begin
                    if(f3 == 1) begin
                        bad = 0;
                        case (x[31:26])
                            6'h12: d.alu_op = NEO_ALU_OP_BCLR;
                            6'h1a: d.alu_op = NEO_ALU_OP_BINV;
                            6'h0a: d.alu_op = NEO_ALU_OP_BSET;
                        endcase
                    end
                    else if(x[31:26] == 6'h12) begin
                        bad      = 0;
                        d.alu_op = NEO_ALU_OP_BEXT;
                    end
                end
                if(word_op && f3 == 1 && x[31:26] == 6'h02) begin
                    bad      = 0;
                    d.alu_op = NEO_ALU_OP_SLLI_UW;
                end
            end
            7'h33, 7'h3b: begin
                d.src_used = 3;
                if(f7 == 1) begin
                    d.fu = (f3[2])? NEO_FU_DIV : NEO_FU_MUL;
                    bad  = word_op && !f3[2] && f3 != 0;
                end
                else begin
                    bad = 1;
                    if(f7 == 0) begin
                        bad = 0;
                        case (f3)
                            0: d.alu_op = (word_op)? NEO_ALU_OP_ADDW : NEO_ALU_OP_ADD;
                            1: d.alu_op = (word_op)? NEO_ALU_OP_SLLW : NEO_ALU_OP_SLL;
                            2: begin
                                d.alu_op = NEO_ALU_OP_SLT;
                                bad      = word_op;
                            end
                            3: begin
                                d.alu_op = NEO_ALU_OP_SLTU;
                                bad      = word_op;
                            end
                            4: begin
                                d.alu_op = NEO_ALU_OP_XOR;
                                bad      = word_op;
                            end
                            5: d.alu_op = (word_op)? NEO_ALU_OP_SRLW : NEO_ALU_OP_SRL;
                            6: begin
                                d.alu_op = NEO_ALU_OP_OR;
                                bad      = word_op;
                            end
                            7: begin
                                d.alu_op = NEO_ALU_OP_AND;
                                bad      = word_op;
                            end
                        endcase
                    end
                    if(f7 == 7'h20)
                        case (f3)
                            0: begin
                                bad      = 0;
                                d.alu_op = (word_op)? NEO_ALU_OP_SUBW : NEO_ALU_OP_SUB;
                            end
                            5: begin
                                bad      = 0;
                                d.alu_op = (word_op)? NEO_ALU_OP_SRAW : NEO_ALU_OP_SRA;
                            end
                            4:
                            if(!word_op) begin
                                bad      = 0;
                                d.alu_op = NEO_ALU_OP_XNOR;
                            end
                            6:
                            if(!word_op) begin
                                bad      = 0;
                                d.alu_op = NEO_ALU_OP_ORN;
                            end
                            7:
                            if(!word_op) begin
                                bad      = 0;
                                d.alu_op = NEO_ALU_OP_ANDN;
                            end
                            default: ;
                        endcase
                    if(f7 == 7'h30 && f3 inside {1, 5}) begin
                        bad      = 0;
                        d.alu_op = (word_op)? (f3 == 1 ? NEO_ALU_OP_ROLW : NEO_ALU_OP_RORW) :
                            (f3 == 1 ? NEO_ALU_OP_ROL : NEO_ALU_OP_ROR);
                    end
                    if(f7 == 7'h10 && f3 inside {2, 4, 6}) begin
                        bad = 0;
                        case (f3)
                            2: d.alu_op = (word_op)? NEO_ALU_OP_SH1ADD_UW : NEO_ALU_OP_SH1ADD;
                            4: d.alu_op = (word_op)? NEO_ALU_OP_SH2ADD_UW : NEO_ALU_OP_SH2ADD;
                            6: d.alu_op = (word_op)? NEO_ALU_OP_SH3ADD_UW : NEO_ALU_OP_SH3ADD;
                        endcase
                    end
                    if(word_op && f7 == 7'h04 && f3 == 0) begin
                        bad      = 0;
                        d.alu_op = NEO_ALU_OP_ADD_UW;
                    end
                    if(word_op && f7 == 7'h04 && f3 == 4 && x[24:20] == 0) begin
                        bad        = 0;
                        d.alu_op   = NEO_ALU_OP_ZEXT_H;
                        d.src_used = 1;
                    end
                    if(!word_op && f7 == 7'h05 && f3 inside {4, 5, 6, 7}) begin
                        bad = 0;
                        case (f3)
                            4: d.alu_op = NEO_ALU_OP_MIN;
                            5: d.alu_op = NEO_ALU_OP_MINU;
                            6: d.alu_op = NEO_ALU_OP_MAX;
                            7: d.alu_op = NEO_ALU_OP_MAXU;
                        endcase
                    end
                    if(!word_op && f7 inside {7'h24, 7'h34, 7'h14} && f3 == 1) begin
                        bad = 0;
                        case (f7)
                            7'h24: d.alu_op = NEO_ALU_OP_BCLR;
                            7'h34: d.alu_op = NEO_ALU_OP_BINV;
                            7'h14: d.alu_op = NEO_ALU_OP_BSET;
                        endcase
                    end
                    if(!word_op && f7 == 7'h24 && f3 == 5) begin
                        bad      = 0;
                        d.alu_op = NEO_ALU_OP_BEXT;
                    end
                    if(!word_op && f7 == 7'h07 && f3 inside {5, 7}) begin
                        bad      = 0;
                        d.alu_op = (f3 == 5)? NEO_ALU_OP_CZERO_EQZ : NEO_ALU_OP_CZERO_NEZ;
                    end
                end
            end
            7'h57: begin  // OP-V: vsetvli / vsetivli / vsetvl run in the CSR file (serializing: vl and vtype size every younger vector instruction)
                if(f3 == 3'd7) begin
                    d.fu          = NEO_FU_CSR;
                    d.serializing = 1;
                    if(!x[31]) d.src_used = 1;
                    else if(x[31:30] == 2'b11) d.src_used = 0;
                    else begin
                        d.src_used = 3;
                        bad        = x[31:25] != 7'h40;
                    end
                end
                else begin
                    // Vector arithmetic: only the registers are classified here; the group sizes (LMUL, EMUL, NF) and the legality of the
                    // encoding come from the vector plan in rename, once the preceding vsetvli has retired and vl / vtype are committed.
                    logic [5:0] f6;
                    logic [4:0] sel;
                    f6            = x[31:26];
                    sel           = x[19:15];
                    d.fu          = NEO_FU_VEC;
                    d.dst_file    = NEO_REGFILE_VR;
                    d.dst_count   = 1;
                    d.src_used    = 4'b0010;
                    d.src_file[0] = NEO_REGFILE_VR;
                    d.src_file[1] = NEO_REGFILE_VR;
                    d.src_file[2] = NEO_REGFILE_VR;
                    d.arch_src[2] = x[11:7];
                    if(f3 == 3'd3) d.src_used[0] = 0;
                    else begin
                        d.src_used[0] = 1;
                        if(f3 == 3'd4 || f3 == 3'd6) d.src_file[0] = NEO_REGFILE_GPR;
                        else if(f3 == 3'd5) d.src_file[0] = NEO_REGFILE_FPR;
                    end
                    if(f3 == 3'd2 && f6 == 6'b010000 &&
                       (sel == 5'd0 || sel == 5'd16 || sel == 5'd17)) begin  // vmv.x.s, vcpop.m, vfirst.m
                        d.dst_file    = NEO_REGFILE_GPR;
                        d.dst_count   = (x[11:7] != 0)? 4'd1 : 4'd0;
                        d.src_used[0] = 0;
                    end
                    else if(f3 == 3'd1 && f6 == 6'b010000 && sel == 5'd0) begin  // vfmv.f.s
                        d.dst_file    = NEO_REGFILE_FPR;
                        d.dst_count   = 1;
                        d.src_used[0] = 0;
                    end
                    else d.src_used[2] = 1;  // old vd (tail / mask / inactive elements)
                end
            end
            7'h03: begin
                d.fu       = NEO_FU_LOAD;
                d.src_used = 1;
                d.imm      = {{52{x[31]}}, x[31:20]};
                bad        = f3 == 7;
            end
            7'h23: begin
                d.fu        = NEO_FU_STA;
                d.src_used  = 3;
                d.dst_count = 0;
                d.imm       = {{52{x[31]}}, x[31:25], x[11:7]};
                bad         = f3 > 3;
            end
            7'h2f: begin
                d.fu          = NEO_FU_AMO;
                d.src_used    = 3;
                d.serializing = 1;
                bad           = !(f3 inside {2, 3}) || !(x[31:27] inside {0, 1, 2, 3, 4, 8, 12, 16, 20, 24, 28});
                if(x[31:27] == 2) begin
                    d.src_used = 1;
                    if(x[24:20] != 0) bad = 1;
                end
            end
            7'h0f: begin
                d.fu          = NEO_FU_FENCE;
                d.serializing = 1;
                d.dst_count   = 0;
                bad           = !(f3 inside {0, 1, 2});
                // Zicbom / Zicboz: CBO.INVAL / CLEAN / FLUSH / ZERO run on the AMO path (rs1 = block address, imm12 selects the operation)
                if(f3 == 2) begin
                    d.fu       = NEO_FU_AMO;
                    d.src_used = 1;
                    bad        = !(x[11:7] == 0 && x[31:20] inside {12'h000, 12'h001, 12'h002, 12'h004});
                end
            end
            7'h73: begin
                d.serializing = 1;
                if(f3 == 3'd4 && x[31] && x[29:28] == 2'b00 && (x[25:22] == 4'b0111 || x[25])) begin
                    // Zimop: MOP.R.n / MOP.RR.n write zero to rd
                    d.serializing = 0;
                    d.fu          = NEO_FU_INT;
                    d.alu_op      = NEO_ALU_OP_LUI;
                    d.imm         = 64'b0;
                    d.src_used    = 0;
                end
                else if(x[31:20] inside {12'h00d, 12'h01d} && f3 == 0 && x[19:7] == 0) begin
                    // Zawrs: WRS.NTO / WRS.STO may return at once
                    d.serializing = 0;
                    d.fu          = NEO_FU_INT;
                    d.alu_op      = NEO_ALU_OP_ADD;
                    d.imm         = 64'b0;
                    d.src_used    = 0;
                    d.dst_count   = 0;
                end
                else if(f3 == 3'd4 && x[31:28] == 4'b0110) begin
                    // H extension: HLV.B/H/W/D(U), HLVX.HU/WU and HSV.B/H/W/D act like loads and stores translated as the guest (V=1) with the privilege hstatus.SPVP.
                    // They serialize so the context (V, privilege, hstatus, vsstatus) is exact at rename, where legality is decided.
                    d.imm = 64'b0;
                    if(x[25]) begin
                        d.fu        = NEO_FU_STA;
                        d.src_used  = 3;
                        d.dst_count = 0;
                        bad         = x[11:7] != 0;
                    end
                    else begin
                        d.fu       = NEO_FU_LOAD;
                        d.src_used = 1;
                        case (x[27:26])
                            2'd3: bad = x[24:20] != 0;
                            default: bad = !(x[24:20] inside {5'd0, 5'd1, 5'd3});
                        endcase
                    end
                end
                else if(f3 inside {1, 2, 3, 5, 6, 7}) begin
                    d.fu       = NEO_FU_CSR;
                    d.src_used = (f3[2])? 4'd0 : 4'd1;
                    d.imm      = {52'b0, x[31:20]};
                end
                else begin
                    d.fu        = NEO_FU_SYSTEM;
                    d.dst_count = 0;
                    // SFENCE.VMA / SINVAL.VMA (Svinval) / HFENCE.*; SFENCE.W.INVAL and SFENCE.INVAL.IR (funct7 0x0c) take no registers
                    bad         = f3 != 0 || x[11:7] != 0 ||
                        !(x[31:20] inside {12'h000, 12'h001, 12'h102, 12'h302, 12'h105} || x[31:25] inside {
                            7'h09, 7'h0b, 7'h11, 7'h31} || (x[31:25] == 7'h0c && x[24:21] == 0 && x[19:15] == 0));
                    if(x[31:25] inside {7'h09, 7'h0b, 7'h11, 7'h31}) d.src_used = 3;
                    else if(x[19:15] != 0) bad = 1;
                end
            end
            7'h07: begin  // FLH / FLW / FLD; widths 0, 5, 6, 7 are vector loads
                if(f3 inside {3'd0, 3'd5, 3'd6, 3'd7}) begin
                    d.fu          = NEO_FU_VEC;
                    d.serializing = 1;
                    d.dst_file    = NEO_REGFILE_VR;
                    d.dst_count   = 1;
                    d.src_used    = 4'b0101;
                    d.src_file[0] = NEO_REGFILE_GPR;
                    d.src_file[2] = NEO_REGFILE_VR;
                    d.arch_src[2] = x[11:7];
                    if(x[27:26] == 2'd2) begin
                        d.src_used[1] = 1;
                        d.src_file[1] = NEO_REGFILE_GPR;
                    end  // strided: rs2
                    else if(x[27:26] != 2'd0) begin
                        d.src_used[1] = 1;
                        d.src_file[1] = NEO_REGFILE_VR;
                    end  // indexed: vs2
                end
                else begin
                    d.fu        = NEO_FU_LOAD;
                    d.src_used  = 1;
                    d.imm       = {{52{x[31]}}, x[31:20]};
                    d.dst_file  = NEO_REGFILE_FPR;
                    d.dst_count = 1;
                    bad         = !(f3 inside {1, 2, 3});
                end
            end
            7'h27: begin  // FSH / FSW / FSD: address from the integer base, data from the FPR; widths 0, 5, 6, 7 are vector stores
                if(f3 inside {3'd0, 3'd5, 3'd6, 3'd7}) begin
                    d.fu          = NEO_FU_VEC;
                    d.serializing = 1;
                    d.dst_count   = 0;
                    d.src_used    = 4'b0101;
                    d.src_file[0] = NEO_REGFILE_GPR;
                    d.src_file[2] = NEO_REGFILE_VR;
                    d.arch_src[2] = x[11:7];
                    if(x[27:26] == 2'd2) begin
                        d.src_used[1] = 1;
                        d.src_file[1] = NEO_REGFILE_GPR;
                    end
                    else if(x[27:26] != 2'd0) begin
                        d.src_used[1] = 1;
                        d.src_file[1] = NEO_REGFILE_VR;
                    end
                end
                else begin
                    d.fu          = NEO_FU_STA;
                    d.src_used    = 3;
                    d.dst_count   = 0;
                    d.imm         = {{52{x[31]}}, x[31:25], x[11:7]};
                    d.src_file[1] = NEO_REGFILE_FPR;
                    bad           = !(f3 inside {1, 2, 3});
                end
            end
            7'h43, 7'h47, 7'h4b, 7'h4f: begin  // FMADD / FMSUB / FNMSUB / FNMADD
                d.fu          = NEO_FU_FP;
                d.src_used    = 7;
                d.arch_src[2] = x[31:27];
                d.src_file[0] = NEO_REGFILE_FPR;
                d.src_file[1] = NEO_REGFILE_FPR;
                d.src_file[2] = NEO_REGFILE_FPR;
                d.dst_file    = NEO_REGFILE_FPR;
                d.dst_count   = 1;
                bad           = x[26:25] == 2'd3 || f3 == 3'd5 || f3 == 3'd6;
            end
            7'h53: begin  // OP-FP (F, D, Zfh); Q and Zfa are not implemented
                logic rm_bad;
                rm_bad        = f3 == 3'd5 || f3 == 3'd6;
                d.fu          = NEO_FU_FP;
                d.src_used    = 3;
                d.src_file[0] = NEO_REGFILE_FPR;
                d.src_file[1] = NEO_REGFILE_FPR;
                d.dst_file    = NEO_REGFILE_FPR;
                d.dst_count   = 1;
                bad           = x[26:25] == 2'd3;
                case (x[31:27])
                    5'd0, 5'd1, 5'd2, 5'd3: bad |= rm_bad;  // FADD FSUB FMUL FDIV
                    5'd11: begin
                        d.src_used = 1;
                        bad        |= rm_bad || x[24:20] != 0;
                    end  // FSQRT
                    5'd4: bad |= !(f3 inside {0, 1, 2});  // FSGNJ FSGNJN FSGNJX
                    5'd5: bad |= !(f3 inside {0, 1, 2, 3});  // FMIN FMAX FMINM FMAXM (Zfa)
                    5'd8: begin
                        d.src_used = 1;
                        bad        |= rm_bad;  // FCVT.fmt.fmt, FROUND / FROUNDNX (Zfa)
                        if(x[24:20] == 5'd4 || x[24:20] == 5'd5) bad |= 0;
                        else bad |= x[24:20] > 2 || x[22:20] == {1'b0, x[26:25]};
                    end
                    5'd20: begin
                        d.dst_file  = NEO_REGFILE_GPR;
                        d.dst_count = (x[11:7] != 0)? 4'd1 : 4'd0;
                        bad         |= !(f3 inside {0, 1, 2, 4, 5});
                    end  // FLE FLT FEQ, FLEQ FLTQ (Zfa)
                    5'd28: begin
                        d.dst_file  = NEO_REGFILE_GPR;
                        d.dst_count = (x[11:7] != 0)? 4'd1 : 4'd0;
                        d.src_used  = 1;
                        bad         |= x[24:20] != 0 || !(f3 inside {0, 1});
                    end  // FMV.X / FCLASS
                    5'd24: begin
                        d.dst_file  = NEO_REGFILE_GPR;
                        d.dst_count = (x[11:7] != 0)? 4'd1 : 4'd0;
                        d.src_used  = 1;  // FCVT.int.fmt, FCVTMOD.W.D (Zfa)
                        if(x[24:20] == 5'd8) bad |= !(x[26:25] == 2'd1 && f3 == 3'd1);
                        else bad |= rm_bad || x[24:22] != 0;
                    end
                    5'd26: begin
                        d.src_file[0] = NEO_REGFILE_GPR;
                        d.src_used    = 1;
                        bad           |= rm_bad || x[24:22] != 0;
                    end  // FCVT.fmt.int
                    5'd30: begin  // FMV.fmt.X, FLI (Zfa)
                        if(x[24:20] == 5'd1) begin
                            d.src_used = 0;
                            bad        |= f3 != 0;
                        end
                        else begin
                            d.src_file[0] = NEO_REGFILE_GPR;
                            d.src_used    = 1;
                            bad           |= x[24:20] != 0 || f3 != 0;
                        end
                    end
                    default: bad = 1;
                endcase
            end
            default: bad = 1;
        endcase
        if(bad) begin
            d.fault.valid = 1;
            d.fault.cause = 2;
            d.fault.tval  = {32'b0, x};
            d.src_used    = 0;
            d.dst_count   = 0;
            d.serializing = 0;
        end
        return d;
    endfunction

endpackage
