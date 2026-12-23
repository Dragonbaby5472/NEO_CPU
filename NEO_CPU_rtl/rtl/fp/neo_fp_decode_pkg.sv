// =====================================================================
// File        : neo_fp_decode_pkg.sv
// Author      : Neo Tsai
// Description : FP command decode for the scalar and vector FP pipes: fp_command_t,
//               Zfa FLI constants, vector source / output widths, the decode_fp()
//               command builder and multiply_terms() (first arithmetic stage).
// Note        : operation: 0 add, 1 sub, 2 mul, 3 FMA, 4 FP to FP convert /
//               round, 5 integer to FP.
//               bypass = 1 means the answer is already formed by the
//               decoder.
// =====================================================================
package neo_fp_decode_pkg;
    import neo_contract_types_pkg::*;
    import neo_fp_math_pkg::*;

    typedef struct packed {
        fp_number_t  a;
        fp_number_t  b;
        fp_number_t  c;
        logic [63:0] raw_a;
        logic [63:0] raw_b;
        logic [63:0] raw_c;
        logic [63:0] integer_magnitude;
        logic [3:0]  operation;
        logic        negate_product;
        logic        negate_addend;
        logic        integer_sign;
        logic [1:0]  fmt;
        logic [2:0]  rm;
        logic        bypass;
        logic        illegal;
        fp_answer_t  answer;
    } fp_command_t;
    // RISC-V Zfa 1.0 Table 1; FLI never raises exception flags.
    function automatic logic [63:0] fli_constant(input int fmt, index); //0 S 1 D 2 H
        case (fmt)
            0:
            case (index)
                0: return 64'h00000000bf800000;
                1: return 64'h0000000000800000;
                2: return 64'h0000000037800000;
                3: return 64'h0000000038000000;
                4: return 64'h000000003b800000;
                5: return 64'h000000003c000000;
                6: return 64'h000000003d800000;
                7: return 64'h000000003e000000;
                8: return 64'h000000003e800000;
                9: return 64'h000000003ea00000;
                10: return 64'h000000003ec00000;
                11: return 64'h000000003ee00000;
                12: return 64'h000000003f000000;
                13: return 64'h000000003f200000;
                14: return 64'h000000003f400000;
                15: return 64'h000000003f600000;
                16: return 64'h000000003f800000;
                17: return 64'h000000003fa00000;
                18: return 64'h000000003fc00000;
                19: return 64'h000000003fe00000;
                20: return 64'h0000000040000000;
                21: return 64'h0000000040200000;
                22: return 64'h0000000040400000;
                23: return 64'h0000000040800000;
                24: return 64'h0000000041000000;
                25: return 64'h0000000041800000;
                26: return 64'h0000000043000000;
                27: return 64'h0000000043800000;
                28: return 64'h0000000047000000;
                29: return 64'h0000000047800000;
                30: return 64'h000000007f800000;
                31: return 64'h000000007fc00000;
                default: return 0;
            endcase
            1:
            case (index)
                0: return 64'hbff0000000000000;
                1: return 64'h0010000000000000;
                2: return 64'h3ef0000000000000;
                3: return 64'h3f00000000000000;
                4: return 64'h3f70000000000000;
                5: return 64'h3f80000000000000;
                6: return 64'h3fb0000000000000;
                7: return 64'h3fc0000000000000;
                8: return 64'h3fd0000000000000;
                9: return 64'h3fd4000000000000;
                10: return 64'h3fd8000000000000;
                11: return 64'h3fdc000000000000;
                12: return 64'h3fe0000000000000;
                13: return 64'h3fe4000000000000;
                14: return 64'h3fe8000000000000;
                15: return 64'h3fec000000000000;
                16: return 64'h3ff0000000000000;
                17: return 64'h3ff4000000000000;
                18: return 64'h3ff8000000000000;
                19: return 64'h3ffc000000000000;
                20: return 64'h4000000000000000;
                21: return 64'h4004000000000000;
                22: return 64'h4008000000000000;
                23: return 64'h4010000000000000;
                24: return 64'h4020000000000000;
                25: return 64'h4030000000000000;
                26: return 64'h4060000000000000;
                27: return 64'h4070000000000000;
                28: return 64'h40e0000000000000;
                29: return 64'h40f0000000000000;
                30: return 64'h7ff0000000000000;
                31: return 64'h7ff8000000000000;
                default: return 0;
            endcase
            2:
            case (index)
                0: return 64'h000000000000bc00;
                1: return 64'h0000000000000400;
                2: return 64'h0000000000000100;
                3: return 64'h0000000000000200;
                4: return 64'h0000000000001c00;
                5: return 64'h0000000000002000;
                6: return 64'h0000000000002c00;
                7: return 64'h0000000000003000;
                8: return 64'h0000000000003400;
                9: return 64'h0000000000003500;
                10: return 64'h0000000000003600;
                11: return 64'h0000000000003700;
                12: return 64'h0000000000003800;
                13: return 64'h0000000000003900;
                14: return 64'h0000000000003a00;
                15: return 64'h0000000000003b00;
                16: return 64'h0000000000003c00;
                17: return 64'h0000000000003d00;
                18: return 64'h0000000000003e00;
                19: return 64'h0000000000003f00;
                20: return 64'h0000000000004000;
                21: return 64'h0000000000004100;
                22: return 64'h0000000000004200;
                23: return 64'h0000000000004400;
                24: return 64'h0000000000004800;
                25: return 64'h0000000000004c00;
                26: return 64'h0000000000005800;
                27: return 64'h0000000000005c00;
                28: return 64'h0000000000007800;
                29: return 64'h0000000000007c00;
                30: return 64'h0000000000007c00;
                31: return 64'h0000000000007e00;
                default: return 0;
            endcase
            default: return 0;
        endcase
    endfunction

    function automatic int fp_format(input int width);
        return (width == 16)? 2 : (width == 32 ? 0 : (width == 64 ? 1 : 3));
    endfunction

    function automatic int output_width(input logic [31:0] insn, input logic [63:0] vtype);
        int w;
        int f6;
        int selector;
        w        = 8 << int'(vtype[5:3]);
        f6       = int'(insn[31:26]);
        selector = int'(insn[19:15]);
        if((f6 == 18 && selector >= 8 && selector < 16) ||
           f6 inside {48, 50, 52, 54, 56, 60, 61, 62, 63})
            w *= 2;
        return w;
    endfunction

    function automatic int source_width(input logic [31:0] insn, input logic [63:0] vtype,
                                        input int source);
        int w;
        int f6;
        int selector;
        w        = 8 << int'(vtype[5:3]);
        f6       = int'(insn[31:26]);
        selector = int'(insn[19:15]);
        if(source == 2) return output_width(insn, vtype);
        if(f6 == 18 && selector >= 16) w *= 2;
        if(source == 1 && (f6 == 52 || f6 == 54)) w *= 2;
        return w;
    endfunction
    // Ratified V 1.0 sections 18.4/18.5. Full Zvfh is this build's profile;
    // explicit arguments also allow a minimal-profile integration to reject H ALU.
    function automatic logic vector_fp_width_legal(input logic [31:0] insn, input logic [63:0] vt,
                                                   input logic zvfh = 1, input logic zvfhmin = 1);
        int sw;
        int fc;
        int sel;
        sw  = 8 << int'(vt[5:3]);
        fc  = int'(insn[31:26]);
        sel = int'(insn[19:15]);
        if(sw == 8)
            return zvfh && insn[14:12] == 1 && fc == 18 && (sel inside {10, 11, 16, 17, 22, 23});
        if(sw == 16) return zvfh || (zvfhmin && insn[14:12] == 1 && fc == 18 && (sel inside {12, 20}));
        return sw == 32 || sw == 64;
    endfunction

    function automatic fp_command_t decode_fp(input logic [31:0] insn, input logic vector_mode,
                                              input logic [63:0] vtype, input logic [2:0] rm,
                                                                                        input logic [63:0] aa, bb, cc);
        fp_command_t d;
        int          fmt;
        int          srcfmt;
        int          f5;
        int          f3;
        int          rs2;
        int          opc;
        int          f6;
        int          aw;
        int          bw;
        int          afmt;
        int          bfmt;
        logic        check_box;
        logic        cmp;
        logic        sgn;
        logic [63:0] a;
        logic [63:0] b;
        logic [63:0] c;
        logic [63:0] t;
        fp_number_t  n;
        fp_answer_t  tmp;
        d   = '0;
        fmt = (vector_mode)? fp_format(output_width(insn, vtype)) : int'(insn[26:25]);
        if(vector_mode && vtype[5:3] == 0 && insn[14:12] == 1 && insn[31:26] == 18 &&
           (insn[19:15] inside {16, 17, 22, 23}))
            fmt   = 2;
        d.fmt     = 2'(fmt);
        d.rm      = rm;
        d.bypass  = 1;
        d.illegal = 0;
        f5        = int'(insn[31:27]);
        f3        = int'(insn[14:12]);
        rs2       = int'(insn[24:20]);
        opc       = int'(insn[6:0]);
        f6        = int'(insn[31:26]);
        check_box = !vector_mode;
        a         = unbox(aa, fmt, check_box);
        b         = unbox(bb, fmt, check_box);
        c         = unbox(cc, fmt, check_box);
        if(vector_mode) begin
            // Vector operands follow architectural rs1,rs2,old-vd order. Arithmetic
            // generally computes vs2 OP vs1; FMA handles its distinct operand order.
            aw   = source_width(insn, vtype, 1);
            bw   = source_width(insn, vtype, 0);
            afmt = fp_format(aw);
            bfmt = fp_format(bw);
            a    = unbox(bb, afmt, 1'(0));
            b    = unbox(aa, bfmt, f3 == 5);
            c    = unbox(cc, fmt, 1'(0));
        end
        d.raw_a = a;
        d.raw_b = b;
        d.raw_c = c;
        d.a     = unpack(a, vector_mode ? afmt : fmt);
        d.b     = unpack(b, vector_mode ? bfmt : fmt);
        d.c     = unpack(c, fmt);
        if(fmt > 2 || rm > 4 || (vector_mode && !vector_fp_width_legal(insn, vtype))) begin
            d.illegal = 1;
            return d;
        end
        if(!vector_mode && (opc inside {7'h43, 7'h47, 7'h4b, 7'h4f})) begin
            d.bypass         = 0;
            d.operation      = 3;
            d.negate_product = insn[3];
            d.negate_addend  = insn[2];
        end
        else if((!vector_mode && opc == 7'h53 && (f5 inside {0, 1, 2})) ||
                    (vector_mode && (f6 inside {0, 2, 36, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 50,
                                                52, 54, 56, 60, 61, 62, 63}))) begin
            d.bypass = 0;
            if(!vector_mode) d.operation = 4'(f5);
            else
                case (f6)
                    0, 48, 52: d.operation = 0;
                    2, 50, 54: d.operation = 1;
                    36, 56: d.operation = 2;
                    39: begin
                        d.operation = 1;
                        n           = d.a;
                        d.a         = d.b;
                        d.b         = n;
                    end
                    40, 41, 42, 43, 44, 45, 46, 47, 60, 61, 62, 63: begin
                        d.operation = 3;
                        if(f6 < 44) begin
                            d.b     = d.c;
                            d.raw_b = c;
                            d.c     = unpack(a, fmt);
                            d.raw_c = a;
                            d.a     = unpack(b, fmt);
                            d.raw_a = b;
                        end
                        d.negate_product = (f6 == 41 || f6 == 43 || f6 == 45 || f6 == 47 || f6 == 61 ||
                                            f6 == 63);
                        d.negate_addend = (f6 == 41 || f6 == 42 || f6 == 45 || f6 == 46 || f6 == 61 ||
                                           f6 == 62);
                    end
                    default: d.illegal = 1;
                endcase
        end
        else if(vector_mode && f6 == 18) begin
            int   selector;
            int   outw;
            logic is_unsigned;
            selector    = int'(insn[19:15]);
            outw        = output_width(insn, vtype);
            is_unsigned = !selector[0];
            if(selector inside {0, 1, 6, 7, 8, 9, 14, 15, 16, 17, 22, 23}) begin
                d.answer =
                    to_integer(d.a, outw, is_unsigned, (selector inside {6, 7, 14, 15, 22, 23})? 3'd1 : rm);
            end
            else if(selector inside {2, 3, 10, 11, 18, 19}) begin
                t                   = bb & mask64(aw);
                // Keep the original unknown read when an unsupported source width exceeds 64.
                d.integer_sign      = !is_unsigned && ((aw > 0 && aw <= 64)? t[$unsigned(6'(aw-1))] : 1'bx);
                d.integer_magnitude = (d.integer_sign)? ((-t) & mask64(aw)) : t;
                d.operation         = 5;
                d.bypass            = 0;
            end
            else if(selector inside {12, 20, 21}) begin
                d.operation = 4;
                d.bypass    = 0;
                if(selector == 21) d.rm = 6;
                if(d.a.nan) begin
                    d.bypass          = 1;
                    d.answer.bits     = canonical(fmt);
                    d.answer.flags[4] = d.a.snan;
                end
                else if(d.a.inf) begin
                    d.bypass      = 1;
                    d.answer.bits = infinity(fmt, d.a.sign);
                end
            end
            else d.illegal = 1;
        end
        else if(vector_mode && f6 == 19 && (insn[19:15] inside {4, 5})) begin
            // Dedicated registered estimate path supplies the result after six stages.
            d.answer = '0;
        end
        else if(vector_mode && f6 == 23 && f3 == 5) begin
            d.answer.bits = b;  // scalar broadcast; masked merge is selected per element by wrapper
        end
        else if(vector_mode && f6 == 19 && insn[19:15] == 16) begin
            d.answer.bits = 64'(classify_bits(a, afmt));
        end
        else if(vector_mode && (f6 inside {24, 25, 27, 28, 29, 31})) begin
            cmp = 0;
            if(d.a.nan || d.b.nan) d.answer.flags[4] = !(f6 inside {24, 28}) || d.a.snan || d.b.snan;
            else
                case (f6)
                    24: cmp = (a == b) || (d.a.zero && d.b.zero);
                    28: cmp = !((a == b) || (d.a.zero && d.b.zero));
                    27: cmp = less(a, b, fmt);
                    25: cmp = !less(b, a, fmt);
                    29: cmp = less(b, a, fmt);
                    31: cmp = !less(a, b, fmt);
                endcase
            if(f6 == 28 && (d.a.nan || d.b.nan)) cmp = 1;
            d.answer.bits = 64'(cmp);
        end
        else if(!vector_mode && opc == 7'h53 && f5 == 8 && rs2 < 3) begin
            srcfmt      = rs2;
            a           = unbox(aa, srcfmt, 1'(1));
            d.a         = unpack(a, srcfmt);
            d.raw_a     = a;
            d.operation = 4;
            d.bypass    = 0;
            if(d.a.nan) begin
                d.bypass          = 1;
                d.answer.bits     = canonical(fmt);
                d.answer.flags[4] = d.a.snan;
            end
            else if(d.a.inf) begin
                d.bypass      = 1;
                d.answer.bits = infinity(fmt, d.a.sign);
            end
        end
        else if(!vector_mode && opc == 7'h53 && f5 == 8 && (rs2 == 4 || rs2 == 5)) begin
            if(d.a.nan) begin
                d.answer.bits     = canonical(fmt);
                d.answer.flags[4] = d.a.snan;
            end
            else if(d.a.inf || d.a.zero || $signed(d.a.exponent) >= 0) d.answer.bits = a;
            else begin
                tmp                 = to_integer(d.a, 64, 1'(0), rm);
                d.operation         = 5;
                d.bypass            = 0;
                d.integer_sign      = d.a.sign;
                d.integer_magnitude = (d.a.sign)? -tmp.bits : tmp.bits;
                d.answer.flags      = (rs2 == 5)? tmp.flags : 5'b0;
            end
        end
        else if(!vector_mode && opc == 7'h53 && f5 == 24 && fmt == 1 && rs2 == 8 && rm == 1) begin
            // Zfa 1.0: flags are exactly FCVT.W.D RTZ (finite overflow sets NV).
            // Only the integer value uses modulo; invalid conversions suppress NX.
            int          e;
            logic [63:0] value;
            tmp   = to_integer(d.a, 32, 1'(0), 3'(1));
            e     = int'($signed(d.a.exponent));
            value = 0;
            if(!d.a.nan && !d.a.inf) begin
                if(e >= 0 && e < 32) value = 64'(d.a.sig) << e;
                else if(e < 0 && -e < 64) value = 64'(d.a.sig) >> (-e);
                if(d.a.sign) value = -value;
            end
            d.answer.bits  = {{32{value[31]}}, value[31:0]};
            d.answer.flags = tmp.flags;
        end
        else if(!vector_mode && opc == 7'h53 && f5 == 30 && rs2 == 1 && f3 == 0) begin
            d.answer.bits = fli_constant(fmt, int'(insn[19:15]));
        end
        else if(!vector_mode && opc == 7'h53 && f5 == 24 && rs2 < 4) begin
            d.answer = to_integer(d.a, rs2 < 2 ? 32 : 64, 1'(rs2 & 1), rm);
        end
        else if(!vector_mode && opc == 7'h53 && f5 == 26 && rs2 < 4) begin
            t                   = (rs2 < 2)? (rs2 == 0 ? {{32{aa[31]}}, aa[31:0]} : {32'b0, aa[31:0]}) : aa;
            d.integer_sign      = !(rs2 & 1) && t[63];
            d.integer_magnitude = (d.integer_sign)? -t : t;
            d.operation         = 5;
            d.bypass            = 0;
        end
        else if((!vector_mode && opc == 7'h53 && f5 == 4 && f3 < 3) ||
                    (vector_mode && (f6 inside {8, 9, 10}))) begin
            int kind;
            kind          = (vector_mode)? f6 - 8 : f3;
            sgn           = (kind == 0)? d.b.sign : (kind == 1 ? !d.b.sign : (d.a.sign ^ d.b.sign));
            d.answer.bits = (a & mask64(width_bits(fmt) - 1)) | (64'(sgn) << (width_bits(fmt) - 1));
        end
        else if((!vector_mode && opc == 7'h53 && f5 == 5 && f3 < 4) ||
                    (vector_mode && (f6 inside {4, 6}))) begin
            logic maximum;
            logic propagate_nan;
            maximum           = (vector_mode)? f6 == 6 : 1'(f3 & 1);
            propagate_nan     = !vector_mode && f3 >= 2;
            d.answer.flags[4] = d.a.snan || d.b.snan;
            if((d.a.nan && d.b.nan) || (propagate_nan && (d.a.nan || d.b.nan)))
                d.answer.bits = canonical(fmt);
            else if(d.a.nan) d.answer.bits = b;
            else if(d.b.nan) d.answer.bits = a;
            else if(d.a.zero && d.b.zero)
                d.answer.bits = 64'(maximum ? (d.a.sign && d.b.sign) : (d.a.sign || d.b.sign)) <<
                    (width_bits(fmt) - 1);
            else d.answer.bits = (less(a, b, fmt) ^ maximum)? a : b;
        end
        else if(!vector_mode && opc == 7'h53 && f5 == 20 && (f3 inside {0, 1, 2, 4, 5})) begin
            cmp = 0;
            if(d.a.nan || d.b.nan) d.answer.flags[4] = (f3 == 0 || f3 == 1) || d.a.snan || d.b.snan;
            else
                case (f3)
                    2: cmp = (a == b) || (d.a.zero && d.b.zero);
                    1, 5: cmp = less(a, b, fmt);
                    0, 4: cmp = !less(b, a, fmt);
                    default: cmp = 0;
                endcase
            d.answer.bits = 64'(cmp);
        end
        else if(!vector_mode && opc == 7'h53 && f5 == 28 && rs2 == 0 && f3 < 2) begin
            if(f3 == 1) d.answer.bits = 64'(classify_bits(a, fmt));
            else
                case (fmt)
                    2: d.answer.bits = {{48{aa[15]}}, aa[15:0]};
                    0: d.answer.bits = {{32{aa[31]}}, aa[31:0]};
                    default: d.answer.bits = aa;
                endcase
        end
        else if(!vector_mode && opc == 7'h53 && f5 == 30 && rs2 == 0 && f3 == 0)
            d.answer.bits = aa & mask64(width_bits(fmt));
        else d.illegal = 1;
        return d;
    endfunction

    function automatic fp_terms_t multiply_terms(input fp_command_t d,
                                                 input logic [105:0] exact_product);
        fp_terms_t  t;
        logic       ps;
        logic       cs;
        logic       invalid;
        fp_number_t c;
        t        = '0;
        t.bypass = d.bypass;
        t.answer = d.answer;
        t.fmt    = d.fmt;
        t.rm     = d.rm;
        if(d.bypass) return t;
        if(d.operation == 5) begin
            t.a  = 106'(d.integer_magnitude);
            t.ae = 0;
            t.as = d.integer_sign;
            t.bs = t.as;
            return t;
        end
        if(d.operation == 4) begin
            t.a  = 106'(d.a.sig);
            t.ae = d.a.exponent;
            t.as = d.a.sign;
            t.bs = t.as;
            return t;
        end
        c       = (d.operation == 3)? d.c : '0;
        ps      = d.a.sign ^ d.b.sign ^ d.negate_product;
        cs      = c.sign ^ d.negate_addend;
        invalid = d.a.snan || d.b.snan || (d.operation == 3 && c.snan);
        if(d.operation >= 2) begin
            invalid |= (d.a.inf && d.b.zero) || (d.b.inf && d.a.zero);
            invalid |= d.operation == 3 && (d.a.inf || d.b.inf) && !d.a.nan &&
                !d.b.nan && c.inf && ps != cs;
            if(invalid || d.a.nan || d.b.nan || (d.operation == 3 && c.nan)) begin
                t.bypass          = 1;
                t.answer.bits     = canonical(32'(d.fmt));
                t.answer.flags[4] = invalid;
            end
            else if(d.a.inf || d.b.inf) begin
                t.bypass      = 1;
                t.answer.bits = infinity(32'(d.fmt), ps);
            end
            else if(d.operation == 3 && c.inf) begin
                t.bypass      = 1;
                t.answer.bits = infinity(32'(d.fmt), cs);
            end
            else begin
                t.a  = exact_product;
                t.ae = 16'($signed(d.a.exponent) + $signed(d.b.exponent));
                t.as = ps;
                t.b  = 106'(c.sig);
                t.be = c.exponent;
                t.bs = (d.operation == 3)? cs : ps;
            end
        end
        else begin
            cs      = d.b.sign ^ (d.operation == 1);
            invalid |= d.a.inf && d.b.inf && d.a.sign != cs;
            if(invalid || d.a.nan || d.b.nan) begin
                t.bypass          = 1;
                t.answer.bits     = canonical(32'(d.fmt));
                t.answer.flags[4] = invalid;
            end
            else if(d.a.inf) begin
                t.bypass      = 1;
                t.answer.bits = infinity(32'(d.fmt), d.a.sign);
            end
            else if(d.b.inf) begin
                t.bypass      = 1;
                t.answer.bits = infinity(32'(d.fmt), cs);
            end
            else begin
                t.a  = 106'(d.a.sig);
                t.ae = d.a.exponent;
                t.as = d.a.sign;
                t.b  = 106'(d.b.sig);
                t.be = d.b.exponent;
                t.bs = cs;
            end
        end
        return t;
    endfunction

endpackage
