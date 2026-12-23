// =====================================================================
// File        : neo_vector_math_pkg.sv
// Author      : Neo Tsai
// Description : Shared vector math helpers: width / mask / element extract / sign
//               extend, popcount and leading-zero count, and the one-cycle fixed /
//               integer chunk result builders.
// Interface   : package, functions only.
// Note        : integer_chunk裡的c有算沒用到
// =====================================================================
package neo_vector_math_pkg;
    import neo_contract_types_pkg::*;

    // ========== Width / Mask / Extract ==========
    function automatic int width_shift(input int w); //log2(w)
        case (w)
            8: return 3;
            16: return 4;
            32: return 5;
            64: return 6;
            128: return 7;
            default: return 8;
        endcase
    endfunction

    function automatic logic [63:0] vmask(input int w);
        case (w)
            8: return 64'hff;
            16: return 64'hffff;
            32: return 64'hffffffff;
            64: return '1;
            default: return 0;
        endcase
    endfunction

    function automatic logic [63:0] vextract(input logic [255:0] data, input int element, w);
        case (w)
            8: return {56'b0, data[(element&31)*8+:8]};
            16: return {48'b0, data[(element&15)*16+:16]};
            32: return {32'b0, data[(element&7)*32+:32]};
            64: return data[(element&3)*64+:64];
            default: return 0;
        endcase
    endfunction

    function automatic logic signed [63:0] vsigned(input logic [63:0] a, input int w);
        return $signed(a << (64 - w)) >>> (64 - w);
    endfunction

    // ========== Popcount / CLZ ==========
    function automatic logic [63:0] count_bits(input logic [63:0] value, input int width);
        logic [6:0] tree[0:6][0:63];
        for (int i = 0; i < 64; i++) tree[0][i] = (i < width)? 7'(value[i]) : 7'b0;
        for (int l = 1; l <= 6; l++)
            for (int i = 0; i < 64; i++) begin
                tree[l][i] = 0;
                if(i < (64 >> l)) tree[l][i] = tree[l-1][2*i] + tree[l-1][2*i+1];
            end
        return 64'(tree[6][0]);
    endfunction

    function automatic logic [63:0] leading_zeros(input logic [63:0] value, input int width,
                                                  input logic trailing);
        logic [63:0] x;
        int count;
        x     = 0;
        count = 0;
        for (int i = 0; i < 64; i++)
            if(i < width) x[63-i] = (trailing)? value[i] : value[$unsigned(6'(width-1-i))];
        if(x == 0) return 64'(width);
        if(x[63:32] == 0) begin
            count += 32;
            x <<= 32;
        end
        if(x[63:48] == 0) begin
            count += 16;
            x <<= 16;
        end
        if(x[63:56] == 0) begin
            count += 8;
            x <<= 8;
        end
        if(x[63:60] == 0) begin
            count += 4;
            x <<= 4;
        end
        if(x[63:62] == 0) begin
            count += 2;
            x <<= 2;
        end
        if(!x[63]) count++;
        return 64'(count);
    endfunction

    // ========== Fixed Point ==========
    function automatic logic is_fixed(input neo_vector_exec_t x);
        return x.op.fu == NEO_FU_VEC &&
            (((x.op.insn[14:12] inside {2, 6}) && (x.op.insn[31:26] inside {8, 9, 10, 11})) ||
             ((x.op.insn[14:12] inside {0, 3, 4}) &&
              (x.op.insn[31:26] inside {32, 33, 34, 35, 39, 42, 43, 46, 47})));
    endfunction

    function automatic neo_result_t fixed_chunk(input neo_vector_exec_t x, input logic [255:0] data,
                                                input logic [31:0] sat);
        neo_result_t r;
        logic        bad;
        logic        narrow;
        logic        lower;
        logic        upper;
        int w;
        r           = '0;
        r.id        = x.op.id;
        r.dst       = x.op.dst;
        r.last_part = x.op.last_part;
        r.status    = NEO_STATUS_OK;
        r.data      = x.operand[2];
        w           = 8 << int'(x.vtype[5:3]);
        narrow      = x.op.insn[31:26] inside {46, 47};
        bad         = !is_fixed(x) || x.vtype[63] || x.vtype[5:3] > 3 || x.vtype[2:0] == 4 ||
            (narrow && w > 32);
        lower = 0;
        upper = 0;
        for (int l = 0; l < 32; l++)
            if(x.active_bytes[l]) begin
                if(l < 16) lower = 1;
                else upper = 1;
            end
        if(narrow && lower && upper) bad = 1;
        // one pass per physical byte (constant indices stay inside [31:0]); byte b belongs to the element at e
        for (int b = 0; b < 32; b++) begin
            int e;
            e = b & ~(w / 8 - 1);
            if(x.active_bytes[e[4:0]] && x.active_bytes[b]) begin
                r.data[b*8+:8]   = data[b*8+:8];
                r.byte_enable[b] = 1;
            end
            if(e == b && x.active_bytes[b]) r.vxsat |= sat[b];
        end
        if(bad) begin
            r.status      = NEO_STATUS_FAULT;
            r.fault.valid = 1;
            r.fault.cause = 2;
            r.fault.tval  = 64'(x.op.insn);
            r.byte_enable = 0;
            r.vxsat       = 0;
        end
        return r;
    endfunction

    // ========== Integer ALU (one chunk) ==========
    function automatic neo_result_t integer_chunk(input neo_vector_exec_t x);
        neo_result_t r;
        int w, n, f6, f3, sourcew, selector, basew, aw, bw;
        logic        wide;
        logic        narrow;
        logic [63:0] a;
        logic [63:0] b;
        logic [63:0] c; //not use
        logic [63:0] y;
        logic [63:0] m;
        logic        compare;
        logic        bit_result;
        logic        illegal;
        r           = '0;
        r.id        = x.op.id;
        r.dst       = x.op.dst;
        r.status    = NEO_STATUS_OK;
        r.last_part = x.op.last_part;
        r.data      = x.operand[2];
        basew       = 8 << int'(x.vtype[5:3]);
        f6          = int'(x.op.insn[31:26]);
        f3          = int'(x.op.insn[14:12]);
        selector    = int'(x.op.insn[19:15]);
        wide        = ((f3 inside {2, 6}) && f6 >= 48) || (f6 == 53 && (f3 inside {0, 3, 4}));
        narrow      = (f3 inside {0, 3, 4}) && (f6 == 44 || f6 == 45);
        w           = (wide)? basew * 2 : basew;
        n           = (w <= 64)? 256 >> width_shift(w) : 0;
        m           = vmask(w);
        illegal     = n == 0 || (narrow && basew > 32);
        compare     = (f3 inside {0, 3, 4}) && ((f6 >= 24 && f6 <= 31) || f6 == 17 || f6 == 19);
        if((f3 inside {2, 6}) && (f6 >= 24 && f6 <= 31)) begin
            // Mask boolean operations have one-bit elements and ignore SEW.
            for (int i = 0; i < 256; i++) begin
                bit aa, bb, yy;
                aa = x.operand[0][i];
                bb = x.operand[1][i];
                yy = 0;
                case (f6)
                    24: yy = bb && !aa;
                    25: yy = bb && aa;
                    26: yy = bb || aa;
                    27: yy = bb ^ aa;
                    28: yy = bb || !aa;
                    29: yy = !(bb && aa);
                    30: yy = !(bb || aa);
                    31: yy = !(bb ^ aa);
                endcase
                if(x.active_bytes[i/8]) begin
                    r.data[i] = yy;
                    r.byte_enable[i/8] = 1;
                end
            end
            return r;
        end
        for (int i = 0; i < 32; i++)
            if(i < n) begin
                sourcew    = basew;
                aw         = basew;
                bw         = (narrow)? 2 * basew : ((wide && f6 >= 52 && f6 <= 55 && (f3 inside {2, 6}))? w : basew);
                a          = vextract(x.operand[0], int'(x.element_base) + i, aw);
                b          = vextract(x.operand[1], int'(x.element_base) + i, bw);
                c          = vextract(x.operand[2], i, w);
                y          = 0;
                bit_result = 0;
                if(f3 == 4 || f3 == 6) a = x.operand[0][63:0] & vmask(aw);
                //imm
                if(f3 == 3)
                    a = (f6 inside {37, 40, 41, 44, 45, 53})? {59'b0, x.op.insn[19:15]} : 64'($signed(x.op.insn[19:15])) & m;
                if(f3 inside {0, 3, 4})
                    case (f6)
                        0: y = b + a;
                        1: y = b & ~a;
                        2: y = b - a;
                        3: y = a - b;
                        4: y = (b < a)? b : a;
                        5: y = (vsigned(b, w) < vsigned(a, w))? b : a;
                        6: y = (b > a)? b : a;
                        7: y = (vsigned(b, w) > vsigned(a, w))? b : a;
                        9: y = b & a;
                        10: y = b | a;
                        11: y = b ^ a;
                        16: y = b + a + 64'(x.operand[3][$unsigned(8'(int'(x.element_base)+i))]);
                        18: y = b - a - 64'(x.operand[3][$unsigned(8'(int'(x.element_base)+i))]);
                        17, 19: begin
                            logic [64:0] total;
                            logic [64:0] subtrahend;
                            logic        carry;
                            carry      = !x.op.insn[25] && x.operand[3][$unsigned(8'(int'(x.element_base)+i))];
                            total      = {1'b0, b} + {1'b0, a} + 65'(carry);
                            subtrahend = {1'b0, a} + 65'(carry);
                            bit_result = (f6 == 17)? total[w[6:0]] : ({1'b0, b} < subtrahend);
                        end
                        20, 21: begin
                            logic [63:0] sh;
                            sh = (f3 == 3 ? {58'b0, x.op.insn[26], x.op.insn[19:15]} : a) & 64'(w - 1);
                            y  = (f6 == 21 && f3 != 3)? (b << sh) | (b >> (w - sh)) : (b >> sh) | (b << (w - sh));
                        end
                        53: y = b << (a & 64'(w - 1));
                        23: y = (x.op.insn[25] || x.operand[3][$unsigned(8'(int'(x.element_base)+i))])? a : b;
                        24: bit_result = b == a;
                        25: bit_result = b != a;
                        26: bit_result = b < a;
                        27: bit_result = vsigned(b, w) < vsigned(a, w);
                        28: bit_result = b <= a;
                        29: bit_result = vsigned(b, w) <= vsigned(a, w);
                        30: bit_result = b > a;
                        31: bit_result = vsigned(b, w) > vsigned(a, w);
                        44: y = b >> (a & 64'(2 * w - 1));
                        45: y = 64'(vsigned(b, 2 * w) >>> (a & 64'(2 * w - 1)));
                        37: y = b << (a & 64'(w - 1));
                        40: y = b >> (a & 64'(w - 1));
                        41: y = 64'(vsigned(b, w) >>> (a & 64'(w - 1)));
                        default: illegal = 1;
                    endcase
                else if(f3 inside {2, 6})
                    case (f6)
                        18: begin
                            case (selector)
                                2, 3, 4, 5, 6, 7: begin
                                    int sw, idx;
                                    sw  = w >> (selector < 4 ? 3 : (selector < 6 ? 2 : 1));
                                    idx = (int'(x.element_base) + i) & ((256 >> width_shift(sw)) - 1);
                                    if(sw < 8) illegal = 1;
                                    else begin
                                        y = vextract(x.operand[1], idx, sw);
                                        if(selector & 1) y = 64'(vsigned(y, sw));
                                    end
                                end
                                8:
                                for (int bitn = 0; bitn < 64; bitn++)
                                    if(bitn < w) y[bitn] = b[(bitn/8)*8+7-(bitn%8)];
                                9:
                                for (int byte_ = 0; byte_ < 8; byte_++)
                                    if(byte_ < w / 8) y[byte_*8+:8] = b[(w/8-1-byte_)*8+:8];
                                10:
                                for (int bitn = 0; bitn < 64; bitn++)
                                    if(bitn < w) y[bitn] = b[$unsigned(6'(w-1-bitn))];
                                12: y = leading_zeros(b, w, 1'(0));
                                13: y = leading_zeros(b, w, 1'(1));
                                14: y = count_bits(b, w);
                                default: illegal = 1;
                            endcase
                        end
                        48, 49, 50, 51, 52, 53, 54, 55: begin
                            if(f6 & 1) begin
                                a = 64'(vsigned(a, aw));
                                b = 64'(vsigned(b, bw));
                            end
                            y = (f6 & 2)? b - a : b + a;
                        end
                        // Multiplication/MAC opcodes are exclusively routed to the registered
                        // neo_vector_int_lane path. Do not infer duplicate combinational
                        // multipliers behind a mode mux in this one-cycle ALU function.
                        default: illegal = 1;
                    endcase
                else illegal = 1;
                if(compare) begin
                    if(x.active_bytes[$unsigned(5'((i*w)/8))]) begin
                        r.data[$unsigned(8'(int'(x.element_base)+i))] = bit_result;
                        r.byte_enable[$unsigned(5'((int'(x.element_base)+i)/8))] = 1;
                    end
                end
                else
                    for (int j = 0; j < 8; j++)
                        if(j < w / 8 && x.active_bytes[$unsigned(5'(i*w/8+j))]) begin
                            r.data[(i*w/8+j)*8+:8] = y[j*8+:8];
                            r.byte_enable[$unsigned(5'(i*w/8+j))] = 1;
                        end
            end
        //narrow只能寫一半
        if(narrow) begin
            logic lower;
            logic upper;
            lower = 0;
            upper = 0;
            for (int byte_ = 0; byte_ < 32; byte_++)
                if(x.active_bytes[byte_]) begin
                    if(byte_ < 16) lower = 1;
                    else upper = 1;
                end
            if(lower && upper) illegal = 1;
        end
        if(illegal) begin
            r.status      = NEO_STATUS_FAULT;
            r.fault.valid = 1;
            r.fault.cause = 2;
            r.fault.tval  = 64'(x.op.insn);
            r.byte_enable = 0;
        end
        return r;
    endfunction

endpackage
