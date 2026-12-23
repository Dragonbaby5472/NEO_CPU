// =====================================================================
// File        : neo_amo_math_pkg.sv
// Author      : Neo Tsai
// Description : Original implementation of the RISC-V word/doubleword AMO ALU. The L2
//               transient owner executes this registered stage after its unique grant.
// Note        : op is funct5: 0 add, 1 swap, 4 xor, 8 or, 12 and, 16 min, 20
//               max, 24 minu, 28 maxu; 3 (SC) and 31 (CAS) store y.
//               amo_old sign-extends a word (size 2) to 64 bits.
// =====================================================================
package neo_amo_math_pkg;

    function automatic logic [63:0] amo_old(input logic [511:0] line, input logic [5:0] offset,
                                            input logic [1:0] size);
        logic [511:0] shifted;
        shifted = line >> (8 * offset);
        return (size == 2)? {{32{shifted[31]}}, shifted[31:0]} : shifted[63:0];
    endfunction

    function automatic logic [63:0] amo_new(input logic [4:0] op, input logic [63:0] a, b,
                                            input logic word_);
        logic [63:0] x;
        logic [63:0] y;
        logic        lt;
        logic        ltu;
        x   = (word_)? {{32{a[31]}}, a[31:0]} : a;
        y   = (word_)? {{32{b[31]}}, b[31:0]} : b;
        lt  = $signed(x) < $signed(y);
        ltu = (word_)? a[31:0] < b[31:0] : a < b; //W只比低32
        case (op)
            0: return x + y;
            1, 3, 31: return y; //swap / SC / CAS
            4: return x ^ y;
            8: return x | y;
            12: return x & y;
            16: return (lt)? x : y;
            20: return (lt)? y : x;
            24: return (ltu)? x : y;
            28: return (ltu)? y : x;
            default: return y;
        endcase
    endfunction

endpackage
