// Generic RISC-V atomic-operation arithmetic example.
// Derived from NEO CPU source by Neo Tsai. Processor integration is omitted.
package neo_amo_math_pkg;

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
