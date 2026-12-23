// =====================================================================
// File        : neo_fp_math_pkg.sv
// Author      : Neo Tsai
// Description : Integer-only IEEE-754 primitives; no real/shortreal or simulation
//               arithmetic. Internal magnitudes carry 190 fraction/alignment bits.
//               Arithmetic registers live in neo_fp_lane; these functions describe one
//               combinational stage each.
// Note        : Formats: 0 single, 1 double, 2 half.
//               Rounding modes: 0 RNE, 1 RTZ, 2 RDN, 3 RUP, 4 RMM, 6 round
//               to odd (internal).
// =====================================================================
package neo_fp_math_pkg;
    typedef struct packed {
        logic [63:0] bits;
        logic [4:0]  flags;
    } fp_answer_t;
    typedef struct packed {
        logic               sign;
        logic               nan;
        logic               snan;
        logic               inf;
        logic               zero;
        logic [52:0]        sig;
        logic signed [15:0] exponent;
    } fp_number_t;
    typedef struct packed {
        logic               bypass;
        fp_answer_t         answer;
        logic [1:0]         fmt;
        logic [2:0]         rm;
        logic [105:0]       a;
        logic [105:0]       b;
        logic signed [15:0] ae;
        logic signed [15:0] be;
        logic               as;
        logic               bs;
    } fp_terms_t;
    typedef struct packed {
        logic               bypass;
        fp_answer_t         answer;
        logic [1:0]         fmt;
        logic [2:0]         rm;
        logic [191:0]       a;
        logic [191:0]       b;
        logic signed [15:0] exponent;
        logic               as;
        logic               bs;
    } fp_aligned_t;
    typedef struct packed {
        logic               bypass;
        fp_answer_t         answer;
        logic [1:0]         fmt;
        logic [2:0]         rm;
        logic [191:0]       magnitude;
        logic signed [15:0] exponent;
        logic               sign;
    } fp_sum_t;
    typedef struct packed {
        logic               bypass;
        fp_answer_t         answer;
        logic [1:0]         fmt;
        logic [2:0]         rm;
        logic [63:0]        integer_part;
        logic               guard_bit;
        logic               sticky_bit;
        logic               sign;
        logic signed [15:0] quantum;
    } fp_round_t;

    function automatic int fraction_bits(input int fmt);
        return (fmt == 1)? 52 : (fmt == 2 ? 10 : 23);
    endfunction

    function automatic int exponent_bits(input int fmt);
        return (fmt == 1)? 11 : (fmt == 2 ? 5 : 8);
    endfunction

    function automatic int width_bits(input int fmt);
        return (fmt == 1)? 64 : (fmt == 2 ? 16 : 32);
    endfunction

    function automatic int bias(input int fmt);
        return (fmt == 1)? 1023 : (fmt == 2 ? 15 : 127);
    endfunction

    function automatic logic [63:0] mask64(input int n);
        return (n >= 64)? '1 : ((64'd1 << n) - 1);
    endfunction

    function automatic logic [63:0] canonical(input int fmt);
        return (mask64(exponent_bits(fmt)) << fraction_bits(fmt)) | (64'd1 << (fraction_bits(fmt) - 1));
    endfunction

    function automatic logic [63:0] infinity(input int fmt, input logic sign);
        return (64'(sign) << (width_bits(fmt) - 1)) |
            (mask64(exponent_bits(fmt)) << fraction_bits(fmt));
    endfunction

    function automatic logic [63:0] boxed(input logic [63:0] x, input int fmt);
        return (x & mask64(width_bits(fmt))) | ~mask64(width_bits(fmt));
    endfunction

    function automatic logic [63:0] unbox(input logic [63:0] x, input int fmt, input logic check_box);
        return (check_box && ((x | mask64(width_bits(fmt))) != '1))?
            canonical(fmt) : (x & mask64(width_bits(fmt)));
    endfunction

    function automatic fp_number_t unpack(input logic [63:0] x, input int fmt);
        fp_number_t  n;
        int          f;
        int          e;
        int          b;
        logic [63:0] ef;
        logic [63:0] fr;
        n          = '0;
        f          = fraction_bits(fmt);
        e          = exponent_bits(fmt);
        b          = bias(fmt);
        ef         = (x >> f) & mask64(e);
        fr         = x & mask64(f);
        n.sign     = x[$unsigned(6'(width_bits(fmt)-1))];
        n.nan      = (ef == mask64(e)) && fr != 0;
        n.snan     = n.nan && !fr[$unsigned(6'(f-1))];
        n.inf      = ef == mask64(e) && fr == 0;
        n.zero     = ef == 0 && fr == 0;
        n.sig      = 53'(fr | (ef != 0 ? (64'd1 << f) : 64'd0));
        n.exponent = 16'((ef == 0 ? 1 : int'(ef)) - b - f);
        return n;
    endfunction

    function automatic int msb192(input logic [191:0] x);
        logic [255:0] v;
        int           n;
        v = {64'b0, x};
        n = 0;
        if(v == 0) return -1;
        if(|v[255:128]) begin
            n += 128;
            v >>= 128;
        end
        if(|v[127:64]) begin
            n += 64;
            v >>= 64;
        end
        if(|v[63:32]) begin
            n += 32;
            v >>= 32;
        end
        if(|v[31:16]) begin
            n += 16;
            v >>= 16;
        end
        if(|v[15:8]) begin
            n += 8;
            v >>= 8;
        end
        if(|v[7:4]) begin
            n += 4;
            v >>= 4;
        end
        if(|v[3:2]) begin
            n += 2;
            v >>= 2;
        end
        if(v[1]) n++;
        return n;
    endfunction

    function automatic logic [191:0] right_jam(input logic [191:0] x, input int shift); //shift + sticky
        logic [191:0] y;
        logic         sticky;
        y      = '0;
        sticky = 0;
        if(shift <= 0) y = x << (-shift);
        else begin
            if(shift < 192) y = x >> shift;
            for (int i = 0; i < 192; i++) if(i < shift) sticky |= x[i];
            y[0] |= sticky;
        end
        return y;
    endfunction

    function automatic fp_aligned_t align_terms(input fp_terms_t t);
        fp_aligned_t x;
        int          topa;
        int          topb;
        int          top;
        x        = '0;
        x.bypass = t.bypass;
        x.answer = t.answer;
        x.fmt    = t.fmt;
        x.rm     = t.rm;
        x.as     = t.as;
        x.bs     = t.bs;
        topa     = msb192(192'(t.a));
        topb     = msb192(192'(t.b));
        if(topa < 0) top = int'($signed(t.be)) + topb;
        else if(topb < 0) top = int'($signed(t.ae)) + topa;
        else
            top    = (int'($signed(t.ae)) + topa > int'($signed(t.be)) + topb)? int'($signed(t.ae)) + topa : int'($signed(t.be)) + topb;
        x.exponent = 16'(top - 190);
        x.a        = right_jam(192'(t.a), top - 190 - int'($signed(t.ae)));
        x.b        = right_jam(192'(t.b), top - 190 - int'($signed(t.be)));
        return x;
    endfunction

    function automatic fp_sum_t add_terms(input fp_aligned_t t);
        fp_sum_t x;
        x          = '0;
        x.bypass   = t.bypass;
        x.answer   = t.answer;
        x.fmt      = t.fmt;
        x.rm       = t.rm;
        x.exponent = t.exponent;
        if(t.as == t.bs) begin
            x.magnitude = t.a + t.b;
            x.sign      = t.as;
        end
        else if(t.a > t.b) begin
            x.magnitude = t.a - t.b;
            x.sign      = t.as;
        end
        else if(t.b > t.a) begin
            x.magnitude = t.b - t.a;
            x.sign      = t.bs;
        end
        else begin
            x.magnitude = 0;
            x.sign      = t.rm == 2;
        end
        return x;
    endfunction

    function automatic fp_round_t normalize(input fp_sum_t s);
        fp_round_t    n;
        int           top;
        int           q;
        int           shift;
        int           emin;
        int           f;
        logic [191:0] v;
        n        = '0;
        n.bypass = s.bypass;
        n.answer = s.answer;
        n.fmt    = s.fmt;
        n.rm     = s.rm;
        n.sign   = s.sign;
        top      = msb192(s.magnitude);
        f        = fraction_bits(32'(s.fmt));
        emin     = 1 - bias(32'(s.fmt));
        q        = int'($signed(s.exponent)) + top - f;
        if(q < emin - f) q = emin - f;
        shift          = q - int'($signed(s.exponent));
        v              = (shift >= 0)? (s.magnitude >> shift) : (s.magnitude << (-shift));
        n.integer_part = v[63:0];
        n.quantum      = 16'(q);
        for (int i = 0; i < 192; i++) begin
            if(i == shift - 1) n.guard_bit = s.magnitude[i];
            if(i < shift - 1) n.sticky_bit |= s.magnitude[i];
        end
        return n;
    endfunction

    function automatic fp_answer_t round_pack(input fp_round_t n);
        fp_answer_t  r;
        logic        inc;
        logic        nx;
        logic        to_inf;
        logic [64:0] v;
        int          top;
        int          e;
        int          f;
        int          emin;
        int          emax;
        logic [63:0] raw;
        r = n.answer;
        if(n.bypass) return r;
        r       = '0;
        r.flags = n.answer.flags;
        f       = fraction_bits(32'(n.fmt));
        emin    = 1 - bias(32'(n.fmt));
        emax    = bias(32'(n.fmt));
        nx      = n.guard_bit || n.sticky_bit;
        case (n.rm)
            0: inc = n.guard_bit && (n.sticky_bit || n.integer_part[0]);
            1: inc = 0;
            2: inc = n.sign && nx;
            3: inc = !n.sign && nx;
            4: inc = n.guard_bit;
            6: inc = nx && !n.integer_part[0];
            default: inc = 0;
        endcase
        v   = {1'b0, n.integer_part} + 65'(inc);
        top = msb192(192'(v));
        e   = int'($signed(n.quantum)) + top;
        raw = 64'(n.sign) << (width_bits(32'(n.fmt)) - 1);
        if(e > emax && v != 0) begin
            to_inf  = n.rm == 0 || n.rm == 4 || (n.rm == 2 && n.sign) || (n.rm == 3 && !n.sign);
            r.bits  = (to_inf)? infinity(32'(n.fmt), n.sign) : (infinity(32'(n.fmt), n.sign) - 1);
            r.flags = 5'b00101;
        end
        else begin
            if(v != 0) begin
                if(e >= emin)
                    raw |= (64'(e + bias(32'(n.fmt))) << f) | ((64'(v >> (top - f))) & mask64(f));
                else raw |= 64'(v) & mask64(f);
            end
            r.bits     = raw;
            r.flags[0] |= nx;
            r.flags[1] |= nx && (v == 0 || e < emin);
        end
        return r;
    endfunction

    function automatic fp_answer_t finish_sum(input fp_sum_t s);
        return round_pack(normalize(s));
    endfunction

    function automatic logic less(input logic [63:0] a, b, input int fmt);
        fp_number_t x;
        fp_number_t y;
        x = unpack(a, fmt);
        y = unpack(b, fmt);
        if(x.zero && y.zero) return 0;
        if(x.sign != y.sign) return x.sign;
        return (x.sign)? a > b : a < b;
    endfunction

    function automatic logic [9:0] classify(input fp_number_t n);
        logic [9:0] x;
        x = '0;
        if(n.nan) x[$unsigned(4'(n.snan ? 8 : 9))] = 1;
        else if(n.inf) x[$unsigned(4'(n.sign ? 0 : 7))] = 1;
        else if(n.zero) x[$unsigned(4'(n.sign ? 3 : 4))] = 1;
        else if(n.sig[52:0] != 0) begin
            // The caller uses classify_bits for format-dependent hidden-bit testing.
            x[$unsigned(4'(n.sign ? 1 : 6))] = 1;
        end
        return x;
    endfunction

    function automatic logic [9:0] classify_bits(input logic [63:0] raw, input int fmt);
        fp_number_t n;
        logic [9:0] x;
        n = unpack(raw, fmt);
        x = classify(n);
        if(!n.nan && !n.inf && !n.zero && !n.sig[$unsigned(6'(fraction_bits(fmt)))]) begin
            x = '0;
            x[$unsigned(4'(n.sign ? 2 : 5))] = 1;
        end
        return x;
    endfunction

    function automatic fp_answer_t to_integer(input fp_number_t n, input int bits,
                                              input logic unsigned_result, input logic [2:0] rm);
        fp_answer_t   r;
        logic [191:0] v;
        logic         guard_bit;
        logic         sticky;
        logic         nx;
        logic         inc;
        logic         invalid;
        logic [64:0]  rounded;
        logic [63:0]  limit;
        logic [63:0]  value;
        int           shift;
        r         = '0;
        guard_bit = 0;
        sticky    = 0;
        v         = 192'(n.sig);
        shift     = -int'($signed(n.exponent));
        if(shift >= 0) begin
            for (int i = 0; i < 192; i++) begin
                if(i == shift - 1) guard_bit = v[i];
                if(i < shift - 1) sticky |= v[i];
            end
            v = (shift >= 192)? 192'b0 : v >> shift;
        end
        else if(-shift + msb192(192'(n.sig)) < 192) v = v << (-shift);
        else v = '1;
        nx = guard_bit || sticky;
        case (rm)
            0: inc = guard_bit && (sticky || v[0]);
            1: inc = 0;
            2: inc = n.sign && nx;
            3: inc = !n.sign && nx;
            4: inc = guard_bit;
            default: inc = 0;
        endcase
        rounded = {1'b0, v[63:0]} + 65'(inc);
        limit   = (unsigned_result)?
            mask64(bits) : (n.sign ? (64'd1 << (bits - 1)) : ((64'd1 << (bits - 1)) - 1));
        invalid = n.nan || n.inf || |v[191:64] || rounded > 65'(limit) ||
            (unsigned_result && n.sign && rounded != 0);
        if(invalid) begin
            value = (n.nan || !n.sign)? (unsigned_result ? mask64(bits) : mask64(bits - 1)) :
                (unsigned_result ? 64'b0 : (64'd1 << (bits - 1)));
            r.flags = 5'b10000;
        end
        else begin
            value      = (n.sign)? -rounded[63:0] : rounded[63:0];
            r.flags[0] = nx;
        end
        r.bits = (bits == 32)? {{32{value[31]}}, value[31:0]} : value;
        return r;
    endfunction

endpackage
