// =====================================================================
// File        : neo_fp_estimate.sv
// Author      : Neo Tsai
// Description : ISA-defined ROM values, RISC-V V 1.0 vfrec7/vfrsqrt7 tables
//               (CC-BY-4.0).
//               https://github.com/riscvarchive/riscv-v-spec/blob/master/{vfrec7,vfrsqrt7}.adoc
//               New normalization/exception/packing logic; no upstream RTL copied.
//               Contents: package neo_fp_estimate_pkg (lookup tables, prepare / pack)
//               and module neo_fp_estimate_lane (six-stage pipe).
// Interface   : neo_fp_estimate_lane: advance, raw operand, format, sqrt select,
//               rounding mode in, answer out.
// Note        : The lane has no reset; it only moves on advance_i.
// =====================================================================
package neo_fp_estimate_pkg;
    import neo_fp_math_pkg::*;

    typedef struct packed {
        logic               special;
        fp_answer_t         answer;
        logic [1:0]         fmt;
        logic               sign;
        logic               sqrt;
        logic [6:0]         index;
        logic signed [15:0] exponent;
    } estimate_t;

    //ROM 128筆 sqrt/rec各一張
    function automatic logic [6:0] lookup(input logic sqrt_op, input logic [6:0] index);
        if(sqrt_op)
            case (index)
                7'd0: return 7'd52;
                7'd1: return 7'd51;
                7'd2: return 7'd50;
                7'd3: return 7'd48;
                7'd4: return 7'd47;
                7'd5: return 7'd46;
                7'd6: return 7'd44;
                7'd7: return 7'd43;
                7'd8: return 7'd42;
                7'd9: return 7'd41;
                7'd10: return 7'd40;
                7'd11: return 7'd39;
                7'd12: return 7'd38;
                7'd13: return 7'd36;
                7'd14: return 7'd35;
                7'd15: return 7'd34;
                7'd16: return 7'd33;
                7'd17: return 7'd32;
                7'd18: return 7'd31;
                7'd19: return 7'd30;
                7'd20: return 7'd30;
                7'd21: return 7'd29;
                7'd22: return 7'd28;
                7'd23: return 7'd27;
                7'd24: return 7'd26;
                7'd25: return 7'd25;
                7'd26: return 7'd24;
                7'd27: return 7'd23;
                7'd28: return 7'd23;
                7'd29: return 7'd22;
                7'd30: return 7'd21;
                7'd31: return 7'd20;
                7'd32: return 7'd19;
                7'd33: return 7'd19;
                7'd34: return 7'd18;
                7'd35: return 7'd17;
                7'd36: return 7'd16;
                7'd37: return 7'd16;
                7'd38: return 7'd15;
                7'd39: return 7'd14;
                7'd40: return 7'd14;
                7'd41: return 7'd13;
                7'd42: return 7'd12;
                7'd43: return 7'd12;
                7'd44: return 7'd11;
                7'd45: return 7'd10;
                7'd46: return 7'd10;
                7'd47: return 7'd9;
                7'd48: return 7'd9;
                7'd49: return 7'd8;
                7'd50: return 7'd7;
                7'd51: return 7'd7;
                7'd52: return 7'd6;
                7'd53: return 7'd6;
                7'd54: return 7'd5;
                7'd55: return 7'd4;
                7'd56: return 7'd4;
                7'd57: return 7'd3;
                7'd58: return 7'd3;
                7'd59: return 7'd2;
                7'd60: return 7'd2;
                7'd61: return 7'd1;
                7'd62: return 7'd1;
                7'd63: return 7'd0;
                7'd64: return 7'd127;
                7'd65: return 7'd125;
                7'd66: return 7'd123;
                7'd67: return 7'd121;
                7'd68: return 7'd119;
                7'd69: return 7'd118;
                7'd70: return 7'd116;
                7'd71: return 7'd114;
                7'd72: return 7'd113;
                7'd73: return 7'd111;
                7'd74: return 7'd109;
                7'd75: return 7'd108;
                7'd76: return 7'd106;
                7'd77: return 7'd105;
                7'd78: return 7'd103;
                7'd79: return 7'd102;
                7'd80: return 7'd100;
                7'd81: return 7'd99;
                7'd82: return 7'd97;
                7'd83: return 7'd96;
                7'd84: return 7'd95;
                7'd85: return 7'd93;
                7'd86: return 7'd92;
                7'd87: return 7'd91;
                7'd88: return 7'd90;
                7'd89: return 7'd88;
                7'd90: return 7'd87;
                7'd91: return 7'd86;
                7'd92: return 7'd85;
                7'd93: return 7'd84;
                7'd94: return 7'd83;
                7'd95: return 7'd82;
                7'd96: return 7'd80;
                7'd97: return 7'd79;
                7'd98: return 7'd78;
                7'd99: return 7'd77;
                7'd100: return 7'd76;
                7'd101: return 7'd75;
                7'd102: return 7'd74;
                7'd103: return 7'd73;
                7'd104: return 7'd72;
                7'd105: return 7'd71;
                7'd106: return 7'd70;
                7'd107: return 7'd70;
                7'd108: return 7'd69;
                7'd109: return 7'd68;
                7'd110: return 7'd67;
                7'd111: return 7'd66;
                7'd112: return 7'd65;
                7'd113: return 7'd64;
                7'd114: return 7'd63;
                7'd115: return 7'd63;
                7'd116: return 7'd62;
                7'd117: return 7'd61;
                7'd118: return 7'd60;
                7'd119: return 7'd59;
                7'd120: return 7'd59;
                7'd121: return 7'd58;
                7'd122: return 7'd57;
                7'd123: return 7'd56;
                7'd124: return 7'd56;
                7'd125: return 7'd55;
                7'd126: return 7'd54;
                7'd127: return 7'd53;
                default: return 0;
            endcase
        else
            case (index)
                7'd0: return 7'd127;
                7'd1: return 7'd125;
                7'd2: return 7'd123;
                7'd3: return 7'd121;
                7'd4: return 7'd119;
                7'd5: return 7'd117;
                7'd6: return 7'd116;
                7'd7: return 7'd114;
                7'd8: return 7'd112;
                7'd9: return 7'd110;
                7'd10: return 7'd109;
                7'd11: return 7'd107;
                7'd12: return 7'd105;
                7'd13: return 7'd104;
                7'd14: return 7'd102;
                7'd15: return 7'd100;
                7'd16: return 7'd99;
                7'd17: return 7'd97;
                7'd18: return 7'd96;
                7'd19: return 7'd94;
                7'd20: return 7'd93;
                7'd21: return 7'd91;
                7'd22: return 7'd90;
                7'd23: return 7'd88;
                7'd24: return 7'd87;
                7'd25: return 7'd85;
                7'd26: return 7'd84;
                7'd27: return 7'd83;
                7'd28: return 7'd81;
                7'd29: return 7'd80;
                7'd30: return 7'd79;
                7'd31: return 7'd77;
                7'd32: return 7'd76;
                7'd33: return 7'd75;
                7'd34: return 7'd74;
                7'd35: return 7'd72;
                7'd36: return 7'd71;
                7'd37: return 7'd70;
                7'd38: return 7'd69;
                7'd39: return 7'd68;
                7'd40: return 7'd66;
                7'd41: return 7'd65;
                7'd42: return 7'd64;
                7'd43: return 7'd63;
                7'd44: return 7'd62;
                7'd45: return 7'd61;
                7'd46: return 7'd60;
                7'd47: return 7'd59;
                7'd48: return 7'd58;
                7'd49: return 7'd57;
                7'd50: return 7'd56;
                7'd51: return 7'd55;
                7'd52: return 7'd54;
                7'd53: return 7'd53;
                7'd54: return 7'd52;
                7'd55: return 7'd51;
                7'd56: return 7'd50;
                7'd57: return 7'd49;
                7'd58: return 7'd48;
                7'd59: return 7'd47;
                7'd60: return 7'd46;
                7'd61: return 7'd45;
                7'd62: return 7'd44;
                7'd63: return 7'd43;
                7'd64: return 7'd42;
                7'd65: return 7'd41;
                7'd66: return 7'd40;
                7'd67: return 7'd40;
                7'd68: return 7'd39;
                7'd69: return 7'd38;
                7'd70: return 7'd37;
                7'd71: return 7'd36;
                7'd72: return 7'd35;
                7'd73: return 7'd35;
                7'd74: return 7'd34;
                7'd75: return 7'd33;
                7'd76: return 7'd32;
                7'd77: return 7'd31;
                7'd78: return 7'd31;
                7'd79: return 7'd30;
                7'd80: return 7'd29;
                7'd81: return 7'd28;
                7'd82: return 7'd28;
                7'd83: return 7'd27;
                7'd84: return 7'd26;
                7'd85: return 7'd25;
                7'd86: return 7'd25;
                7'd87: return 7'd24;
                7'd88: return 7'd23;
                7'd89: return 7'd23;
                7'd90: return 7'd22;
                7'd91: return 7'd21;
                7'd92: return 7'd21;
                7'd93: return 7'd20;
                7'd94: return 7'd19;
                7'd95: return 7'd19;
                7'd96: return 7'd18;
                7'd97: return 7'd17;
                7'd98: return 7'd17;
                7'd99: return 7'd16;
                7'd100: return 7'd15;
                7'd101: return 7'd15;
                7'd102: return 7'd14;
                7'd103: return 7'd14;
                7'd104: return 7'd13;
                7'd105: return 7'd12;
                7'd106: return 7'd12;
                7'd107: return 7'd11;
                7'd108: return 7'd11;
                7'd109: return 7'd10;
                7'd110: return 7'd9;
                7'd111: return 7'd9;
                7'd112: return 7'd8;
                7'd113: return 7'd8;
                7'd114: return 7'd7;
                7'd115: return 7'd7;
                7'd116: return 7'd6;
                7'd117: return 7'd5;
                7'd118: return 7'd5;
                7'd119: return 7'd4;
                7'd120: return 7'd4;
                7'd121: return 7'd3;
                7'd122: return 7'd3;
                7'd123: return 7'd2;
                7'd124: return 7'd2;
                7'd125: return 7'd1;
                7'd126: return 7'd1;
                7'd127: return 7'd0;
                default: return 0;
            endcase
    endfunction

    function automatic estimate_t prepare(input logic [63:0] raw, input int fmt, input logic sqrt_op,
                                          input logic [2:0] rm);
        estimate_t   t;
        fp_number_t  n;
        int          f;
        int          e;
        int          top;
        int          ne;
        int          oe;
        logic [63:0] sig;
        logic        to_inf;
        t         = '0;
        t.fmt     = 2'(fmt);
        t.sqrt    = sqrt_op;
        n         = unpack(raw, fmt);
        t.sign    = n.sign;
        f         = fraction_bits(fmt);
        e         = exponent_bits(fmt);
        t.special = 1;
        if(n.nan || (sqrt_op && n.sign && !n.zero)) begin
            t.answer.bits     = canonical(fmt);
            t.answer.flags[4] = n.snan || (!n.nan && sqrt_op && n.sign && !n.zero);
        end
        else if(n.zero) begin
            t.answer.bits     = infinity(fmt, n.sign);
            t.answer.flags[3] = 1;
        end
        else if(n.inf) t.answer.bits = 64'(n.sign) << (width_bits(fmt) - 1);
        else begin
            top        = msb192(192'(n.sig));
            ne         = int'($signed(n.exponent)) + top + bias(fmt);
            sig        = 64'(n.sig) << (f - top);
            oe         = (sqrt_op)? (3 * bias(fmt) - 1 - ne) / 2 : 2 * bias(fmt) - 1 - ne;
            t.index    = (sqrt_op)? {1'(ne), 6'(sig >> (f - 6))} : 7'(sig >> (f - 7));
            t.exponent = 16'(oe);
            if(!sqrt_op && oe > 2 * bias(fmt)) begin
                to_inf         = rm == 0 || rm == 4 || (rm == 2 && n.sign) || (rm == 3 && !n.sign);
                t.answer.bits  = (to_inf)? infinity(fmt, n.sign) : infinity(fmt, n.sign) - 1;
                t.answer.flags = 5'b00101;
            end
            else t.special = 0;
        end
        return t;
    endfunction

    function automatic fp_answer_t pack_estimate(input estimate_t t, input logic [6:0] entry);
        fp_answer_t  r;
        int          f;
        int          oe;
        logic [63:0] sig;
        r = t.answer;
        if(t.special) return r;
        f      = fraction_bits(32'(t.fmt));
        oe     = int'($signed(t.exponent));
        sig    = 64'(entry) << (f - 7);
        r.bits = 64'(t.sign) << (width_bits(32'(t.fmt)) - 1);
        if(oe <= 0) r.bits |= ((64'd1 << f) | sig) >> (1 - oe);
        else r.bits |= (64'(oe) << f) | sig;
        return r;
    endfunction
endpackage

// =====================================================================
// Module: neo_fp_estimate_lane
// vfrec7 / vfrsqrt7 for one element; answer out six advances after raw_i.
// =====================================================================
module neo_fp_estimate_lane (
    // ========== Clock ==========
    input  logic                        clk_i,

    // ========== Control ==========
    input  logic                        advance_i,

    // ========== Operand ==========
    input  logic [63:0]                 raw_i,
    input  logic [1:0]                  fmt_i,
    input  logic                        sqrt_i,
    input  logic [2:0]                  rm_i,

    // ========== Answer ==========
    output neo_fp_math_pkg::fp_answer_t answer_o
);

    import neo_fp_math_pkg::*;
    import neo_fp_estimate_pkg::*;

    estimate_t  normalized_q;
    estimate_t  table_meta_q;
    logic [6:0] entry_q;
    fp_answer_t packed_q;
    fp_answer_t delay_q[0:2];
    assign answer_o = delay_q[2];

    always_ff @(posedge clk_i)
        if(advance_i) begin
            normalized_q <= prepare(raw_i, 32'(fmt_i), sqrt_i, rm_i);
            table_meta_q <= normalized_q;
            entry_q      <= lookup(normalized_q.sqrt, normalized_q.index);
            packed_q     <= pack_estimate(table_meta_q, entry_q);
            delay_q[0]   <= packed_q;
            delay_q[1]   <= delay_q[0];
            delay_q[2]   <= delay_q[1];
        end

endmodule
