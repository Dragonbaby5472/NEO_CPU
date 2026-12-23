// =====================================================================
// File        : neo_predictor_pkg.sv
// Author      : Neo Tsai
// Description : Predictor state transforms: SC weights and selection, branch kind,
//               direction history.
// Note        : GHW = 256 bits of direction history.
// =====================================================================
package neo_predictor_pkg;
    import neo_contract_types_pkg::*;

    typedef struct packed {logic valid, tage, sc, used, low_conf;} sc_meta_t;

    function automatic logic signed [10:0] sc_total(input logic signed [9:0] raw, input logic tage);
        return 11'(raw) + (tage ? 11'sd16 : -11'sd16);
    endfunction

    // TAGE input of the statistical corrector, weighted by the confidence of the counter that made the TAGE
    // prediction (XiangShan / TAGE-SC-L style): a saturated provider (+-56) is out of SC's reach unless SC's tables
    // agree strongly, a weak one (+-8) is easily corrected. 3-bit provider counter: (2c-7)*8; 2-bit bimodal: (2c-3)*8.
    function automatic logic signed [6:0] sc_tage_weight(input logic [2:0] ctr);
        return 7'(({4'b0, ctr} <<< 4) - 7'sd56);
    endfunction
    function automatic logic signed [6:0] sc_base_weight(input logic [1:0] ctr);
        return 7'(({5'b0, ctr} <<< 4) - 7'sd24);
    endfunction
    function automatic sc_meta_t sc_select_w(input logic signed [9:0] raw, input logic tage,
                                             input logic signed [6:0] weight, input logic [5:0] threshold);
        logic signed [10:0] score;
        logic signed [10:0] threshold_;
        logic signed [10:0] limit_;
        sc_meta_t           m;
        score      = 11'(raw) + 11'(weight);
        threshold_ = $signed({5'b0, threshold});
        limit_     = (threshold_ <<< 1) + 11'sd16;
        m.valid    = 1;
        m.tage     = tage;
        m.sc       = score >= 0;
        m.used     = m.sc != tage && (score >= threshold_ || score <= -threshold_);
        m.low_conf = score < limit_ && score > -limit_;
        return m;
    endfunction

    function automatic sc_meta_t sc_select(input logic signed [9:0] raw, input logic tage,
                                           input logic [5:0] threshold);
        logic signed [10:0] score;
        logic signed [10:0] threshold_;
        logic signed [10:0] limit_;
        sc_meta_t           m;
        score      = sc_total(raw, tage);
        threshold_ = $signed({5'b0, threshold});
        limit_     = (threshold_ <<< 1) + 11'sd16;
        m.valid    = 1;
        m.tage     = tage;
        m.sc       = score >= 0;
        m.used     = m.sc != tage && (score >= threshold_ || score <= -threshold_);
        m.low_conf = score < limit_ && score > -limit_;
        return m;
    endfunction

    function automatic logic [3:0] branch_kind(input logic [31:0] insn, input logic [2:0] len);
        logic       rd;
        logic       rs;
        logic [3:0] k;
        rd = insn[11:7] == 1 || insn[11:7] == 5;
        rs = insn[19:15] == 1 || insn[19:15] == 5;
        k  = {len == 2, 3'b0};
        if(insn[6:0] == 7'h6f) k[2:0] = 3'(rd ? 2 : 1);
        if(insn[6:0] == 7'h67)
            k[2:0] = 3'(rd && rs && insn[11:7] != insn[19:15] ? 5 : rd ? 2 : rs ? 3 : 4);
        return k;
    endfunction

    localparam int GHW = 256;
    // Direction history: the bits a fetch block pushes. Every conditional branch of the line mask cbm in
    // [start, stop) pushes a 0 (it was not taken: the block went on past it); a taken exit then pushes a 1. At most 4
    // bits per block (the youngest ones). Returns {length, value}; the value's bit 0 is the youngest bit.
    function automatic logic [6:0] dir_bits(input logic [15:0] cbm, input logic [4:0] start, input logic [4:0] stop,
                                           input logic exit_taken);
        int         n;
        logic [2:0] len;
        logic [3:0] v;
        n = 0;
        for (int i = 0; i < 16; i++) if(cbm[i] && 5'(i) >= start && 5'(i) < stop) n++;
        if(exit_taken) begin
            len = 3'(n > 3 ? 4 : n + 1);
            v   = 4'b0001;
        end
        else begin
            len = 3'(n > 4 ? 4 : n);
            v   = 4'b0000;
        end
        return {len, v};
    endfunction
    function automatic logic [GHW-1:0] dir_push(input logic [GHW-1:0] old, input logic [6:0] b);
        logic [GHW-1:0] r;
        r      = old << int'(b[6:4]);
        r[3:0] = r[3:0] | (b[3:0] & ((4'b1 << b[6:4]) - 4'b1));
        return r;
    endfunction

    function automatic int clamp(input int x, lo, hi);
        return (x < lo)? lo : x > hi ? hi : x;
    endfunction
endpackage
