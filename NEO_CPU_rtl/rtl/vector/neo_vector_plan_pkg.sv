// =====================================================================
// File        : neo_vector_plan_pkg.sv
// Author      : Neo Tsai
// Description : Descriptor geometry and immutable source selection shared by sequencer
//               tests and integration helpers. Scalar register values never come from
//               a latest RAT.
// Interface   : package: plan_t + plan(), operand_ref(), zero_operand(),
//               gather_exec(), element_policy().
// Note        : plan_t的fp_reduce跟max_vl有算,目前沒人讀
// =====================================================================
package neo_vector_plan_pkg;
    import neo_contract_types_pkg::*;
    import neo_vector_math_pkg::*;
    import neo_fp_decode_pkg::*;

    typedef struct packed {
        logic        legal;
        logic        memory;
        logic        store;
        logic        fof;
        logic        whole;
        logic        mask_memory;
        logic        indexed;
        logic        strided;
        logic        group;
        logic        reduce;
        logic        fp_reduce;
        logic        mask_compare;
        logic        mask_bits;
        logic        iota;
        logic        vid;
        logic        extract;
        logic        insert;
        logic        ei16;
        logic        narrow;
        logic        use_a;
        logic        use_b;
        logic        scalar_a;
        logic [6:0]  sew;
        logic [6:0]  dw;
        logic [6:0]  aw;
        logic [6:0]  bw;
        logic [3:0]  words;
        logic [3:0]  source_words;
        logic [3:0]  phases;
        logic [3:0]  nf;
        logic [3:0]  field_words;
        logic [15:0] max_vl;
        logic [15:0] evl;
    } plan_t; //per descriptor

    // ========== Helpers ==========
    function automatic int log_width(input int w);
        case (w)
            1: return 0;
            8: return 3;
            16: return 4;
            32: return 5;
            64: return 6;
            default: return 7;
        endcase
    endfunction

    function automatic int registers(input int lm, eew, sew);
        int p;
        p = lm + log_width(eew) - log_width(sew);
        return (p > 3)? 16 : (p < 0 ? 1 : 1 << p);
    endfunction

    //0 fma 1 permute 2 div
    function automatic int execution_route(input neo_vector_exec_t x);
        int f3, f6, s;
        f3 = int'(x.op.insn[14:12]);
        f6 = int'(x.op.insn[31:26]);
        s  = int'(x.op.insn[19:15]);
        if(x.op.fu == NEO_FU_FP)
            return (x.op.insn[6:0] == 7'h53 && (x.op.insn[31:27] inside {3, 11}))? 2 : 0;
        if(((f3 inside {2, 6}) && (f6 inside {32, 33, 34, 35})) ||
           ((f3 inside {1, 5}) && ((f6 inside {32, 33}) || (f6 == 19 && s == 0))))
            return 2;
        if((f3 == 2 && ((f6 <= 7) || (f6 == 16 && (s inside {0, 16, 17})) ||
                        (f6 == 20 && (s inside {1, 2, 3, 16, 17})) || (f6 >= 24 && f6 <= 31))) ||
           (f3 == 1 && (f6 inside {1, 3, 5, 7, 49, 51})) || (f3 == 0 && (f6 inside {48, 49})) ||
                (f6 == 12 && (f3 inside {0, 3, 4})) || (f6 == 14 && f3 == 0) ||
                ((f6 inside {14, 15}) && (f3 inside {3, 4, 5, 6})) || (f6 == 23 && f3 == 2) ||
                (f6 == 39 && f3 == 3) || (f6 == 16 && (f3 inside {1, 5, 6})))
            return 1;
        return 0;
    endfunction

    function automatic logic overlaps(input int a, an, b, bn);
        return a < b + bn && b < a + an;
    endfunction

    function automatic logic group_valid(input int base, count);
        return count > 0 && count <= 8 && (base & (count - 1)) == 0 && base + count <= 32;
    endfunction

    function automatic logic overlap_valid(input int rd, dn, de, rs, sn, se,
                                           input int source_emul_log);
        if(!overlaps(rd, dn, rs, sn)) return 1;
        if(de == se) return 1;
        if(de < se) return rd == rs;
        return source_emul_log >= 0 && rs == rd + dn - sn;
    endfunction

    // ========== Plan ==========
    function automatic plan_t plan(input neo_vec_descriptor_t d, input logic zvfh = 1,
                                   input logic zvfhmin = 1);
        plan_t p;
        int lm, sw, dw, aw, bw, f3, fc, sel, n, rd, aidx, bidx, nf;
        logic fp;
        p  = '0;
        fp = 0;
        sw = 8 << int'(d.ctx.vtype[5:3]);
        lm = int'(d.ctx.vtype[2:0]);
        if(lm >= 4) lm -= 8;
        f3      = int'(d.op.insn[14:12]);
        fc      = int'(d.op.insn[31:26]);
        sel     = int'(d.op.insn[19:15]);
        rd      = int'(d.op.insn[11:7]);
        aidx    = sel;
        bidx    = int'(d.op.insn[24:20]);
        p.legal = !d.ctx.vtype[63] && d.ctx.vtype[62:8] == 0 && d.ctx.vtype[5:3] <= 3 &&
            d.ctx.vtype[2:0] != 4 && (8 - log_width(sw) + lm) >= 0;
        n          = 1 << (8 - log_width(sw) + lm);
        p.max_vl   = 16'(n);
        p.evl      = d.ctx.vl;
        p.legal    &= int'(d.ctx.vl) <= n;
        dw         = sw;
        aw         = sw;
        bw         = sw;
        p.use_a    = 1;
        p.use_b    = 1;
        p.scalar_a = f3 inside {4, 5, 6};
        p.memory   = d.op.insn[6:0] inside {7'h07, 7'h27};
        p.store    = d.op.insn[6:0] == 7'h27;
        //load / store
        if(p.memory) begin
            int ew, mop, mode;
            ew             = (f3 == 0)? 8 : (f3 == 5 ? 16 : (f3 == 6 ? 32 : 64));
            mop            = int'(d.op.insn[27:26]);
            mode           = int'(d.op.insn[24:20]);
            nf             = int'(d.op.insn[31:29]) + 1;
            p.legal        &= f3 inside {0, 5, 6, 7};
            p.indexed      = mop == 1 || mop == 3;
            p.strided      = mop == 2;
            p.whole        = mop == 0 && mode == 8;
            p.mask_memory  = mop == 0 && mode == 11;
            p.fof          = !p.store && mop == 0 && mode == 16;
            p.legal        &= !d.op.insn[28];
            p.legal        &= mop != 0 || (mode inside {0, 8, 11, 16});
            p.legal        &= !(p.store && mode == 16 && mop == 0);
            dw             = (p.indexed)? sw : ew;
            bw             = (p.indexed)? ew : 64;
            aw             = 64;
            p.scalar_a     = 1;
            p.use_b        = p.strided || p.indexed;
            p.nf           = 4'(nf);
            p.field_words  = 4'(registers(lm, dw, sw));
            p.words        = 4'(int'(p.field_words) * nf);
            p.source_words = 4'(p.indexed ? registers(lm, ew, sw) : 1);
            if(p.whole) begin
                p.legal = !d.op.insn[28] && (f3 inside {0, 5, 6, 7}) && (nf inside {1, 2, 4, 8}) &&
                    d.op.insn[25] && (!p.store || ew == 8);
                sw            = ew;
                lm            = 0;
                p.field_words = 1;
                p.words       = 4'(nf);
                p.nf          = 1;
                p.evl         = 16'(nf * (256 >> log_width(ew)));
            end
            if(p.mask_memory) begin
                p.legal       &= nf == 1 && ew == 8 && d.op.insn[25];
                p.words       = 1;
                p.field_words = 1;
                p.nf          = 1;
                p.evl         = 16'((d.ctx.vl + 7) >> 3);
                dw            = 8;
            end
            p.legal &= p.words != 0 && p.words <= 8 && int'(p.field_words) * nf <= 8 &&
                p.source_words != 0 && p.source_words <= 8;
            p.phases = 1;
        end
        else begin
            fp        = f3 inside {1, 5};
            p.legal   &= d.op.insn[6:0] == 7'h57 && f3 != 7;
            p.extract = fc == 16 && (f3 inside {1, 2}) && sel == 0;
            p.insert  = fc == 16 && (f3 inside {5, 6}) && d.op.insn[24:20] == 0;
            p.reduce  = (f3 == 2 && fc <= 7) || (f3 == 0 && (fc inside {48, 49})) ||
                (f3 == 1 && (fc inside {1, 3, 5, 7, 49, 51}));
            p.fp_reduce = p.reduce && f3 == 1;
            p.mask_bits = f3 == 2 && ((fc >= 24 && fc <= 31) || (fc == 20 && (sel inside {1, 2, 3})) ||
                                      (fc == 16 && (sel inside {16, 17})));
            p.iota         = fc == 20 && f3 == 2 && sel == 16;
            p.vid          = fc == 20 && f3 == 2 && sel == 17;
            p.mask_compare = ((f3 inside {0, 3, 4}) && (fc inside {17, 19, 24, 25, 26, 27, 28, 29, 30, 31}
                                                )) || ((f3 inside {1, 5}) && (fc inside {24, 25, 27, 28, 29, 31}));
            p.group = (fc == 12 && (f3 inside {0, 3, 4})) || (fc == 14 && f3 == 0) ||
                ((fc inside {14, 15}) && (f3 inside {3, 4, 5, 6})) || (fc == 23 && f3 == 2);
            p.whole = fc == 39 && f3 == 3 && d.op.insn[25] && (sel inside {0, 1, 3, 7});
            p.ei16  = fc == 14 && f3 == 0;
            if(fp && !p.extract && !p.insert && !p.reduce) begin
                dw = output_width(d.op.insn, d.ctx.vtype);
                aw = source_width(d.op.insn, d.ctx.vtype, 0);
                bw = source_width(d.op.insn, d.ctx.vtype, 1);
            end
            if(!fp && (((f3 inside {2, 6}) && fc >= 48) || (fc == 53 && (f3 inside {0, 3, 4})))) begin
                dw = 2 * sw;
                if((f3 inside {2, 6}) && fc >= 52 && fc <= 55) bw = 2 * sw;
            end
            if(!fp && (f3 inside {0, 3, 4}) && (fc inside {44, 45, 46, 47})) bw = 2 * sw;
            if(fc == 18 && f3 == 2 && (sel inside {2, 3, 4, 5, 6, 7}))
                bw   = sw >> (sel < 4 ? 3 : (sel < 6 ? 2 : 1));
            p.narrow = bw > dw && !p.reduce;
            p.legal  &= dw <= 64 && aw <= 64 && bw <= 64 && bw >= 8;
            if(p.reduce) begin
                dw      = (fc >= 48)? 2 * sw : sw;
                p.legal &= dw <= 64 && d.ctx.vstart == 0;
                p.use_a = 1;
            end
            if(p.mask_compare) dw = 1;
            if(p.mask_bits) begin
                dw         = 1;
                aw         = 1;
                bw         = 1;
                p.use_a    = fc >= 24;
                p.scalar_a = 0;
                if(fc < 24) p.legal &= d.ctx.vstart == 0;
            end
            if(p.iota || p.vid) begin
                bw         = 1;
                p.use_a    = 0;
                p.scalar_a = 0;
                p.use_b    = !p.vid;
                if(p.iota) p.legal &= d.ctx.vstart == 0;
            end
            if((fp && fc inside {18, 19}) || (fc == 18 && f3 == 2)) p.use_a = 0;
            if(f3 == 3) p.use_a = 0;
            if(fc == 23 && d.op.insn[25] && (f3 inside {0, 3, 4, 5})) p.use_b = 0;
            if(p.extract) begin
                p.use_a = 0;
                p.use_b = 1;
                p.legal = !d.ctx.vtype[63] && d.ctx.vtype[62:8] == 0 && sw <= 64 && !(f3 == 1 && sw == 8) &&
                    d.op.insn[25];
            end
            if(p.insert) begin
                p.use_b    = 0;
                p.scalar_a = 1;
                p.legal    = !d.ctx.vtype[63] && d.ctx.vtype[62:8] == 0 && sw <= 64 && !(f3 == 5 && sw == 8) &&
                    d.op.insn[25];
            end
            p.words        = 4'(registers(lm, dw, sw));
            p.source_words = 4'(registers(lm, bw, sw));
            p.nf           = 1;
            p.field_words  = p.words;
            p.phases       = 4'(p.narrow ? 2 : 1);
            if(p.reduce || p.mask_compare || p.group) p.phases = p.source_words;
            if(p.ei16 && sw == 8) p.phases = 4'(int'(p.source_words) * 2);
            if(p.reduce || p.mask_compare || p.mask_bits || p.extract || p.insert) p.words = 1;
            if(p.extract) p.source_words = 1;
            if(p.mask_bits && fc >= 24) p.legal &= d.op.insn[25];
            if(fp) p.legal &= d.ctx.frm <= 4;
            if(p.whole) begin
                p.words        = 4'(sel + 1);
                p.source_words = p.words;
                p.phases       = 1;
                p.use_a        = 0;
                p.use_b        = 1;
                p.evl          = 16'((sel + 1) * (256 >> log_width(sw)));
                p.legal        = !d.ctx.vtype[63] && d.ctx.vtype[62:8] == 0 && sw <= 64;
            end
            if(p.group && fc == 23) p.legal &= d.ctx.vstart == 0 && d.op.insn[25];
            p.legal &= p.words != 0 && p.words <= 8 && p.source_words != 0 && p.source_words <= 8 &&
                p.phases != 0;
            if(p.ei16) p.legal &= registers(lm, 16, sw) <= 8;
        end
        // Logical group constraints are checked independently of physical rename.
        // Segment fields align to EMUL, not NF*EMUL (NF need not be a power of 2).
        if(p.memory) begin
            int align;
            align   = (p.whole)? int'(p.words) : int'(p.field_words);
            p.legal &= group_valid(rd, align) && rd + int'(p.words) <= 32;
            if(p.indexed) begin
                p.legal &= group_valid(bidx, int'(p.source_words));
                // Indexed segment loads forbid any index/destination overlap.
                if(!p.store && int'(p.nf) > 1)
                    p.legal &= !overlaps(rd, int'(p.words), bidx, int'(p.source_words));
                else if(!p.store)
                    p.legal &= overlap_valid(rd, int'(p.words), dw, bidx, int'(p.source_words), bw,
                        lm + log_width(bw) - log_width(sw));
            end
            if(!p.store && !d.op.insn[25] && !p.whole && !p.mask_memory) p.legal &= rd != 0;
        end
        else begin
            int an, bn, dn;
            logic has_vd;
            logic va;
            logic vb;
            an     = registers(lm, p.ei16 ? 16 : aw, sw);
            bn     = int'(p.source_words);
            dn     = int'(p.words);
            has_vd = d.op.dst.file == NEO_REGFILE_VR && !p.extract;
            va     = p.use_a && !p.scalar_a && f3 != 3;
            vb     = p.use_b;
            if(p.reduce) an = 1;
            if(p.mask_bits || (p.group && fc == 23)) an = 1;
            if(has_vd) p.legal &= group_valid(rd, dn);
            if(va) p.legal &= group_valid(aidx, an);
            if(vb) p.legal &= group_valid(bidx, bn);
            if(has_vd && !p.reduce && !p.insert) begin
                if(va)
                    p.legal &= overlap_valid(
                            rd, dn, dw, aidx, an, p.ei16 ? 16 : aw, lm + log_width(p.ei16 ? 16 : aw) - log_width(sw)
                        );
                if(vb)
                    p.legal &= overlap_valid(rd, dn, dw, bidx, bn, bw, lm + log_width(bw) - log_width(sw));
            end
            if(has_vd && p.group) begin
                if(fc == 12 || p.ei16) begin
                    p.legal &= !overlaps(rd, dn, bidx, bn);
                    if(va) p.legal &= !overlaps(rd, dn, aidx, an);
                end
                if(fc == 14 && !p.ei16) p.legal &= !overlaps(rd, dn, bidx, bn);  // slide[1]up
                if(fc == 23) p.legal &= !overlaps(rd, dn, bidx, bn) && !overlaps(rd, dn, aidx, 1);
            end
            if(has_vd && p.iota) p.legal &= !overlaps(rd, dn, bidx, 1);
            if(has_vd && p.mask_bits && fc == 20) p.legal &= rd != bidx && (d.op.insn[25] || rd != 0);
            if(has_vd && !d.op.insn[25] && !p.mask_compare && !p.mask_bits && !p.reduce && !p.whole)
                p.legal &= rd != 0;
        end
        if(!p.memory && fp) p.legal &= vector_fp_width_legal(d.op.insn, d.ctx.vtype, zvfh, zvfhmin);
        p.sew = 7'(sw);
        p.dw  = 7'(dw);
        p.aw  = 7'(aw);
        p.bw  = 7'(bw);
        return p;
    endfunction

    // ========== Operand Ref ==========
    function automatic neo_phys_ref_t operand_ref(input neo_vec_descriptor_t d, input plan_t p,
                                                  input int word, phase, role, element);
        neo_phys_ref_t r;
        int base, index, chunk, fc;
        fc   = int'(d.op.insn[31:26]);
        base = word << (8 - log_width(p.dw == 1 ? int'(p.sew) : int'(p.dw)));
        if(p.mask_compare) base = phase << (8 - log_width(32'(p.sew)));
        chunk = (p.ei16 && p.sew == 8)? phase >> 1 : phase;
        r     = '0;
        index = 0;
        //0 a, 1 b, 2 old vd, 3 mask
        case (role)
            0: begin
                if(!p.use_a) return r;
                if(p.memory || p.scalar_a) begin
                    r = d.sources[0];
                    if(!r.valid) r = d.op.src[0];
                    return r;
                end
                if(p.reduce || p.mask_bits || (p.group && fc == 23)) index = 0;
                else if(p.ei16) index = (base >> 4) + (p.sew == 8 ? (phase & 1) : 0);
                else index = (base * int'(p.aw)) >> 8;
                if(index < 8) r = d.sources[index[4:0]];
            end
            1: begin
                if(!p.use_b) return r;
                if(p.memory) begin
                    index = (p.indexed)? (element * int'(p.bw)) >> 8 : 0;
                    r     = d.sources[$unsigned(5'(8+index))];
                    if(!r.valid && index == 0) r = d.op.src[1];
                    return r;
                end
                if(p.reduce || p.group) index = chunk;
                else if(p.mask_bits || p.iota || p.vid || p.extract) index = 0;
                else if(p.narrow) index = word * 2 + phase;
                else index = (base * int'(p.bw)) >> 8;
                if(index < 8) r = d.sources[$unsigned(5'(8+index))];
            end
            2: r = d.sources[16+word];
            3: r = d.mask;
            default: ;
        endcase
        return r;
    endfunction

    function automatic logic zero_operand(input neo_vec_descriptor_t d, input plan_t p,
                                          input int role, input neo_phys_ref_t r);
        if(role == 0 && !p.use_a || role == 1 && !p.use_b) return 1;
        if(role == 2 && d.op.dst.file != NEO_REGFILE_VR && !p.memory) return 1;
        if(role == 3 && (d.op.insn[25] || p.whole || p.mask_memory)) return 1;
        if(((role == 0 && (p.memory || (p.scalar_a && d.op.insn[14:12] != 5))) ||
            (role == 1 && p.memory && p.strided)) && r.file == NEO_REGFILE_GPR && r.index == 0)
            return 1;
        return 0;
    endfunction

    // ========== Exec Build / Element Policy ==========
    function automatic neo_vector_exec_t gather_exec(input neo_vec_descriptor_t d, input plan_t p,
                                                     input int word, phase, input logic [255:0] a, b,
                                                                                                      c, mask_data);
        neo_vector_exec_t x;
        int base, chunk;
        chunk = (p.ei16 && p.sew == 8)? phase >> 1 : phase;
        base  = word << (8 - log_width(p.dw == 1 ? int'(p.sew) : int'(p.dw)));
        if(p.mask_compare) base = phase << (8 - log_width(32'(p.sew)));
        if(p.reduce || p.mask_bits || p.extract || p.insert) base = 0;
        x              = '0;
        x.op           = d.op;
        x.op.id.part   = 16'(word * 16 + phase);
        x.op.fu        = NEO_FU_VEC;
        x.op.dst       = (word == 0 && d.op.dst.file != NEO_REGFILE_VR)? d.op.dst : d.destinations[word[2:0]];
        x.op.last_part = word == int'(p.words) - 1 && phase == int'(p.phases) - 1;
        x.operand[0]   = a;
        x.operand[1]   = b;
        x.operand[2]   = c;
        x.operand[3]   = mask_data;
        x.vtype        = d.ctx.vtype;
        x.vl           = p.evl;
        x.vstart       = d.ctx.vstart;
        x.rounding     = d.ctx.frm;
        x.vxrm         = d.ctx.vxrm;
        x.element_base = 16'(base);
        x.phase        = 4'(phase);
        x.src_chunk    = 8'(p.group || p.reduce || p.mask_compare ?
                         chunk : (p.narrow ? word * 2 + phase : (base * int'(p.bw)) >> 8));
        x.last_phase = phase == int'(p.phases) - 1;
        return x;
    endfunction

    function automatic neo_vector_exec_t element_policy(input neo_vector_exec_t incoming,
                                                        input plan_t p);
        neo_vector_exec_t x;
        int w, origin, per, fc, f3;
        logic predicate;
        x                 = incoming;
        x.active_elements = 0;
        x.active_bytes    = 0;
        w                 = int'(p.reduce || p.mask_compare ? p.sew : p.dw);
        if(p.mask_bits) w = 1;
        origin = (p.reduce)? int'(x.src_chunk) << (8 - log_width(32'(p.sew))) : int'(x.element_base);
        per    = (w == 1)? 256 : 256 >> log_width(w);
        fc     = int'(x.op.insn[31:26]);
        f3     = int'(x.op.insn[14:12]);
        predicate =
            !(((f3 inside {0, 3, 4}) && (fc inside {16, 17, 18, 19, 23})) || (fc == 23 && f3 == 5));
        for (int i = 0; i < 256; i++)
            if(i < per) begin
                int j;
                logic on;
                j  = origin + i;
                on = j < int'(x.vl) && j >= int'(x.vstart) &&
                    (!predicate || x.op.insn[25] || x.operand[3][j[7:0]]);
                if(p.whole) on = j < int'(p.evl) && j >= int'(x.vstart);
                if(p.insert) on = j == 0 && x.vstart == 0 && x.vl > 0;
                if(p.extract) on = i == 0;
                if(p.narrow) on &= (i >= (per >> 1)) == int'(x.phase);
                x.active_elements[i] = on;
            end
        for (int b = 0; b < 32; b++) begin
            if(w == 1) x.active_bytes[b] = |x.active_elements[b*8+:8];
            else x.active_bytes[b] = x.active_elements[$unsigned(8'(b>>(log_width(w)-3)))];
        end
        return x;
    endfunction

endpackage
