// =====================================================================
// File        : neo_rtl_pkg.sv
// Author      : Neo Tsai
// Description : Helper functions shared by the RTL blocks: balanced popcount /
//               priority / rank trees, move elimination check, Sdtrig match, boot
//               physical mapping, fetch ring cut checks, modulo-2^32 sequence compare
//               and flush kill test, FP / H-extension decode helpers, carry-free sum
//               compare, ALU branch resolution and the L1D micro-tag hash.
// Note        : killed() is used by almost every block: a hart flush kills
//               ids younger than cut_seq (or equal with kill_equal), except
//               ones younger than fence_seq.
//               neo_rename_definitions_t and neo_branch_outcome_t are
//               defined here, not in the contract package.
// =====================================================================
package neo_rtl_pkg;
    import neo_contract_types_pkg::*;

    typedef struct packed {
        logic                 valid;
        logic                 complete;
        logic [31:0]          ordinal;
        logic [3:0][4:0]      logical;
        neo_regfile_t [3:0]   file;
        logic [3:0][3:0]      count;
        neo_phys_ref_t [31:0] refs;
    } neo_rename_definitions_t;

    // Explicit balanced trees: no loop-carried increment on a credit/rank path.
    function automatic logic [5:0] popcount32(input logic [31:0] mask);
        logic [1:0] a[0:15];
        logic [2:0] b[0:7];
        logic [3:0] c[0:3];
        logic [4:0] d[0:1];
        for (int i = 0; i < 16; i++) a[i] = {1'b0,mask[2*i]} + {1'b0,mask[2*i+1]};
        for (int i = 0; i < 8; i++) b[i] = {1'b0,a[2*i]} + {1'b0,a[2*i+1]};
        for (int i = 0; i < 4; i++) c[i] = {1'b0,b[2*i]} + {1'b0,b[2*i+1]};
        for (int i = 0; i < 2; i++) d[i] = {1'b0,c[2*i]} + {1'b0,c[2*i+1]};
        return {1'b0,d[0]} + {1'b0,d[1]};
    endfunction

    function automatic logic [31:0] first32(input logic [31:0] mask);
        logic [31:0] prefix[0:5];
        prefix[0] = mask;
        for (int s = 0; s < 5; s++) prefix[s+1] = prefix[s] | (prefix[s] << (1 << s));
        return mask & ~(prefix[5] << 1);
    endfunction

    // Circular priority without rotating the payload or serially scanning slots.
    function automatic logic [31:0] rr_first32(input logic [31:0] mask,
                                               input logic [4:0] start);
        logic [31:0] upper;
        upper = mask & (32'hffff_ffff << start);
        return first32(upper) | (first32(mask) & {32{!(|upper)}});
    endfunction

    function automatic int onehot_index32(input logic [31:0] mask);
        logic [4:0] index_;
        index_ = '0;
        for (int i = 0; i < 32; i++) index_ |= 5'(i) & {5{mask[i]}};
        return (|mask)? int'(index_) : -1;
    endfunction

    // All ranks use constant masks. Call with a constant rank before the late
    // resource-used mux, rather than putting a priority scan after that mux.
    function automatic logic [31:0] rank32(input logic [31:0] mask, input int rank);
        logic [31:0] result_;
        for (int i = 0; i < 32; i++)
            result_[i] = mask[i] && int'(popcount32(mask & (32'hffff_ffff >> (32-i)))) == rank;
        // A shift by 32 deliberately yields zero for position zero.
        return result_;
    endfunction

    // Full-width integer copies only. ADDIW/ADDW must still sign-extend and execute.
    // C.MV has already expanded to ADD rd,x0,rs2 before rename.
    function automatic int integer_move_source(input neo_decoded_t d);
        // Keep zero initialization on its existing execution/locality path. This
        // change eliminates register copies, not constant-producing instructions.
        if((d.insn[6:0] == 7'h13 && d.arch_src[0] == 0) ||
           (d.insn[6:0] == 7'h33 && d.arch_src[0] == 0 && d.arch_src[1] == 0)) return -1;
        if(d.fault.valid || d.serializing || d.fu != NEO_FU_INT ||
           d.dst_file != NEO_REGFILE_GPR || d.dst_count != 1 || d.arch_dst == 0 ||
                d.alu_op != NEO_ALU_OP_ADD) return -1;
        if(d.insn[6:0] == 7'h13 && d.insn[14:12] == 0 && d.insn[31:20] == 0 &&
           d.imm == 0 && d.src_used[0] && d.src_file[0] == NEO_REGFILE_GPR) return 0;
        if(d.insn[6:0] == 7'h33 && d.insn[14:12] == 0 && d.insn[31:25] == 0 &&
           d.src_used[1:0] == 2'b11 && d.src_file[0] == NEO_REGFILE_GPR &&
                d.src_file[1] == NEO_REGFILE_GPR) begin
            if(d.arch_src[0] == 0) return 1;
            if(d.arch_src[1] == 0) return 0;
        end
        return -1;
    endfunction

    // Sdtrig: does any enabled mcontrol6 address trigger (type 6, match equal / >= / <) fire for this access in the current privilege?
    function automatic logic trig_match(input neo_context_t c, input logic [63:0] addr,
                                        input logic is_exec, input logic is_load,
                                                                            input logic is_store);
        for (int i = 0; i < 4; i++) begin
            logic [63:0] t1;
            logic        en;
            logic        kind;
            logic        m;
            t1   = c.tdata1[i];
            en   = (c.priv == 2'd3 && t1[6]) || (c.priv == 2'd1 && t1[4]) || (c.priv == 2'd0 && t1[3]);
            kind = (is_exec && t1[2]) || (is_store && t1[1]) || (is_load && t1[0]);
            case (t1[10:7])
                4'd0: m = addr == c.tdata2[i];
                4'd2: m = addr >= c.tdata2[i];
                4'd3: m = addr < c.tdata2[i];
                default: m = 0;
            endcase
            if(t1[63:60] == 4'd6 && en && kind && m) return 1;
        end
        return 0;
    endfunction

    // Hart <-> integer cluster: hart h owns the cluster pair {2h, 2h+1}. Rename steering, the boot register mapping and
    // the pair-sharing rule use these instead of the hart number.
    function automatic logic [1:0] neo_home_cluster(input int h);
        return 2'(2 * h);
    endfunction

    function automatic int neo_cluster_owner(input int c);
        return c >> 1;
    endfunction

    // The flush transactions of all harts, packed for neo_flush_ack (hart h at [h]).
    function automatic logic [NEO_HARTS-1:0][15:0] flush_transactions(input neo_flush_t f[0:NEO_HARTS-1]);
        for (int h = 0; h < NEO_HARTS; h++) flush_transactions[h] = f[h].transaction;
    endfunction

    // Next hart in round-robin order (wraps at NEO_HARTS, not at the 2-bit hart ID).
    function automatic logic [1:0] neo_hart_next(input logic [1:0] h);
        return (h >= 2'(NEO_HARTS - 1))? 2'd0 : h + 2'd1;
    endfunction

    function automatic neo_phys_ref_t boot_phys(input neo_regfile_t file_id, input int hart,
                                                logical_index);
        neo_phys_ref_t p;
        p = '0;
        if(file_id != NEO_REGFILE_SPECIAL && !(file_id == NEO_REGFILE_GPR && logical_index == 0)) begin
            p.valid   = 1;
            p.file    = file_id;
            p.version = 1;
            p.index   = 9'((file_id == NEO_REGFILE_VR ? hart * 64 : int'(neo_home_cluster(hart)) * 128) + logical_index);
        end
        return p;
    endfunction

    // D9: the physical registers reserved at reset are those of four slots (GPR/FPR slot s at s*128, VR at s*64); the
    // two harts boot in slots neo_home_cluster(h) (GPR/FPR) and h (VR), the other slots keep one reference each. Every
    // running hart's boot mapping (boot_phys) is one of these slots.
    localparam int NEO_PRF_RESERVE_SLOTS = 4;
    function automatic neo_phys_ref_t reserved_phys(input neo_regfile_t file_id, input int slot, input int logical_index);
        neo_phys_ref_t p;
        p = '0;
        if(file_id != NEO_REGFILE_SPECIAL && !(file_id == NEO_REGFILE_GPR && logical_index == 0)) begin
            p.valid = 1;
            p.file = file_id;
            p.version = 1;
            p.index = 9'((file_id == NEO_REGFILE_VR ? slot * 64 : slot * 128) + logical_index);
        end
        return p;
    endfunction

    // Ring tickets include their generation. All live/canceled intervals are
    // shorter than half the 21-bit space; an older miss remains outside a cut.
    function automatic logic fetch_cut_contains(input neo_fetch_req_t req, input neo_fetch_cut_t cut);
        logic [20:0] distance_;
        logic [20:0] span_;
        distance_ = {req.ftq_gen,req.ftq_idx}-cut.first;
        span_     = cut.last-cut.first;
        return req.ftq_valid && cut.valid && req.hart==cut.hart && !span_[20] && distance_<=span_;
    endfunction

    function automatic logic fetch_ticket_cut(input logic [1:0] hart, input logic [20:0] ticket,
                                              input neo_fetch_cut_t cut);
        logic [20:0] distance_;
        logic [20:0] span_;
        distance_ = ticket-cut.first;
        span_     = cut.last-cut.first;
        return cut.valid && hart==cut.hart && !span_[20] && distance_<=span_;
    endfunction

    function automatic logic seq_younger(input logic [31:0] seq, cut);
        logic [31:0] a;
        logic [31:0] b;
        logic [7:0]  equal_;
        logic [7:0]  greater_;
        logic [7:0]  less_;
        logic [7:0]  prefix_;
        logic [7:0]  high_equal;
        // Exact modulo-2^32 ordering, including the ambiguous half-ring distance.
        // Compare eight nibbles in parallel; no subtract/carry chain on flush.
        a = {1'b0, seq[30:0]};
        b = {1'b0, cut[30:0]};
        for (int n = 0; n < 8; n++) begin
            equal_[n]   = a[n*4+:4] == b[n*4+:4];
            greater_[n] = a[n*4+:4] > b[n*4+:4];
            less_[n]    = a[n*4+:4] < b[n*4+:4];
        end
        prefix_    = equal_;
        prefix_    &= (prefix_ >> 1) | 8'h80;
        prefix_    &= (prefix_ >> 2) | 8'hc0;
        prefix_    &= (prefix_ >> 4) | 8'hf0;
        high_equal = (prefix_ >> 1) | 8'h80;
        return (seq[31] ^ cut[31])? (|(less_ & high_equal)) : (|(greater_ & high_equal));
    endfunction

    // Five signed 10-bit terms: three carry-save levels and one final adder.
    function automatic logic signed [9:0] sum5_10(input logic [9:0] a, b, c, d, e);
        logic [9:0] s0;
        logic [9:0] c0;
        logic [9:0] s1;
        logic [9:0] c1;
        logic [9:0] s2;
        logic [9:0] c2;
        s0 = a ^ b ^ c;
        c0 = ((a & b) | (a & c) | (b & c)) << 1;
        s1 = d ^ e ^ s0;
        c1 = ((d & e) | (d & s0) | (e & s0)) << 1;
        s2 = c0 ^ s1 ^ c1;
        c2 = ((c0 & s1) | (c0 & c1) | (s1 & c1)) << 1;
        return $signed(s2 + c2);
    endfunction

    //最常用的幾乎每個block都有
    function automatic logic killed(input neo_arch_id_t id, input neo_flush_t flush,
                                    input logic valid);
        // With a fence, an operation younger than fence_seq was allocated after the flush began (a new path) and survives.
        return valid && id.hart == flush.hart &&
            (seq_younger(id.seq, flush.cut_seq) || (flush.kill_equal && id.seq == flush.cut_seq)) &&
            !(flush.fence_valid && seq_younger(id.seq, flush.fence_seq));
    endfunction

    // Compare each registered hart's flush in parallel. Select one predicate,
    // rather than selecting two wide sequence operands before comparing.
    function automatic logic killed_harts(input neo_arch_id_t id,
                                          input  neo_flush_t flushes[0:NEO_HARTS-1],
                                                                                input logic [NEO_HARTS-1:0] valid);
        logic [NEO_HARTS-1:0] result_;
        for (int h = 0; h < NEO_HARTS; h++) result_[h] = id.hart == 2'(h) && killed(id,flushes[h],valid[h]);
        return |result_;
    endfunction

    function automatic logic same_phys(input neo_phys_ref_t a, b);
        return a.valid && b.valid && a.file == b.file && a.index == b.index && a.version == b.version;
    endfunction

    function automatic logic is_zero(input neo_phys_ref_t p);
        return !p.valid || (p.file == NEO_REGFILE_GPR && p.index == 0);
    endfunction
    // F/D/Zfh instruction (arithmetic, FMA, load, store); vector loads and stores use the other widths of 0x07/0x27.
    function automatic logic is_fp_insn(input logic [31:0] x);
        return x[6:0] inside {7'h43, 7'h47, 7'h4b, 7'h4f, 7'h53} ||
            (x[6:0] inside {7'h07, 7'h27} && x[14:12] inside {3'd1, 3'd2, 3'd3});
    endfunction
    // funct3 carries a rounding mode (7 = dynamic, resolved against fcsr.frm at rename).
    function automatic logic fp_has_rm(input logic [31:0] x);
        return x[6:0] inside {7'h43, 7'h47, 7'h4b, 7'h4f} ||
            (x[6:0] == 7'h53 && x[31:27] inside {5'd0, 5'd1, 5'd2, 5'd3, 5'd8, 5'd11, 5'd24, 5'd26});
    endfunction
    // H extension: HLV.* / HLVX.* / HSV.* (SYSTEM opcode, funct3 = 4, funct7 = 0110xxx). Bit 25 selects the store, bits 27:26 the width,
    // rs2 of a load: 0 signed, 1 unsigned, 3 HLVX (execute permission makes the page readable).
    function automatic logic is_hlsv(input logic [31:0] x);
        return x[6:0] == 7'h73 && x[14:12] == 3'd4 && x[31:28] == 4'b0110;
    endfunction

    function automatic logic is_hlvx(input logic [31:0] x);
        return is_hlsv(x) && !x[25] && x[21:20] == 2'b11;
    endfunction

    function automatic logic [63:0] sext32(input logic [31:0] data); //W指令用
        return {{32{data[31]}}, data};
    endfunction
    // a + b == c without waiting for the carry chain: bit i of the sum equals c_i exactly when the carry into it is
    // a_i ^ b_i ^ c_i, and assuming the lower bits match, that carry is (a & b | (a | b) & ~c) of bit i - 1
    function automatic logic sum_equals(input logic [63:0] a, b, c);
        logic [63:0] generate_bits;
        logic [63:0] carry;
        generate_bits = (a & b) | ((a | b) & ~c);
        carry         = {generate_bits[62:0], 1'b0};
        return (a ^ b ^ c) == carry;
    endfunction

    // A branch resolved in an ALU's EX stage (conditional branch, JAL, JALR; a = rs1, b = rs2). The misprediction
    // compare does not wait for the target adder: the targets of a conditional branch or JAL (pc + imm, pc + len) do not
    // depend on the operands, and the JALR target rs1 + imm is compared with the prediction as a sum.
    typedef struct packed {
        logic        taken;
        logic        illegal;
        logic        mispredict;
        logic [63:0] target;
        logic [63:0] successor;
    } neo_branch_outcome_t;

    function automatic neo_branch_outcome_t branch_outcome(input neo_uop_t op, input logic [63:0] a, b);
        neo_branch_outcome_t o;
        logic [63:0]         len;
        logic [63:0]         pred;
        logic                target_hit;
        logic                fallthrough_hit;
        o               = '0;
        len             = 64'(op.length_bytes);
        pred            = op.predicted_next_pc;
        target_hit      = sum_equals(op.pc, op.imm, pred);
        fallthrough_hit = sum_equals(op.pc, len, pred);
        o.target        = op.pc + op.imm;
        case (op.insn[6:0])
            7'h63: begin
                case (op.insn[14:12])
                    0: o.taken = a == b;
                    1: o.taken = a != b;
                    4: o.taken = $signed(a) < $signed(b);
                    5: o.taken = $signed(a) >= $signed(b);
                    6: o.taken = a < b;
                    7: o.taken = a >= b;
                    default: o.illegal = 1;
                endcase
                o.mispredict = (o.taken)? !target_hit : !fallthrough_hit;
            end
            7'h6f: begin
                o.taken      = 1;
                o.mispredict = !target_hit;
            end
            7'h67: begin
                o.taken      = 1;
                o.target     = (a + op.imm) & ~64'd1;
                o.illegal    = op.insn[14:12] != 0;
                // the target's bit 0 is cleared: take the sum's own bit 0 in its place
                o.mispredict = pred[0] || !sum_equals(a, op.imm, {pred[63:1], a[0] ^ op.imm[0]});
            end
            default: o.illegal = 1;
        endcase
        o.successor = (o.taken)? o.target : op.pc + len;
        if(o.illegal || op.fu != NEO_FU_BR || (o.taken && o.target[0])) o.mispredict = 0;
        return o;
    endfunction

    // L1D micro-tag: virtual-address hash that predicts the way of a load (VA[11:6] is the set, VA[5:0] the offset)
    function automatic logic [7:0] utag_hash(input logic [63:0] va);
        return va[19:12] ^ va[27:20] ^ va[35:28] ^ va[43:36]; //4段xor
    endfunction

endpackage
