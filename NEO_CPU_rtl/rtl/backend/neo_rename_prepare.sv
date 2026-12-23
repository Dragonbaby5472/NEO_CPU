// =====================================================================
// File        : neo_rename_prepare.sv
// Author      : Neo Tsai
// Description : Two instances serve the two rename lanes (R1). Instructions
//               first_i..first_i+count_i-1 of the decode group are renamed in this
//               cycle: sources come from the hart's RAT image, the older definitions
//               not yet in it (definitions_i) and the earlier instructions taken here;
//               the outputs are packed from position 0.
// Interface   : decode group + hart context / RAT image / older definitions in,
//               publication + map delta + vector descriptors out (pure comb).
// =====================================================================
module neo_rename_prepare (
    // ========== Decode Group In ==========
    input  logic                                        valid_i,
    input  logic [1:0]                                  first_i, //0~3
    input  logic [2:0]                                  count_i, //how many taken this cycle
    input  neo_contract_types_pkg::neo_decode_group_t   decoded_i,
    input  neo_contract_types_pkg::neo_context_t        context_i,
    input  neo_contract_types_pkg::neo_arch_id_t        ids_i[0:3],
    // ========== Map Sources ==========
    input  neo_contract_types_pkg::neo_rat_image_t      image_i,
    input  neo_contract_types_pkg::neo_phys_ref_t       destinations_i[0:31],
    input  neo_rtl_pkg::neo_rename_definitions_t        definitions_i[0:7],
    // ========== Out ==========
    output neo_contract_types_pkg::neo_rename_publish_t publication_o,
    output neo_contract_types_pkg::neo_map_delta_t      delta_o,
    output neo_contract_types_pkg::neo_vec_descriptor_t vector_o[0:3]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    typedef neo_rename_definitions_t definitions_t;
    typedef struct packed {
        logic          valid;
        logic [31:0]   ordinal;
        neo_phys_ref_t physical;
    } match_t;

    neo_decoded_t        insn[0:3];
    logic                take[0:3];              //renamed this cycle
    neo_phys_ref_t       src_ref[0:3][0:3][0:7]; //[insn][src][reg], reg > 0 only for vector
    neo_phys_ref_t       old_ref[0:3][0:7];      //mapping before this insn
    neo_phys_ref_t       mask_ref[0:3];          //v0
    logic                dst_on[0:3][0:7];
    neo_uop_t            op[0:3];
    neo_fault_t          fault[0:3];
    logic                trigger[0:3];
    logic                hlsv[0:3];              //HLV / HSV
    logic                serial[0:3];
    logic                always_head[0:3];
    neo_vec_descriptor_t vector[0:3];
    logic [1:0]          pack[0:3];              //which insn goes to output j
    logic                pack_on[0:3];

    // ========== Source Lookup ==========
    // Eight independent candidate matches followed by a three-level age tree.
    // Matching within one older four-instruction group gives the last WAW.
    function automatic neo_phys_ref_t forward_ref(input neo_regfile_t file_id,
                                                  input int logical_index, input neo_phys_ref_t base,
                                                  input definitions_t definitions[0:7]);
        match_t tree[1:15];
        for (int k = 0; k < 8; k++) begin
            tree[8+k]         = '0;
            tree[8+k].ordinal = definitions[k].ordinal;
            for (int n = 0; n < 4; n++) begin
                int offset;
                offset = logical_index - int'(definitions[k].logical[n]);
                if(definitions[k].valid && definitions[k].file[n] == file_id &&
                   offset >= 0 && offset < int'(definitions[k].count[n])) begin
                    tree[8+k].valid    = 1;
                    tree[8+k].physical = definitions[k].refs[$unsigned(5'(n*8+offset))];
                end
            end
        end
        for (int k = 7; k > 0; k--) begin
            tree[k] = tree[k*2];
            if(tree[k*2+1].valid && (!tree[k*2].valid || seq_younger(tree[k*2+1].ordinal, tree[k*2].ordinal)))
                tree[k] = tree[k*2+1];
        end
        return (tree[1].valid)? tree[1].physical : base;
    endfunction

    //same group, older inst
    function automatic neo_phys_ref_t local_ref(input int instruction, input neo_regfile_t file_id,
                                                input int logical_index, input neo_phys_ref_t base);
        neo_phys_ref_t result;
        result = base;
        for (int n = 0; n < 4; n++) begin
            int offset;
            offset = logical_index - int'(decoded_i.insn[n].arch_dst);
            if(n >= int'(first_i) && n < instruction && decoded_i.insn[n].dst_file == file_id &&
               offset >= 0 && offset < int'(decoded_i.insn[n].dst_count)) result = destinations_i[$unsigned(5'(n*8+offset))];
        end
        return result;
    endfunction

    function automatic neo_phys_ref_t lookup(input neo_regfile_t file_id, input int logical_index);
        if(int'(file_id) < 3 && logical_index < 32) return image_i.refs[int'(file_id)*32+logical_index];
        return '0;
    endfunction

    //map -> older groups -> same group, newest wins
    function automatic neo_phys_ref_t mapping(input int instruction, input neo_regfile_t file_id, input int logical_index);
        return local_ref(instruction, file_id, logical_index,
                         forward_ref(file_id, logical_index, lookup(file_id, logical_index), definitions_i));
    endfunction

    // ========== Take ==========
    always_comb begin
        for (int n = 0; n < 4; n++) begin
            insn[n] = decoded_i.insn[n];
            take[n] = valid_i && n >= int'(first_i) && n < int'(first_i) + int'(count_i);
        end
    end

    // ========== Sources ==========
    always_comb begin
        for (int n = 0; n < 4; n++)
            for (int s = 0; s < 4; s++)
                for (int k = 0; k < 8; k++) begin
                    src_ref[n][s][k] = '0;
                    if(take[n] && insn[n].src_used[s] && (k == 0 || insn[n].src_file[s] == NEO_REGFILE_VR) &&
                       int'(insn[n].arch_src[s]) + k < 32)
                        src_ref[n][s][k] = mapping(n, insn[n].src_file[s], int'(insn[n].arch_src[s]) + k);
                end
    end

    always_comb begin
        for (int n = 0; n < 4; n++) mask_ref[n] = mapping(n, NEO_REGFILE_VR, 0);
    end

    // ========== Destinations ==========
    always_comb begin
        for (int n = 0; n < 4; n++)
            for (int d = 0; d < 8; d++) dst_on[n][d] = take[n] && d < int'(insn[n].dst_count);
    end

    always_comb begin
        for (int n = 0; n < 4; n++)
            for (int d = 0; d < 8; d++) old_ref[n][d] = mapping(n, insn[n].dst_file, int'(insn[n].arch_dst) + d);
    end

    //only used dst goes in, no hole
    always_comb begin
        delta_o = '0;
        for (int n = 0; n < 4; n++)
            for (int d = 0; d < 8; d++)
                if(dst_on[n][d]) begin
                    delta_o.entry[delta_o.count[4:0]]         = '0;
                    delta_o.entry[delta_o.count[4:0]].id      = ids_i[n];
                    delta_o.entry[delta_o.count[4:0]].logical = 5'(int'(insn[n].arch_dst) + d);
                    delta_o.entry[delta_o.count[4:0]].file    = insn[n].dst_file;
                    delta_o.entry[delta_o.count[4:0]].old_ref = old_ref[n][d];
                    delta_o.entry[delta_o.count[4:0]].new_ref = destinations_i[n*8+d];
                    delta_o.count++;
                end
    end

    // ========== Head Only ==========
    // vector memory ops serialize rename but ask for the head only when they are stores (PREPARED); so do scalar
    // stores: an ordinary store retires without head service (TERMINAL straight away, see neo_store_queue SENIOR)
    always_comb begin
        for (int n = 0; n < 4; n++) begin
            hlsv[n]        = is_hlsv(insn[n].insn);
            serial[n]      = insn[n].serializing && insn[n].fu != NEO_FU_VEC && !(insn[n].fu == NEO_FU_LOAD && hlsv[n]);
            always_head[n] = insn[n].fu inside {NEO_FU_AMO, NEO_FU_CSR, NEO_FU_FENCE, NEO_FU_SYSTEM};
        end
    end

    // ========== Uop ==========
    always_comb begin
        for (int n = 0; n < 4; n++) begin
            op[n]                   = '0;
            op[n].id.arch           = ids_i[n];
            op[n].pc                = insn[n].pc;
            op[n].insn              = insn[n].insn;
            op[n].fu                = insn[n].fu;
            op[n].alu_op            = insn[n].alu_op;
            op[n].imm               = insn[n].imm;
            op[n].last_part         = 1;
            op[n].predicted_next_pc = insn[n].predicted_next_pc;
            op[n].history_token     = insn[n].history_token;
            op[n].length_bytes      = insn[n].length_bytes;
            op[n].mem_size          = (hlsv[n])? {1'b0, insn[n].insn[27:26]} : insn[n].insn[14:12];
            op[n].mem_signed        = (hlsv[n])? !insn[n].insn[20] : !insn[n].insn[14];
            op[n].aq                = insn[n].fu == NEO_FU_AMO && insn[n].insn[26];
            op[n].rl                = insn[n].fu == NEO_FU_AMO && insn[n].insn[25];
            op[n].head_only         = serial[n] || always_head[n];
            if(fp_has_rm(insn[n].insn) && insn[n].insn[14:12] == 3'd7) op[n].insn[14:12] = context_i.frm; // dynamic rounding mode
            if(insn[n].dst_count != 0) op[n].dst = destinations_i[n*8];
            for (int s = 0; s < 4; s++) op[n].src[s] = src_ref[n][s][0];
        end
    end

    // ========== Fault ==========
    // Sdtrig execute trigger: breakpoint before the instruction
    always_comb begin
        for (int n = 0; n < 4; n++)
            trigger[n] = !insn[n].fault.valid && trig_match(context_i, insn[n].pc, 1'b1, 1'b0, 1'b0);
    end

    always_comb begin
        for (int n = 0; n < 4; n++) begin
            fault[n] = insn[n].fault;
            if(trigger[n]) begin
                fault[n].valid = 1;
                fault[n].cause = 64'd3;
                fault[n].tval  = insn[n].pc;
            end
        end
    end

    // ========== Vector ==========
    always_comb begin
        for (int n = 0; n < 4; n++) begin
            vector[n]      = '0;
            vector[n].op   = op[n];
            vector[n].ctx  = context_i;
            vector[n].mask = mask_ref[n];
            for (int s = 0; s < 4; s++) for (int k = 0; k < 8; k++) vector[n].sources[s*8+k] = src_ref[n][s][k];
            for (int d = 0; d < 8; d++) if(dst_on[n][d]) vector[n].destinations[d] = destinations_i[n*8+d];
        end
    end

    // ========== Pack ==========
    // Pack the taken instructions from position 0.
    always_comb begin
        for (int j = 0; j < 4; j++) begin
            pack[j]    = 2'(int'(first_i) + j);
            pack_on[j] = valid_i && j < int'(count_i);
        end
    end

    always_comb begin
        publication_o       = '0;
        publication_o.count = (valid_i)? count_i : 3'd0;
        for (int j = 0; j < 4; j++) begin
            if(pack_on[j] && take[pack[j]]) begin
                publication_o.uops[j]  = op[pack[j]];
                publication_o.fault[j] = fault[pack[j]];
            end
            if(pack_on[j]) publication_o.eliminated[j] = integer_move_source(insn[pack[j]]) >= 0;
            for (int d = 0; d < 8; d++)
                if(pack_on[j] && dst_on[pack[j]][d]) begin
                    publication_o.old_dst[j*8+d] = old_ref[pack[j]][d];
                    publication_o.new_dst[j*8+d] = destinations_i[int'(pack[j])*8+d];
                end
        end
    end

    always_comb begin
        for (int j = 0; j < 4; j++) vector_o[j] = (pack_on[j] && take[pack[j]])? vector[pack[j]] : '0;
    end

endmodule
