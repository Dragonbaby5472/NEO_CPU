// =====================================================================
// File        : neo_vec_group_permute.sv
// Author      : Neo Tsai
// Description : Group permutes (gather, slide, compress, whole-register move,
//               scalar insert), one source register per phase: operand 1 is the
//               source chunk src_chunk, and only the elements it supplies are
//               written. 8 stages: capture; 4 x two-level
//               prefix; index; register select; element select.
// Interface   : execute in + vstart, result out.
// Note        : kind: 0 from source, 1 scalar, 3 zero
// =====================================================================
module neo_vec_group_permute (
    // ========== Clock / Reset ==========
    input  logic                                     clk_i,
    input  logic                                     rst_ni,

    // ========== Init ==========
    output logic                                     init_done_o,

    // ========== Control / Flush ==========
    input  logic [3:0]                               ctrl_quiesce_req_i,
    output logic [3:0]                               ctrl_quiescent_o,
    input  neo_contract_types_pkg::neo_flush_t       ctrl_flush_i[0:3],
    input  logic [3:0]                               ctrl_flush_valid_i,
    output logic [3:0]                               ctrl_flush_ack_o,

    // ========== Execute / Group In ==========
    input  logic                                     execute_valid_i,
    output logic                                     execute_ready_o,
    input  neo_contract_types_pkg::neo_vector_exec_t execute_bits_i,
    input  logic [15:0]                              vstart_i,
    // ========== Result ==========
    output logic                                     result_valid_o,
    input  logic                                     result_ready_i,
    output neo_contract_types_pkg::neo_result_t      result_bits_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_vector_math_pkg::*;
    import neo_fp_math_pkg::*;

    localparam logic [2:0] ELEMENT = 0, SCALAR = 1, ZERO = 3; // what goes into this destination element

    typedef struct packed {
        neo_vector_exec_t x;
        logic [15:0]      vstart;
    } request_t;

    // ========== Pipe ==========
    logic               advance;
    logic [7:0]         valid_q;
    logic [7:0]         cancel_q;
    request_t           req_q[0:4]; //stage 0~4
    neo_vector_exec_t   x_q[5:6];
    logic [255:0][8:0]  prefix_q[0:4]; //popcount prefix
    logic [255:0][8:0]  half[0:3];
    // ========== Stage 5 Decode ==========
    neo_vector_exec_t   x;
    int                 fc;
    int                 f3;
    int                 w;
    int                 perreg;     // elements in one register
    int                 lmul;
    int                 n;          // vlmax
    int                 vl;
    int                 vstart;
    logic [63:0]        amount;     // slide amount / vx index
    logic               is_whole;   // vmv<nr>r
    logic               is_gather;
    logic               is_gather16;
    logic               is_slide;
    logic               is_slide1;
    logic               is_compress;
    logic               is_vmv_sx;  // vmv.s.x, vfmv.s.f
    logic               gather16_e8;
    logic               first_source;
    logic               bad;
    logic [31:0]        on;
    logic [31:0][7:0]   index;
    logic [31:0][2:0]   kind;
    logic [31:0]        write;
    // ========== Stage 5,6 ==========
    logic [31:0][7:0]   index_q;
    logic [31:0][2:0]   kind_q;
    logic [31:0][2:0]   kind6_q;
    logic [31:0][255:0] chunks_q;
    logic [31:0][7:0]   local_index_q;
    logic [31:0]        write_q[5:6];
    logic               bad_q[5:6];
    int                 perreg5;
    // ========== Stage 7 ==========
    int                 w6;
    logic [63:0]        scalar6;
    neo_result_t        reply;
    neo_result_t        reply_q;
    neo_arch_id_t       out_id_q;
    // ========== Status ==========
    logic [3:0]         busy;
    logic [3:0]         blocked;

    function automatic logic dead(input neo_arch_id_t id);
        return killed(id, ctrl_flush_i[id.hart], ctrl_flush_valid_i[id.hart]);
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack #(.N(4)) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );

    assign advance         = !valid_q[7] || result_ready_i;
    assign execute_ready_o = init_done_o && advance && !ctrl_quiesce_req_i[execute_bits_i.op.id.arch.hart];

    // ========== Pipe ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      valid_q <= 0;
        else if(advance) valid_q <= {valid_q[6:0], execute_valid_i && execute_ready_o};
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 5; s++) req_q[s] <= '0;
        else if(advance) begin
            req_q[0] <= {execute_bits_i, vstart_i};
            for (int s = 1; s < 5; s++) req_q[s] <= req_q[s-1];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 5; s < 7; s++) x_q[s] <= '0;
        else if(advance) begin
            x_q[5] <= req_q[4].x;
            x_q[6] <= x_q[5];
        end
    end

    // bit 7沒用
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) cancel_q <= 0;
        else if(advance) begin
            cancel_q[0] <= dead(execute_bits_i.op.id.arch);
            for (int s = 1; s < 6; s++) cancel_q[s] <= cancel_q[s-1] || dead(req_q[s-1].x.op.id.arch);
            cancel_q[6] <= cancel_q[5] || dead(x_q[5].op.id.arch);
        end
    end

    // ========== Prefix Network (2 level / stage) ==========
    // for vcompress
    always_ff @(posedge clk_i) begin
        if(rst_ni && advance)
            for (int i = 0; i < 256; i++)
                prefix_q[0][i] <= 9'(execute_bits_i.operand[0][i] && i < int'(execute_bits_i.vl));
    end

    for (genvar s = 0; s < 4; s++) begin : g_prefix
        localparam int DIST = 1 << (2 * s);
        for (genvar i = 0; i < 256; i++) begin : g_bit
            if(i >= DIST) begin : g_first
                assign half[s][i] = prefix_q[s][i] + prefix_q[s][i-DIST];
            end
            else begin : g_first_edge
                assign half[s][i] = prefix_q[s][i];
            end
            if(i >= 2 * DIST) begin : g_second
                always_ff @(posedge clk_i) if(advance) prefix_q[s+1][i] <= half[s][i] + half[s][i-2*DIST];
            end
            else begin : g_second_edge
                always_ff @(posedge clk_i) if(advance) prefix_q[s+1][i] <= half[s][i];
            end
        end
    end

    // ========== Stage 5 Decode ==========
    assign x      = req_q[4].x;
    assign vstart = int'(req_q[4].vstart);
    assign fc     = int'(x.op.insn[31:26]);
    assign f3     = int'(x.op.insn[14:12]);
    assign w      = 8 << int'(x.vtype[5:3]);
    assign perreg = (w <= 64)? 256 >> width_shift(w) : 1;
    assign lmul   = int'(x.vtype[2:0]);
    assign vl     = int'(x.vl);
    assign amount = (f3 == 3)? 64'(x.op.insn[19:15]) : x.operand[0][63:0];

    assign is_gather   = fc == 12 && (f3 inside {0, 3, 4});
    assign is_gather16 = fc == 14 && f3 == 0;
    assign is_slide    = (fc == 14 || fc == 15) && (f3 inside {3, 4, 5, 6}); //14 up, 15 down
    assign is_slide1   = f3 == 5 || f3 == 6;
    assign is_compress = fc == 23 && f3 == 2;
    assign is_whole    = fc == 39 && f3 == 3 && x.op.insn[25] && (x.op.insn[19:15] inside {0, 1, 3, 7});
    assign is_vmv_sx   = fc == 16 && (f3 inside {5, 6}) && x.op.insn[25] && x.op.insn[24:20] == 0;

    always_comb begin
        if(is_whole)      n = perreg * (int'(x.op.insn[19:15]) + 1);
        else if(lmul < 4) n = perreg << lmul;
        else              n = perreg >> (8 - lmul);
    end

    always_comb begin
        bad = x.op.fu != NEO_FU_VEC || x.vtype[63] || w > 64;
        if(!is_whole)                                     bad |= lmul == 4 || n == 0 || vl > n;
        if(f3 == 5 && w == 8)                             bad = 1;
        if(is_gather16 && w == 8 && lmul == 3)            bad = 1; // index EMUL=16 is reserved
        if(is_compress && (vstart != 0 || !x.op.insn[25])) bad = 1;
        if(!is_gather && !is_gather16 && !is_slide && !is_compress && !is_whole && !is_vmv_sx) bad = 1;
    end

    // gather16 with e8 : index has two registers, phase[0] picks the half
    assign gather16_e8  = is_gather16 && w == 8;
    assign first_source = (gather16_e8)? x.phase[3:1] == 0 : x.phase == 0;

    // ========== Stage 5 Index / Kind ==========
    // One part has one source register. The part with the right source writes the element,
    // scalar / zero is written only by the first part.
    always_comb begin
        int          j;         // element number in the group
        logic [63:0] idx;
        for (int i = 0; i < 32; i++) begin
            j       = int'(x.element_base) + i;
            idx     = 0;
            kind[i] = ZERO;
            on[i]   = j < n && j < vl && j >= vstart && x.active_bytes[$unsigned(5'(i*w/8))];
            if(is_gather) begin
                idx = (f3 == 0)? vextract(x.operand[0], i, w) : amount;
                if(idx < 64'(n)) kind[i] = ELEMENT;
            end
            else if(is_gather16) begin
                idx = {48'b0, x.operand[0][(j&15)*16+:16]};
                if(idx < 64'(n)) kind[i] = ELEMENT;
            end
            else if(is_slide && fc == 14) begin //slideup
                if(is_slide1 && j == 0) kind[i] = SCALAR;
                else if((is_slide1 && j > 0) || (!is_slide1 && 64'(j) >= amount)) begin
                    idx     = 64'(j) - (is_slide1 ? 64'd1 : amount);
                    kind[i] = ELEMENT;
                end
                else on[i] = 0;
            end
            else if(is_slide) begin //slidedown
                if(is_slide1 && j == vl - 1) kind[i] = SCALAR;
                else if((is_slide1 || amount < 64'(n)) && (is_slide1 ? 64'(j) + 1 : 64'(j) + amount) < 64'(n)) begin
                    idx     = 64'(j) + (is_slide1 ? 64'd1 : amount);
                    kind[i] = ELEMENT;
                end
            end
            else if(is_compress) begin
                // the source whose count is j+1
                on[i] = 0;
                for (int k = 0; k < 256; k++)
                    if(k < vl && x.operand[0][k] && prefix_q[4][k] == 9'(j + 1)) begin
                        idx     |= 64'(k);
                        kind[i] = ELEMENT;
                        on[i]   = 1;
                    end
            end
            else if(is_whole) begin
                idx     = 64'(j);
                kind[i] = ELEMENT;
                on[i]   = j < n && j >= vstart;
            end
            else if(is_vmv_sx) begin
                kind[i] = SCALAR;
                on[i]   = j == 0 && vl > 0 && vstart == 0;
            end
            else on[i] = 0;
            if(kind[i] == ELEMENT && (idx >> (8 - width_shift(w))) != 64'(x.src_chunk)) on[i] = 0;
            if(kind[i] != ELEMENT && !first_source)                                     on[i] = 0;
            if(gather16_e8 && (i >= 16) != x.phase[0])                                  on[i] = 0;
            if(!is_whole && !is_compress && !(fc == 16 && (f3 inside {5, 6})))          on[i] &= x.active_elements[i];
            index[i] = 8'(idx);
            if(i >= perreg) begin
                on[i]    = 0;
                index[i] = 0;
                kind[i]  = 0;
            end
        end
    end

    // element -> byte
    always_comb begin
        write = 0;
        for (int i = 0; i < 32; i++)
            for (int b = 0; b < 8; b++) if(on[i] && b < w / 8) write[$unsigned(5'(i*w/8+b))] = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            index_q <= 0;
            kind_q  <= 0;
            kind6_q <= 0;
        end
        else if(advance) begin
            index_q <= index;
            kind_q  <= kind;
            kind6_q <= kind_q;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 5; s < 7; s++) begin
                write_q[s] <= 0;
                bad_q[s]   <= 0;
            end
        else if(advance) begin
            write_q[5] <= write;
            write_q[6] <= write_q[5];
            bad_q[5]   <= bad;
            bad_q[6]   <= bad_q[5];
        end
    end

    // ========== Stage 6 Register Select ==========
    assign perreg5 = (8 << int'(x_q[5].vtype[5:3])) <= 64 ? 256 >> width_shift(8 << int'(x_q[5].vtype[5:3])) : 1;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            chunks_q      <= 0;
            local_index_q <= 0;
        end
        else if(advance)
            for (int i = 0; i < 32; i++) begin
                chunks_q[i]      <= x_q[5].operand[1];
                local_index_q[i] <= 8'(int'(index_q[i]) & (perreg5 - 1));
            end
    end

    // ========== Stage 7 Element Select ==========
    assign w6      = 8 << int'(x_q[6].vtype[5:3]);
    assign scalar6 = (x_q[6].op.insn[14:12] == 5)?
        unbox(x_q[6].operand[0][63:0], w6 == 64 ? 1 : (w6 == 16 ? 2 : 0), 1'(1)) : x_q[6].operand[0][63:0];

    always_comb begin
        logic [63:0] v;
        reply             = '0;
        reply.id          = x_q[6].op.id;
        reply.dst         = x_q[6].op.dst;
        reply.last_part   = x_q[6].op.last_part;
        reply.data        = x_q[6].operand[2];
        reply.byte_enable = write_q[6];
        reply.status      = NEO_STATUS_OK;
        for (int i = 0; i < 32; i++) begin
            if(kind6_q[i] == ELEMENT)     v = 64'(chunks_q[i] >> (int'(local_index_q[i]) << width_shift(w6)));
            else if(kind6_q[i] == SCALAR) v = scalar6;
            else                          v = 0;
            for (int b = 0; b < 8; b++)
                if(i * w6 < 256 && b < w6 / 8 && write_q[6][$unsigned(5'(i*w6/8+b))])
                    reply.data[(i*w6/8+b)*8+:8] = v[b*8+:8];
        end
        if(cancel_q[6] || dead(x_q[6].op.id.arch)) begin
            reply.status      = NEO_STATUS_CANCELED;
            reply.byte_enable = 0;
        end
        else if(bad_q[6]) begin
            reply.status      = NEO_STATUS_FAULT;
            reply.fault.valid = 1;
            reply.fault.cause = 2;
            reply.fault.tval  = 64'(x_q[6].op.insn);
            reply.byte_enable = 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            reply_q  <= '0;
            out_id_q <= '0;
        end
        else if(advance) begin
            reply_q  <= reply;
            out_id_q <= x_q[6].op.id.arch;
        end
    end

    assign result_valid_o = init_done_o && valid_q[7];
    assign result_bits_o  = (result_valid_o)? reply_q : '0;

    // ========== Quiesce / Flush ==========
    always_comb begin
        busy = 0;
        for (int s = 0; s < 5; s++) if(valid_q[s]) busy[req_q[s].x.op.id.arch.hart] = 1;
        for (int s = 5; s < 7; s++) if(valid_q[s]) busy[x_q[s].op.id.arch.hart] = 1;
        if(valid_q[7])                         busy[out_id_q.hart] = 1;
        if(execute_valid_i && execute_ready_o) busy[execute_bits_i.op.id.arch.hart] = 1;
    end

    always_comb begin
        blocked = 0;
        for (int s = 0; s < 5; s++)
            if(valid_q[s] && ctrl_flush_valid_i[req_q[s].x.op.id.arch.hart]) blocked[req_q[s].x.op.id.arch.hart] = 1;
        for (int s = 5; s < 7; s++)
            if(valid_q[s] && ctrl_flush_valid_i[x_q[s].op.id.arch.hart]) blocked[x_q[s].op.id.arch.hart] = 1;
        if(valid_q[7] && ctrl_flush_valid_i[out_id_q.hart]) blocked[out_id_q.hart] = 1;
        if(execute_valid_i)                                 blocked[execute_bits_i.op.id.arch.hart] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy;
`ifndef SYNTHESIS
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        result_valid_o && !result_ready_i |=> result_valid_o && $stable(result_bits_o));
`endif

endmodule
