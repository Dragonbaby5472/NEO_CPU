// =====================================================================
// File        : neo_vec_mask.sv
// Author      : Neo Tsai
// Description : Six-stage mask/prefix leaf. Explicit bit activity is required: byte
//               enables cannot encode VSTART or a partial final mask byte. Prefix
//               network performs two distance-doubling levels per registered stage,
//               never a 256-bit ripple.
// Interface   : execute in + active elements + vstart, result out.
// Note        : mask logic (fc 24~31), vmsbf/vmsif/vmsof, vcpop/vfirst,
//               viota/vid
// =====================================================================
module neo_vec_mask (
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

    // ========== Execute / Result ==========
    input  logic                                     execute_valid_i,
    output logic                                     execute_ready_o,
    input  neo_contract_types_pkg::neo_vector_exec_t execute_bits_i,
    input  logic [255:0]                             active_elements_i,
    input  logic [15:0]                              vstart_i,
    output logic                                     result_valid_o,
    input  logic                                     result_ready_i,
    output neo_contract_types_pkg::neo_result_t      result_bits_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_vector_math_pkg::*;

    // ========== Pipe ==========
    logic              advance;
    logic [5:0]        valid_q;
    logic [5:0]        cancel_q;
    neo_vector_exec_t  meta_q[0:4];
    logic [255:0]      active_q[0:4];
    logic [15:0]       vstart_q[0:4];
    logic [255:0][8:0] prefix_q[0:4]; //popcount prefix
    logic [255:0][8:0] half[0:3];
    // ========== Last Stage ==========
    neo_vector_exec_t  last;
    logic [255:0]      last_active;
    logic [15:0]       last_vstart;
    int                fc;
    int                sel;
    int                width;
    int                n;               // elements in one register
    logic              is_logic;        // vmand ...
    logic              is_set;          // vmsbf, vmsof, vmsif
    logic              is_count;        // vcpop, vfirst
    logic              is_iota;         // viota, vid
    logic              bad;
    int                first;
    logic [255:0]      logic_data;
    logic [31:0]       logic_be;
    logic [255:0]      iota_data;
    logic [31:0]       iota_be;
    neo_result_t       reply;
    neo_result_t       reply_q;
    neo_arch_id_t      out_id_q;
    // ========== Status ==========
    logic [3:0]        busy;
    logic [3:0]        blocked;

    function automatic logic dead(input neo_arch_id_t id);
        return killed(id, ctrl_flush_i[id.hart], ctrl_flush_valid_i[id.hart]);
    endfunction

    function automatic logic mask_op(input int op, input logic a, b);
        case (op)
            24: return b && !a;
            25: return b && a;
            26: return b || a;
            27: return b ^ a;
            28: return b || !a;
            29: return !(b && a);
            30: return !(b || a);
            31: return !(b ^ a);
            default: return 0;
        endcase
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

    assign advance         = !valid_q[5] || result_ready_i;
    assign execute_ready_o = init_done_o && advance && !ctrl_quiesce_req_i[execute_bits_i.op.id.arch.hart];

    // ========== Pipe ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      valid_q <= 0;
        else if(advance) valid_q <= {valid_q[4:0], execute_valid_i && execute_ready_o};
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 5; s++) begin
                meta_q[s]   <= '0;
                active_q[s] <= 0;
                vstart_q[s] <= 0;
            end
        else if(advance) begin
            meta_q[0]   <= execute_bits_i;
            active_q[0] <= active_elements_i;
            vstart_q[0] <= vstart_i;
            for (int s = 1; s < 5; s++) begin
                meta_q[s]   <= meta_q[s-1];
                active_q[s] <= active_q[s-1];
                vstart_q[s] <= vstart_q[s-1];
            end
        end
    end

    // bit 5沒用
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) cancel_q <= 0;
        else if(advance) begin
            cancel_q[0] <= dead(execute_bits_i.op.id.arch);
            for (int s = 1; s < 5; s++) cancel_q[s] <= cancel_q[s-1] || dead(meta_q[s-1].op.id.arch);
        end
    end

    // ========== Prefix Network ==========
    // prefix_q[4][i] = how many 1 in vs2[i:0]
    always_ff @(posedge clk_i) begin
        if(rst_ni && advance)
            for (int i = 0; i < 256; i++)
                prefix_q[0][i] <= 9'(execute_bits_i.operand[1][i] && active_elements_i[i] && i < int'(execute_bits_i.vl));
    end

    for (genvar stage = 0; stage < 4; stage++) begin : g_prefix
        localparam int DIST = 1 << (2 * stage);
        for (genvar i = 0; i < 256; i++) begin : g_bit
            if(i >= DIST) begin : g_first
                assign half[stage][i] = prefix_q[stage][i] + prefix_q[stage][i-DIST];
            end
            else begin : g_first_edge
                assign half[stage][i] = prefix_q[stage][i];
            end
            if(i >= 2 * DIST) begin : g_second
                always_ff @(posedge clk_i) if(advance) prefix_q[stage+1][i] <= half[stage][i] + half[stage][i-2*DIST];
            end
            else begin : g_second_edge
                always_ff @(posedge clk_i) if(advance) prefix_q[stage+1][i] <= half[stage][i];
            end
        end
    end

    // ========== Last Stage Decode ==========
    assign last        = meta_q[4];
    assign last_active = active_q[4];
    assign last_vstart = vstart_q[4];
    assign fc          = int'(last.op.insn[31:26]);
    assign sel         = int'(last.op.insn[19:15]);
    assign width       = 8 << int'(last.vtype[5:3]);
    assign n           = (width <= 64)? 256 >> width_shift(width) : 0;
    assign is_logic    = fc >= 24 && fc <= 31;
    assign is_set      = fc == 20 && (sel inside {1, 2, 3});
    assign is_count    = fc == 16 && (sel inside {16, 17});
    assign is_iota     = fc == 20 && (sel inside {16, 17});

    // vid is the only one that can start from vstart != 0 (and mask logic)
    always_comb begin
        bad = last.op.fu != NEO_FU_VEC || last.op.insn[14:12] != 2 || last.vtype[63] || n == 0 || last.vtype[2:0] == 4;
        if(is_logic)               bad |= !last.op.insn[25];
        else if(is_set)            bad |= last_vstart != 0;
        else if(is_count)          bad |= last_vstart != 0;
        else if(is_iota)           bad |= sel == 16 && last_vstart != 0;
        else                       bad = 1;
    end

    // ========== Mask Logic / Set ==========
    always_comb begin
        logic b;
        logic none;     // no 1 before this bit
        logic y;
        logic_data = last.operand[2];
        logic_be   = 0;
        for (int i = 0; i < 256; i++) begin
            b    = last.operand[1][i];
            none = int'(prefix_q[4][i]) - int'(b) == 0;
            case (sel)
                1: y = none && !b;
                2: y = none && b;
                3: y = none;
                default: y = 0;
            endcase
            if(is_logic) y = mask_op(fc, last.operand[0][i], b);
            if(i < int'(last.vl) && i >= int'(last_vstart) && last_active[i]) begin
                logic_data[i] = y;
                logic_be[i/8] = 1;
            end
        end
    end

    // ========== First ==========
    always_comb begin
        first = -1;
        for (int i = 0; i < 256; i++)
            if(last.operand[1][i] && last_active[i] && i < int'(last.vl) && prefix_q[4][i] == 1) first = i;
    end

    // ========== Iota / Id ==========
    always_comb begin
        int          index;
        logic [63:0] y;
        logic        self;      // prefix has itself, take it away
        iota_data = last.operand[2];
        iota_be   = 0;
        for (int i = 0; i < 32; i++) begin
            index = int'(last.element_base) + i;
            self  = last.operand[1][index[7:0]] && last_active[index[7:0]] && index < int'(last.vl);
            if(sel == 17)        y = 64'(index);
            else if(index < 256) y = 64'(prefix_q[4][index[7:0]]) - 64'(self);
            else                 y = 0;
            if(i < n && index < int'(last.vl) && index >= int'(last_vstart) && last_active[index[7:0]])
                for (int b = 0; b < 8; b++)
                    if(b < width / 8) begin
                        iota_data[(i*width/8+b)*8+:8]          = y[b*8+:8];
                        iota_be[$unsigned(5'(i*width/8+b))] = 1;
                    end
        end
    end

    // ========== Reply ==========
    always_comb begin
        reply           = '0;
        reply.id        = last.op.id;
        reply.dst       = last.op.dst;
        reply.last_part = last.op.last_part;
        reply.status    = NEO_STATUS_OK;
        reply.data      = last.operand[2];
        if(is_logic || is_set) begin
            reply.data        = logic_data;
            reply.byte_enable = logic_be;
        end
        else if(is_count) begin
            reply.data        = 0;
            reply.data[63:0]  = (sel == 16)? 64'(prefix_q[4][255]) : 64'($signed(first));
            reply.byte_enable = 32'hff;
        end
        else if(is_iota) begin
            reply.data        = iota_data;
            reply.byte_enable = iota_be;
        end
        if(cancel_q[4] || dead(last.op.id.arch)) begin
            reply.status      = NEO_STATUS_CANCELED;
            reply.byte_enable = 0;
        end
        else if(bad) begin
            reply.status      = NEO_STATUS_FAULT;
            reply.fault.valid = 1;
            reply.fault.cause = 2;
            reply.fault.tval  = 64'(last.op.insn);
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
            out_id_q <= last.op.id.arch;
        end
    end

    assign result_valid_o = init_done_o && valid_q[5];
    assign result_bits_o  = (result_valid_o)? reply_q : '0;

    // ========== Quiesce / Flush ==========
    always_comb begin
        busy = 0;
        for (int s = 0; s < 5; s++) if(valid_q[s]) busy[meta_q[s].op.id.arch.hart] = 1;
        if(valid_q[5])                         busy[out_id_q.hart] = 1;
        if(execute_valid_i && execute_ready_o) busy[execute_bits_i.op.id.arch.hart] = 1;
    end

    always_comb begin
        blocked = 0;
        for (int s = 0; s < 5; s++)
            if(valid_q[s] && ctrl_flush_valid_i[meta_q[s].op.id.arch.hart]) blocked[meta_q[s].op.id.arch.hart] = 1;
        if(valid_q[5] && ctrl_flush_valid_i[out_id_q.hart]) blocked[out_id_q.hart] = 1;
        if(execute_valid_i)                                 blocked[execute_bits_i.op.id.arch.hart] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy;
`ifndef SYNTHESIS
    assert property (@(posedge clk_i) disable iff (!rst_ni)
        result_valid_o && !result_ready_i |=> result_valid_o && $stable(result_bits_o));
`endif

endmodule
