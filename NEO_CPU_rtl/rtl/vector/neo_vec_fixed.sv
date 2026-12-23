// =====================================================================
// File        : neo_vec_fixed.sv
// Author      : Neo Tsai
// Description : Fixed-point vector unit: neo_vec_fixed_lane (one width-specialized
//               lane, 6 stages), neo_vec_fixed_datapath (32 lanes) and the top
//               neo_vec_fixed.
//               Six-stage fixed-point lanes. The public FMA and standalone leaf share
//               this datapath; vxrm and vxsat travel with the same ready/valid
//               transaction.
// Interface   : execute in, vxrm, result + vxsat out.
// Note        : 一個檔案三個module,lane -> datapath -> top
//               lane: stage0 ctrl / partial product, 1 product, 2 sign fix,
//               3 round / saturate
// =====================================================================
// ========== neo_vec_fixed_lane: one lane, WIDTH = 8/16/32/64 ==========
module neo_vec_fixed_lane #(
    parameter int WIDTH = 64
) (
    input  logic        clk_i,
    input  logic        advance_i,
    input  logic [63:0] a_i,
    input  logic [63:0] b_i,
    input  logic [6:0]  sew_i,
    input  logic [5:0]  op_i,
    input  logic [1:0]  vxrm_i,
    output logic [63:0] data_o,
    output logic        saturated_o
);
    import neo_vector_math_pkg::*;

    localparam int HALF    = WIDTH / 2;
    localparam int BWIDTH  = (2 * WIDTH < 64)? 2 * WIDTH : 64;
    localparam int VW      = 2 * WIDTH + 1;     //value width
    localparam int RW      = (WIDTH == 64)? 66 : VW;
    localparam int A_IDX_W = (WIDTH > 1)? $clog2(WIDTH) : 1;
    localparam int B_IDX_W = (BWIDTH > 1)? $clog2(BWIDTH) : 1;

    typedef struct packed {
        logic [WIDTH-1:0]  a;
        logic [BWIDTH-1:0] b;
        logic [6:0]        w;
        logic [5:0]        op;
        logic [1:0]        rm;
    } ctrl_t;

    ctrl_t                ctrl_q[0:3]; //ctrl跟著pipe走
    // ========== Multiply ==========
    logic [WIDTH-1:0]     ma;
    logic [WIDTH-1:0]     mb;
    logic [WIDTH-1:0]     partial_q[0:3];
    logic [2*WIDTH-1:0]   product_q;
    logic                 neg_a;
    logic                 neg_b;
    logic [2*WIDTH-1:0]   product_s;        // signed product
    // ========== Add ==========
    int                   w0;
    logic signed [VW-1:0] add_a;
    logic signed [VW-1:0] add_b;
    logic signed [VW-1:0] value_q[0:2];
    // ========== Round / Saturate ==========
    int                   w3;
    int                   shift;
    logic                 guard_bit;
    logic                 sticky;
    logic                 inc;
    logic signed [RW-1:0] shifted;
    logic signed [RW-1:0] rounded;
    logic signed [RW-1:0] minval;
    logic signed [RW-1:0] maxval;
    logic signed [RW-1:0] low_ok;           // after the low limit
    logic                 can_saturate;
    logic                 below;
    logic                 above;
    logic [WIDTH-1:0]     clipped;
    logic [WIDTH-1:0]     rounded_q;
    logic [WIDTH-1:0]     data_q;
    logic                 sat_q;
    logic                 out_sat_q;

    always_ff @(posedge clk_i) begin
        if(advance_i) begin
            ctrl_q[0].a  <= WIDTH'(a_i);
            ctrl_q[0].b  <= BWIDTH'(b_i);
            ctrl_q[0].w  <= 7'(sew_i > WIDTH ? WIDTH : sew_i);
            ctrl_q[0].op <= op_i;
            ctrl_q[0].rm <= vxrm_i;
            for (int s = 1; s < 4; s++) ctrl_q[s] <= ctrl_q[s-1];
        end
    end

    // ========== Multiply ==========
    //4個half product
    assign ma = WIDTH'(ctrl_q[0].a);
    assign mb = WIDTH'(ctrl_q[0].b);

    always_ff @(posedge clk_i) begin
        if(advance_i) begin
            partial_q[0] <= ma[HALF-1:0] * mb[HALF-1:0];
            partial_q[1] <= ma[HALF-1:0] * mb[WIDTH-1:HALF];
            partial_q[2] <= ma[WIDTH-1:HALF] * mb[HALF-1:0];
            partial_q[3] <= ma[WIDTH-1:HALF] * mb[WIDTH-1:HALF];
        end
    end

    always_ff @(posedge clk_i) begin
        if(advance_i)
            product_q <= (2 * WIDTH)'(partial_q[0]) + ((2 * WIDTH)'(partial_q[1]) << HALF) +
                ((2 * WIDTH)'(partial_q[2]) << HALF) + ((2 * WIDTH)'(partial_q[3]) << WIDTH);
    end

    // unsigned -> signed product, 兩個都負才加回來
    assign neg_a = (ctrl_q[2].w > 0 && ctrl_q[2].w <= WIDTH)?
        ctrl_q[2].a[$unsigned(A_IDX_W'(int'(ctrl_q[2].w)-1))] : 1'bx;
    assign neg_b = (ctrl_q[2].w > 0 && ctrl_q[2].w <= BWIDTH)?
        ctrl_q[2].b[$unsigned(B_IDX_W'(int'(ctrl_q[2].w)-1))] : 1'bx;

    always_comb begin
        product_s = product_q;
        if(neg_a)          product_s -= (2 * WIDTH)'(ctrl_q[2].b) << int'(ctrl_q[2].w);
        if(neg_b)          product_s -= (2 * WIDTH)'(ctrl_q[2].a) << int'(ctrl_q[2].w);
        if(neg_a && neg_b) product_s += (2 * WIDTH)'(1) << (2 * int'(ctrl_q[2].w));
    end

    // ========== Add ==========
    // op[0] = signed. Narrowing clip (op >= 46) has a double width b
    assign w0    = int'(ctrl_q[0].w);
    assign add_a = (ctrl_q[0].op[0])? VW'($signed(vsigned(64'(ctrl_q[0].a), w0))) :
        $signed({{(VW - WIDTH) {1'b0}}, ctrl_q[0].a});
    assign add_b = (ctrl_q[0].op[0])? VW'($signed(vsigned(64'(ctrl_q[0].b), (ctrl_q[0].op >= 46 ? 2 * w0 : w0)))) :
        $signed({{(VW - BWIDTH) {1'b0}}, ctrl_q[0].b});

    always_ff @(posedge clk_i) begin
        if(advance_i) begin
            case (ctrl_q[0].op)
                8, 9, 32, 33: value_q[0]   <= add_b + add_a;
                10, 11, 34, 35: value_q[0] <= add_b - add_a;
                default: value_q[0]        <= add_b;
            endcase
            value_q[1] <= value_q[0];
            value_q[2] <= (ctrl_q[2].op == 39)? $signed({product_s[2*WIDTH-1], product_s}) : value_q[1]; //39 vsmul
        end
    end

    // ========== Round ==========
    assign w3 = int'(ctrl_q[3].w);

    always_comb begin
        if(ctrl_q[3].op inside {8, 9, 10, 11}) shift = 1; // average
        else if(ctrl_q[3].op == 39)            shift = w3 - 1;
        else if(ctrl_q[3].op inside {42, 43, 46, 47})
            shift = int'(ctrl_q[3].a) & (ctrl_q[3].op >= 46 ? 2 * w3 - 1 : w3 - 1);
        else                                   shift = 0;
    end

    always_comb begin
        guard_bit = 0;
        sticky    = 0;
        for (int j = 0; j < VW; j++) begin
            if(j == shift - 1) guard_bit = value_q[2][j];
            if(j < shift - 1)  sticky |= value_q[2][j];
        end
    end

    assign shifted = RW'(value_q[2] >>> shift);

    //0 rnu 1 rne 2 rdn 3 rod
    always_comb begin
        case (ctrl_q[3].rm)
            0: inc = guard_bit;
            1: inc = guard_bit && (sticky || shifted[0]);
            2: inc = 0;
            3: inc = (guard_bit || sticky) && !shifted[0];
        endcase
    end

    assign rounded = shifted + RW'(inc);

    // ========== Saturate ==========
    assign minval       = (ctrl_q[3].op[0])? -(RW'(1) << (w3 - 1)) : RW'(0);
    assign maxval       = RW'(ctrl_q[3].op[0] ? (RW'(1) << (w3 - 1)) - 1 : (RW'(1) << w3) - 1);
    assign can_saturate = ctrl_q[3].op inside {32, 33, 34, 35, 39, 46, 47};
    assign below        = can_saturate && rounded < minval;
    assign low_ok       = (below)? minval : rounded;
    assign above        = can_saturate && low_ok > maxval;
    assign clipped      = (above)? WIDTH'(maxval) : WIDTH'(low_ok);

    always_ff @(posedge clk_i) begin
        if(advance_i) begin
            rounded_q <= clipped & WIDTH'(vmask(w3));
            data_q    <= rounded_q;
        end
    end

    always_ff @(posedge clk_i) begin
        if(advance_i) begin
            sat_q     <= below || above;
            out_sat_q <= sat_q;
        end
    end

    assign data_o      = 64'(data_q);
    assign saturated_o = out_sat_q;

endmodule

// =====================================================================
// neo_vec_fixed_datapath: 32 lanes (lane 0,8,16,24 = 64b ... odd = 8b)
// =====================================================================
module neo_vec_fixed_datapath (
    input  logic                                     clk_i,
    input  logic                                     advance_i,
    input  neo_contract_types_pkg::neo_vector_exec_t execute_i,
    input  logic [1:0]                               vxrm_i,
    output logic [255:0]                             data_o,
    output logic [31:0]                              sat_o
);
    import neo_vector_math_pkg::*;

    logic [5:0]  f6;
    logic [2:0]  f3;
    logic [6:0]  width;
    int          source_width_b;    // narrowing clip reads double width
    logic [6:0]  width_q[0:5];
    logic [63:0] a[0:31];
    logic [63:0] b[0:31];
    logic [63:0] data[0:31];

    // ========== Operand Extract ==========
    assign f6             = execute_i.op.insn[31:26];
    assign f3             = execute_i.op.insn[14:12];
    assign width          = 7'(8 << int'(execute_i.vtype[5:3]));
    assign source_width_b = (f6 == 46 || f6 == 47)? 2 * int'(width) : int'(width);

    // a : vector / x register / imm (shift imm is unsigned)
    always_comb begin
        int idx;
        for (int l = 0; l < 32; l++) begin
            idx = int'(execute_i.element_base) + ((l * 8) >> width_shift(32'(width)));
            if(f3 == 3 && (f6 inside {42, 43, 46, 47})) a[l] = {59'b0, execute_i.op.insn[19:15]};
            else if(f3 == 3)              a[l] = 64'($signed(execute_i.op.insn[19:15])) & vmask(32'(width));
            else if(f3 == 4 || f3 == 6) a[l] = execute_i.operand[0][63:0] & vmask(32'(width));
            else                          a[l] = vextract(execute_i.operand[0], idx, 32'(width));
            b[l] = vextract(execute_i.operand[1], idx, source_width_b);
        end
    end

    // ========== Lanes ==========
    for (genvar l = 0; l < 32; l++) begin : g_lane
        localparam int W = (l % 8 == 0)? 64 : (l % 4 == 0 ? 32 : (l % 2 == 0 ? 16 : 8));
        neo_vec_fixed_lane #(
            .WIDTH (W)
        ) u_lane (
            .clk_i,
            .advance_i,
            .a_i         (a[l]),
            .b_i         (b[l]),
            .sew_i       (width),
            .op_i        (f6),
            .vxrm_i,
            .data_o      (data[l]),
            .saturated_o (sat_o[l])
        );
    end

    // ========== Result Pack ==========
    always_ff @(posedge clk_i) begin
        if(advance_i) begin
            width_q[0] <= width;
            for (int s = 1; s < 6; s++) width_q[s] <= width_q[s-1];
        end
    end

    always_comb begin
        data_o = 0;
        for (int l = 0; l < 32; l++)
            for (int j = 0; j < 8; j++)
                if(((l * 8) & (width_q[5] - 1)) == 0 && j < width_q[5] / 8 && l + j < 32)
                    data_o[(l+j)*8+:8] = data[l][j*8+:8];
    end

endmodule

// =====================================================================
// neo_vec_fixed: top, 6 stage valid / cancel track
// =====================================================================
module neo_vec_fixed (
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
    input  logic [1:0]                               vxrm_i,
    output logic                                     result_valid_o,
    input  logic                                     result_ready_i,
    output neo_contract_types_pkg::neo_result_t      result_bits_o,
    output logic                                     vxsat_o //只有result valid才有
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_vector_math_pkg::*;

    logic [5:0]       valid_q;
    logic [5:0]       cancel_q;
    neo_vector_exec_t meta_q[0:5];
    logic [255:0]     data;
    logic [31:0]      sat;
    logic             advance;
    logic [3:0]       busy;
    logic [3:0]       blocked;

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
    //最後一級空了或被收走就往前
    assign advance         = !valid_q[5] || result_ready_i;
    assign execute_ready_o = init_done_o && advance && !ctrl_quiesce_req_i[execute_bits_i.op.id.arch.hart];

    // ========== Datapath ==========
    neo_vec_fixed_datapath u_datapath (
        .clk_i,
        .advance_i (advance),
        .execute_i (execute_bits_i),
        .vxrm_i,
        .data_o    (data),
        .sat_o     (sat)
    );

    // ========== Busy / Result ==========
    always_comb begin
        busy    = 0;
        blocked = 0;
        for (int s = 0; s < 6; s++)
            if(valid_q[s]) begin
                busy[meta_q[s].op.id.arch.hart]    = 1;
                blocked[meta_q[s].op.id.arch.hart] = ctrl_flush_valid_i[meta_q[s].op.id.arch.hart];
            end
        if(execute_valid_i && execute_ready_o) busy[execute_bits_i.op.id.arch.hart] = 1;
        if(execute_valid_i) blocked[execute_bits_i.op.id.arch.hart] = 1;
        ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy;
        result_valid_o   = init_done_o && valid_q[5];
        result_bits_o    = '0;
        vxsat_o          = 0;
        if(result_valid_o) begin
            result_bits_o = fixed_chunk(meta_q[5], data, sat);
            if(cancel_q[5]) begin
                result_bits_o.status      = NEO_STATUS_CANCELED;
                result_bits_o.fault       = '0;
                result_bits_o.byte_enable = 0;
                result_bits_o.vxsat       = 0;
            end
            vxsat_o = result_bits_o.vxsat;
        end
    end

    // ========== Valid / Meta / Cancel ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            valid_q  <= 0;
            cancel_q <= 0;
            for (int s = 0; s < 6; s++) meta_q[s] <= '0;
        end
        else if(advance) begin
            valid_q[0]  <= execute_valid_i && execute_ready_o;
            meta_q[0]   <= execute_bits_i;
            cancel_q[0] <= killed(
                    execute_bits_i.op.id.arch,
                    ctrl_flush_i[execute_bits_i.op.id.arch.hart],
                    ctrl_flush_valid_i[execute_bits_i.op.id.arch.hart]
                );
            for (int s = 1; s < 6; s++) begin
                valid_q[s]  <= valid_q[s-1];
                meta_q[s]   <= meta_q[s-1];
                cancel_q[s] <= cancel_q[s-1] || killed(
                        meta_q[s-1].op.id.arch,
                        ctrl_flush_i[meta_q[s-1].op.id.arch.hart],
                        ctrl_flush_valid_i[meta_q[s-1].op.id.arch.hart]
                    );
            end
        end
    end
`ifndef SYNTHESIS
    property held;
        @(posedge clk_i) disable iff (!rst_ni)
            result_valid_o && !result_ready_i |=> result_valid_o && $stable({result_bits_o, vxsat_o});
    endproperty
    assert property (held);
`endif

endmodule
