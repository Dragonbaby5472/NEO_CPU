// =====================================================================
// File        : neo_vector_int_lane.sv
// Author      : Neo Tsai
// Description : Width-specialized integer multiply lane. Four HALF x HALF products are
//               registered before the product combine and accumulator/sign-correction
//               stages.
// Interface   : a / b / c / sew / operation in (advance_i), result out 5 cycles later.
// Note        : op: 36 mulhu 37 mul 38 mulhsu 39 mulh, 41 / 43 / 45 / 47
//               macc / nmsac / madd / nmsub, 56~63 widening
// =====================================================================
module neo_vector_int_lane #(
    parameter int WIDTH = 64
) (
    // ========== Clock ==========
    input  logic        clk_i,
    input  logic        advance_i,
    // ========== Operands ==========
    input  logic [63:0] a_i,
    input  logic [63:0] b_i,
    input  logic [63:0] c_i,
    input  logic [6:0]  sew_i,
    input  logic [5:0]  operation_i,
    // ========== Result ==========
    output logic [63:0] result_o
);
    localparam int LANE_IDX_W = (WIDTH > 1)? $clog2(WIDTH) : 1;
    localparam int HALF       = WIDTH / 2;

    import neo_vector_math_pkg::*;

    typedef struct packed {
        logic [WIDTH-1:0] a;
        logic [WIDTH-1:0] b;
        logic [WIDTH-1:0] c;
        logic [6:0]       sew;
        logic [5:0]       op;
    } control_t;

    control_t           control_q[0:2]; //跟著pipe走
    logic [WIDTH-1:0]   ma;
    logic [WIDTH-1:0]   mb;
    logic [WIDTH-1:0]   partial_q[0:3];
    logic [2*WIDTH-1:0] product_q;
    // sign correction
    control_t           last;
    logic [63:0]        high;       // product >> sew
    logic               top_a;      // sign bit
    logic               top_b;
    logic               sign_a;
    logic               sign_b;
    logic [63:0]        wide;       // widening ops
    logic [WIDTH-1:0]   corrected;
    logic [WIDTH-1:0]   corrected_q;
    logic [WIDTH-1:0]   delay_q;    //多delay一拍對齊
    logic [WIDTH-1:0]   result_q;

    // vmadd / vnmsub multiply with c
    assign ma       = WIDTH'(control_q[0].a);
    assign mb       = WIDTH'((control_q[0].op == 41 || control_q[0].op == 43)? control_q[0].c : control_q[0].b);
    assign last     = control_q[2];
    assign result_o = 64'(result_q);

    always_ff @(posedge clk_i) begin
        if(advance_i) begin
            control_q[0].a   <= WIDTH'(a_i);
            control_q[0].b   <= WIDTH'(b_i);
            control_q[0].c   <= WIDTH'(c_i);
            control_q[0].sew <= 7'(sew_i > WIDTH ? WIDTH : sew_i);
            control_q[0].op  <= operation_i;
            control_q[1]     <= control_q[0];
            control_q[2]     <= control_q[1];
        end
    end

    //4個half product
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

    // ========== Sign Correction ==========
    // multiply is unsigned, so take b away when a is negative (and a when b is negative)
    assign high  = 64'(product_q >> last.sew);
    assign top_a = last.a[$unsigned(LANE_IDX_W'(last.sew-1))];
    assign top_b = last.b[$unsigned(LANE_IDX_W'(last.sew-1))];

    // vmulsu : vs2 signed, vmaccsu : vs1 signed, vmaccus : vs2 signed
    assign sign_a = (last.op inside {59, 61, 63}) && (last.sew != 0 ? top_a : 1'bx);
    assign sign_b = (last.op inside {58, 59, 61, 62}) && (last.sew != 0 ? top_b : 1'bx);
    assign wide   = 64'(product_q) - (sign_a ? 64'(last.b) << last.sew : 64'b0) -
        (sign_b ? 64'(last.a) << last.sew : 64'b0);

    always_comb begin
        case (last.op)
            36: corrected = WIDTH'(high);                                                   // vmulhu
            37: corrected = WIDTH'(64'(product_q));                                         // vmul
            38: corrected = WIDTH'(high - (top_b ? last.a : 64'b0));                        // vmulhsu
            39: corrected = WIDTH'(high - (top_a ? last.b : 64'b0) - (top_b ? last.a : 64'b0)); // vmulh
            41: corrected = WIDTH'(64'(product_q) + last.b);                                // vmadd
            43: corrected = WIDTH'(last.b - 64'(product_q));                                // vnmsub
            45: corrected = WIDTH'(64'(product_q) + last.c);                                // vmacc
            47: corrected = WIDTH'(last.c - 64'(product_q));                                // vnmsac
            56, 58, 59, 60, 61, 62, 63: corrected = WIDTH'(wide + (last.op >= 60 ? last.c : 64'b0));
            default: corrected = 0;
        endcase
    end

    always_ff @(posedge clk_i) begin
        if(advance_i) begin
            corrected_q <= corrected;
            delay_q     <= corrected_q;
            result_q    <= delay_q;
        end
    end

endmodule
