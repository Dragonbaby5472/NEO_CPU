// =====================================================================
// File        : neo_divsqrt_lane.sv
// Author      : Neo Tsai
// Description : Precision-bounded radix-4 restoring division and radix-4 digit square
//               root. The recurrence/guard+remainder approach follows the public
//               HardFloat design notes (DivSqrtRecFN_small.scala); this is a new
//               SystemVerilog implementation, with three parallel trial subtractors
//               rather than two dependent binary steps. No quotient lookup, reciprocal
//               approximation, /, %, real or DPI arithmetic.
// Interface   : start / abort / operands and mode in, done and answer out (one
//               element).
// Note        : WIDTH sets the lane precision (8, 16, 32 or 64).
//               The data registers are not reset; only state_q and answer_q
//               are.
//               p is assigned twice in SETUP with the same value.
// =====================================================================
module neo_divsqrt_lane #(
    parameter int WIDTH = 64
) (
    // ========== Clock / Reset ==========
    input  logic                        clk_i,
    input  logic                        rst_ni,

    // ========== Command ==========
    input  logic                        start_i,
    input  logic                        abort_i,
    input  logic                        enable_i,
    input  logic                        integer_i,
    input  logic                        sqrt_i,
    input  logic                        remainder_i,
    input  logic                        signed_i,
    input  logic [1:0]                  fmt_i,
    input  logic [6:0]                  width_i,
    input  logic [2:0]                  rm_i,
    input  logic [63:0]                 a_i,
    input  logic [63:0]                 b_i,
    input  logic                        check_box_i,

    // ========== Answer ==========
    output logic                        done_o,
    output neo_fp_math_pkg::fp_answer_t answer_o
);
    import neo_fp_math_pkg::*;

    typedef enum logic [2:0] {
        DONE,
        SETUP,
        DIVIDE,
        ROOT,
        NORMALIZE,
        ROUND,
        INT_FINISH
    } state_t;

    // ========== Command ==========
    state_t              state_q;
    logic [63:0]         a_q;
    logic [63:0]         b_q;
    logic [1:0]          fmt_q;
    logic [2:0]          rm_q;
    logic                integer_q;
    logic                sqrt_q;
    logic                remainder_q;
    logic                signed_q;
    logic                check_box_q;
    logic [6:0]          width_q;
    // ========== Step ==========
    logic                load;              // new command
    logic                run;               // not reset / abort / start
    logic                setup_int;
    logic                setup_fp;          // fp, and not a special answer
    logic                setup_root;
    logic                setup_div;
    logic                div_go;
    logic                root_go;
    logic                last_step;
    // ========== Setup, integer ==========
    logic [63:0]         mask;
    logic [63:0]         int_a;
    logic [63:0]         int_b;
    logic                neg_a;
    logic                neg_b;
    logic [63:0]         abs_a;
    logic [63:0]         abs_b;
    // ========== Setup, fp ==========
    logic [63:0]         box_a;
    logic [63:0]         box_b;
    fp_number_t          num_a;
    fp_number_t          num_b;
    fp_answer_t          special;
    logic                is_special;
    int                  p;                 // precision
    int                  lead_a;
    int                  lead_b;
    int                  exp_a;
    int                  exp_b;
    logic [WIDTH:0]      sig_a;
    logic [WIDTH:0]      sig_b;
    logic                odd;               // sqrt needs an even exponent
    logic [WIDTH:0]      root_sig;
    int                  root_exp;
    int                  root_shift;
    int                  root_groups;
    int                  div_bits;
    // ========== Recurrence ==========
    // 2 bits every cycle
    logic [WIDTH-1:0]    divisor_q;
    logic [WIDTH-1:0]    source_q;
    logic [WIDTH-1:0]    quotient_q;
    logic [WIDTH-1:0]    root_q;
    logic [WIDTH+4:0]    rem_q;
    logic [2*WIDTH-1:0]  radicand_q;
    logic [6:0]          count_q;
    logic [WIDTH+4:0]    div_shift;
    logic [WIDTH+4:0]    div_1;
    logic [WIDTH+4:0]    div_2;
    logic [WIDTH+4:0]    div_3;
    logic [1:0]          div_digit;
    logic [WIDTH+4:0]    div_rem;
    logic [WIDTH-1:0]    div_q;
    logic [WIDTH+4:0]    root_in;
    logic [WIDTH+4:0]    root_r;
    logic [WIDTH+4:0]    root_1;
    logic [WIDTH+4:0]    root_2;
    logic [WIDTH+4:0]    root_3;
    logic [1:0]          root_digit;
    logic [WIDTH+4:0]    root_rem;
    logic [WIDTH-1:0]    root_next;
    // ========== Finish ==========
    logic                sign_q;
    logic signed [15:0]  exponent_q;
    logic [63:0]         integer_result_q;
    fp_sum_t             sum_q;
    fp_round_t           rounded_q;
    fp_answer_t          answer_q;

    // try 3, 2, 1 at the same time : {digit, next remainder}
    function automatic logic [WIDTH+6:0] pick(input logic [WIDTH+4:0] value, t1, t2, t3);
        logic [WIDTH+5:0] diff1;
        logic [WIDTH+5:0] diff2;
        logic [WIDTH+5:0] diff3;
        diff1 = {1'b0, value} - {1'b0, t1};
        diff2 = {1'b0, value} - {1'b0, t2};
        diff3 = {1'b0, value} - {1'b0, t3};
        if(!diff3[WIDTH+5])      return {2'd3, diff3[WIDTH+4:0]};
        else if(!diff2[WIDTH+5]) return {2'd2, diff2[WIDTH+4:0]};
        else if(!diff1[WIDTH+5]) return {2'd1, diff1[WIDTH+4:0]};
        return {2'd0, value};
    endfunction

    assign done_o   = state_q == DONE;
    assign answer_o = answer_q;

    // ========== Step ==========
    assign load       = rst_ni && !abort_i && start_i;
    assign run        = rst_ni && !abort_i && !start_i;
    assign setup_int  = run && state_q == SETUP && integer_q;
    assign setup_fp   = run && state_q == SETUP && !integer_q && !is_special;
    assign setup_root = setup_fp && sqrt_q;
    assign setup_div  = setup_fp && !sqrt_q;
    assign div_go     = run && state_q == DIVIDE;
    assign root_go    = run && state_q == ROOT;
    assign last_step  = count_q == 1;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      state_q <= DONE;
        else if(abort_i) state_q <= DONE;
        else if(start_i) state_q <= (enable_i)? SETUP : DONE;
        else
            case (state_q)
                SETUP: begin
                    if(integer_q)       state_q <= (int_b == 0)? DONE : DIVIDE;
                    else if(is_special) state_q <= DONE;
                    else                state_q <= (sqrt_q)? ROOT : DIVIDE;
                end
                DIVIDE:     if(last_step) state_q <= (integer_q)? INT_FINISH : NORMALIZE;
                ROOT:       if(last_step) state_q <= NORMALIZE;
                INT_FINISH: state_q <= DONE;
                NORMALIZE:  state_q <= ROUND;
                ROUND:      state_q <= DONE;
                default: ;
            endcase
    end

    // ========== Command ==========
    always_ff @(posedge clk_i) begin
        if(load) begin
            a_q         <= a_i;
            b_q         <= b_i;
            fmt_q       <= fmt_i;
            rm_q        <= rm_i;
            integer_q   <= integer_i;
            sqrt_q      <= sqrt_i;
            remainder_q <= remainder_i;
            signed_q    <= signed_i;
            width_q     <= width_i;
            check_box_q <= check_box_i;
        end
    end

    // ========== Setup, integer ==========
    // divide the absolute values, sign is put back at the end
    assign mask  = mask64(32'(width_q));
    assign int_a = a_q & mask;
    assign int_b = b_q & mask;
    assign neg_a = signed_q && ((width_q > 0 && width_q <= 64)? int_a[$unsigned(6'(width_q-1))] : 1'bx);
    assign neg_b = signed_q && ((width_q > 0 && width_q <= 64)? int_b[$unsigned(6'(width_q-1))] : 1'bx);
    assign abs_a = (neg_a)? (-int_a) & mask : int_a;
    assign abs_b = (neg_b)? (-int_b) & mask : int_b;

    // ========== Setup, fp ==========
    assign box_a = unbox(a_q, 32'(fmt_q), check_box_q);
    assign box_b = unbox(b_q, 32'(fmt_q), check_box_q);
    assign num_a = unpack(box_a, 32'(fmt_q));
    assign num_b = unpack(box_b, 32'(fmt_q));

    // NaN, inf, zero : answer now
    always_comb begin
        special    = '0;
        is_special = 1;
        if(sqrt_q) begin
            if(num_a.snan || (num_a.sign && !num_a.nan && !num_a.zero)) begin
                special.bits  = canonical(32'(fmt_q));
                special.flags = 5'b10000; //NV
            end
            else if(num_a.nan)               special.bits = canonical(32'(fmt_q));
            else if(num_a.inf || num_a.zero) special.bits = box_a;
            else                             is_special = 0;
        end
        else if(num_a.snan || num_b.snan || (num_a.zero && num_b.zero) || (num_a.inf && num_b.inf)) begin
            special.bits  = canonical(32'(fmt_q));
            special.flags = 5'b10000;
        end
        else if(num_a.nan || num_b.nan) special.bits = canonical(32'(fmt_q));
        else if(num_a.inf)              special.bits = infinity(32'(fmt_q), num_a.sign ^ num_b.sign);
        else if(num_b.zero) begin
            special.bits  = infinity(32'(fmt_q), num_a.sign ^ num_b.sign);
            special.flags = 5'b01000; //DZ
        end
        else if(num_a.zero || num_b.inf) special.bits = 64'(num_a.sign ^ num_b.sign) << (width_bits(32'(fmt_q)) - 1);
        else                             is_special = 0;
    end

    // subnormal : shift the leading 1 to the same place
    always_comb begin
        p      = fraction_bits(32'(fmt_q)) + 1;
        lead_a = msb192(192'(num_a.sig));
        lead_b = msb192(192'(num_b.sig));
        sig_a  = (WIDTH + 1)'(num_a.sig) << (p - 1 - lead_a);
        sig_b  = (WIDTH + 1)'(num_b.sig) << (p - 1 - lead_b);
        exp_a  = int'($signed(num_a.exponent)) - (p - 1 - lead_a);
        exp_b  = int'($signed(num_b.exponent)) - (p - 1 - lead_b);
    end

    always_comb begin
        odd         = exp_a[0];
        root_sig    = (odd)? sig_a << 1 : sig_a;
        root_exp    = (odd)? exp_a - 1 : exp_a;
        root_shift  = 2 * ((p + 7) / 2);
        root_groups = (p + 1 + root_shift + 3) / 4;
        div_bits    = 2 * ((p + 3) / 2); // even, >= p+2
    end

    // ========== Divide Step ==========
    assign div_shift = (rem_q << 2) | (integer_q ? (WIDTH + 5)'(source_q[WIDTH-1-:2]) : (WIDTH + 5)'(0));
    assign div_1     = (WIDTH + 5)'(divisor_q);
    assign div_2     = div_1 << 1;
    assign div_3     = div_2 + div_1;
    assign div_q     = (quotient_q << 2) | WIDTH'(div_digit);

    assign {div_digit, div_rem} = pick(div_shift, div_1, div_2, div_3);

    // ========== Root Step ==========
    assign root_in   = (rem_q << 4) | (WIDTH + 5)'(radicand_q[2*WIDTH-1-:4]);
    assign root_r    = (WIDTH + 5)'(root_q);
    assign root_1    = (WIDTH + 5)'((root_r << 3) + 1);
    assign root_2    = (WIDTH + 5)'((root_r << 4) + 4);
    assign root_3    = (WIDTH + 5)'((root_r << 4) + (root_r << 3) + 9); //digit 3 trial
    assign root_next = (root_q << 2) | WIDTH'(root_digit);

    assign {root_digit, root_rem} = pick(root_in, root_1, root_2, root_3);

    // ========== Recurrence Registers ==========
    //以下都沒有reset
    always_ff @(posedge clk_i) begin
        if(setup_int)       rem_q <= 0;
        else if(setup_root) rem_q <= 0;
        else if(setup_div)  rem_q <= (sig_a >= sig_b)? (WIDTH + 5)'(sig_a - sig_b) : (WIDTH + 5)'(sig_a);
        else if(div_go)     rem_q <= div_rem;
        else if(root_go)    rem_q <= root_rem;
    end

    always_ff @(posedge clk_i) begin
        if(setup_int)      divisor_q <= WIDTH'(abs_b);
        else if(setup_div) divisor_q <= sig_b[WIDTH-1:0];
    end

    always_ff @(posedge clk_i) begin
        if(setup_int)      source_q <= WIDTH'(abs_a) << (WIDTH - int'(width_q));
        else if(setup_div) source_q <= 0;
        else if(div_go)    source_q <= source_q << 2;
    end

    always_ff @(posedge clk_i) begin
        if(setup_int)      quotient_q <= 0;
        else if(setup_div) quotient_q <= WIDTH'(sig_a >= sig_b);
        else if(div_go)    quotient_q <= div_q;
    end

    always_ff @(posedge clk_i) begin
        if(setup_fp)     root_q <= 0;
        else if(root_go) root_q <= root_next;
    end

    always_ff @(posedge clk_i) begin
        if(setup_root)   radicand_q <= ((2 * WIDTH)'(root_sig) << root_shift) << (2 * WIDTH - 4 * root_groups);
        else if(root_go) radicand_q <= radicand_q << 4;
    end

    always_ff @(posedge clk_i) begin
        if(setup_int)              count_q <= width_q >> 1; //2bit一次
        else if(setup_root)        count_q <= 7'(root_groups);
        else if(setup_div)         count_q <= 7'(div_bits / 2);
        else if(div_go || root_go) count_q <= count_q - 1'b1;
    end

    // ========== Sign / Exponent ==========
    always_ff @(posedge clk_i) begin
        if(setup_int)       sign_q <= (remainder_q)? neg_a : (neg_a ^ neg_b);
        else if(setup_root) sign_q <= 0;
        else if(setup_div)  sign_q <= num_a.sign ^ num_b.sign;
    end

    always_ff @(posedge clk_i) begin
        if(setup_root)     exponent_q <= 16'((root_exp - root_shift) / 2);
        else if(setup_div) exponent_q <= 16'(exp_a - exp_b - div_bits);
    end

    // ========== Finish ==========
    always_ff @(posedge clk_i) begin
        if(div_go && last_step && integer_q) integer_result_q <= (remainder_q)? 64'(div_rem) : 64'(div_q);
    end

    // remainder not 0 -> sticky bit
    always_ff @(posedge clk_i) begin
        if((div_go && last_step && !integer_q) || (root_go && last_step)) begin
            sum_q           <= '0;
            sum_q.fmt       <= fmt_q;
            sum_q.rm        <= rm_q;
            sum_q.sign      <= state_q == DIVIDE && sign_q;
            sum_q.exponent  <= exponent_q;
            sum_q.magnitude <= (state_q == DIVIDE)? 192'(div_q) | 192'(div_rem != 0) :
                192'(root_next) | 192'(root_rem != 0);
        end
    end

    always_ff @(posedge clk_i) begin
        if(run && state_q == NORMALIZE) rounded_q <= normalize(sum_q);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                 answer_q <= '0;
        else if(abort_i || start_i) answer_q <= '0;
        else if(state_q == SETUP && integer_q && int_b == 0) begin
            answer_q.bits  <= (remainder_q)? int_a : mask;
            answer_q.flags <= 0;
        end
        else if(state_q == SETUP && !integer_q && is_special) answer_q <= special;
        else if(state_q == INT_FINISH) begin
            answer_q.bits  <= (sign_q ? -integer_result_q : integer_result_q) & mask;
            answer_q.flags <= 0;
        end
        else if(state_q == ROUND) answer_q <= round_pack(rounded_q);
    end

endmodule
