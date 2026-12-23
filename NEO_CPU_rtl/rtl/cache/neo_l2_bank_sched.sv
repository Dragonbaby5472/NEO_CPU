// =====================================================================
// File        : neo_l2_bank_sched.sv
// Author      : Neo Tsai
// Description : Private L2 way-port scheduler. No shared global array grant: each
//               physical way issues one line operation per cycle. NC context slots
//               plus two response writers share a rotating calendar per way. A
//               response that requires SRAM is accepted only on its grant; different
//               ways may accept both response writers.
// Interface   : context ops xCONTEXTS, response writers x2 -> per-way bank op x8, read
//               owner next cycle.
// Note        : slot 0,1 = response writer, 2~ = context
// =====================================================================
module neo_l2_bank_sched #(
    parameter int CONTEXTS = 18
) (
    // ========== Clock / Reset ==========
    input  logic         clk_i,
    input  logic         rst_ni,

    // ========== Contexts / Responses ==========
    input  logic         enable_i,
    input  logic         context_valid_i[0:CONTEXTS-1],
    input  logic         context_write_i[0:CONTEXTS-1],
    input  logic [2:0]   context_way_i[0:CONTEXTS-1],
    input  logic [10:0]  context_row_i[0:CONTEXTS-1],
    input  logic [511:0] context_data_i[0:CONTEXTS-1],
    input  logic         response_valid_i[0:1],
    input  int           response_context_i[0:1],
    input  logic [511:0] response_data_i[0:1],
    output logic         response_grant_o[0:1],
    // ========== Per-way Bank Op ==========
    output logic         bank_enable_o[0:7],
    output logic         bank_write_o[0:7],
    output logic [10:0]  bank_row_o[0:7],
    output logic [511:0] bank_data_o[0:7],
    output int           bank_context_o[0:7],
    output logic         read_pending_o[0:7],
    output int           read_owner_o[0:7]
);
    localparam int SLOTS = CONTEXTS + 2, CW = $clog2(SLOTS), IW = $clog2(CONTEXTS), LEAVES = 2 ** CW;

    typedef struct packed {
        logic          write_;
        logic [10:0]   row_;
        logic [511:0]  data_;
        logic [IW-1:0] owner_;
        logic [CW-1:0] choice_;
    } operation_t;

    logic [CW-1:0]    rr_q[0:7];
    int               slot_ctx[0:SLOTS-1];
    logic             slot_v[0:SLOTS-1];
    operation_t       slot_op[0:SLOTS-1];
    logic [SLOTS-1:0] eligible[0:7];
    logic [SLOTS-1:0] selected[0:7];     // one hot
    operation_t       way_op[0:7];

    // first request from start, wrap around. Prefix tree, not a long priority chain
    function automatic logic [SLOTS-1:0] rr_first(input logic [SLOTS-1:0] request_, input logic [CW-1:0] start_);
        logic [SLOTS-1:0] upper;
        logic [SLOTS-1:0] active;
        logic [SLOTS-1:0] prefix;
        for (int s = 0; s < SLOTS; s++) upper[s] = request_[s] && s >= int'(start_);
        active = (|upper)? upper : request_;
        prefix = active;
        for (int level_ = 0; level_ < CW; level_++) prefix |= prefix << (1 << level_);
        return active & ~(prefix << 1);
    endfunction

    // ========== Slots ==========
    // slot 0,1 = response writer, 2~ = context
    always_comb begin
        for (int r = 0; r < 2; r++)        slot_ctx[r]   = response_context_i[r];
        for (int c = 0; c < CONTEXTS; c++) slot_ctx[c+2] = c;
    end

    always_comb begin
        for (int r = 0; r < 2; r++)
            slot_v[r] = enable_i && slot_ctx[r] >= 0 && slot_ctx[r] < CONTEXTS && response_valid_i[r];
        for (int c = 0; c < CONTEXTS; c++) slot_v[c+2] = enable_i && context_valid_i[c];
    end

    always_comb begin
        for (int s = 0; s < SLOTS; s++) begin
            slot_op[s].row_    = context_row_i[slot_ctx[s][IW-1:0]];
            slot_op[s].owner_  = IW'(slot_ctx[s]);
            slot_op[s].choice_ = CW'(s);
        end
        //response只會寫
        for (int r = 0; r < 2; r++) begin
            slot_op[r].write_ = 1;
            slot_op[r].data_  = response_data_i[r];
        end
        for (int c = 0; c < CONTEXTS; c++) begin
            slot_op[c+2].write_ = context_write_i[c];
            slot_op[c+2].data_  = context_data_i[c];
        end
    end

    // ========== Way Pick ==========
    always_comb begin
        for (int w = 0; w < 8; w++)
            for (int s = 0; s < SLOTS; s++)
                eligible[w][s] = slot_v[s] && context_way_i[slot_ctx[s][IW-1:0]] == 3'(w);
    end

    always_comb begin
        for (int w = 0; w < 8; w++) selected[w] = rr_first(eligible[w], rr_q[w]);
    end

    // OR tree for the payload
    always_comb begin
        operation_t tree[1:2*LEAVES-1];
        for (int w = 0; w < 8; w++) begin
            for (int s = 0; s < LEAVES; s++) tree[LEAVES+s] = '0;
            for (int s = 0; s < SLOTS; s++) if(selected[w][s]) tree[LEAVES+s] = slot_op[s];
            for (int n = LEAVES - 1; n > 0; n--) tree[n] = tree[n*2] | tree[n*2+1];
            way_op[w] = tree[1];
        end
    end

    // ========== Outputs ==========
    always_comb begin
        for (int w = 0; w < 8; w++) begin
            bank_enable_o[w]  = |selected[w];
            bank_write_o[w]   = way_op[w].write_;
            bank_row_o[w]     = way_op[w].row_;
            bank_data_o[w]    = way_op[w].data_;
            bank_context_o[w] = (|selected[w])? int'(way_op[w].owner_) : -1;
        end
    end

    always_comb begin
        for (int r = 0; r < 2; r++) begin
            response_grant_o[r] = 0;
            for (int w = 0; w < 8; w++) if(selected[w][r]) response_grant_o[r] = 1;
        end
    end

    // ========== Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int w = 0; w < 8; w++) rr_q[w] <= 0;
        else
            for (int w = 0; w < 8; w++)
                if(bank_enable_o[w])
                    rr_q[w] <= (int'(way_op[w].choice_) == SLOTS - 1)? '0 : way_op[w].choice_ + CW'(1);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int w = 0; w < 8; w++) read_pending_o[w] <= 0;
        else
            for (int w = 0; w < 8; w++) read_pending_o[w] <= bank_enable_o[w] && !bank_write_o[w];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int w = 0; w < 8; w++) read_owner_o[w] <= 0;
        else
            for (int w = 0; w < 8; w++) if(bank_enable_o[w]) read_owner_o[w] <= bank_context_o[w];
    end

endmodule
