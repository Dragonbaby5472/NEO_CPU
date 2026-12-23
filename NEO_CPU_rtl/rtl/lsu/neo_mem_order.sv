// =====================================================================
// File        : neo_mem_order.sv
// Author      : Neo Tsai
// Description : Conservative full IORW fence at ROB head. store_empty includes
//               committed RAM and Device stores through their replies. Same-hart
//               younger admission is held by rename's serializing barrier until
//               retirement. Each slice returns a paired ACE visibility acknowledgment.
//               Held offers/results survive cancellation.
// Interface   : head requests / done x2, order requests / answers x2 (one per L2
//               slice), store_empty per hart.
// Note        : A canceled fence still owes head_router one response
//               (CANCELED).
// =====================================================================
module neo_mem_order (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Head Request / Done ==========
    input  logic                                         head_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_req_t        head_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         done_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t        done_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         done_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Order (per Slice) ==========
    output logic                                         order_valid_o[0:1],
    output neo_contract_types_pkg::neo_order_req_t       order_bits_o[0:1],
    input  logic                                         order_ready_i[0:1],
    input  logic                                         ordered_valid_i[0:1],
    input  neo_contract_types_pkg::neo_order_rsp_t       ordered_bits_i[0:1],
    output logic                                         ordered_ready_o[0:1],

    // ========== Store Empty ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] store_empty_i
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    typedef enum logic [1:0] {
        S_IDLE,
        S_DRAIN,    //wait stores
        S_ACTIVE,   //ask both slices
        S_DONE
    } state_t;

    // ========== Per Hart ==========
    state_t               state_q[0:NEO_HARTS-1];
    state_t               state_d[0:NEO_HARTS-1];
    neo_head_req_t        req_q[0:NEO_HARTS-1];
    logic [1:0]           sent_q[0:NEO_HARTS-1];     //1 bit per slice
    logic [1:0]           sent_d[0:NEO_HARTS-1];
    logic [1:0]           ack_q[0:NEO_HARTS-1];
    logic [1:0]           ack_d[0:NEO_HARTS-1];
    logic                 bad_q[0:NEO_HARTS-1];
    logic                 dead_q[0:NEO_HARTS-1];     //fence is flushed
    logic                 dead_d[0:NEO_HARTS-1];
    logic                 take[0:NEO_HARTS-1];
    logic                 running[0:NEO_HARTS-1];
    logic                 kill[0:NEO_HARTS-1];
    logic                 all_ack[0:NEO_HARTS-1];
    logic                 held[0:NEO_HARTS-1];       //request still in the output register
    logic                 dead_end[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] blocked;

    // ========== Per Slice ==========
    logic                 ov_q[0:1];
    logic                 ov_d[0:1];
    neo_order_req_t       ob_q[0:1];
    neo_order_req_t       ob_d[0:1];
    logic [1:0]           rr_q[0:1];
    logic                 order_take[0:1];
    logic                 ov_free[0:1];
    logic [NEO_HARTS-1:0] want[0:1];
    logic                 pick_v[0:1];
    logic [1:0]           pick_h[0:1];
    logic [NEO_HARTS-1:0] ack_hit[0:1];

    //tag = seq + hart
    function automatic logic [15:0] token(input neo_head_req_t r);
        return {r.id.seq[13:0], r.id.hart};
    endfunction

    // ========== Head Request ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            head_ready_o[h] = init_done_o && state_q[h] == S_IDLE && !ctrl_flush_valid_i[h];
            take[h]         = head_valid_i[h] && head_ready_o[h];
            running[h]      = state_q[h] == S_DRAIN || state_q[h] == S_ACTIVE;
            kill[h]         = killed(req_q[h].id, ctrl_flush_i[h], ctrl_flush_valid_i[h]);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) req_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(take[h]) req_q[h] <= head_bits_i[h];
    end

    // a DONE answer is already offered, flush can not change it
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(take[h])                    dead_d[h] = 0;
            else if(running[h] && kill[h]) dead_d[h] = 1;
            else                           dead_d[h] = dead_q[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) dead_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) dead_q[h] <= dead_d[h];
    end

    // ========== Order Request (per Slice) ==========
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            order_take[l] = ov_q[l] && order_ready_i[l];
            ov_free[l]    = !ov_q[l] || order_ready_i[l];
        end
    end

    always_comb begin
        for (int l = 0; l < 2; l++)
            for (int h = 0; h < NEO_HARTS; h++)
                want[l][h] = state_q[h] == S_ACTIVE && !dead_d[h] && !sent_d[h][l];
    end

    //round robin, small offset wins
    always_comb begin
        logic [1:0] h;
        for (int l = 0; l < 2; l++) begin
            pick_v[l] = 0;
            pick_h[l] = 0;
            for (int off = NEO_HARTS - 1; off >= 0; off--) begin
                h = 2'((int'(rr_q[l]) + off) % NEO_HARTS);
                if(want[l][h]) begin
                    pick_v[l] = 1;
                    pick_h[l] = h;
                end
            end
        end
    end

    always_comb begin
        for (int l = 0; l < 2; l++) ov_d[l] = (ov_free[l])? pick_v[l] : 1'b1;
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            ob_d[l] = ob_q[l];
            if(ov_free[l] && pick_v[l]) begin
                ob_d[l]         = '0;
                ob_d[l].tag     = token(req_q[pick_h[l]]);
                ob_d[l].hart    = pick_h[l];
                ob_d[l].cut_seq = req_q[pick_h[l]].id.seq;
                ob_d[l].pred    = 4'hf;
                ob_d[l].succ    = 4'hf;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) ov_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++) ov_q[l] <= ov_d[l];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) ob_q[l] <= '0;
        else
            for (int l = 0; l < 2; l++) ob_q[l] <= ob_d[l];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) rr_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++) if(order_take[l]) rr_q[l] <= neo_hart_next(ob_q[l].hart);
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            order_valid_o[l] = ov_q[l];
            order_bits_o[l]  = (ov_q[l])? ob_q[l] : '0;
        end
    end

    // ========== Sent / Ack ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int l = 0; l < 2; l++) begin
                if(order_take[l] && ob_q[l].hart == 2'(h)) sent_d[h][l] = 1;
                else if(take[h])                           sent_d[h][l] = 0;
                else                                       sent_d[h][l] = sent_q[h][l];
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) sent_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) sent_q[h] <= sent_d[h];
    end

    // tag must match and the request must be really sent : an old or repeated answer can not ack another fence
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            ordered_ready_o[l] = init_done_o;
            for (int h = 0; h < NEO_HARTS; h++)
                ack_hit[l][h] = ordered_valid_i[l] && ordered_ready_o[l] && ordered_bits_i[l].tag[1:0] == 2'(h) &&
                    ordered_bits_i[l].tag == token(req_q[h]) && state_q[h] == S_ACTIVE && sent_d[h][l] && !ack_q[h][l];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int l = 0; l < 2; l++) begin
                if(ack_hit[l][h]) ack_d[h][l] = 1;
                else if(take[h])  ack_d[h][l] = 0;
                else              ack_d[h][l] = ack_q[h][l];
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) ack_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) ack_q[h] <= ack_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) bad_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(take[h]) bad_q[h] <= 0;
                for (int l = 0; l < 2; l++)
                    if(ack_hit[l][h] && ordered_bits_i[l].status != NEO_STATUS_OK) bad_q[h] <= 1;
            end
    end

    // ========== State ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            held[h] = 0;
            for (int l = 0; l < 2; l++) if(ov_d[l] && ob_d[l].hart == 2'(h)) held[h] = 1;
        end
    end

    // A canceled fence still owes one answer to head_router (it waits in S_WAIT).
    // It ends after every sent request got its ack.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            all_ack[h]  = sent_d[h] == 2'b11 && ack_d[h] == 2'b11;
            dead_end[h] = dead_d[h] && !held[h] && sent_d[h] == ack_d[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            state_d[h] = state_q[h];
            case (state_q[h])
                S_IDLE: if(take[h]) state_d[h] = S_DRAIN;
                S_DRAIN:
                if(dead_end[h])                         state_d[h] = S_DONE;
                else if(store_empty_i[h] && !dead_d[h]) state_d[h] = S_ACTIVE;
                S_ACTIVE: if(dead_end[h] || (all_ack[h] && !dead_d[h])) state_d[h] = S_DONE;
                default: if(done_ready_i[h]) state_d[h] = S_IDLE;
            endcase
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) state_q[h] <= S_IDLE;
        else
            for (int h = 0; h < NEO_HARTS; h++) state_q[h] <= state_d[h];
    end

    // ========== Done / Status ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            done_valid_o[h] = state_q[h] == S_DONE;
            done_bits_o[h]  = '0;
            if(done_valid_o[h]) begin
                done_bits_o[h].id        = req_q[h].id;
                done_bits_o[h].status    = (dead_q[h])? NEO_STATUS_CANCELED : (bad_q[h])? NEO_STATUS_FAULT : NEO_STATUS_OK;
                done_bits_o[h].target_pc = req_q[h].pc + 64'd4;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) blocked[h] = state_d[h] != S_IDLE && kill[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && state_q[h] == S_IDLE && !head_valid_i[h];
    end

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_mem_order_checks.svh"
`endif
`endif

endmodule
