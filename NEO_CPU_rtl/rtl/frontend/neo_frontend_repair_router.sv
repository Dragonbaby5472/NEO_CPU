// =====================================================================
// File        : neo_frontend_repair_router.sv
// Author      : Neo Tsai
// Description : One owned correction, two independent obligations. Never fan out a
//               valid with
//               ANDed ready: either consumer may accept first and must see the record
//               once. Consumer 0 (the scheduler) never sees the record before consumer
//               1 (the BPU history) has taken it.
//               An empty router offers the incoming record (a register
//               of the FTQ's correction courier) to both consumers in its own cycle,
//               and consumer 0 may take it in the cycle consumer 1 does, instead of a
//               registered copy a cycle later and consumer 0 one more cycle after
//               that. Only the record that a consumer did not take is captured. Both
//               readies are registered-state functions (no valid input), so the late
//               ready of consumer 1 only gates consumer 0's valid.
// Interface   : one correction record in, two consumers out (0 scheduler, 1 BPU
//               history).
// Note        : Consumer 0 never sees the record before consumer 1 has taken
//               it.
// =====================================================================
module neo_frontend_repair_router (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Record In ==========
    input  logic                                         valid_i,
    output logic                                         ready_o,
    input  neo_contract_types_pkg::neo_frontend_repair_t bits_i,

    // ========== Consumers ==========
    output logic                                         valid_o[0:1],
    input  logic                                         ready_i[0:1],
    output neo_contract_types_pkg::neo_frontend_repair_t bits_o[0:1],

    // ========== Status ==========
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] busy_o,
    // the router is empty: valid_o/bits_o are the incoming record (a registered-state function)
    output logic                                         direct_o
);
    import neo_contract_types_pkg::*;

    logic [1:0]           pending_q; //bit0 c0 bit1 c1
    neo_frontend_repair_t record_q;
    logic                 take;

    // empty -> the input goes to both consumers in the same cycle
    assign direct_o = pending_q == 0;
    assign ready_o  = direct_o;
    assign take     = valid_i && ready_o;

    // c1 first, c0 waits for it
    always_comb begin
        if(direct_o) begin
            valid_o[1] = valid_i;
            valid_o[0] = valid_i && ready_i[1];
        end
        else begin
            valid_o[1] = pending_q[1];
            valid_o[0] = pending_q[0] && (!pending_q[1] || ready_i[1]);
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            if(direct_o) bits_o[p] = (valid_i)? bits_i : '0;
            else         bits_o[p] = (pending_q[p])? record_q : '0;
        end
    end

    always_comb begin
        busy_o = 0;
        if(!direct_o) busy_o[record_q.hart] = 1;
        if(take)      busy_o[bits_i.hart] = 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   pending_q <= 0;
        else if(take) pending_q <= {!ready_i[1], !(valid_o[0] && ready_i[0])};
        else
            for (int p = 0; p < 2; p++) if(valid_o[p] && ready_i[p]) pending_q[p] <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   record_q <= '0;
        else if(take) record_q <= bits_i;
    end

endmodule
