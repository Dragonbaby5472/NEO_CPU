// =====================================================================
// File        : neo_l1d_vector_slots.sv
// Author      : Neo Tsai
// Description : Sixteen credited chunk contexts. Requests, MSHR waiters and held
//               responses retain the same slot until the consumer accepts its
//               response. The MSHR holds only a four-bit reference, not another copy
//               of the 32-byte store payload.
// Interface   : vector chunk request in, dispatch to the cache, slot lookup,
//               completion, response out.
// =====================================================================
module neo_l1d_vector_slots (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control / Flush ==========
    input  logic                                         enable_i,
    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,
    // ========== Request ==========
    input  logic                                         request_valid_i,
    input  neo_contract_types_pkg::neo_vec_cache_req_t   request_i,
    output logic                                         request_ready_o,
    // ========== Dispatch / Lookup ==========
    output logic                                         dispatch_valid_o,
    output neo_contract_types_pkg::neo_vec_cache_req_t   dispatch_o,
    output logic [3:0]                                   dispatch_slot_o,
    output logic                                         dispatch_canceled_o,
    input  logic                                         dispatch_ready_i,
    input  logic [3:0]                                   lookup_slot_i,
    output neo_contract_types_pkg::neo_vec_cache_req_t   lookup_o,
    output logic                                         lookup_canceled_o,
    // ========== Complete / Response ==========
    input  logic                                         complete_valid_i,
    input  logic [3:0]                                   complete_slot_i,
    input  neo_contract_types_pkg::neo_vec_mem_rsp_t     complete_i,
    output logic                                         response_valid_o,
    output neo_contract_types_pkg::neo_vec_mem_rsp_t     response_o,
    input  logic                                         response_ready_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] busy_harts_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    typedef enum logic [1:0] {
        FREE,
        QUEUED,
        WAITING,
        DONE //等response被拿
    } state_t;
    // ========== Slots ==========
    state_t             state_q[0:15];
    neo_vec_cache_req_t request_q[0:15];
    neo_vec_mem_rsp_t   response_q[0:15];
    logic               dead_q[0:15];
    logic               dead[0:15];
    // older request of the same line, still not sent. Clear when it goes, then MSHR keeps the order
    logic [15:0]        older_q[0:15];
    // ========== Pick ==========
    logic               dispatch_lock_q;
    logic               response_lock_q;
    logic [3:0]         dispatch_rr_q;
    logic [3:0]         response_rr_q;
    logic [3:0]         dispatch_sel_q;
    logic [3:0]         response_sel_q;
    logic [15:0]        queued;
    logic [15:0]        done;
    int                 free_slot;       // -1 = full
    int                 dispatch_pick;
    int                 response_pick;
    logic [3:0]         new_slot;
    logic [3:0]         response_slot;
    logic               new_go;
    logic               dispatch_go;
    logic               response_go;

    assign new_go      = request_valid_i && request_ready_o;
    assign dispatch_go = dispatch_valid_o && dispatch_ready_i;
    assign response_go = response_valid_o && response_ready_i;

    neo_cache_rr_select #(
        .N (16)
    ) u_dispatch (
        .request_i (queued),
        .cursor_i  (dispatch_rr_q),
        .grant_o   (),
        .index_o   (dispatch_pick)
    );

    neo_cache_rr_select #(
        .N (16)
    ) u_response (
        .request_i (done),
        .cursor_i  (response_rr_q),
        .grant_o   (),
        .index_o   (response_pick)
    );

    always_comb begin
        for (int s = 0; s < 16; s++) begin
            queued[s] = state_q[s] == QUEUED && !(|older_q[s]);
            done[s]   = state_q[s] == DONE;
        end
    end

    //store is already committed, flush can not kill it
    always_comb begin
        for (int s = 0; s < 16; s++)
            dead[s] = dead_q[s] || (!request_q[s].store && killed(
                    request_q[s].id.arch,
                    flush_i[request_q[s].id.arch.hart],
                    flush_valid_i[request_q[s].id.arch.hart]
                ));
    end

    always_comb begin
        free_slot = -1;
        for (int s = 15; s >= 0; s--) if(state_q[s] == FREE) free_slot = s;
    end

    // ========== Outputs ==========
    assign new_slot        = free_slot[3:0];
    assign request_ready_o = enable_i && free_slot >= 0;

    // lock : keep the same slot until it is taken
    assign dispatch_slot_o     = (dispatch_lock_q)? dispatch_sel_q : 4'(dispatch_pick);
    assign dispatch_valid_o    = dispatch_lock_q || dispatch_pick >= 0;
    assign dispatch_o          = (dispatch_valid_o)? request_q[dispatch_slot_o] : '0;
    assign dispatch_canceled_o = dispatch_valid_o && dead[dispatch_slot_o];

    assign lookup_o          = request_q[lookup_slot_i];
    assign lookup_canceled_o = dead[lookup_slot_i];

    assign response_slot    = (response_lock_q)? response_sel_q : 4'(response_pick);
    assign response_valid_o = response_lock_q || response_pick >= 0;
    assign response_o       = (response_valid_o)? response_q[response_slot] : '0;

    always_comb begin
        busy_harts_o = 0;
        for (int s = 0; s < 16; s++) if(state_q[s] != FREE) busy_harts_o[request_q[s].id.arch.hart] = 1;
    end

    // ========== Slot Registers ==========
    // hit can dispatch and complete in the same cycle, so complete is after dispatch (later one wins)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 16; s++) state_q[s] <= FREE;
        else begin
            if(dispatch_go)      state_q[dispatch_slot_o] <= WAITING;
            if(response_go)      state_q[response_slot]   <= FREE;
            if(complete_valid_i) state_q[complete_slot_i] <= DONE;
            if(new_go)           state_q[new_slot]        <= QUEUED;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 16; s++) dead_q[s] <= 0;
        else begin
            for (int s = 0; s < 16; s++) if(state_q[s] != FREE && dead[s]) dead_q[s] <= 1;
            if(new_go)
                dead_q[new_slot] <= !request_i.store && killed(
                        request_i.id.arch, flush_i[request_i.id.arch.hart], flush_valid_i[request_i.id.arch.hart]
                    );
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 16; s++) older_q[s] <= 0;
        else begin
            for (int s = 0; s < 16; s++) if(dispatch_go) older_q[s][dispatch_slot_o] <= 0;
            for (int s = 0; s < 16; s++)
                if(new_go)
                    older_q[new_slot][s] <= state_q[s] == QUEUED && request_q[s].pa[55:6] == request_i.pa[55:6] &&
                        !(dispatch_go && dispatch_slot_o == 4'(s));
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 16; s++) request_q[s] <= '0;
        else if(new_go) request_q[new_slot] <= request_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 16; s++) response_q[s] <= '0;
        else if(complete_valid_i) response_q[complete_slot_i] <= complete_i;
    end

    // ========== Pick Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            dispatch_lock_q <= 0;
            response_lock_q <= 0;
        end
        else begin
            dispatch_lock_q <= dispatch_valid_o && !dispatch_ready_i;
            response_lock_q <= response_valid_o && !response_ready_i;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)               dispatch_sel_q <= 0;
        else if(dispatch_valid_o) dispatch_sel_q <= dispatch_slot_o;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                   response_sel_q <= 0;
        else if(response_valid_o && !response_lock_q) response_sel_q <= 4'(response_pick);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)          dispatch_rr_q <= 0;
        else if(dispatch_go) dispatch_rr_q <= dispatch_slot_o + 4'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)          response_rr_q <= 0;
        else if(response_go) response_rr_q <= response_slot + 4'd1;
    end
`ifndef SYNTHESIS

    always @(posedge clk_i)
        if(rst_ni && complete_valid_i) begin
            assert (state_q[complete_slot_i] == WAITING ||
                    (dispatch_valid_o && dispatch_ready_i && dispatch_slot_o == complete_slot_i &&
                     state_q[complete_slot_i] == QUEUED))
            else $fatal(1, "chunk completion without ownership");
            assert (complete_i.id == request_q[complete_slot_i].id &&
                    complete_i.tag == request_q[complete_slot_i].tag)
            else $fatal(1, "chunk completion identity");
            assert (complete_i.prefix_bytes == ((complete_i.status == NEO_STATUS_OK && !complete_i.split)
                                                                                    ? request_q[complete_slot_i].bytes : 0))
            else $fatal(1, "chunk completion must be all or nothing");
        end
`endif

endmodule
