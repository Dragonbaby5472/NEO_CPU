// =====================================================================
// File        : neo_cluster_fifos.sv
// Author      : Neo Tsai
// Description : Queues of the integer cluster: neo_exec_fifo,
//               neo_completion_fifo and neo_event_fifo.
// Interface   : Exec / completion fifo take up to NPUSH entries per
//               cycle into space the producer reserved earlier (credits
//               counted at issue), so neither has a ready signal on its
//               push side.
// =====================================================================

// =====================================================================
// Module      : neo_exec_fifo
// Author      : Neo Tsai
// Description : Holds operations on their way to a unit that may stall
//               (branch unit, AGU, system port).
//               A flush marks killed entries dead in the cycle it is
//               seen (the queue reports itself blocked only until
//               then); a dead entry is discarded when it reaches the
//               head, unless it is already offered to a stalled unit
//               (an offer is never withdrawn; the unit cancels it).
// Interface   : freed_o tells the credit owner that an entry left,
//               freed_dead_o that it left without the unit.
// =====================================================================
module neo_exec_fifo #(
    parameter type T    = neo_contract_types_pkg::neo_scalar_exec_t, // any operation record with an .op field
    parameter int DEPTH = 4,
    parameter int NPUSH = 1,
    localparam int PW   = $clog2(DEPTH)
) (
    input  logic                                         clk_i,
    input  logic                                         rst_ni,                                         // async reset, active low

    // From flush ctrl
    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1], // index by hart
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,

    // Push side (no ready, credit already reserved)
    input  logic                                         push_valid_i[0:NPUSH-1],
    input  T                                             push_bits_i[0:NPUSH-1],
    input  logic                                         push_tag_i[0:NPUSH-1],

    // To exec unit
    output logic                                         pop_valid_o,
    output T                                             pop_bits_o,
    output logic                                         pop_tag_o,
    input  logic                                         pop_ready_i,

    // To credit owner
    output logic                                         freed_o,                                        //freed=1 dead=0: unit took it  freed=1 dead=1: dropped
    output logic                                         freed_dead_o,
    output logic                                         freed_tag_o,

    // Status (1 bit per hart)
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] occupied_o,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] blocked_o                                       // only the cycle flush is first seen
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    T                 data_q[0:DEPTH-1]; // no reset, v_q says whats valid
    logic [DEPTH-1:0] v_q;
    logic [DEPTH-1:0] v_d;
    logic [DEPTH-1:0] dead_q;            // killed but still in queue
    logic [DEPTH-1:0] dead_d;
    logic [DEPTH-1:0] tag_q;
    logic [DEPTH-1:0] tag_d;
    logic [PW-1:0]    rd_q;
    logic [PW-1:0]    rd_d;
    logic [PW-1:0]    wr_q;
    logic [PW-1:0]    wr_d;
    logic             stalled_q;         // head offered last cycle but not taken

    // ========== Next State ==========
    always_comb begin
        logic [PW-1:0] at;
        v_d        = v_q;
        dead_d     = dead_q;
        tag_d      = tag_q;
        rd_d       = rd_q;
        occupied_o = '0;
        blocked_o  = '0;

        // flush
        for (int e = 0; e < DEPTH; e++)
            if(v_q[e]) begin
                occupied_o[data_q[e].op.id.arch.hart] = 1;
                if(killed(data_q[e].op.id.arch,
                          flush_i[data_q[e].op.id.arch.hart],
                          flush_valid_i[data_q[e].op.id.arch.hart])) begin
                    dead_d[e] = 1;
                    if(!dead_q[e]) blocked_o[data_q[e].op.id.arch.hart] = 1; // first cycle only
                end
            end

        // pop
        pop_valid_o  = v_q[rd_q] && (!dead_q[rd_q] || stalled_q);        // dead + not stalled -> dont offer
        pop_bits_o   = (pop_valid_o)? data_q[rd_q] : '0;
        pop_tag_o    = tag_q[rd_q];
        freed_o      = v_q[rd_q] && ((pop_valid_o)? pop_ready_i : 1'b1); // dead head just leaves
        freed_dead_o = v_q[rd_q] && !pop_valid_o;
        freed_tag_o  = tag_q[rd_q];
        if(freed_o) begin
            v_d[rd_q]    = 0;
            dead_d[rd_q] = 0;
            rd_d         = rd_q + 1'b1;
        end

        // push
        at = wr_q;
        for (int n = 0; n < NPUSH; n++)
            if(push_valid_i[n]) begin
                v_d[at]    = 1;
                dead_d[at] = 0;
                tag_d[at]  = push_tag_i[n];
                at         = at + 1'b1; // at 會自己繞回去 (DEPTH 是 2 的次方)
            end
        wr_d = at;
    end

    // ========== Control Register ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            v_q       <= '0;
            dead_q    <= '0;
            tag_q     <= '0;
            rd_q      <= '0;
            wr_q      <= '0;
            stalled_q <= 0;
        end
        else begin
            stalled_q <= pop_valid_o && !pop_ready_i; // offered, not taken
            v_q       <= v_d;
            dead_q    <= dead_d;
            tag_q     <= tag_d;
            rd_q      <= rd_d;
            wr_q      <= wr_d;
        end
    end

    // ========== Data Register ==========
    always_ff @(posedge clk_i) begin
        logic [PW-1:0] at;
        at = wr_q;
        for (int n = 0; n < NPUSH; n++)
            if(push_valid_i[n]) begin
                data_q[at] <= push_bits_i[n];
                at         = at + 1'b1;
            end
        // no push -> data stays
    end

`ifndef SYNTHESIS
    initial assert (DEPTH == 2 ** PW);
    always @(posedge clk_i)
        if(rst_ni) begin
            automatic logic [PW-1:0] at = wr_q;
            for (int n = 0; n < NPUSH; n++)
                if(push_valid_i[n]) begin
                    assert (!v_q[at]) else $fatal(1, "exec fifo push without a reserved entry");
                    at = at + 1'b1;
                end
        end
`endif

endmodule

// =====================================================================
// Module      : neo_completion_fifo
// Author      : Neo Tsai
// Description : Buffers completions for one ROB completion lane (the
//               lane tag rides along). A flush turns killed entries
//               into CANCELED completions, as a writeback lane would
//               have, except the head while it is offered and held:
//               an offer never changes.
// Interface   : The ROB matches the whole id (sequence numbers are
//               never reused) and ignores killed ones, so that head is
//               harmless and does not hold the flush ACK.
// =====================================================================
module neo_completion_fifo #(
    parameter int DEPTH = 8,
    parameter int NPUSH = 2,
    localparam int PW   = $clog2(DEPTH)
) (
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // From flush ctrl
    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,

    // Push side
    input  logic                                         push_valid_i[0:NPUSH-1],
    input  neo_contract_types_pkg::neo_completion_t      push_bits_i[0:NPUSH-1],
    input  logic [1:0]                                   push_tag_i[0:NPUSH-1],                          // lane tag

    // To ROB
    output logic                                         pop_valid_o,
    output neo_contract_types_pkg::neo_completion_t      pop_bits_o,
    output logic [1:0]                                   pop_tag_o,
    input  logic                                         pop_ready_i,

    // Status
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] occupied_o,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] blocked_o
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    neo_completion_t  data_q[0:DEPTH-1];
    logic [1:0]       tag_q[0:DEPTH-1];
    logic [DEPTH-1:0] v_q;
    logic [DEPTH-1:0] v_d;    // not used
    logic [DEPTH-1:0] cancel; // turn entry e into CANCELED this cycle
    logic [PW-1:0]    rd_q;
    logic [PW-1:0]    wr_q;

    // ========== Cancel / Pop ==========
    always_comb begin
        occupied_o = '0;
        blocked_o  = '0;
        for (int e = 0; e < DEPTH; e++) begin
            cancel[e] = 0;
            if(v_q[e]) begin
                occupied_o[data_q[e].id.arch.hart] = 1;
                // skip: head that is held / already canceled
                if(!(PW'(e) == rd_q && !pop_ready_i) && data_q[e].status != NEO_STATUS_CANCELED &&
                   killed(data_q[e].id.arch, flush_i[data_q[e].id.arch.hart], flush_valid_i[data_q[e].id.arch.hart])) begin
                    cancel[e]                         = 1;
                    blocked_o[data_q[e].id.arch.hart] = 1;
                end
            end
        end
        pop_valid_o = v_q[rd_q];
        pop_bits_o  = (pop_valid_o)? data_q[rd_q] : '0;
        pop_tag_o   = tag_q[rd_q];
    end

    // ========== Control Register ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            v_q  <= '0;
            rd_q <= '0;
            wr_q <= '0;
        end
        else begin
            logic [PW-1:0] at;
            logic [DEPTH-1:0] v;
            v = v_q;
            // pop
            if(pop_valid_o && pop_ready_i) begin
                v[rd_q] = 0;
                rd_q    <= rd_q + 1'b1;
            end
            // push
            at = wr_q;
            for (int n = 0; n < NPUSH; n++)
                if(push_valid_i[n]) begin
                    v[at] = 1;
                    at    = at + 1'b1;
                end
            wr_q <= at;
            v_q  <= v;
        end
    end

    // ========== Data Register ==========
    always_ff @(posedge clk_i) begin
        logic [PW-1:0] at;
        for (int e = 0; e < DEPTH; e++)
            if(cancel[e]) begin
                data_q[e].status <= NEO_STATUS_CANCELED;
                data_q[e].fault  <= '0;
                data_q[e].fflags <= '0;
            end
        at = wr_q;
        for (int n = 0; n < NPUSH; n++)
            if(push_valid_i[n]) begin
                data_q[at] <= push_bits_i[n];
                tag_q[at]  <= push_tag_i[n];
                at         = at + 1'b1;
            end
    end

`ifndef SYNTHESIS
    initial assert (DEPTH == 2 ** PW);
    // each push lands on the next free entry after the earlier pushes of the cycle (a push can come without the ones
    // before it)
    always @(posedge clk_i)
        if(rst_ni) begin
            automatic logic [PW-1:0] at = wr_q;
            for (int n = 0; n < NPUSH; n++)
                if(push_valid_i[n]) begin
                    assert (!v_q[at]) else $fatal(1, "completion fifo push without a reserved entry");
                    at = at + 1'b1;
                end
        end
`endif

endmodule

// =====================================================================
// Module      : neo_event_fifo
// Author      : Neo Tsai
// Description : Merges up to NPUSH result observations per cycle into
//               one event per cycle (never stalls).
// Interface   : No ready on either side. It shadows a completion queue
//               that is fed the same pushes and drains no faster, so it
//               needs no more entries than that queue.
// =====================================================================
module neo_event_fifo #(
    parameter int DEPTH = 8,
    parameter int NPUSH = 2,
    localparam int PW   = $clog2(DEPTH)
) (
    input  logic                                clk_i,
    input  logic                                rst_ni,

    input  logic                                push_valid_i[0:NPUSH-1],
    input  neo_contract_types_pkg::neo_result_t push_bits_i[0:NPUSH-1],
    output logic                                pop_valid_o, // 1 event per cycle
    output neo_contract_types_pkg::neo_result_t pop_bits_o
);

    import neo_contract_types_pkg::*;

    neo_result_t       data_q[0:DEPTH-1];
    logic [DEPTH-1:0]  v_q;
    logic [PW-1:0]     rd_q;
    logic [PW-1:0]     wr_q;

    assign pop_valid_o = v_q[rd_q];
    assign pop_bits_o  = (pop_valid_o)? data_q[rd_q] : '0;

    // ========== Control Register ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            v_q  <= '0;
            rd_q <= '0;
            wr_q <= '0;
        end
        else begin
            logic [PW-1:0] at;
            logic [DEPTH-1:0] v;
            v = v_q;
            if(pop_valid_o) begin // always pop, nobody can say no
                v[rd_q]           = 0;
                rd_q              <= rd_q + 1'b1;
            end
            at = wr_q;
            for (int n = 0; n < NPUSH; n++)
                if(push_valid_i[n]) begin
                    v[at] = 1;
                    at    = at + 1'b1;
                end
            wr_q <= at;
            v_q  <= v;
        end
    end

    // ========== Data Register ==========
    always_ff @(posedge clk_i) begin
        logic [PW-1:0] at;
        at = wr_q;
        for (int n = 0; n < NPUSH; n++)
            if(push_valid_i[n]) begin
                data_q[at] <= push_bits_i[n];
                at         = at + 1'b1;
            end
    end

`ifndef SYNTHESIS
    // Assume never full (same size as the completion fifo it shadows)
    for (genvar n = 0; n < NPUSH; n++) begin : g_check_room
        assert property (@(posedge clk_i) disable iff (!rst_ni)
            push_valid_i[n] |-> !v_q[PW'(unsigned'(int'(wr_q) + n))]) else $fatal(1, "event fifo overflow");
    end
`endif

endmodule
