// =====================================================================
// File        : neo_debug_ctrl.sv
// Author      : Neo Tsai
// Description : Debug transport endpoint, one command outstanding.
//               halt / resume / step a hart and read / write the debug
//               registers (dpc, halt status).
// Interface   : Operations and addresses are listed right below.
//               External DMI/JTAG is outside the CPU; the command channel
//               is already synchronized.
// =====================================================================
//
// Debug transport endpoint: one command outstanding. Operations (command.operation): 0 halt, 1 resume, 2 step,
// 3 read, 4 write. Debug register addresses: 0 dpc (restart PC used by resume/step; reading it returns the last
// value written), 1 halt status (bit h = hart h halted). Anything else, or a resume/step of a running hart, answers FAULT.
//   halt   : raise halt_request[hart]; answered OK once halted_i[hart] reads 1 (variable latency; the consumer finishes
//            irreversible head services first).
//   resume : if dpc was written, send a DEBUG redirect to it, then drop halt_request; answered OK at once.
//   step   : resume, wait until the hart runs (halted_i low), raise halt_request again and answer when it has halted.
//            The halt consumer must retire at least one instruction between a resume and the next halt.
// External DMI/JTAG is outside the CPU; the command channel is already synchronized.
module neo_debug_ctrl (
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Debug Command ==========
    input  logic                                         command_valid_i,
    input  neo_contract_types_pkg::neo_debug_cmd_t       command_bits_i,
    output logic                                         command_ready_o,
    output logic                                         response_valid_o,
    output neo_contract_types_pkg::neo_debug_rsp_t       response_bits_o,
    input  logic                                         response_ready_i,
    // ========== To Core ==========
    output logic                                         redirect_valid_o,
    output neo_contract_types_pkg::neo_redirect_t        redirect_bits_o,
    input  logic                                         redirect_ready_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] halt_request_o,
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] halted_i
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    typedef enum logic [2:0] {
        S_IDLE, // wait command
        S_HALT_WAIT, // wait halted_i
        S_REDIRECT, // send dpc redirect
        S_STEP_RUN, // wait hart runs
        S_STEP_HALT, // wait it halts again
        S_RESP // hold response
    } state_t;
    state_t               state_q;
    state_t               state_d;
    neo_debug_cmd_t       c;                      // command on the port
    neo_debug_cmd_t       cmd_q;
    logic [1:0]           h;                      // hart of current command
    neo_debug_rsp_t       rsp_q;
    neo_debug_rsp_t       rsp_d;
    logic                 rsp_we;
    logic [NEO_HARTS-1:0] halt_q;
    logic [63:0]          dpc_q[0:NEO_HARTS-1];
    logic                 dpc_v_q[0:NEO_HARTS-1]; // dpc written since last resume
    logic                 step_q;                 // 1 = this resume is a step
    logic                 accept;
    logic                 bad_hart;               // hart 2, 3 do not exist
    logic                 op_halt;                // command accepted this cycle
    logic                 op_resume;              // resume or step, hart is halted
    logic                 op_running;             // resume or step, but hart still runs
    logic                 op_read;
    logic                 op_write;
    logic                 halt_done;              // halted, answer it
    logic                 redirect_done;
    logic                 step_done;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    function automatic neo_debug_rsp_t answer(input neo_debug_cmd_t c, input neo_status_t st,
                                              input logic [63:0] data);
        neo_debug_rsp_t r;
        r        = '0;
        r.tag    = c.tag;
        r.status = st;
        r.data   = data;
        return r;
    endfunction

    // ========== Command Decode ==========
    assign c        = command_bits_i;
    assign h        = cmd_q.hart;
    assign accept   = state_q == S_IDLE && command_valid_i && command_ready_o;
    assign bad_hart = int'(c.hart) >= NEO_HARTS;

    //0 halt 1 resume 2 step 3 read 4 write
    assign op_halt    = accept && !bad_hart && c.operation == 4'd0;
    assign op_resume  = accept && !bad_hart && (c.operation inside {4'd1, 4'd2}) && halted_i[c.hart];
    assign op_running = accept && !bad_hart && (c.operation inside {4'd1, 4'd2}) && !halted_i[c.hart];
    assign op_read    = accept && !bad_hart && c.operation == 4'd3;
    assign op_write   = accept && !bad_hart && c.operation == 4'd4;

    assign halt_done     = state_q == S_HALT_WAIT && halted_i[h];
    assign redirect_done = state_q == S_REDIRECT && redirect_ready_i;
    assign step_done     = state_q == S_STEP_HALT && halted_i[h];

    // ========== State ==========
    always_comb begin
        state_d = state_q;
        case (state_q)
            S_IDLE:
                if(op_halt) state_d = S_HALT_WAIT;
                else if(op_resume && dpc_v_q[c.hart]) state_d = S_REDIRECT;
                else if(op_resume && c.operation == 4'd2) state_d = S_STEP_RUN;
                else if(accept) state_d = S_RESP;
            S_HALT_WAIT: if(halt_done) state_d = S_RESP;
            S_REDIRECT:  if(redirect_done) state_d = (step_q)? S_STEP_RUN : S_RESP;
            S_STEP_RUN:  if(!halted_i[h]) state_d = S_STEP_HALT;
            S_STEP_HALT: if(step_done) state_d = S_RESP;
            S_RESP:      if(response_ready_i) state_d = S_IDLE;
            default: state_d = S_IDLE;
        endcase
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) state_q <= S_IDLE;
        else        state_q <= state_d;
    end

    // ========== Command ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)     cmd_q <= '0;
        else if(accept) cmd_q <= c;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)        step_q <= 0;
        else if(op_resume) step_q <= c.operation == 4'd2;
        else if(step_done) step_q <= 0;
    end

    // ========== Response ==========
    //halt and resume with dpc answer later, others answer now
    assign rsp_we = (accept && !op_halt && !(op_resume && dpc_v_q[c.hart])) || halt_done || step_done ||
                    (redirect_done && !step_q);

    always_comb begin
        rsp_d = answer(c, NEO_STATUS_FAULT, 64'(0)); //bad hart, hart still running, unknown op
        if(state_q != S_IDLE)                       rsp_d = answer(cmd_q, NEO_STATUS_OK, 64'(0));
        else if(op_resume)                          rsp_d = answer(c, NEO_STATUS_OK, 64'(0));
        else if(op_read && c.address == 16'd0)      rsp_d = answer(c, NEO_STATUS_OK, dpc_q[c.hart]); //addr 0: dpc
        else if(op_read && c.address == 16'd1)      rsp_d = answer(c, NEO_STATUS_OK, 64'(halted_i)); //addr 1: halt status
        else if(op_write && c.address == 16'd0)     rsp_d = answer(c, NEO_STATUS_OK, 64'(0));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)     rsp_q <= '0;
        else if(rsp_we) rsp_q <= rsp_d;
    end

    // ========== Halt Request ==========
    //step: 先放掉 halt, pull it back after it really runs
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                halt_q         <= 0;
        else if(op_halt)                           halt_q[c.hart] <= 1;
        else if(op_resume && !dpc_v_q[c.hart])     halt_q[c.hart] <= 0;
        else if(redirect_done)                     halt_q[h]      <= 0;
        else if(state_q == S_STEP_RUN)             halt_q[h]      <= !halted_i[h];
    end

    // ========== DPC ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                             for (int i = 0; i < NEO_HARTS; i++) dpc_q[i] <= 0;
        else if(op_write && c.address == 16'd0) dpc_q[c.hart] <= c.data;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                             for (int i = 0; i < NEO_HARTS; i++) dpc_v_q[i] <= 0;
        else if(op_write && c.address == 16'd0) dpc_v_q[c.hart] <= 1;
        else if(redirect_done)                  dpc_v_q[h]      <= 0; //used
    end

    // ========== Outputs ==========
    assign command_ready_o  = init_done_o && state_q == S_IDLE;
    assign response_valid_o = state_q == S_RESP;
    assign response_bits_o  = (response_valid_o)? rsp_q : '0;
    assign halt_request_o   = halt_q;
    assign ctrl_quiescent_o = ctrl_quiesce_req_i & {NEO_HARTS{state_q == S_IDLE}};
    assign redirect_valid_o = state_q == S_REDIRECT;

    always_comb begin
        redirect_bits_o = '0;
        if(state_q == S_REDIRECT) begin
            redirect_bits_o.id.hart = h;
            redirect_bits_o.target  = dpc_q[h];
            redirect_bits_o.reason  = NEO_FLUSH_REASON_DEBUG;
        end
    end
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_debug_ctrl_checks.svh"
`endif
`endif

endmodule
