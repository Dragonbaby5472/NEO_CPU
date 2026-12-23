// =====================================================================
// File        : neo_pmu.sv
// Author      : Neo Tsai
// Description : Per-hart performance counters: index 0 mcycle, 2 minstret, 3..31
//               mhpmcounter (event selected by configuration.selector[index-3][11:0],
//               event 0 = none); index 1 (time) is external and reads as zero. Two
//               registered aggregation stages: stage 1 sums, per counter, the
//               increments of every matching event of the cycle (several events of one
//               id add up); stage 2 adds the sum to the counter. Counter writes take
//               priority over a concurrent increment and return the old value one
//               cycle later. Sscofpmf mode filters apply at event sampling; a hardware
//               carry emits an overflow request only while the CSR-owned OF bit is
//               clear.
// Interface   : perf events x32, retire, counter CSR write / read back, Sscofpmf
//               overflow out.
// Note        : index 1 (time) 這邊不算,外面給
// =====================================================================
module neo_pmu (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Events / Retire ==========
    input  logic                                         event_valid_i[0:31],
    input  neo_contract_types_pkg::neo_perf_event_t      event_bits_i[0:31],
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [63:0]                                  counter_o[0:neo_contract_types_pkg::NEO_HARTS*32-1],
    // ========== CSR Side ==========
    input  neo_contract_types_pkg::neo_perf_control_t    configuration_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         counter_write_valid_i,
    input  neo_contract_types_pkg::neo_counter_req_t     counter_write_bits_i,
    output logic                                         counter_write_ready_o,
    output logic                                         counter_written_valid_o,
    output neo_contract_types_pkg::neo_counter_rsp_t     counter_written_bits_o,
    input  logic                                         counter_written_ready_i,
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [31:0]                                  overflow_o[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    logic [63:0]      cnt_q[0:NEO_HARTS-1][0:31];     //[hart][index]
    logic [13:0]      event_sum[0:NEO_HARTS-1][0:31]; //sum of selected event
    logic [13:0]      inc_d[0:NEO_HARTS-1][0:31];     //how much to add
    logic [13:0]      inc1_q[0:NEO_HARTS-1][0:31];    //stage1 sum
    logic [5:0]       mode_bit[0:NEO_HARTS-1];        //filter bit of current mode in selector
    logic [63:0]      selector[0:NEO_HARTS-1][0:31];  //0 for index 0~2
    logic             count_on[0:NEO_HARTS-1][0:31];  //not inhibit, not filtered
    logic             writing[0:NEO_HARTS-1][0:31];   //csr write hits this counter
    logic [63:0]      base[0:NEO_HARTS-1][0:31];      //value before add
    logic [64:0]      total[0:NEO_HARTS-1][0:31];     //bit 64 = overflow
    logic [31:0]      overflow_q[0:NEO_HARTS-1];
    logic             write_fire;
    logic             rsp_v_q;
    neo_counter_rsp_t rsp_q;
    neo_counter_rsp_t rsp_d;

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    // ========== Mode Filter ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(context_i[h].priv == 2'd3)                                   mode_bit[h] = 6'd62; //M
            else if(!context_i[h].virtualized && context_i[h].priv == 2'd1) mode_bit[h] = 6'd61; //S
            else if(!context_i[h].virtualized)                              mode_bit[h] = 6'd60; //U
            else if(context_i[h].priv == 2'd1)                              mode_bit[h] = 6'd59; //VS
            else                                                            mode_bit[h] = 6'd58; //VU
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) selector[h][i] = (i < 3)? '0 : configuration_i[h].selector[(i < 3) ? 0 : (i - 3)];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) count_on[h][i] = !configuration_i[h].inhibit[i] && !selector[h][i][mode_bit[h]];
    end

    // ========== Stage 1 (event sum) ==========
    //add all events this counter listens to
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) begin
                event_sum[h][i] = 0;
                for (int e = 0; e < 32; e++)
                    if(event_valid_i[e] && event_bits_i[e].hart == 2'(h) && event_bits_i[e].event_id == selector[h][i][11:0])
                        event_sum[h][i] += 14'(event_bits_i[e].increment);
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) begin
                if(!count_on[h][i])                             inc_d[h][i] = 0;
                else if(i == 0)                                 inc_d[h][i] = 14'd1; //mcycle
                else if(i == 2 && retire_valid_i[h])            inc_d[h][i] = 14'(retire_bits_i[h].count); //minstret
                else if(i >= 3 && selector[h][i][11:0] != 0)    inc_d[h][i] = event_sum[h][i];
                else                                            inc_d[h][i] = 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int i = 0; i < 32; i++) inc1_q[h][i] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) for (int i = 0; i < 32; i++) inc1_q[h][i] <= inc_d[h][i];
    end

    // ========== CSR Write ==========
    assign counter_write_ready_o = init_done_o && (!rsp_v_q || counter_written_ready_i);
    assign write_fire            = counter_write_valid_i && counter_write_ready_o;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++)
                writing[h][i] = write_fire && int'(counter_write_bits_i.hart) == h &&
                    int'(counter_write_bits_i.index) == i && i != 1 && counter_write_bits_i.operation != 2'd3; //3 = read only
    end

    // ========== Stage 2 (counter) ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++) begin
                base[h][i] = cnt_q[h][i];
                if(writing[h][i] && counter_write_bits_i.operation == 2'd0) base[h][i] = counter_write_bits_i.data; //write
                if(writing[h][i] && counter_write_bits_i.operation == 2'd1) base[h][i] = cnt_q[h][i] | counter_write_bits_i.data; //set
                if(writing[h][i] && counter_write_bits_i.operation == 2'd2) base[h][i] = cnt_q[h][i] & ~counter_write_bits_i.data; //clear
            end
    end

    //write cycle does not add
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int i = 0; i < 32; i++)
                total[h][i] = {1'b0, base[h][i]} + (writing[h][i] ? 65'b0 : 65'(inc1_q[h][i]));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int i = 0; i < 32; i++) cnt_q[h][i] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) for (int i = 0; i < 32; i++) cnt_q[h][i] <= total[h][i][63:0];
    end

    // ========== Overflow ==========
    //selector bit 63 = already overflow, no more interrupt
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) overflow_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 32; i++) overflow_q[h][i] <= i >= 3 && total[h][i][64] && !selector[h][i][63];
    end

    // ========== Write Response ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                 rsp_v_q <= 0;
        else if(write_fire)                         rsp_v_q <= 1;
        else if(rsp_v_q && counter_written_ready_i) rsp_v_q <= 0;
    end

    always_comb begin
        rsp_d        = '0;
        rsp_d.tag    = counter_write_bits_i.tag;
        rsp_d.status = (counter_write_bits_i.operation == 2'd3 || counter_write_bits_i.index == 5'd1)?
            NEO_STATUS_FAULT : NEO_STATUS_OK;
        rsp_d.data = cnt_q[counter_write_bits_i.hart][counter_write_bits_i.index]; // old value
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)         rsp_q <= '0;
        else if(write_fire) rsp_q <= rsp_d;
    end

    // ========== Outputs ==========
    assign counter_written_valid_o = rsp_v_q;
    assign counter_written_bits_o  = (rsp_v_q)? rsp_q : '0;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            overflow_o[h] = overflow_q[h];
            for (int i = 0; i < 32; i++) counter_o[h*32+i] = cnt_q[h][i];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && !rsp_v_q;
            for (int i = 1; i < 32; i++) if(inc1_q[h][i] != 0) ctrl_quiescent_o[h] = 0; // mcycle always counts
        end
    end
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_pmu_checks.svh"
`endif
`endif

endmodule
