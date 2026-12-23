// =====================================================================
// File        : neo_int_prf.sv
// Author      : Neo Tsai
// Description : Integer cluster register file: 128 x 64-bit flop array (this cluster's
//               quarter of the 512 integer registers).
// Interface   : GR global read ports, one per (cluster, issue slot, source) of all
//               four clusters (port c*4+p*2+k), read combinationally in the
//               register-read stage: any ALU reads any integer register without a
//               fetch; the reader picks the bank by the register's cluster bits; the
//               hit is the register's ready bit (no version compare on this path).
//               NWP write ports, one per result lane, written at the end of the lane's
//               writeback cycle; wr_status_o tells the lane how the write ended (OK /
//               STALE allocation / CANCELED / FAULT) and wr_wake_o whether consumers
//               may be woken (built from registered state only, so it can feed the
//               issue queues' wakeup compare).
//               Two remote read ports shared by the six network bank ports (the vector
//               unit's reads of integer registers). A granted read answers on the next
//               cycle from a two-entry response FIFO per bank port; a port is granted
//               only while its FIFO has room, so no ready signal travels back from the
//               network.
// Note        : Ports are all fixed in time, no arbitration on the issue
//               path.
// =====================================================================
module neo_int_prf #(
    parameter int CLUSTER_ID = 0,
    parameter int NWP        = 5,
    parameter int GR         = 16
) (
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Allocate / Probe ==========
    input  logic                                         allocate_valid_i[0:7],
    input  neo_contract_types_pkg::neo_phys_ref_t        allocate_bits_i[0:7],
    input  neo_contract_types_pkg::neo_phys_ref_t        probe_i[0:15],
    output logic                                         probe_ready_o[0:15],

    // ========== Global Read ==========
    input  neo_contract_types_pkg::neo_phys_ref_t        read_ref_i[0:GR-1],
    output logic [63:0]                                  read_data_o[0:GR-1],
    output logic                                         read_hit_o[0:GR-1],

    // ========== Write Lanes ==========
    input  logic                                         write_valid_i[0:NWP-1],
    input  neo_contract_types_pkg::neo_result_t          write_bits_i[0:NWP-1],
    output neo_contract_types_pkg::neo_status_t          write_status_o[0:NWP-1],
    output logic                                         write_wake_o[0:NWP-1],

    // ========== Network Bank Ports (vector reads) ==========
    input  logic                                         bank_valid_i[0:5],
    output logic                                         bank_ready_o[0:5],
    input  neo_contract_types_pkg::neo_rf_read_req_t     bank_bits_i[0:5],
    output logic                                         bank_response_valid_o[0:5],
    input  logic                                         bank_response_ready_i[0:5],
    output neo_contract_types_pkg::neo_rf_read_rsp_t     bank_response_bits_o[0:5]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int RW = $bits(neo_rf_read_rsp_t);

    logic [63:0]      values_q[0:127];
    logic [15:0]      version_q[0:127];
    logic [127:0]     allocated_q;
    logic [127:0]     ready_q;
    logic             control_init_done;
    logic             boot_done_q;
    logic [1:0]       boot_row_q;
    logic [15:0]      row_hit[0:GR-1];        //onehot row
    logic [7:0]       bank_hit[0:GR-1];       //onehot bank
    logic [63:0]      bank_data[0:GR-1][0:7];
    logic             write_kill[0:NWP-1];    //canceled or flushed
    logic             write_stale[0:NWP-1];   //register has a new owner
    logic             write_bad[0:NWP-1];     //fault or partial data
    logic             write_ok[0:NWP-1];      //really write the register
    logic             alloc_hit[0:7];         //allocate a register of this cluster
    logic [2:0]       bank_rr_q;
    logic [2:0]       bank_rr_d;
    logic             grant[0:5];
    logic             push[0:5];
    logic             space[0:5];
    logic             pop_valid[0:5];
    logic [1:0]       fifo_count[0:5];
    logic             bank_kill[0:5];
    logic             bank_stale[0:5];
    logic             bank_wait[0:5];         //not written yet
    neo_rf_read_rsp_t answer[0:5];
    logic [RW+1:0]    fifo_bits[0:5];         //{hart, rsp}

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o (control_init_done)
    );
    assign init_done_o = control_init_done && boot_done_q;

    // the register file holds no operation of its own: a flush never waits for it
    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i ('0),
        .ack_o     (ctrl_flush_ack_o)
    );

    // ========== Helpers ==========
    function automatic logic local_ref(input neo_phys_ref_t p);
        return p.valid && p.file == NEO_REGFILE_GPR && p.index[8:7] == 2'(CLUSTER_ID) && p.index != 0; //x0 not here
    endfunction

    function automatic logic reallocated(input neo_phys_ref_t p);
        logic hit;
        hit = 0;
        for (int a = 0; a < 8; a++) if(alloc_hit[a] && allocate_bits_i[a].index == p.index) hit = 1;
        return hit;
    endfunction

    function automatic logic current(input neo_phys_ref_t p);
        return local_ref(p) && allocated_q[p.index[6:0]] && version_q[p.index[6:0]] == p.version;
    endfunction

    always_comb begin
        for (int a = 0; a < 8; a++) alloc_hit[a] = allocate_valid_i[a] && local_ref(allocate_bits_i[a]);
    end

    // ========== Global Reads ==========
    //onehot row + bank, 不用大mux
    always_comb begin
        for (int r = 0; r < GR; r++) begin
            for (int i = 0; i < 16; i++) row_hit[r][i]  = read_ref_i[r].index[3:0] == 4'(i);
            for (int b = 0; b < 8; b++)  bank_hit[r][b] = read_ref_i[r].index[6:4] == 3'(b);
        end
    end

    always_comb begin
        for (int r = 0; r < GR; r++)
            for (int b = 0; b < 8; b++) begin
                bank_data[r][b] = '0;
                for (int i = 0; i < 16; i++) bank_data[r][b] |= values_q[b*16+i] & {64{row_hit[r][i]}};
            end
    end

    always_comb begin
        for (int r = 0; r < GR; r++) begin
            read_data_o[r] = '0;
            for (int b = 0; b < 8; b++) read_data_o[r] |= bank_data[r][b] & {64{bank_hit[r][b]}};
        end
    end

    // A live reader's source is always the register's current allocation (a register is freed only after every
    // reader of it retired), so readiness alone answers; a killed reader may see anything and is dropped anyway.
    always_comb begin
        for (int r = 0; r < GR; r++) read_hit_o[r] = local_ref(read_ref_i[r]) && ready_q[read_ref_i[r].index[6:0]];
    end

    // ========== Probes ==========
    always_comb begin
        for (int p = 0; p < 16; p++) begin
            if(local_ref(probe_i[p]))
                probe_ready_o[p] = current(probe_i[p]) && ready_q[probe_i[p].index[6:0]] && !reallocated(probe_i[p]);
            else
                probe_ready_o[p] = is_zero(probe_i[p]);
        end
    end

    // ========== Writes ==========
    always_comb begin
        for (int w = 0; w < NWP; w++)
            write_kill[w] = write_bits_i[w].status == NEO_STATUS_CANCELED ||
                killed(write_bits_i[w].id.arch, ctrl_flush_i[write_bits_i[w].id.arch.hart],
                       ctrl_flush_valid_i[write_bits_i[w].id.arch.hart]);
    end

    always_comb begin
        for (int w = 0; w < NWP; w++) begin
            write_stale[w] = !current(write_bits_i[w].dst) || reallocated(write_bits_i[w].dst);
            write_bad[w]   = write_bits_i[w].status != NEO_STATUS_OK || write_bits_i[w].byte_enable != 32'hff;
        end
    end

    always_comb begin
        for (int w = 0; w < NWP; w++) begin
            if(write_kill[w])       write_status_o[w] = NEO_STATUS_CANCELED;
            else if(write_stale[w]) write_status_o[w] = NEO_STATUS_STALE;
            else if(write_bad[w])   write_status_o[w] = NEO_STATUS_FAULT;
            else                    write_status_o[w] = NEO_STATUS_OK;
        end
    end

    always_comb begin
        for (int w = 0; w < NWP; w++)
            write_wake_o[w] = write_valid_i[w] && write_bits_i[w].status == NEO_STATUS_OK && !write_bits_i[w].fault.valid &&
                write_bits_i[w].byte_enable == 32'hff && current(write_bits_i[w].dst);
    end

    always_comb begin
        for (int w = 0; w < NWP; w++)
            write_ok[w] = write_valid_i[w] && write_status_o[w] == NEO_STATUS_OK && !is_zero(write_bits_i[w].dst);
    end

    // ========== Vector Reads (2 of 6 bank ports) ==========
    always_comb begin
        int taken;
        int b;
        taken = 0; //max 2
        for (int i = 0; i < 6; i++) grant[i] = 0;
        for (int off = 0; off < 6; off++) begin
            b = (int'(bank_rr_q) + off) % 6;
            if(bank_valid_i[b[2:0]] && space[b[2:0]] && init_done_o && taken < 2) begin
                grant[b[2:0]] = 1;
                taken++;
            end
        end
    end

    always_comb begin
        for (int b = 0; b < 6; b++) begin
            bank_ready_o[b] = grant[b];
            push[b]         = grant[b];
        end
    end

    //start after the last granted one
    always_comb begin
        bank_rr_d = bank_rr_q;
        for (int b = 0; b < 6; b++) if(grant[b]) bank_rr_d = 3'((b + 1) % 6);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) bank_rr_q <= 0;
        else        bank_rr_q <= bank_rr_d;
    end

    always_comb begin
        for (int b = 0; b < 6; b++)
            bank_kill[b] = killed(bank_bits_i[b].id.arch, ctrl_flush_i[bank_bits_i[b].id.arch.hart],
                                  ctrl_flush_valid_i[bank_bits_i[b].id.arch.hart]);
    end

    always_comb begin
        for (int b = 0; b < 6; b++) begin
            bank_stale[b] = !current(bank_bits_i[b].physical) || reallocated(bank_bits_i[b].physical);
            bank_wait[b]  = !ready_q[bank_bits_i[b].physical.index[6:0]];
        end
    end

    //x0 reads 0, always ok
    always_comb begin
        for (int b = 0; b < 6; b++) begin
            answer[b]          = '0;
            answer[b].tag      = bank_bits_i[b].tag;
            answer[b].physical = bank_bits_i[b].physical;
            if(bank_kill[b])                          answer[b].status = NEO_STATUS_CANCELED;
            else if(is_zero(bank_bits_i[b].physical)) answer[b].status = NEO_STATUS_OK;
            else if(bank_stale[b])                    answer[b].status = NEO_STATUS_STALE;
            else if(bank_wait[b])                     answer[b].status = NEO_STATUS_RETRY;
            else begin
                answer[b].status     = NEO_STATUS_OK;
                answer[b].data[63:0] = values_q[bank_bits_i[b].physical.index[6:0]];
            end
        end
    end

    for (genvar b = 0; b < 6; b++) begin : g_bank
        neo_rv_fifo #(
            .WIDTH (RW + 2),
            .DEPTH (2)
        ) u_fifo (
            .clk_i,
            .rst_ni,
            .push_valid_i (push[b]),
            .push_ready_o (), //not use, space[] is enough
            .push_bits_i  ({bank_bits_i[b].id.arch.hart, answer[b]}),
            .pop_valid_o  (pop_valid[b]),
            .pop_ready_i  (bank_response_ready_i[b]),
            .pop_bits_o   (fifo_bits[b]),
            .count_o      (fifo_count[b])
        );
        // room for this cycle's grant even if nothing leaves
        assign space[b]                 = fifo_count[b] < 2;
        assign bank_response_valid_o[b] = pop_valid[b];
        assign bank_response_bits_o[b]  = (pop_valid[b])? neo_rf_read_rsp_t'(fifo_bits[b][RW-1:0]) : '0;
    end

    // ========== Boot ==========
    // Match pool/RAT boot mappings: local entries 0..31, version 1, value 0 (eight per edge).
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)              boot_done_q <= 0;
        else if(boot_row_q == 3) boot_done_q <= 1; //4 rows x 8 = 32
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                              boot_row_q <= 0;
        else if(!boot_done_q && boot_row_q != 3) boot_row_q <= boot_row_q + 1'b1;
    end

    // ========== Allocated / Ready ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) allocated_q <= '0;
        else begin
            for (int b = 0; b < 8; b++) if(!boot_done_q) allocated_q[{boot_row_q, 3'(b)}]           <= 1;
            for (int a = 0; a < 8; a++) if(alloc_hit[a]) allocated_q[allocate_bits_i[a].index[6:0]] <= 1;
        end
    end

    //allocate is last, it wins
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ready_q <= '0;
        else begin
            for (int b = 0; b < 8; b++)   if(!boot_done_q) ready_q[{boot_row_q, 3'(b)}]           <= 1;
            for (int w = 0; w < NWP; w++) if(write_ok[w])  ready_q[write_bits_i[w].dst.index[6:0]] <= 1;
            for (int a = 0; a < 8; a++)   if(alloc_hit[a]) ready_q[allocate_bits_i[a].index[6:0]] <= 0;
        end
    end

    // ========== Value / Version ==========
    //no reset, boot writes the first 32
    always_ff @(posedge clk_i) begin
        for (int b = 0; b < 8; b++)   if(!boot_done_q) values_q[{boot_row_q, 3'(b)}]           <= 64'b0;
        for (int w = 0; w < NWP; w++) if(write_ok[w])  values_q[write_bits_i[w].dst.index[6:0]] <= write_bits_i[w].data[63:0];
    end

    always_ff @(posedge clk_i) begin
        for (int b = 0; b < 8; b++) if(!boot_done_q) version_q[{boot_row_q, 3'(b)}]           <= 16'd1;
        for (int a = 0; a < 8; a++) if(alloc_hit[a]) version_q[allocate_bits_i[a].index[6:0]] <= allocate_bits_i[a].version;
    end

    // ========== Quiesce ==========
    always_comb begin
        ctrl_quiescent_o = ctrl_quiesce_req_i;
        for (int b = 0; b < 6; b++)   if(pop_valid[b])     ctrl_quiescent_o[fifo_bits[b][RW+:2]]           = 0;
        for (int b = 0; b < 6; b++)   if(bank_valid_i[b])  ctrl_quiescent_o[bank_bits_i[b].id.arch.hart]   = 0;
        for (int w = 0; w < NWP; w++) if(write_valid_i[w]) ctrl_quiescent_o[write_bits_i[w].id.arch.hart]  = 0;
    end
`ifndef SYNTHESIS
    initial assert (CLUSTER_ID >= 0 && CLUSTER_ID < 4);
    for (genvar b = 0; b < 6; b++) begin : g_check_space
        assert
            property (@(posedge clk_i) disable iff (!rst_ni) push[b] |-> g_bank[b].u_fifo.push_ready_o);
    end
`endif

endmodule
