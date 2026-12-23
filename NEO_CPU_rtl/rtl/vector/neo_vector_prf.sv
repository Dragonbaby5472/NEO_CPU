// =====================================================================
// File        : neo_vector_prf.sv
// Author      : Neo Tsai
// Description : Eight banks per file. FPR banks expose two row reads/one byte-masked
//               write; VR banks expose one row read/one byte-masked write. Same-row
//               R/W serializes. Registered addresses, registered bank data, credited
//               response queue: 3 cycles. FLUSH_DEAD_ONLY: a flush waits only for
//               killed accesses of its hart (in flight or offered) and for a held
//               response of the hart (offered and not taken: it stays immutable until
//               consumed); surviving reads and writes keep flowing, so a long older FP
//               operation cannot hold the acknowledgment. A late killed response is
//               dropped by its requester's tag.
// Interface   : RF read x8 / response x8, result write x4 / write ack x4, allocate x8
//               (version update).
// Note        : boot 16 cycle把每個row寫成allocated + valid
// =====================================================================
module neo_vector_prf #(
    parameter bit FLUSH_DEAD_ONLY = 1
) (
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

    // ========== Read / Response ==========
    input  logic                                         read_valid_i[0:7],
    input  neo_contract_types_pkg::neo_rf_read_req_t     read_bits_i[0:7],
    output logic                                         read_ready_o[0:7],
    output logic                                         response_valid_o[0:7],
    output neo_contract_types_pkg::neo_rf_read_rsp_t     response_bits_o[0:7],
    input  logic                                         response_ready_i[0:7],
    // ========== Write / Ack ==========
    input  logic                                         write_valid_i[0:3],
    input  neo_contract_types_pkg::neo_result_t          write_bits_i[0:3],
    output logic                                         write_ready_o[0:3],
    output logic                                         written_valid_o[0:3],
    output neo_contract_types_pkg::neo_write_ack_t       written_bits_o[0:3],
    input  logic                                         written_ready_i[0:3],
    // ========== Allocate ==========
    input  logic                                         allocate_valid_i[0:7],
    input  neo_contract_types_pkg::neo_phys_ref_t        allocate_bits_i[0:7]
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int RW = $bits(neo_rf_read_rsp_t);

    // file index : 0 = FPR, 1 = VR. 8 banks each, bank = index[2:0]
    // ========== Boot / Live ==========
    logic                 control_init;
    logic                 boot_done_q;
    logic [3:0]           boot_q;
    logic [5:0]           live_q[0:NEO_HARTS-1];
    logic [5:0]           live_d[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] asking;           // request on a port now
    logic [NEO_HARTS-1:0] asking_dead;      // ... and it is flushed
    logic [NEO_HARTS-1:0] inside_dead;      // flushed one in the pipe / answer not taken
    logic [NEO_HARTS-1:0] blocked;
    // ========== Write Grant ==========
    logic                 write_try[0:3];
    neo_status_t          wstatus[0:3];
    logic                 wgrant[0:3];
    logic [1:0]           write_rr_q[0:1][0:7];
    logic [2:0]           wcredit_q[0:3];
    logic                 write_live_q[0:3];
    neo_result_t          write_q[0:3];
    neo_status_t          write_status_q[0:3];
    logic                 writer_current[0:3];
    neo_status_t          commit_status[0:3];
    neo_write_ack_t       ack[0:3];
    logic                 wspace[0:3];
    // ========== Read Grant ==========
    logic                 read_try[0:7];
    logic                 collision[0:7];   // same row written now
    neo_status_t          rstatus[0:7];
    logic                 rgrant[0:7];
    logic [2:0]           rbank[0:7];
    logic                 rport[0:7];
    logic [2:0]           read_rr_q[0:1][0:7];
    logic [2:0]           rcredit_q[0:7];
    // ========== Read Pipe ==========
    logic                 read_live_q[0:7];
    neo_rf_read_req_t     read_q[0:7];
    neo_status_t          read_status_q[0:7];
    logic [2:0]           read_bank_q[0:7];
    logic                 read_port_q[0:7];
    neo_status_t          capture_status[0:7];
    logic                 captured_live_q[0:7];
    neo_rf_read_rsp_t     captured_q[0:7];
    neo_arch_id_t         captured_id_q[0:7];
    logic [2:0]           bank_q[0:7];
    logic                 port_q[0:7];
    neo_rf_read_rsp_t     pushed[0:7];
    logic                 rspace[0:7];
    logic [RW+1:0]        response_fifo[0:7];
    // ========== Bank ==========
    neo_status_t          fmeta[0:7][0:1];
    neo_status_t          vmeta[0:7];
    logic                 fwriter_current[0:7];
    logic                 vwriter_current[0:7];
    logic [1:0]           fread_q[0:7];
    logic [5:0]           frow_q[0:7][0:1];
    logic [15:0]          fexpected_q[0:7][0:1];
    logic [63:0]          fbank_q[0:7][0:1];
    logic                 vread_q[0:7];
    logic [4:0]           vrow_q[0:7];
    logic [15:0]          vexpected_q[0:7];
    logic [255:0]         vbank_q[0:7];

    // ========== Helpers ==========
    function automatic logic supported(input neo_phys_ref_t p);
        return p.valid && (p.file == NEO_REGFILE_FPR || (p.file == NEO_REGFILE_VR && !p.index[8]));
    endfunction

    // someone allocates the same register now
    function automatic logic reallocated(input neo_phys_ref_t p);
        logic hit;
        hit = 0;
        for (int a = 0; a < 8; a++)
            if(allocate_valid_i[a] && supported(allocate_bits_i[a])
                && allocate_bits_i[a].file == p.file && allocate_bits_i[a].index == p.index)
                hit = 1;
        return hit;
    endfunction

    function automatic logic dead(input neo_arch_id_t id);
        return killed(id, ctrl_flush_i[id.hart], ctrl_flush_valid_i[id.hart]);
    endfunction

    function automatic neo_status_t admission_write(input neo_result_t x);
        if(dead(x.id.arch) || x.status == NEO_STATUS_CANCELED) return NEO_STATUS_CANCELED;
        if(!supported(x.dst) || reallocated(x.dst))            return NEO_STATUS_STALE;
        return NEO_STATUS_OK;
    endfunction

    function automatic logic [7:0] pick8(input logic [7:0] requests, input logic [2:0] start); //rr pick one-hot
        logic [7:0] upper;
        logic [7:0] eligible;
        upper    = requests & (8'hff << start);
        eligible = (|upper)? upper : requests;
        return eligible & (~eligible + 8'd1);
    endfunction

    function automatic logic [3:0] pick4(input logic [3:0] requests, input logic [1:0] start);
        logic [3:0] upper;
        logic [3:0] eligible;
        upper    = requests & (4'hf << start);
        eligible = (|upper)? upper : requests;
        return eligible & (~eligible + 4'd1);
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o (control_init)
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );

    // boot : write 0 to the 16 architectural rows of every bank
    assign init_done_o = control_init && boot_done_q;

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)            boot_done_q <= 0;
        else if(boot_q == 15) boot_done_q <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                            boot_q <= 0;
        else if(!boot_done_q && boot_q != 15) boot_q <= boot_q + 1'b1;
    end

    // ========== Write Grant ==========
    // bad one needs no bank, taken at once and only acked
    always_comb begin
        for (int w = 0; w < 4; w++) begin
            wstatus[w]   = admission_write(write_bits_i[w]);
            write_try[w] = init_done_o && write_valid_i[w] && wcredit_q[w] < 4;
        end
    end

    always_comb begin
        logic [3:0] requests;
        logic [3:0] selected;
        for (int w = 0; w < 4; w++) wgrant[w] = write_try[w] && wstatus[w] != NEO_STATUS_OK;
        for (int file_id = 0; file_id < 2; file_id++)
            for (int bank = 0; bank < 8; bank++) begin
                for (int w = 0; w < 4; w++)
                    requests[w] = write_try[w] && wstatus[w] == NEO_STATUS_OK &&
                        write_bits_i[w].dst.file == (file_id == 0 ? NEO_REGFILE_FPR : NEO_REGFILE_VR) &&
                        write_bits_i[w].dst.index[2:0] == 3'(bank);
                selected = pick4(requests, write_rr_q[file_id][bank]);
                for (int w = 0; w < 4; w++) wgrant[w] |= selected[w];
            end
    end

    always_comb begin
        for (int w = 0; w < 4; w++) write_ready_o[w] = wgrant[w];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < 2; f++)
                for (int b = 0; b < 8; b++) write_rr_q[f][b] <= 0;
        else
            for (int w = 0; w < 4; w++)
                if(wgrant[w] && wstatus[w] == NEO_STATUS_OK)
                    write_rr_q[write_bits_i[w].dst.file==NEO_REGFILE_VR][write_bits_i[w].dst.index[2:0]] <= 2'(w + 1);
    end

    // credit : ack fifo has 4 places
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int w = 0; w < 4; w++) wcredit_q[w] <= 0;
        else
            for (int w = 0; w < 4; w++) begin
                if(wgrant[w] && !(written_valid_o[w] && written_ready_i[w]))      wcredit_q[w] <= wcredit_q[w] + 1'b1;
                else if(!wgrant[w] && written_valid_o[w] && written_ready_i[w]) wcredit_q[w] <= wcredit_q[w] - 1'b1;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int w = 0; w < 4; w++) write_live_q[w] <= 0;
        else
            for (int w = 0; w < 4; w++) write_live_q[w] <= wgrant[w];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int w = 0; w < 4; w++) begin
                write_q[w]        <= '0;
                write_status_q[w] <= NEO_STATUS_OK;
            end
        else
            for (int w = 0; w < 4; w++)
                if(wgrant[w]) begin
                    write_q[w]        <= write_bits_i[w];
                    write_status_q[w] <= wstatus[w];
                end
    end

    // ========== Write Commit ==========
    // check again in the write cycle : flush, version, whole FPR
    always_comb begin
        for (int w = 0; w < 4; w++)
            writer_current[w] = (write_q[w].dst.file == NEO_REGFILE_FPR)? fwriter_current[write_q[w].dst.index[2:0]] :
                vwriter_current[write_q[w].dst.index[2:0]];
    end

    always_comb begin
        for (int w = 0; w < 4; w++) begin
            commit_status[w] = write_status_q[w];
            if(write_live_q[w] && write_status_q[w] == NEO_STATUS_OK) begin
                commit_status[w] = admission_write(write_q[w]);
                if(commit_status[w] == NEO_STATUS_OK) begin
                    if(!writer_current[w]) commit_status[w] = NEO_STATUS_STALE;
                    else if(write_q[w].status != NEO_STATUS_OK || write_q[w].fault.valid ||
                            (write_q[w].dst.file == NEO_REGFILE_FPR && write_q[w].byte_enable != 32'hff))
                        commit_status[w] = NEO_STATUS_FAULT;
                end
            end
        end
    end

    always_comb begin
        for (int w = 0; w < 4; w++) begin
            ack[w]        = '0;
            ack[w].id     = write_q[w].id;
            ack[w].dst    = write_q[w].dst;
            ack[w].status = commit_status[w];
        end
    end

    // ========== Read Grant ==========
    always_comb begin
        for (int r = 0; r < 8; r++) begin
            read_try[r] = init_done_o && read_valid_i[r] && rcredit_q[r] < 4;
            if(dead(read_bits_i[r].id.arch)) rstatus[r] = NEO_STATUS_CANCELED;
            else if(!supported(read_bits_i[r].physical) || reallocated(read_bits_i[r].physical))
                rstatus[r] = NEO_STATUS_STALE;
            else rstatus[r] = NEO_STATUS_OK;
        end
    end

    // array不能同時讀寫同一個row, version不管
    always_comb begin
        for (int r = 0; r < 8; r++) begin
            collision[r] = 0;
            for (int w = 0; w < 4; w++)
                if(wgrant[w] && wstatus[w] == NEO_STATUS_OK && write_bits_i[w].dst.file == read_bits_i[r].physical.file
                    && write_bits_i[w].dst.index == read_bits_i[r].physical.index)
                    collision[r] = 1;
        end
    end

    // FPR bank has two read ports, VR bank has one
    always_comb begin
        logic [7:0] requests;
        logic [7:0] first;
        logic [7:0] second;
        for (int r = 0; r < 8; r++) begin
            rgrant[r] = read_try[r] && rstatus[r] != NEO_STATUS_OK;
            rbank[r]  = 0;
            rport[r]  = 0;
        end
        for (int file_id = 0; file_id < 2; file_id++)
            for (int bank = 0; bank < 8; bank++) begin
                for (int r = 0; r < 8; r++)
                    requests[r] = read_try[r] && rstatus[r] == NEO_STATUS_OK && !collision[r] &&
                        read_bits_i[r].physical.file == (file_id == 0 ? NEO_REGFILE_FPR : NEO_REGFILE_VR) &&
                        read_bits_i[r].physical.index[2:0] == 3'(bank);
                first  = pick8(requests, read_rr_q[file_id][bank]);
                second = (file_id == 0)? pick8(requests & ~first, read_rr_q[file_id][bank]) : 8'b0;
                for (int r = 0; r < 8; r++)
                    if(first[r] || second[r]) begin
                        rgrant[r] = 1;
                        rbank[r]  = 3'(bank);
                        rport[r]  = second[r];
                    end
            end
    end

    always_comb begin
        for (int r = 0; r < 8; r++) read_ready_o[r] = rgrant[r];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < 2; f++)
                for (int b = 0; b < 8; b++) read_rr_q[f][b] <= 0;
        else
            for (int r = 0; r < 8; r++)
                if(rgrant[r] && rstatus[r] == NEO_STATUS_OK)
                    read_rr_q[read_bits_i[r].physical.file==NEO_REGFILE_VR][rbank[r]] <= 3'(r + 1);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 8; r++) rcredit_q[r] <= 0;
        else
            for (int r = 0; r < 8; r++) begin
                if(rgrant[r] && !(response_valid_o[r] && response_ready_i[r]))      rcredit_q[r] <= rcredit_q[r] + 1'b1;
                else if(!rgrant[r] && response_valid_o[r] && response_ready_i[r]) rcredit_q[r] <= rcredit_q[r] - 1'b1;
            end
    end

    // ========== Read Pipe ==========
    // grant -> read array / check version -> captured -> fifo
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 8; r++) begin
                read_live_q[r]     <= 0;
                captured_live_q[r] <= 0;
            end
        else
            for (int r = 0; r < 8; r++) begin
                read_live_q[r]     <= rgrant[r];
                captured_live_q[r] <= read_live_q[r];
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 8; r++) begin
                read_q[r]        <= '0;
                read_status_q[r] <= NEO_STATUS_OK;
                read_bank_q[r]   <= 0;
                read_port_q[r]   <= 0;
            end
        else
            for (int r = 0; r < 8; r++)
                if(rgrant[r]) begin
                    read_q[r]        <= read_bits_i[r];
                    read_status_q[r] <= rstatus[r];
                    read_bank_q[r]   <= rbank[r];
                    read_port_q[r]   <= rport[r];
                end
    end

    always_comb begin
        for (int r = 0; r < 8; r++) begin
            if(dead(read_q[r].id.arch))                              capture_status[r] = NEO_STATUS_CANCELED;
            else if(read_status_q[r] != NEO_STATUS_OK)               capture_status[r] = read_status_q[r];
            else if(read_q[r].physical.file == NEO_REGFILE_FPR) capture_status[r] = fmeta[read_bank_q[r]][read_port_q[r]];
            else                                                     capture_status[r] = vmeta[read_bank_q[r]];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 8; r++) begin
                captured_q[r]    <= '0;
                captured_id_q[r] <= '0;
                bank_q[r]        <= 0;
                port_q[r]        <= 0;
            end
        else
            for (int r = 0; r < 8; r++)
                if(read_live_q[r]) begin
                    captured_q[r]          <= '0;
                    captured_q[r].tag      <= read_q[r].tag;
                    captured_q[r].physical <= read_q[r].physical;
                    captured_q[r].status   <= capture_status[r];
                    captured_id_q[r]       <= read_q[r].id.arch;
                    bank_q[r]              <= read_bank_q[r];
                    port_q[r]              <= read_port_q[r];
                end
    end

    always_comb begin
        for (int r = 0; r < 8; r++) begin
            pushed[r] = captured_q[r];
            if(dead(captured_id_q[r])) pushed[r].status = NEO_STATUS_CANCELED;
            if(pushed[r].status != NEO_STATUS_OK) pushed[r].data = 0;
            else if(pushed[r].physical.file == NEO_REGFILE_FPR)
                pushed[r].data = {192'b0, fbank_q[bank_q[r]][port_q[r]]};
            else pushed[r].data = vbank_q[bank_q[r]];
        end
    end

    for (genvar r = 0; r < 8; r++) begin : g_read
        neo_rv_fifo #(
            .WIDTH (RW + 2),
            .DEPTH (4)
        ) fifo (
            .clk_i,
            .rst_ni,
            .push_valid_i (captured_live_q[r]),
            .push_ready_o (rspace[r]),
            .push_bits_i  ({captured_id_q[r].hart, pushed[r]}),
            .pop_valid_o  (response_valid_o[r]),
            .pop_ready_i  (response_ready_i[r]),
            .pop_bits_o   (response_fifo[r]),
            .count_o      ()
        );

        assign response_bits_o[r] = neo_rf_read_rsp_t'(response_fifo[r][RW-1:0]);
`ifndef SYNTHESIS
        assert property (@(posedge clk_i) disable iff (!rst_ni) captured_live_q[r] |-> rspace[r]);
`endif
    end

    for (genvar w = 0; w < 4; w++) begin : g_write
        neo_rv_fifo #(
            .WIDTH ($bits(neo_write_ack_t)),
            .DEPTH (4)
        ) fifo (
            .clk_i,
            .rst_ni,
            .push_valid_i (write_live_q[w]),
            .push_ready_o (wspace[w]),
            .push_bits_i  (ack[w]),
            .pop_valid_o  (written_valid_o[w]),
            .pop_ready_i  (written_ready_i[w]),
            .pop_bits_o   (written_bits_o[w]),
            .count_o      ()
        );
`ifndef SYNTHESIS
        assert property (@(posedge clk_i) disable iff (!rst_ni) write_live_q[w] |-> wspace[w]);
`endif
    end

    // ========== Banks ==========
    for (genvar b = 0; b < 8; b++) begin : g_bank
        // write port
        logic [3:0]   selected_f;
        logic [3:0]   selected_v;
        logic         fw;
        logic         vw;
        logic [5:0]   fa;
        logic [4:0]   va;
        logic [63:0]  fd;
        logic [255:0] vd;
        logic [7:0]   fm;
        logic [31:0]  vm;
        logic [15:0]  fwriter_version;
        logic [15:0]  vwriter_version;
        // row state
        logic [7:0]   alloc_f;
        logic [7:0]   alloc_v;
        logic [63:0]  fallocated_q;
        logic [31:0]  vallocated_q;
        logic [15:0]  fversion_q[0:63];
        logic [15:0]  vversion_q[0:31];
        logic [7:0]   fvalid_q[0:63];
        logic [31:0]  vvalid_q[0:31];

        // ----- write port -----
        always_comb begin
            for (int w = 0; w < 4; w++) begin
                selected_f[w] = boot_done_q && write_live_q[w] && write_status_q[w] == NEO_STATUS_OK &&
                    write_q[w].dst.index[2:0] == 3'(b) && write_q[w].dst.file == NEO_REGFILE_FPR;
                selected_v[w] = boot_done_q && write_live_q[w] && write_status_q[w] == NEO_STATUS_OK &&
                    write_q[w].dst.index[2:0] == 3'(b) && write_q[w].dst.file == NEO_REGFILE_VR;
            end
        end

        // address / data do not wait for commit_status, only the write enable does
        always_comb begin
            fa              = 0;
            fd              = 0;
            fm              = 0;
            fwriter_version = 0;
            for (int w = 0; w < 4; w++)
                if(selected_f[w]) begin
                    fa              |= write_q[w].dst.index[8:3];
                    fd              |= write_q[w].data[63:0];
                    fm              |= write_q[w].byte_enable[7:0];
                    fwriter_version |= write_q[w].dst.version;
                end
            if(!boot_done_q) begin
                fa = {boot_q[3:2], 2'b0, boot_q[1:0]};
                fm = '1;
            end
        end

        always_comb begin
            va              = 0;
            vd              = 0;
            vm              = 0;
            vwriter_version = 0;
            for (int w = 0; w < 4; w++)
                if(selected_v[w]) begin
                    va              |= write_q[w].dst.index[7:3];
                    vd              |= write_q[w].data;
                    vm              |= write_q[w].byte_enable;
                    vwriter_version |= write_q[w].dst.version;
                end
            if(!boot_done_q) begin
                va = {boot_q[3:2], 1'b0, boot_q[1:0]};
                vm = '1;
            end
        end

        assign fwriter_current[b] = fallocated_q[fa] && fversion_q[fa] == fwriter_version;
        assign vwriter_current[b] = vallocated_q[va] && vversion_q[va] == vwriter_version;

        //boot時一直寫
        always_comb begin
            fw = !boot_done_q;
            vw = !boot_done_q;
            for (int w = 0; w < 4; w++) begin
                if(selected_f[w] && commit_status[w] == NEO_STATUS_OK) fw = 1;
                if(selected_v[w] && commit_status[w] == NEO_STATUS_OK) vw = 1;
            end
        end

        // ----- read port -----
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                fread_q[b] <= 0;
                vread_q[b] <= 0;
            end
            else begin
                fread_q[b] <= 0;
                vread_q[b] <= 0;
                for (int r = 0; r < 8; r++)
                    if(rgrant[r] && rstatus[r] == NEO_STATUS_OK && rbank[r] == 3'(b)) begin
                        if(read_bits_i[r].physical.file == NEO_REGFILE_FPR) fread_q[b][rport[r]] <= 1;
                        else                                                vread_q[b] <= 1;
                    end
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)
                for (int p = 0; p < 2; p++) begin
                    frow_q[b][p]      <= 0;
                    fexpected_q[b][p] <= 0;
                end
            else
                for (int r = 0; r < 8; r++)
                    if(rgrant[r] && rstatus[r] == NEO_STATUS_OK && rbank[r] == 3'(b) &&
                       read_bits_i[r].physical.file == NEO_REGFILE_FPR) begin
                        frow_q[b][rport[r]]      <= read_bits_i[r].physical.index[8:3];
                        fexpected_q[b][rport[r]] <= read_bits_i[r].physical.version;
                    end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                vrow_q[b]      <= 0;
                vexpected_q[b] <= 0;
            end
            else
                for (int r = 0; r < 8; r++)
                    if(rgrant[r] && rstatus[r] == NEO_STATUS_OK && rbank[r] == 3'(b) &&
                       read_bits_i[r].physical.file != NEO_REGFILE_FPR) begin
                        vrow_q[b]      <= read_bits_i[r].physical.index[7:3];
                        vexpected_q[b] <= read_bits_i[r].physical.version;
                    end
        end

        // ----- read check -----
        // STALE : old version, RETRY : not written yet
        for (genvar p = 0; p < 2; p++) begin : g_fmeta
            always_comb begin
                neo_phys_ref_t ref_;
                ref_       = '0;
                ref_.valid = 1;
                ref_.file  = NEO_REGFILE_FPR;
                ref_.index = {frow_q[b][p], 3'(b)};
                if(reallocated(ref_) || !fallocated_q[frow_q[b][p]] || fversion_q[frow_q[b][p]] != fexpected_q[b][p])
                    fmeta[b][p] = NEO_STATUS_STALE;
                else if(!(&fvalid_q[frow_q[b][p]])) fmeta[b][p] = NEO_STATUS_RETRY;
                else                                fmeta[b][p] = NEO_STATUS_OK;
            end
        end

        always_comb begin
            neo_phys_ref_t ref_;
            ref_       = '0;
            ref_.valid = 1;
            ref_.file  = NEO_REGFILE_VR;
            ref_.index = {1'b0, vrow_q[b], 3'(b)};
            if(reallocated(ref_) || !vallocated_q[vrow_q[b]] || vversion_q[vrow_q[b]] != vexpected_q[b])
                vmeta[b] = NEO_STATUS_STALE;
            else if(!(&vvalid_q[vrow_q[b]])) vmeta[b] = NEO_STATUS_RETRY;
            else                             vmeta[b] = NEO_STATUS_OK;
        end

        // ----- arrays -----
        //FPR兩份copy給兩個read port
        for (genvar p = 0; p < 2; p++) begin : g_fpr_copy
            neo_vector_prf_array #(
                .WORDS (64),
                .WIDTH (64)
            ) array_ (
                .clk_i,
                .rst_ni,
                .read_i  (fread_q[b][p]),
                .write_i (fw),
                .raddr_i (frow_q[b][p]),
                .waddr_i (fa),
                .data_i  (fd),
                .mask_i  (fm),
                .data_o  (fbank_q[b][p])
            );
        end

        neo_vector_prf_array array_ (
            .clk_i,
            .rst_ni,
            .read_i  (vread_q[b]),
            .write_i (vw),
            .raddr_i (vrow_q[b]),
            .waddr_i (va),
            .data_i  (vd),
            .mask_i  (vm),
            .data_o  (vbank_q[b])
        );
`ifndef SYNTHESIS
        assert property (@(posedge clk_i) $onehot0(selected_f) && $onehot0(selected_v));
`endif

        // ----- row state -----
        always_comb begin
            for (int a = 0; a < 8; a++) begin
                alloc_f[a] = boot_done_q && allocate_valid_i[a] && supported(allocate_bits_i[a]) &&
                    allocate_bits_i[a].index[2:0] == 3'(b) && allocate_bits_i[a].file == NEO_REGFILE_FPR;
                alloc_v[a] = boot_done_q && allocate_valid_i[a] && supported(allocate_bits_i[a]) &&
                    allocate_bits_i[a].index[2:0] == 3'(b) && allocate_bits_i[a].file != NEO_REGFILE_FPR;
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) fallocated_q <= 0;
            else begin
                if(!boot_done_q) fallocated_q[fa] <= 1;
                for (int a = 0; a < 8; a++) if(alloc_f[a]) fallocated_q[allocate_bits_i[a].index[8:3]] <= 1;
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) vallocated_q <= 0;
            else begin
                if(!boot_done_q) vallocated_q[va] <= 1;
                for (int a = 0; a < 8; a++) if(alloc_v[a]) vallocated_q[allocate_bits_i[a].index[7:3]] <= 1;
            end
        end

        // version / valid沒有reset, boot會寫
        always_ff @(posedge clk_i) begin
            if(rst_ni && !boot_done_q) fversion_q[fa] <= 1;
            for (int a = 0; a < 8; a++)
                if(rst_ni && alloc_f[a]) fversion_q[allocate_bits_i[a].index[8:3]] <= allocate_bits_i[a].version;
        end

        always_ff @(posedge clk_i) begin
            if(rst_ni && !boot_done_q) vversion_q[va] <= 1;
            for (int a = 0; a < 8; a++)
                if(rst_ni && alloc_v[a]) vversion_q[allocate_bits_i[a].index[7:3]] <= allocate_bits_i[a].version;
        end

        // allocate clears it, wins over the write
        always_ff @(posedge clk_i) begin
            if(rst_ni && !boot_done_q) fvalid_q[fa] <= '1;
            else if(rst_ni && fw)      fvalid_q[fa] <= fvalid_q[fa] | fm;
            for (int a = 0; a < 8; a++) if(rst_ni && alloc_f[a]) fvalid_q[allocate_bits_i[a].index[8:3]] <= 0;
        end

        always_ff @(posedge clk_i) begin
            if(rst_ni && !boot_done_q) vvalid_q[va] <= '1;
            else if(rst_ni && vw)      vvalid_q[va] <= vvalid_q[va] | vm;
            for (int a = 0; a < 8; a++) if(rst_ni && alloc_v[a]) vvalid_q[allocate_bits_i[a].index[7:3]] <= 0;
        end
    end

    // ========== Live Count ==========
    always_comb begin
        int delta;
        for (int h = 0; h < NEO_HARTS; h++) begin
            delta = 0;
            for (int r = 0; r < 8; r++) begin
                if(rgrant[r] && read_bits_i[r].id.arch.hart == 2'(h))                              delta++;
                if(response_valid_o[r] && response_ready_i[r] && response_fifo[r][RW+:2] == 2'(h)) delta--;
            end
            for (int w = 0; w < 4; w++) begin
                if(wgrant[w] && write_bits_i[w].id.arch.hart == 2'(h))                                       delta++;
                if(written_valid_o[w] && written_ready_i[w] && written_bits_o[w].id.arch.hart == 2'(h)) delta--;
            end
            live_d[h] = 6'(int'(live_q[h]) + delta);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) live_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) live_q[h] <= live_d[h];
    end

    // ========== Quiesce / Flush Block ==========
    always_comb begin
        asking      = 0;
        asking_dead = 0;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int r = 0; r < 8; r++)
                if(read_valid_i[r] && read_bits_i[r].id.arch.hart == 2'(h)) begin
                    asking[h] = 1;
                    if(killed(read_bits_i[r].id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h])) asking_dead[h] = 1;
                end
            for (int w = 0; w < 4; w++)
                if(write_valid_i[w] && write_bits_i[w].id.arch.hart == 2'(h)) begin
                    asking[h] = 1;
                    if(killed(write_bits_i[w].id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h])) asking_dead[h] = 1;
                end
        end
    end

    always_comb begin
        inside_dead = 0;
        for (int h = 0; h < NEO_HARTS; h++) begin
            for (int r = 0; r < 8; r++) begin
                if(read_live_q[r] && read_q[r].id.arch.hart == 2'(h) &&
                   killed(read_q[r].id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h]))                inside_dead[h] = 1;
                if(captured_live_q[r] && captured_id_q[r].hart == 2'(h) &&
                   killed(captured_id_q[r], ctrl_flush_i[h], ctrl_flush_valid_i[h]))                 inside_dead[h] = 1;
                if(response_valid_o[r] && !response_ready_i[r] && response_fifo[r][RW+:2] == 2'(h)) inside_dead[h] = 1;
            end
            for (int w = 0; w < 4; w++) begin
                if(write_live_q[w] && write_q[w].id.arch.hart == 2'(h) &&
                   killed(write_q[w].id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h])) inside_dead[h] = 1;
                if(written_valid_o[w] && !written_ready_i[w] && written_bits_o[w].id.arch.hart == 2'(h))
                    inside_dead[h] = 1;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(FLUSH_DEAD_ONLY) blocked[h] = asking_dead[h] || inside_dead[h];
            else                blocked[h] = asking[h] || live_q[h] != 0;
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && live_q[h] == 0 && !asking[h];
    end
`ifndef SYNTHESIS
    //同一個row不能同時allocate兩次
    for (genvar a = 0; a < 8; a++)
        for (genvar b = a + 1; b < 8; b++)
            assert property (@(posedge clk_i) disable iff (!rst_ni)
                !(allocate_valid_i[a] && allocate_valid_i[b] && supported(allocate_bits_i[a]) && supported(allocate_bits_i[b])
                  && allocate_bits_i[a].file == allocate_bits_i[b].file
                  && allocate_bits_i[a].index == allocate_bits_i[b].index));
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_vector_prf_checks.svh"
`endif
`endif

endmodule
