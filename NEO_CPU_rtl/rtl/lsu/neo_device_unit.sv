// =====================================================================
// File        : neo_device_unit.sv
// Author      : Neo Tsai
// Description : Device (non-cacheable I/O) accesses, strictly in order per hart.
//               * A Device Load takes one of 8 load slots, is reported PREPARED, and
//               waits for the ROB head. When the head names it, it waits for every
//               older Device store of the hart to finish and for the committed-store
//               buffer to drain (older normal stores become visible first), then
//               issues one AXI read through neo_axi_io_master and returns the extended
//               value (or an access fault) with the head response. Loads reach the
//               unit out of order, so the last free slot is kept for a load older than
//               all held ones.
//               * A Device Store arrives from the store queue already authorized
//               (irrevocable) and is queued (4 deep). Queued stores are written in
//               order, each after the committed-store buffer is empty; the store queue
//               has already reported them complete, so they keep draining after a
//               flush. An error response on a store is reported through machine_error;
//               store_drained remains low through B.
//               Contract difference: 8 load slots + 4 store entries per hart instead
//               of 4 candidate slots.
// Interface   : candidates per hart (device loads and authorized stores), PREPARED /
//               head / head done, device requests / responses, results, machine
//               errors, store_empty / store_drained.
// Note        : complete_valid_o is tied low; completion goes through
//               prepared / head done.
//               DS states 1 and 2 are not used.
//               The last free load slot is kept for a load older than every
//               held one.
// =====================================================================
module neo_device_unit (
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

    // ========== Candidate ==========
    input  logic                                         candidate_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_mem_op_t          candidate_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         candidate_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Prepared / Head ==========
    output logic                                         prepared_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_completion_t      prepared_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         prepared_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         head_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_req_t        head_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_done_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t        head_done_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         head_done_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Device Request / Response ==========
    output logic                                         request_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_device_req_t      request_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         request_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         response_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_data_rsp_t        response_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         response_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Result / Completion ==========
    output logic                                         result_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_result_t          result_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         result_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         complete_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_completion_t      complete_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         complete_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Store Empty / Error ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] store_empty_i,
    output logic                                         machine_error_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_machine_error_t   machine_error_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] store_drained_o
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int NL = 8;  //load slots per hart
    //active load : wait stores -> request -> response -> output
    localparam logic [2:0] DS_IDLE = 0, DS_WAIT = 3, DS_REQ = 4, DS_RSP = 5, DS_OUT = 6;
    //store寫出
    localparam logic [1:0] SW_IDLE = 0, SW_WAIT = 1, SW_REQ = 2, SW_RSP = 3;

    // ========== Load Slots ==========
    logic                 lv_q[0:NEO_HARTS-1][0:NL-1];
    logic [1:0]           lp_q[0:NEO_HARTS-1][0:NL-1];   //0 needs PREPARED, 1 waiting for head
    neo_mem_op_t          lo_q[0:NEO_HARTS-1][0:NL-1];
    logic [2:0]           ls_q[0:NEO_HARTS-1];           //state of the active load
    logic [2:0]           act_q[0:NEO_HARTS-1];          //active slot
    neo_mem_op_t          act_op[0:NEO_HARTS-1];
    logic [NL-1:0]        drop[0:NEO_HARTS-1];           //slot flushed

    // ========== Candidate ==========
    logic                 cand_load[0:NEO_HARTS-1];
    logic                 cand_kill[0:NEO_HARTS-1];
    logic [3:0]           free_n[0:NEO_HARTS-1];
    logic [2:0]           free_s[0:NEO_HARTS-1];
    logic                 oldest[0:NEO_HARTS-1];         //older than every held load
    logic                 take_load[0:NEO_HARTS-1];
    logic                 take_store[0:NEO_HARTS-1];

    // ========== Prepared / Head ==========
    logic                 prep_v[0:NEO_HARTS-1];
    logic [2:0]           prep_s[0:NEO_HARTS-1];
    logic                 report[0:NEO_HARTS-1];
    neo_completion_t      report_bits[0:NEO_HARTS-1];
    logic                 pv_q[0:NEO_HARTS-1];
    neo_completion_t      pq_q[0:NEO_HARTS-1];
    logic                 head_v[0:NEO_HARTS-1];
    logic [2:0]           head_s[0:NEO_HARTS-1];
    logic                 head_take[0:NEO_HARTS-1];

    // ========== Store Queue ==========
    neo_mem_op_t          sf_q[0:NEO_HARTS-1][0:3];
    logic [1:0]           sfh_q[0:NEO_HARTS-1];          //head
    logic [1:0]           sft_q[0:NEO_HARTS-1];          //tail
    logic [2:0]           sfc_q[0:NEO_HARTS-1];          //count
    logic [1:0]           sw_q[0:NEO_HARTS-1];
    neo_mem_op_t          sf_head[0:NEO_HARTS-1];
    logic                 store_idle[0:NEO_HARTS-1];
    logic                 store_done[0:NEO_HARTS-1];

    // ========== Request / Result ==========
    logic                 send_store[0:NEO_HARTS-1];
    logic                 send_load[0:NEO_HARTS-1];
    logic                 load_done[0:NEO_HARTS-1];
    logic                 load_free[0:NEO_HARTS-1];
    logic                 rsp_ok[0:NEO_HARTS-1];
    neo_fault_t           rsp_fault[0:NEO_HARTS-1];
    neo_result_t          res_new[0:NEO_HARTS-1];
    neo_head_rsp_t        done_new[0:NEO_HARTS-1];
    logic                 rv_q[0:NEO_HARTS-1];
    neo_result_t          res_q[0:NEO_HARTS-1];
    logic                 dv_q[0:NEO_HARTS-1];
    neo_head_rsp_t        done_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0] blocked;

    function automatic logic [63:0] extend(input neo_mem_op_t m, input logic [63:0] raw);
        case (m.op.mem_size[1:0])
            2'd0:    return (m.op.mem_signed)? {{56{raw[7]}}, raw[7:0]} : {56'b0, raw[7:0]};
            2'd1:    return (m.op.mem_signed)? {{48{raw[15]}}, raw[15:0]} : {48'b0, raw[15:0]};
            2'd2:    return (m.op.mem_signed)? {{32{raw[31]}}, raw[31:0]} : {32'b0, raw[31:0]};
            default: return raw;
        endcase
    endfunction

    // ========== Candidate ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            cand_load[h] = candidate_bits_i[h].op.fu == NEO_FU_LOAD;
            cand_kill[h] = killed(candidate_bits_i[h].op.id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            free_n[h] = 0;
            for (int s = 0; s < NL; s++) if(!lv_q[h][s]) free_n[h] = free_n[h] + 4'd1;
        end
    end

    //lowest free slot
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            free_s[h] = 3'd7;
            for (int s = NL - 1; s >= 0; s--) if(!lv_q[h][s]) free_s[h] = 3'(s);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            oldest[h] = 1;
            for (int s = 0; s < NL; s++)
                if(lv_q[h][s] && !seq_younger(lo_q[h][s].op.id.arch.seq, candidate_bits_i[h].op.id.arch.seq)) oldest[h] = 0;
        end
    end

    // loads come out of order : the last free slot is only for a load older than all
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(!init_done_o)      candidate_ready_o[h] = 0;
            else if(cand_load[h]) candidate_ready_o[h] = free_n[h] >= 2 || (free_n[h] == 1 && oldest[h]);
            else                  candidate_ready_o[h] = sfc_q[h] < 3'd4;
        end
    end

    //store is already authorized, flush can not drop it
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            take_load[h]  = candidate_valid_i[h] && candidate_ready_o[h] && cand_load[h] && !cand_kill[h];
            take_store[h] = candidate_valid_i[h] && candidate_ready_o[h] && !cand_load[h];
        end
    end

    // ========== Load Slots ==========
    // flush drops the loads that do not have the head yet (head taken in this cycle is safe too)
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int s = 0; s < NL; s++)
                drop[h][s] = killed(lo_q[h][s].op.id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h]) &&
                    !(ls_q[h] != DS_IDLE && act_q[h] == 3'(s)) && !(head_take[h] && head_s[h] == 3'(s));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < NL; s++) lv_q[h][s] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < NL; s++) begin
                    if(load_free[h] && act_q[h] == 3'(s))       lv_q[h][s] <= 0;
                    else if(take_load[h] && free_s[h] == 3'(s)) lv_q[h][s] <= 1;
                    else if(drop[h][s])                         lv_q[h][s] <= 0;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < NL; s++) lp_q[h][s] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < NL; s++) begin
                    if(report[h] && prep_s[h] == 3'(s))         lp_q[h][s] <= 1;
                    else if(take_load[h] && free_s[h] == 3'(s)) lp_q[h][s] <= 0;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int s = 0; s < NL; s++) lo_q[h][s] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(take_load[h]) lo_q[h][free_s[h]] <= candidate_bits_i[h];
    end

    // ========== Prepared ==========
    //lowest slot not reported yet
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            prep_v[h] = 0;
            prep_s[h] = 0;
            for (int s = NL - 1; s >= 0; s--)
                if(lv_q[h][s] && lp_q[h][s] == 0) begin
                    prep_v[h] = 1;
                    prep_s[h] = 3'(s);
                end
            report[h] = prep_v[h] && (!pv_q[h] || prepared_ready_i[h]);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            report_bits[h]                = '0;
            report_bits[h].id             = lo_q[h][prep_s[h]].op.id;
            report_bits[h].id.part        = 0;
            report_bits[h].status         = NEO_STATUS_OK;
            report_bits[h].kind           = NEO_COMPLETION_KIND_PREPARED;
            report_bits[h].head_ready     = 1;
            report_bits[h].needs_head     = 1;
            report_bits[h].head_operation = NEO_HEAD_OP_DEVICE;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) pv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(report[h])                pv_q[h] <= 1;
                else if(prepared_ready_i[h]) pv_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) pq_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(report[h]) pq_q[h] <= report_bits[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            prepared_valid_o[h] = pv_q[h];
            prepared_bits_o[h]  = (pv_q[h])? pq_q[h] : '0;
        end
    end

    // ========== Head ==========
    //slot that is reported and has the same id as head
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            head_v[h] = 0;
            head_s[h] = 0;
            for (int s = NL - 1; s >= 0; s--)
                if(lv_q[h][s] && lp_q[h][s] == 1 && head_bits_i[h].id == lo_q[h][s].op.id.arch) begin
                    head_v[h] = 1;
                    head_s[h] = 3'(s);
                end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            head_take[h] = head_valid_i[h] && head_bits_i[h].operation == NEO_HEAD_OP_DEVICE && head_v[h] &&
                ls_q[h] == DS_IDLE && !pv_q[h];
            head_ready_o[h] = head_take[h];
        end
    end

    // ========== Active Load ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) ls_q[h] <= DS_IDLE;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                case (ls_q[h])
                    DS_IDLE: if(head_take[h]) ls_q[h] <= DS_WAIT;
                    DS_WAIT: if(store_empty_i[h] && store_idle[h]) ls_q[h] <= DS_REQ;
                    DS_REQ:  if(send_load[h] && request_ready_i[h]) ls_q[h] <= DS_RSP;
                    DS_RSP:  if(load_done[h]) ls_q[h] <= DS_OUT;
                    DS_OUT:  if(load_free[h]) ls_q[h] <= DS_IDLE;
                    default: ;
                endcase
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) act_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(head_take[h]) act_q[h] <= head_s[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            act_op[h]    = lo_q[h][act_q[h]];
            load_done[h] = ls_q[h] == DS_RSP && response_valid_i[h] && sw_q[h] == SW_IDLE;
            load_free[h] = ls_q[h] == DS_OUT && !rv_q[h] && !dv_q[h];
        end
    end

    // ========== Store Queue ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 4; i++) sf_q[h][i] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(take_store[h]) sf_q[h][sft_q[h]] <= candidate_bits_i[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) sft_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(take_store[h]) sft_q[h] <= sft_q[h] + 2'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) sfh_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(store_done[h]) sfh_q[h] <= sfh_q[h] + 2'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) sfc_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(take_store[h] && !store_done[h])      sfc_q[h] <= sfc_q[h] + 3'd1;
                else if(!take_store[h] && store_done[h]) sfc_q[h] <= sfc_q[h] - 3'd1;
            end
    end

    // write the head store, but not when a load is on the port
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) sw_q[h] <= SW_IDLE;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                case (sw_q[h])
                    SW_IDLE: if(sfc_q[h] != 0 && ls_q[h] != DS_REQ && ls_q[h] != DS_RSP) sw_q[h] <= SW_WAIT;
                    SW_WAIT: if(store_empty_i[h]) sw_q[h] <= SW_REQ;
                    SW_REQ:  if(request_ready_i[h]) sw_q[h] <= SW_RSP;
                    default: if(response_valid_i[h]) sw_q[h] <= SW_IDLE;
                endcase
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            sf_head[h]         = sf_q[h][sfh_q[h]];
            store_idle[h]      = sfc_q[h] == 0 && sw_q[h] == SW_IDLE;
            store_done[h]      = sw_q[h] == SW_RSP && response_valid_i[h];
            store_drained_o[h] = store_idle[h] && !(candidate_valid_i[h] && !cand_load[h]);
        end
    end

    // ========== Device Request ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            send_store[h]      = sw_q[h] == SW_REQ;
            send_load[h]       = ls_q[h] == DS_REQ && !send_store[h];
            request_valid_o[h] = send_store[h] || send_load[h];
        end
    end

    //tag = hart
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            request_bits_o[h] = '0;
            if(send_store[h]) begin
                request_bits_o[h].is_write          = 1;
                request_bits_o[h].write.tag         = 32'(h);
                request_bits_o[h].write.id          = sf_head[h].op.id;
                request_bits_o[h].write.pa          = sf_head[h].pa;
                request_bits_o[h].write.data        = sf_head[h].data >> (8 * int'(sf_head[h].pa[3:0]));
                request_bits_o[h].write.byte_enable = sf_head[h].byte_enable >> int'(sf_head[h].pa[3:0]);
                request_bits_o[h].write.attributes  = sf_head[h].attributes;
                request_bits_o[h].write.committed   = 1;
            end
            else if(send_load[h]) begin
                request_bits_o[h].read.tag        = 32'(h);
                request_bits_o[h].read.id         = act_op[h].op.id;
                request_bits_o[h].read.pa         = act_op[h].pa;
                request_bits_o[h].read.size       = act_op[h].op.mem_size;
                request_bits_o[h].read.attributes = act_op[h].attributes;
            end
        end
    end

    // ========== Device Response ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            response_ready_o[h] = 1;
            rsp_ok[h]           = response_bits_i[h].status == NEO_STATUS_OK;
        end
    end

    //no fault from the port : use load access fault
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            rsp_fault[h] = response_bits_i[h].fault;
            if(!response_bits_i[h].fault.valid) begin
                rsp_fault[h].valid = 1;
                rsp_fault[h].cause = 5;
                rsp_fault[h].tval  = act_op[h].va;
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            res_new[h]                        = '0;
            res_new[h].id                     = act_op[h].op.id;
            res_new[h].id.part                = 0;
            res_new[h].dst                    = act_op[h].op.dst;
            res_new[h].last_part              = 1;
            res_new[h].architectural_terminal = 1;
            res_new[h].next_pc_valid          = 1;
            res_new[h].next_pc                = act_op[h].op.pc + 64'(act_op[h].op.length_bytes);
            if(rsp_ok[h]) begin
                res_new[h].status      = NEO_STATUS_OK;
                res_new[h].data[63:0]  = extend(act_op[h], response_bits_i[h].data[63:0]);
                res_new[h].byte_enable = (act_op[h].op.dst.valid)? 32'hff : 32'h0;
            end
            else begin
                res_new[h].status = NEO_STATUS_FAULT;
                res_new[h].fault  = rsp_fault[h];
            end
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            done_new[h]        = '0;
            done_new[h].id     = act_op[h].op.id.arch;
            done_new[h].status = (rsp_ok[h])? NEO_STATUS_OK : NEO_STATUS_FAULT;
            if(!rsp_ok[h]) done_new[h].fault = rsp_fault[h];
        end
    end

    //store error is too late for a trap, report machine error
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            machine_error_valid_o[h] = store_done[h] && !rsp_ok[h];
            machine_error_bits_o[h]  = '0;
            if(machine_error_valid_o[h]) begin
                machine_error_bits_o[h].valid    = 1;
                machine_error_bits_o[h].source   = 1;
                machine_error_bits_o[h].id_valid = 1;
                machine_error_bits_o[h].id       = sf_head[h].op.id;
                machine_error_bits_o[h].pa       = sf_head[h].pa;
                machine_error_bits_o[h].status   = response_bits_i[h].status;
            end
        end
    end

    // ========== Result / Head Done ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) rv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(load_done[h])           rv_q[h] <= 1;
                else if(result_ready_i[h]) rv_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) dv_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(load_done[h])              dv_q[h] <= 1;
                else if(head_done_ready_i[h]) dv_q[h] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                res_q[h]  <= '0;
                done_q[h] <= '0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(load_done[h]) begin
                    res_q[h]  <= res_new[h];
                    done_q[h] <= done_new[h];
                end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            result_valid_o[h]    = rv_q[h];
            result_bits_o[h]     = (rv_q[h])? res_q[h] : '0;
            head_done_valid_o[h] = dv_q[h];
            head_done_bits_o[h]  = (dv_q[h])? done_q[h] : '0;
            complete_valid_o[h]  = 0; //not use
            complete_bits_o[h]   = '0;
        end
    end

    // ========== Status ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            blocked[h] = ls_q[h] != DS_IDLE || !store_idle[h] || pv_q[h] || rv_q[h] || dv_q[h];
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = ctrl_quiesce_req_i[h] && free_n[h] == 4'(NL) && store_idle[h] && !pv_q[h] &&
                !rv_q[h] && !dv_q[h];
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
    `include "neo_device_unit_checks.svh"
`endif
`endif

endmodule
