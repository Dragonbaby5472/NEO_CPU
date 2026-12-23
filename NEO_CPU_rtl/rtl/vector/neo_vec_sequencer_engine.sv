// =====================================================================
// File        : neo_vec_sequencer_engine.sv
// Author      : Neo Tsai
// Description : Local engine exposes explicit data feedback and final publication.
//               These local ports are deliberate: completion-only feedback cannot
//               carry a partial vector. 16 descriptors, eight independent destination
//               tasks each, two issue pipelines.
// Interface   : descriptors x4 in, execute x2, RF read x6, memory ops x4, part done
//               x8, feedback x4, publish / complete / head service / head done x4,
//               vector memory request / response x4.
// Note        : task = desc * 8 + word, 一個desc最多8個destination word
// =====================================================================
module neo_vec_sequencer_engine (
    // ========== Clock / Reset ==========
    input  logic                                        clk_i,
    input  logic                                        rst_ni,

    // ========== Control / Init ==========
    input  logic [3:0]                                  ctrl_quiesce_req_i,
    output logic [3:0]                                  ctrl_quiescent_o,
    output logic                                        init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t          ctrl_flush_i[0:3],
    input  logic [3:0]                                  ctrl_flush_valid_i,
    output logic [3:0]                                  ctrl_flush_ack_o,

    // ========== Descriptor / Execute ==========
    input  logic                                        descriptor_valid_i[0:3],
    input  neo_contract_types_pkg::neo_vec_descriptor_t descriptor_bits_i[0:3],
    output logic                                        descriptor_ready_o[0:3],
    output logic                                        execute_valid_o[0:1],
    output neo_contract_types_pkg::neo_vector_exec_t    execute_bits_o[0:1],
    input  logic                                        execute_ready_i[0:1],
    // ========== RF Read ==========
    output logic                                        read_valid_o[0:5],
    output neo_contract_types_pkg::neo_rf_read_req_t    read_bits_o[0:5],
    input  logic                                        read_ready_i[0:5],
    input  logic                                        read_response_valid_i[0:5],
    input  neo_contract_types_pkg::neo_rf_read_rsp_t    read_response_bits_i[0:5],
    output logic                                        read_response_ready_o[0:5],
    // ========== Memory Op / Part Done ==========
    output logic                                        memory_valid_o[0:3],
    output neo_contract_types_pkg::neo_mem_op_t         memory_bits_o[0:3],
    input  logic                                        memory_ready_i[0:3],
    input  logic                                        part_done_valid_i[0:7],
    input  neo_contract_types_pkg::neo_completion_t     part_done_bits_i[0:7],
    output logic                                        part_done_ready_o[0:7],
    // ========== Feedback / Publish / Complete ==========
    input  logic                                        feedback_valid_i[0:3],
    input  neo_contract_types_pkg::neo_result_t         feedback_bits_i[0:3],
    output logic                                        feedback_ready_o[0:3],
    output logic                                        publish_valid_o[0:3],
    output neo_contract_types_pkg::neo_result_t         publish_bits_o[0:3],
    input  logic                                        publish_ready_i[0:3],
    output logic                                        complete_valid_o[0:3],
    output neo_contract_types_pkg::neo_completion_t     complete_bits_o[0:3],
    input  logic                                        complete_ready_i[0:3],
    // ========== Head Service ==========
    input  logic                                        head_service_valid_i[0:3],
    input  neo_contract_types_pkg::neo_head_req_t       head_service_bits_i[0:3],
    output logic                                        head_service_ready_o[0:3],
    output logic                                        head_done_valid_o[0:3],
    output neo_contract_types_pkg::neo_head_rsp_t       head_done_bits_o[0:3],
    input  logic                                        head_done_ready_i[0:3],
    // ========== Vector Memory ==========
    output logic                                        vmem_request_valid_o[0:3],
    output neo_contract_types_pkg::neo_vec_mem_req_t    vmem_request_bits_o[0:3],
    input  logic                                        vmem_request_ready_i[0:3],
    input  logic                                        vmem_response_valid_i[0:3],
    input  neo_contract_types_pkg::neo_vec_mem_rsp_t    vmem_response_bits_i[0:3],
    output logic                                        vmem_response_ready_o[0:3]
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;
    import neo_vector_math_pkg::*;
    import neo_vector_plan_pkg::*;

    localparam int DESCS = 16;
    localparam int TASKS = 128;
    localparam int RFW   = $bits(neo_rf_read_req_t);
    localparam int EXW   = $bits(neo_vector_exec_t);
    localparam int RESW  = $bits(neo_result_t);
    localparam int CW    = $bits(neo_completion_t);
    localparam int HW    = $bits(neo_head_rsp_t);

    typedef enum logic [3:0] {
        UNUSED,
        INITIAL,
        READING,
        READY,
        EXECUTE,
        FEEDBACK,
        PUBLISH,
        PUBWAIT,
        DONE
    } task_state_t; //per task (desc*8+word)

    typedef enum logic [3:0] {
        M_READ,
        M_HEAD,
        M_ISSUE,
        M_WAIT,
        M_COMMIT,
        M_FINISH,
        M_DONE
    } mem_state_t; //per descriptor

    // ========== Descriptor ==========
    // hart h owns descriptor h*4 ~ h*4+3
    logic                valid_q[0:DESCS-1];
    logic [1:0]          init_q[0:DESCS-1];             // 1 -> plan, 2 -> start tasks, 0 -> run
    neo_vec_descriptor_t desc_q[0:DESCS-1];
    plan_t               plan_q[0:DESCS-1];
    logic [22:0]         generation_q[0:DESCS-1];
    neo_status_t         status_q[0:DESCS-1];
    neo_fault_t          fault_q[0:DESCS-1];
    logic [4:0]          flags_q[0:DESCS-1];
    logic                sat_q[0:DESCS-1];
    logic                complete_queued_q[0:DESCS-1];
    logic                activate[0:DESCS-1];
    logic                finished[0:DESCS-1];
    logic                partial_ok[0:DESCS-1];         // load fault, old elements still go out
    int                  admission[0:3];
    logic [3:0]          blocked;
    // ========== Task ==========
    task_state_t         state_q[0:TASKS-1];
    logic [3:0]          phase_q[0:TASKS-1];
    logic [3:0]          ready_q[0:TASKS-1];            // role : 0 A, 1 B, 2 old vd, 3 mask
    logic [3:0]          requested_q[0:TASKS-1];
    logic [3:0]          waiting_q[0:TASKS-1];
    neo_phys_ref_t       refs_q[0:TASKS-1][0:3];
    logic [255:0]        a_q[0:TASKS-1];
    logic [255:0]        b_q[0:TASKS-1];
    logic [255:0]        word_q[0:TASKS-1];
    logic [255:0]        mask_q[0:DESCS-1];
    logic                task_bad_q[0:TASKS-1];
    // ========== RF Read Pick ==========
    logic [511:0]        read_need;                     // task * 4 + role
    int                  read_choice[0:5];
    int                  read_flat[0:5];
    logic [6:0]          read_rr_q[0:5];
    logic                read_pick_take[0:5];
    logic                read_pick_valid_q[0:5];
    logic [8:0]          read_pick_q[0:5];
    neo_rf_read_req_t    next_read[0:5];
    logic                read_space[0:5];
    logic [RFW-1:0]      read_fifo[0:5];
    // ========== Issue ==========
    logic [127:0]        issue_eligible;
    int                  execute_choice[0:1];
    logic [6:0]          issue_rr_q[0:1];
    logic                ex_pick_advance[0:1];
    logic                ex_pick_valid_q[0:1];
    logic [6:0]          ex_pick_q[0:1];
    logic                ex_bundle_advance[0:1];
    logic                ex_bundle_valid_q[0:1];
    logic [6:0]          ex_bundle_task_q[0:1];
    neo_vector_exec_t    ex_bundle_q[0:1];
    neo_vector_exec_t    policy_exec[0:1];
    logic                ex_space[0:1];
    logic [EXW-1:0]      execute_fifo[0:1];
    // ========== Publish / Complete ==========
    logic [127:0]        publish_eligible;
    int                  publish_choice[0:3];
    logic [4:0]          pub_rr_q[0:3];
    logic                pub_space[0:3];
    logic                pub_push[0:3];
    neo_result_t         next_publish[0:3];
    logic [RESW-1:0]     publish_fifo[0:3];
    int                  complete_choice[0:3];          // oldest one not completed
    logic                prepare[0:3];                  // store asks the ROB for head service
    logic                comp_space[0:3];
    logic                comp_push[0:3];
    neo_completion_t     next_complete[0:3];
    logic [CW+3:0]       complete_fifo[0:3];
    // ========== Head Service ==========
    int                  head_match[0:3];
    logic                head_try[0:3];
    logic                head_reject[0:3];
    int                  head_finish[0:3];              // store done, answer now
    logic [1:0]          head_credit_q[0:3];
    logic                hd_space[0:3];
    logic                hd_push[0:3];
    neo_head_rsp_t       next_hd[0:3];
    logic [HW-1:0]       hd_fifo[0:3];
    logic [1:0]          hd_count[0:3];
    // ========== Memory ==========
    // one element (or one chunk) after another, a segment commits after all fields
    mem_state_t          memory_state_q[0:DESCS-1];
    logic                memory_sources_ready[0:DESCS-1];
    logic                memory_refresh[0:DESCS-1];     // next index register
    logic                memory_publish_q[0:DESCS-1];
    logic [15:0]         element_q[0:DESCS-1];
    logic [2:0]          field_q[0:DESCS-1];
    logic [63:0]         fields_q[0:DESCS-1][0:7];
    logic                authorized_q[0:DESCS-1];
    logic                prepared_q[0:DESCS-1];
    logic                head_queued_q[0:DESCS-1];
    logic [15:0]         restart_q[0:DESCS-1];
    logic [15:0]         new_vl_q[0:DESCS-1];
    logic                shrink_q[0:DESCS-1];
    int                  memory_choice[0:3];            // oldest memory descriptor
    logic                mem_go[0:3];
    logic                mem_valid_q[0:3];
    neo_mem_op_t         mem_q[0:3];
    logic                mem_chunk_q[0:3];
    logic [5:0]          mem_count_q[0:3];
    neo_vec_mem_req_t    chunk_q[0:3];
    // ========== Load Window ==========
    // 4 requests in flight, answers come in any order, commit in element order
    logic                windowed[0:DESCS-1];
    logic                window_offer[0:DESCS-1];
    int                  window_slot[0:DESCS-1];
    int                  window_head[0:DESCS-1];
    logic [15:0]         issue_element_q[0:DESCS-1];
    logic [15:0]         offer_element[0:DESCS-1];
    logic [3:0]          window_valid_q[0:DESCS-1];
    logic [3:0]          window_ready_q[0:DESCS-1];
    logic [3:0]          window_retry_q[0:DESCS-1];
    logic [3:0]          window_chunk_q[0:DESCS-1];
    logic [3:0]          window_fallback_q[0:DESCS-1];  // chunk failed, go one by one
    logic [15:0]         window_element_q[0:DESCS-1][0:3];
    logic [5:0]          window_count_q[0:DESCS-1][0:3];
    logic [15:0]         window_end_q[0:DESCS-1][0:3];
    neo_result_t         window_response_q[0:DESCS-1][0:3];
    // ========== Chunk ==========
    logic                chunkable[0:DESCS-1];
    logic                offer_chunk[0:DESCS-1];
    int                  offer_count[0:DESCS-1];
    logic                serial_chunk[0:DESCS-1];
    int                  serial_count[0:DESCS-1];
    logic [15:0]         store_fallback_end_q[0:DESCS-1];
    logic                commit_chunk_q[0:DESCS-1];
    logic [5:0]          commit_count_q[0:DESCS-1];
    logic [255:0]        commit_data_q[0:DESCS-1];

    // ========== Helpers ==========
    // how many elements go in one request : stop at vl, 32B, line, page, masked element
    function automatic int chunk_span(input plan_t p, input neo_vec_descriptor_t d,
                                      input logic [255:0] mask, input logic [63:0] base,
                                      input int elem);
        int          bytes_;
        int          n;
        logic        active;
        logic [63:0] addr;
        bytes_ = int'(p.dw) >> 3;
        addr   = base + 64'(elem * bytes_);
        n      = 0;
        active = bytes_ > 0;
        for (int k = 0; k < 32; k++) begin
            if(elem + k >= int'(p.evl) || k * bytes_ >= 32 - ((elem * bytes_) & 31) ||
               k * bytes_ >= 64 - int'(addr[5:0]) || k * bytes_ >= 4096 - int'(addr[11:0]))
                active = 0;
            if(!d.op.insn[25] && !p.whole && !mask[$unsigned(8'(elem+k))]) active = 0;
            if(active) n++;
        end
        return (n > 0)? n : 1;
    endfunction

    // candidate -> task * 4 + role. A / B / old vd spread on all six ports, mask on one, -1 = not mine
    function automatic int rf_flat(input int port, candidate);
        if(candidate < 0)  return -1;
        if(candidate < 64) return ((candidate * 2 + (port >= 3)) * 4) + (port % 3);
        if(candidate < 80 && port == (candidate - 64) % 6) return (candidate - 64) * 32 + 3;
        return -1;
    endfunction

    function automatic int first128(input logic [127:0] data);
        logic [127:0] x;
        int           n;
        x = data;
        n = 0;
        if(x == 0) return -1;
        if(x[63:0] == 0) begin
            n += 64;
            x >>= 64;
        end
        if(x[31:0] == 0) begin
            n += 32;
            x >>= 32;
        end
        if(x[15:0] == 0) begin
            n += 16;
            x >>= 16;
        end
        if(x[7:0] == 0) begin
            n += 8;
            x >>= 8;
        end
        if(x[3:0] == 0) begin
            n += 4;
            x >>= 4;
        end
        if(x[1:0] == 0) begin
            n += 2;
            x >>= 2;
        end
        if(!x[0]) n++;
        return n;
    endfunction

    function automatic int choose128(input logic [127:0] eligible, input logic [6:0] start); //rr from start
        logic [255:0] ring;
        int           n;
        ring = {eligible, eligible} >> start;
        n    = first128(ring[127:0]);
        return (n < 0)? -1 : (n + int'(start)) & 127;
    endfunction

    function automatic logic source_supported(input neo_vec_descriptor_t d, input plan_t p,
                                              input int role, input neo_phys_ref_t r);
        neo_regfile_t expected;
        expected = NEO_REGFILE_VR;
        if(role == 0 && p.scalar_a)
            expected = (p.memory || d.op.insn[14:12] != 5)? NEO_REGFILE_GPR : NEO_REGFILE_FPR;
        if(role == 1 && p.memory && p.strided) expected = NEO_REGFILE_GPR;
        return r.valid && r.file == expected && (expected != NEO_REGFILE_VR || r.index < 256);
    endfunction

    // memory element id = 0x4000 | element * 8 + field
    function automatic logic [15:0] mem_part(input logic [15:0] element, input logic [2:0] field);
        return 16'h4000 | 16'(int'(element) * 8 + int'(field));
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack #(.N(4)) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked),
        .ack_o     (ctrl_flush_ack_o)
    );

    // ========== Admission ==========
    always_comb begin
        logic [15:0] free;
        logic [1:0]  hart;
        for (int e = 0; e < DESCS; e++) free[e] = !valid_q[e];
        for (int p = 0; p < 4; p++) begin
            hart         = descriptor_bits_i[p].op.id.arch.hart;
            admission[p] = -1;
            for (int i = 0; i < 4; i++)
                if(admission[p] < 0 && free[{hart, 2'(i)}]) admission[p] = int'(hart) * 4 + i;
            descriptor_ready_o[p] = init_done_o && !ctrl_quiesce_req_i[hart] && admission[p] >= 0;
            if(descriptor_valid_i[p] && descriptor_ready_o[p]) free[admission[p][3:0]] = 0;
        end
    end

    // ========== Quiesce / Flush Block ==========
    always_comb begin
        blocked = 0;
        for (int e = 0; e < DESCS; e++) if(valid_q[e])            blocked[desc_q[e].op.id.arch.hart] = 1;
        for (int p = 0; p < 4; p++)     if(descriptor_valid_i[p]) blocked[descriptor_bits_i[p].op.id.arch.hart] = 1;
        for (int h = 0; h < 4; h++)     if(hd_count[h] != 0 || head_service_valid_i[h]) blocked[h] = 1;
    end

    assign ctrl_quiescent_o = ctrl_quiesce_req_i & ~blocked;

    // ========== Descriptor Status ==========
    always_comb begin
        for (int e = 0; e < DESCS; e++) begin
            activate[e]   = valid_q[e] && init_q[e] == 2;
            partial_ok[e] = plan_q[e].memory && !plan_q[e].store && memory_publish_q[e] && status_q[e] == NEO_STATUS_FAULT;
        end
    end

    always_comb begin
        for (int e = 0; e < DESCS; e++) begin
            finished[e] = valid_q[e] && init_q[e] == 0 && !(plan_q[e].memory && memory_state_q[e] != M_DONE);
            for (int w = 0; w < 8; w++)
                if(state_q[e*8+w] != UNUSED && state_q[e*8+w] != DONE) finished[e] = 0;
        end
    end

    always_comb begin
        for (int e = 0; e < DESCS; e++)
            memory_refresh[e] = plan_q[e].memory && memory_state_q[e] == M_READ && plan_q[e].indexed &&
                state_q[e*8] == READY && refs_q[e*8][1] != operand_ref(desc_q[e], plan_q[e], 0, 0, 1, int'(element_q[e]));
    end

    always_comb begin
        for (int e = 0; e < DESCS; e++) begin
            memory_sources_ready[e] = valid_q[e] && init_q[e] == 0 && ready_q[e*8][3] && !memory_refresh[e];
            for (int w = 0; w < 8; w++)
                if(w < int'(plan_q[e].words) && state_q[e*8+w] != READY) memory_sources_ready[e] = 0;
        end
    end

    // ========== Chunk / Window ==========
    // unit stride only
    always_comb begin
        for (int e = 0; e < DESCS; e++) begin
            chunkable[e] = plan_q[e].memory && plan_q[e].nf == 1 && !plan_q[e].fof && !plan_q[e].mask_memory &&
                !plan_q[e].indexed && !plan_q[e].strided;
            windowed[e]  = plan_q[e].memory && !plan_q[e].store && !plan_q[e].fof && !plan_q[e].mask_memory &&
                plan_q[e].nf == 1 && (!plan_q[e].indexed || desc_q[e].op.insn[27:26] == 2'd1);
        end
    end

    always_comb begin
        for (int e = 0; e < DESCS; e++) begin
            serial_chunk[e] = chunkable[e] && element_q[e] >= store_fallback_end_q[e];
            serial_count[e] = (serial_chunk[e])?
                chunk_span(plan_q[e], desc_q[e], mask_q[e], a_q[e*8][63:0], int'(element_q[e])) : 1;
        end
    end

    // retry slot first, then a free one
    always_comb begin
        for (int e = 0; e < DESCS; e++) begin
            window_slot[e] = -1;
            for (int s = 0; s < 4; s++)
                if(window_slot[e] < 0 && window_valid_q[e][s] && window_retry_q[e][s]) window_slot[e] = s;
            if(window_slot[e] < 0 && issue_element_q[e] < plan_q[e].evl)
                for (int s = 0; s < 4; s++) if(window_slot[e] < 0 && !window_valid_q[e][s]) window_slot[e] = s;
        end
    end

    always_comb begin
        for (int e = 0; e < DESCS; e++) begin
            window_head[e] = -1;
            for (int s = 0; s < 4; s++)
                if(window_valid_q[e][s] && window_element_q[e][s] == element_q[e]) window_head[e] = s;
        end
    end

    always_comb begin
        logic retry_slot;
        for (int e = 0; e < DESCS; e++) begin
            retry_slot       = window_slot[e] >= 0 && window_valid_q[e][window_slot[e][1:0]];
            offer_element[e] = (retry_slot)? window_element_q[e][window_slot[e][1:0]] : issue_element_q[e];
            offer_chunk[e]   = chunkable[e] && !(retry_slot && window_fallback_q[e][window_slot[e][1:0]]);
            offer_count[e]   = (offer_chunk[e])?
                chunk_span(plan_q[e], desc_q[e], mask_q[e], a_q[e*8][63:0], int'(offer_element[e])) : 1;
        end
    end

    always_comb begin
        logic masked_off;
        logic other_index;      // index is in another register, wait for the refresh
        for (int e = 0; e < DESCS; e++) begin
            masked_off  = !desc_q[e].op.insn[25] && !plan_q[e].whole && !mask_q[e][offer_element[e][7:0]];
            other_index = plan_q[e].indexed && ((int'(offer_element[e]) * int'(plan_q[e].bw)) >> 8) !=
                ((int'(element_q[e]) * int'(plan_q[e].bw)) >> 8);
            window_offer[e] = windowed[e] && window_slot[e] >= 0 && !mem_valid_q[e/4] && memory_choice[e/4] == e &&
                memory_sources_ready[e] && status_q[e] == NEO_STATUS_OK &&
                (memory_state_q[e] inside {M_READ, M_ISSUE, M_WAIT, M_COMMIT}) &&
                !killed(desc_q[e].op.id.arch, ctrl_flush_i[e/4], ctrl_flush_valid_i[e/4]) && !masked_off && !other_index;
        end
    end

    // ========== RF Read Pick ==========
    // pick -> register -> read ref mux -> fifo
    always_comb begin
        for (int t = 0; t < TASKS; t++)
            for (int role = 0; role < 4; role++)
                read_need[t*4+role] = valid_q[t>>3] && init_q[t>>3] == 0 && status_q[t>>3] == NEO_STATUS_OK &&
                    state_q[t] == READING && !(role == 3 && t % 8 != 0) &&
                    !ready_q[t][role] && !requested_q[t][role] && !waiting_q[t][role];
    end

    always_comb begin
        logic [127:0] eligible;
        int           flat;
        flat = 0;
        for (int r = 0; r < 6; r++) begin
            for (int c = 0; c < 128; c++) begin
                flat        = rf_flat(r, c);
                eligible[c] = flat >= 0 && read_need[flat[8:0]];
            end
            read_pick_take[r] = !read_pick_valid_q[r] || read_space[r];
            read_choice[r]    = (init_done_o && read_pick_take[r])? choose128(eligible, read_rr_q[r]) : -1;
            read_flat[r]      = rf_flat(r, read_choice[r]);
        end
    end

    // tag = generation, desc, word, role
    always_comb begin
        for (int r = 0; r < 6; r++) begin
            next_read[r] = '0;
            if(read_pick_valid_q[r]) begin
                next_read[r].tag      = {generation_q[read_pick_q[r][8:5]], read_pick_q[r]};
                next_read[r].id       = desc_q[read_pick_q[r][8:5]].op.id;
                next_read[r].physical = refs_q[read_pick_q[r][8:2]][read_pick_q[r][1:0]];
            end
        end
    end

    for (genvar r = 0; r < 6; r++) begin : g_rf_channel
        neo_rv_fifo #(
            .WIDTH (RFW),
            .DEPTH (2)
        ) qread (
            .clk_i,
            .rst_ni,
            .push_valid_i (read_pick_valid_q[r] && read_space[r]),
            .push_ready_o (read_space[r]),
            .push_bits_i  (next_read[r]),
            .pop_valid_o  (read_valid_o[r]),
            .pop_ready_i  (read_ready_i[r]),
            .pop_bits_o   (read_fifo[r]),
            .count_o      ()
        );

        assign read_bits_o[r]           = neo_rf_read_req_t'(read_fifo[r]);
        assign read_response_ready_o[r] = init_done_o;

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                read_pick_valid_q[r] <= 0;
            else if(read_pick_take[r]) read_pick_valid_q[r] <= read_choice[r] >= 0;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                read_pick_q[r] <= 0;
                read_rr_q[r]   <= 0;
            end
            else if(read_pick_take[r] && read_choice[r] >= 0) begin
                read_pick_q[r] <= 9'(read_flat[r]);
                read_rr_q[r]   <= 7'(read_choice[r] + 1);
            end
        end
    end

    // ========== Issue Pipes ==========
    // pick -> bundle (operands) -> fifo
    always_comb begin
        for (int t = 0; t < TASKS; t++)
            issue_eligible[t] = valid_q[t>>3] && init_q[t>>3] == 0 && status_q[t>>3] == NEO_STATUS_OK &&
                !plan_q[t>>3].memory && state_q[t] == READY && ready_q[(t>>3)*8][3];
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            ex_bundle_advance[p] = !ex_bundle_valid_q[p] || ex_space[p];
            ex_pick_advance[p]   = !ex_pick_valid_q[p] || ex_bundle_advance[p];
        end
    end

    always_comb begin
        logic [127:0] remaining;
        remaining = issue_eligible;
        for (int p = 0; p < 2; p++) begin
            execute_choice[p] = -1;
            if(init_done_o && ex_pick_advance[p]) execute_choice[p] = choose128(remaining, issue_rr_q[p]);
            if(execute_choice[p] >= 0) remaining[execute_choice[p][6:0]] = 0;
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) policy_exec[p] = element_policy(ex_bundle_q[p], plan_q[ex_bundle_task_q[p]>>3]);
    end

    for (genvar p = 0; p < 2; p++) begin : g_issue
        neo_rv_fifo #(
            .WIDTH (EXW),
            .DEPTH (2)
        ) qexecute (
            .clk_i,
            .rst_ni,
            .push_valid_i (ex_bundle_valid_q[p] && ex_space[p]),
            .push_ready_o (ex_space[p]),
            .push_bits_i  (policy_exec[p]),
            .pop_valid_o  (execute_valid_o[p]),
            .pop_ready_i  (execute_ready_i[p]),
            .pop_bits_o   (execute_fifo[p]),
            .count_o      ()
        );

        assign execute_bits_o[p] = neo_vector_exec_t'(execute_fifo[p]);

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                 ex_pick_valid_q[p] <= 0;
            else if(ex_pick_advance[p]) ex_pick_valid_q[p] <= execute_choice[p] >= 0;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                ex_pick_q[p]  <= 0;
                issue_rr_q[p] <= 0;
            end
            else if(ex_pick_advance[p] && execute_choice[p] >= 0) begin
                ex_pick_q[p]  <= 7'(execute_choice[p]);
                issue_rr_q[p] <= 7'(execute_choice[p] + 1);
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                ex_bundle_valid_q[p] <= 0;
                ex_bundle_task_q[p]  <= 0;
            end
            else if(ex_bundle_advance[p]) begin
                ex_bundle_valid_q[p] <= ex_pick_valid_q[p];
                ex_bundle_task_q[p]  <= ex_pick_q[p];
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) ex_bundle_q[p] <= '0;
            else if(ex_bundle_advance[p] && ex_pick_valid_q[p])
                ex_bundle_q[p] <= gather_exec(
                    desc_q[ex_pick_q[p][6:3]],
                    plan_q[ex_pick_q[p][6:3]],
                    int'(ex_pick_q[p]) & 7,
                    32'(phase_q[ex_pick_q[p]]),
                    a_q[ex_pick_q[p]],
                    b_q[ex_pick_q[p]],
                    word_q[ex_pick_q[p]],
                    mask_q[ex_pick_q[p][6:3]]
                );
        end
    end

    // ========== Publish ==========
    always_comb begin
        for (int t = 0; t < TASKS; t++)
            publish_eligible[t] = valid_q[t>>3] && (status_q[t>>3] == NEO_STATUS_OK || partial_ok[t>>3]) &&
                state_q[t] == PUBLISH;
    end

    always_comb begin
        int t;
        t = 0;
        for (int h = 0; h < 4; h++) begin
            publish_choice[h] = -1;
            for (int off = 0; off < 32; off++) begin
                t = h * 32 + ((int'(pub_rr_q[h]) + off) & 31);
                if(publish_choice[h] < 0 && publish_eligible[t[6:0]]) publish_choice[h] = t;
            end
            pub_push[h] = publish_choice[h] >= 0 && pub_space[h];
        end
    end

    always_comb begin
        logic [3:0] e;
        logic [2:0] w;
        for (int h = 0; h < 4; h++) begin
            e               = publish_choice[h][6:3];
            w               = publish_choice[h][2:0];
            next_publish[h] = '0;
            if(publish_choice[h] >= 0) begin
                next_publish[h].id      = desc_q[e].op.id;
                next_publish[h].id.part = 16'h8000 | 16'(w);
                next_publish[h].dst     = (w == 0 && desc_q[e].op.dst.file != NEO_REGFILE_VR)? desc_q[e].op.dst :
                    desc_q[e].destinations[w];
                next_publish[h].data        = word_q[publish_choice[h][6:0]];
                next_publish[h].byte_enable = (next_publish[h].dst.file == NEO_REGFILE_VR)? 32'hffffffff : 32'hff;
                next_publish[h].status      = NEO_STATUS_OK;
                next_publish[h].last_part   = int'(w) == int'(plan_q[e].words) - 1;
            end
        end
    end

    // ========== Complete ==========
    // seq order in one hart
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            complete_choice[h] = -1;
            for (int e = h * 4; e < h * 4 + 4; e++)
                if(valid_q[e] && !complete_queued_q[e] && (complete_choice[h] < 0 ||
                   seq_younger(desc_q[complete_choice[h][3:0]].op.id.arch.seq, desc_q[e].op.id.arch.seq)))
                    complete_choice[h] = e;
        end
    end

    always_comb begin
        logic [3:0] e;
        for (int h = 0; h < 4; h++) begin
            e          = complete_choice[h][3:0];
            prepare[h] = complete_choice[h] >= 0 && plan_q[e].memory && plan_q[e].store && memory_state_q[e] == M_HEAD &&
                !prepared_q[e] && status_q[e] == NEO_STATUS_OK;
            comp_push[h] = complete_choice[h] >= 0 && (finished[e] || prepare[h]) && comp_space[h];
        end
    end

    always_comb begin
        logic [3:0] e;
        for (int h = 0; h < 4; h++) begin
            e                = complete_choice[h][3:0];
            next_complete[h] = '0;
            if(complete_choice[h] >= 0) begin
                next_complete[h].id                 = desc_q[e].op.id;
                next_complete[h].kind               = NEO_COMPLETION_KIND_TERMINAL;
                next_complete[h].last_part          = 1;
                next_complete[h].status             = status_q[e];
                next_complete[h].fault              = fault_q[e];
                next_complete[h].fflags             = (status_q[e] == NEO_STATUS_CANCELED)? 5'b0 : flags_q[e];
                next_complete[h].vxsat              = (status_q[e] == NEO_STATUS_CANCELED)? 1'b0 : sat_q[e];
                next_complete[h].vector_state_valid = !(fault_q[e].valid && fault_q[e].cause == 2);
                next_complete[h].vstart             = restart_q[e];
                next_complete[h].update_vl          = shrink_q[e];
                next_complete[h].new_vl             = new_vl_q[e];
            end
            if(prepare[h]) begin
                next_complete[h].kind               = NEO_COMPLETION_KIND_PREPARED;
                next_complete[h].head_ready         = 1;
                next_complete[h].needs_head         = 1;
                next_complete[h].head_operation     = NEO_HEAD_OP_VECTOR_STORE;
                next_complete[h].last_part          = 0;
                next_complete[h].vector_state_valid = 0;
            end
        end
    end

    // ========== Head Service ==========
    // store waits for the ROB head, then writes memory, then answers
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            head_match[h]  = -1;
            head_finish[h] = -1;
            for (int e = h * 4; e < h * 4 + 4; e++) begin
                if(valid_q[e] && desc_q[e].op.id.arch == head_service_bits_i[h].id) head_match[h] = e;
                if(head_finish[h] < 0 && valid_q[e] && plan_q[e].memory && plan_q[e].store &&
                   memory_state_q[e] == M_FINISH && authorized_q[e] && !head_queued_q[e])
                    head_finish[h] = e;
            end
        end
    end

    always_comb begin
        logic [3:0] e;
        for (int h = 0; h < 4; h++) begin
            e              = head_match[h][3:0];
            head_try[h]    = head_service_valid_i[h] && init_done_o && head_credit_q[h] < 2;
            head_reject[h] = head_try[h] && (head_match[h] < 0 || status_q[e] != NEO_STATUS_OK);
            hd_push[h]     = hd_space[h] && (head_reject[h] || head_finish[h] >= 0);
            if(head_reject[h]) head_service_ready_o[h] = hd_space[h];
            else head_service_ready_o[h] = head_try[h] && prepared_q[e] && !authorized_q[e] && memory_state_q[e] == M_HEAD;
        end
    end

    always_comb begin
        logic [3:0] m;
        logic [3:0] f;
        for (int h = 0; h < 4; h++) begin
            m          = head_match[h][3:0];
            f          = head_finish[h][3:0];
            next_hd[h] = '0;
            if(head_reject[h]) begin
                next_hd[h].id     = head_service_bits_i[h].id;
                next_hd[h].status = (head_match[h] < 0)? NEO_STATUS_STALE : status_q[m];
                if(head_match[h] >= 0) next_hd[h].fault = fault_q[m];
            end
            else if(head_finish[h] >= 0 && hd_space[h]) begin
                next_hd[h].id        = desc_q[f].op.id.arch;
                next_hd[h].status    = status_q[f];
                next_hd[h].fault     = fault_q[f];
                next_hd[h].target_pc = desc_q[f].op.pc + 64'(desc_q[f].op.length_bytes);
            end
        end
    end

    // ========== Memory Pick ==========
    // memory descriptors of one hart go in program order
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            memory_choice[h] = -1;
            for (int e = h * 4; e < h * 4 + 4; e++)
                if(valid_q[e] && init_q[e] == 0 && plan_q[e].memory && memory_state_q[e] != M_DONE &&
                   (memory_choice[h] < 0 ||
                    seq_younger(desc_q[memory_choice[h][3:0]].op.id.arch.seq, desc_q[e].op.id.arch.seq)))
                    memory_choice[h] = e;
        end
    end

    always_comb begin
        logic [3:0] e;
        for (int h = 0; h < 4; h++) begin
            e         = memory_choice[h][3:0];
            mem_go[h] = !mem_valid_q[h] && memory_choice[h] >= 0 &&
                (windowed[e] ? window_offer[e] : (memory_state_q[e] == M_ISSUE && status_q[e] == NEO_STATUS_OK));
        end
    end

    always_comb begin
        for (int f = 0; f < 4; f++) feedback_ready_o[f] = init_done_o;
        for (int w = 0; w < 8; w++) part_done_ready_o[w] = init_done_o;
    end

    // ========== Per Hart Output (Publish / Complete / Head Done / Memory) ==========
    for (genvar h = 0; h < 4; h++) begin : g_output
        logic [3:0]       me;           // memory descriptor
        plan_t            mp;
        int               elem;
        int               dw;
        int               bytes;
        int               shift;        // log2 bytes
        int               word;         // register of this element
        int               bitoff;
        int               span;
        logic             use_chunk;
        logic [63:0]      index;
        logic [63:0]      offset;
        neo_mem_op_t      mem_d;
        neo_vec_mem_req_t chunk_d;

        neo_rv_fifo #(
            .WIDTH (RESW),
            .DEPTH (2)
        ) qpublish (
            .clk_i,
            .rst_ni,
            .push_valid_i (pub_push[h]),
            .push_ready_o (pub_space[h]),
            .push_bits_i  (next_publish[h]),
            .pop_valid_o  (publish_valid_o[h]),
            .pop_ready_i  (publish_ready_i[h]),
            .pop_bits_o   (publish_fifo[h]),
            .count_o      ()
        );

        neo_rv_fifo #(
            .WIDTH (CW + 4),
            .DEPTH (2)
        ) qcomplete (
            .clk_i,
            .rst_ni,
            .push_valid_i (comp_push[h]),
            .push_ready_o (comp_space[h]),
            .push_bits_i  ({4'(complete_choice[h]), next_complete[h]}),
            .pop_valid_o  (complete_valid_o[h]),
            .pop_ready_i  (complete_ready_i[h]),
            .pop_bits_o   (complete_fifo[h]),
            .count_o      ()
        );

        neo_rv_fifo #(
            .WIDTH (HW),
            .DEPTH (2)
        ) qhead (
            .clk_i,
            .rst_ni,
            .push_valid_i (hd_push[h]),
            .push_ready_o (hd_space[h]),
            .push_bits_i  (next_hd[h]),
            .pop_valid_o  (head_done_valid_o[h]),
            .pop_ready_i  (head_done_ready_i[h]),
            .pop_bits_o   (hd_fifo[h]),
            .count_o      (hd_count[h])
        );

        assign publish_bits_o[h]       = neo_result_t'(publish_fifo[h]);
        assign complete_bits_o[h]      = neo_completion_t'(complete_fifo[h][CW-1:0]);
        assign head_done_bits_o[h]     = neo_head_rsp_t'(hd_fifo[h]);
        assign memory_valid_o[h]       = mem_valid_q[h] && !mem_chunk_q[h];
        assign memory_bits_o[h]        = (memory_valid_o[h])? mem_q[h] : '0;
        assign vmem_request_valid_o[h] = mem_valid_q[h] && mem_chunk_q[h];
        assign vmem_request_bits_o[h]  = (vmem_request_valid_o[h])? chunk_q[h] : '0;
        assign vmem_response_ready_o[h] = init_done_o;

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)          pub_rr_q[h] <= 0;
            else if(pub_push[h]) pub_rr_q[h] <= 5'(publish_choice[h] + 1);
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) head_credit_q[h] <= 0;
            else
                case ({
                    head_service_valid_i[h] && head_service_ready_o[h],
                    head_done_valid_o[h] && head_done_ready_i[h]
                })
                    2'b10: head_credit_q[h] <= head_credit_q[h] + 1'b1;
                    2'b01: head_credit_q[h] <= head_credit_q[h] - 1'b1;
                    default: ;
                endcase
        end

        // ----- memory address -----
        assign me        = memory_choice[h][3:0];
        assign mp        = plan_q[me];
        assign elem      = (windowed[me])? int'(offer_element[me]) : int'(element_q[me]);
        assign span      = (windowed[me])? offer_count[me] : serial_count[me];
        assign use_chunk = (windowed[me])? offer_chunk[me] : serial_chunk[me];
        assign dw        = int'(mp.dw);
        assign bytes     = dw >> 3;
        assign shift     = log_width(dw) - 3;
        assign word      = int'(field_q[me]) * int'(mp.field_words) + ((elem * dw) >> 8);
        assign bitoff    = (elem * dw) & 255;
        assign index     = 64'(b_q[{me, 3'b0}] >> ((elem * int'(mp.bw)) & 255)) & vmask(32'(mp.bw));

        always_comb begin
            if(mp.indexed)      offset = index + 64'(int'(field_q[me]) << shift);
            else if(mp.strided) offset = b_q[{me, 3'b0}][63:0] * 64'(elem) + 64'(int'(field_q[me]) << shift);
            else                offset = 64'((elem * int'(mp.nf) + int'(field_q[me])) << shift);
        end

        // ----- memory op -----
        always_comb begin
            mem_d                 = '0;
            mem_d.op              = desc_q[me].op;
            mem_d.op.fu           = (mp.store)? NEO_FU_STA : NEO_FU_LOAD;
            mem_d.op.mem_size     = 3'(shift);
            mem_d.op.mem_signed   = 0;
            mem_d.op.memory_role  = 0;
            mem_d.op.id.part      = 16'h4000 | 16'(elem * 8 + int'(field_q[me]));
            mem_d.op.memory_chunk = mem_d.op.id.part;
            mem_d.op.dst          = (mp.store)? neo_phys_ref_t'('0) : desc_q[me].destinations[word[2:0]];
            mem_d.op.head_only    = mp.store;
            mem_d.op.last_part    = elem + 1 >= int'(mp.evl) && int'(field_q[me]) + 1 >= int'(mp.nf);
            mem_d.va              = a_q[{me, 3'b0}][63:0] + offset;
            mem_d.data            = 128'(word_q[$unsigned(7'(int'(me)*8+word))] >> bitoff);
            mem_d.byte_enable     = 16'((17'b1 << bytes) - 1'b1);
        end

        always_comb begin
            chunk_d       = '0;
            chunk_d.id    = mem_d.op.id;
            chunk_d.va    = mem_d.va;
            chunk_d.eew   = mem_d.op.mem_size;
            chunk_d.store = mp.store;
            chunk_d.bytes = 6'(span * bytes);
            chunk_d.be    = 32'hffffffff >> (32 - span * bytes);
            chunk_d.data  = word_q[$unsigned(7'(int'(me)*8+word))] >> bitoff;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)        mem_valid_q[h] <= 0;
            else if(mem_go[h]) mem_valid_q[h] <= 1;
            else if(mem_chunk_q[h] ? vmem_request_ready_i[h] : memory_ready_i[h]) mem_valid_q[h] <= 0;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                mem_q[h]       <= '0;
                chunk_q[h]     <= '0;
                mem_chunk_q[h] <= 0;
                mem_count_q[h] <= 1;
            end
            else if(mem_go[h]) begin
                mem_q[h]       <= mem_d;
                chunk_q[h]     <= chunk_d;
                mem_chunk_q[h] <= use_chunk;
                mem_count_q[h] <= 6'(span);
            end
        end
    end

    // ========== Descriptors ==========
    for (genvar e = 0; e < DESCS; e++) begin : g_descriptor
        localparam int H = e / 4;
        logic        start;
        logic [1:0]  start_port;
        logic        ok;
        logic        mem_on;                // memory descriptor, running
        logic        cancel;
        logic        bad_insn;
        logic [5:0]  read_bad;
        logic [7:0]  part_bad;
        // answers for this descriptor
        logic [3:0]  fb_mine;
        logic [3:0]  fb_task;               // a compute task waits for it
        logic [3:0]  fb_mem;                // the element in flight
        logic [3:0]  fb_retry;
        logic [3:0]  fb_good;
        logic [3:0]  fb_stop;
        logic [3:0]  fb_shrink;             // fault only first, not element 0
        logic [3:0]  vm_mine;
        logic [3:0]  vm_again;
        logic [3:0]  vm_split;
        logic [3:0]  vm_mem;                // chunk store in flight
        logic [3:0]  vm_retry;
        logic [3:0]  vm_good;
        logic [3:0]  vm_stop;
        // load window
        logic [3:0]  win_fb[0:3];           // slot, port
        logic [3:0]  win_vm[0:3];
        logic [3:0]  win_send;
        logic [3:0]  win_new;
        logic [3:0]  win_take;
        logic [3:0]  win_rest;              // fallback : more elements left in this slot
        logic [3:0]  win_drop;
        neo_result_t head_reply;
        logic        take_ok;
        logic        take_bad;
        // memory steps
        logic        more_field;
        logic        read_step;
        logic        read_masked;
        logic        issue_masked;
        logic        head_grant;
        logic        head_queue;
        logic        load_done;

        always_comb begin
            start      = 0;
            start_port = 0;
            for (int p = 0; p < 4; p++)
                if(descriptor_valid_i[p] && descriptor_ready_o[p] && admission[p] == e) begin
                    start      = 1;
                    start_port = 2'(p);
                end
        end

        assign ok     = status_q[e] == NEO_STATUS_OK;
        assign mem_on = valid_q[e] && plan_q[e].memory && init_q[e] == 0;
        assign cancel = !authorized_q[e] && killed(desc_q[e].op.id.arch, ctrl_flush_i[desc_q[e].op.id.arch.hart],
            ctrl_flush_valid_i[desc_q[e].op.id.arch.hart]);

        // ----- error -----
        always_comb begin
            bad_insn = init_q[e] == 2 && !plan_q[e].legal;
            for (int w = 0; w < 8; w++) if(init_q[e] == 0 && task_bad_q[e*8+w]) bad_insn = 1;
        end

        always_comb begin
            for (int r = 0; r < 6; r++)
                read_bad[r] = read_response_valid_i[r] && read_response_ready_o[r] &&
                    read_response_bits_i[r].tag[8:5] == 4'(e) && read_response_bits_i[r].tag[31:9] == generation_q[e] &&
                    (read_response_bits_i[r].status inside {NEO_STATUS_STALE, NEO_STATUS_FAULT, NEO_STATUS_FATAL});
            for (int p = 0; p < 8; p++)
                part_bad[p] = part_done_valid_i[p] && part_done_ready_o[p] &&
                    part_done_bits_i[p].id.arch == desc_q[e].op.id.arch && part_done_bits_i[p].id.part[15] &&
                    part_done_bits_i[p].status != NEO_STATUS_OK;
        end

        // ----- feedback match -----
        always_comb begin
            logic [6:0] t;
            for (int f = 0; f < 4; f++) begin
                t          = {4'(e), feedback_bits_i[f].id.part[6:4]};
                fb_mine[f] = feedback_valid_i[f] && feedback_ready_o[f] &&
                    feedback_bits_i[f].id.arch == desc_q[e].op.id.arch;
                fb_task[f] = fb_mine[f] && feedback_bits_i[f].id.part < 128 && (state_q[t] inside {EXECUTE, FEEDBACK}) &&
                    feedback_bits_i[f].id.part[3:0] == phase_q[t];
            end
        end

        // no window : one element at a time
        always_comb begin
            for (int f = 0; f < 4; f++) begin
                fb_mem[f]    = mem_on && !windowed[e] && memory_state_q[e] == M_WAIT && fb_mine[f] &&
                    feedback_bits_i[f].id.part == mem_part(element_q[e], field_q[e]);
                fb_retry[f]  = fb_mem[f] && ok && feedback_bits_i[f].status == NEO_STATUS_RETRY;
                fb_good[f]   = fb_mem[f] && ok && feedback_bits_i[f].status == NEO_STATUS_OK;
                fb_stop[f]   = fb_mem[f] && !fb_retry[f] && !fb_good[f];
                fb_shrink[f] = fb_stop[f] && feedback_bits_i[f].status == NEO_STATUS_FAULT && plan_q[e].fof &&
                    element_q[e] != 0;
            end
        end

        always_comb begin
            for (int f = 0; f < 4; f++) begin
                vm_mine[f]  = vmem_response_valid_i[f] && vmem_response_ready_o[f] &&
                    vmem_response_bits_i[f].id.arch == desc_q[e].op.id.arch;
                vm_split[f] = vmem_response_bits_i[f].split || vmem_response_bits_i[f].status == NEO_STATUS_FAULT;
                vm_again[f] = vm_split[f] || (vmem_response_bits_i[f].status inside {NEO_STATUS_RETRY, NEO_STATUS_STALE});
                vm_mem[f]   = mem_on && !windowed[e] && memory_state_q[e] == M_WAIT && vm_mine[f] &&
                    vmem_response_bits_i[f].id.part == mem_part(element_q[e], 3'd0);
                vm_retry[f] = vm_mem[f] && vm_again[f];
                vm_good[f]  = vm_mem[f] && !vm_again[f] && vmem_response_bits_i[f].status == NEO_STATUS_OK;
                vm_stop[f]  = vm_mem[f] && !vm_again[f] && vmem_response_bits_i[f].status != NEO_STATUS_OK;
            end
        end

        // ----- window events -----
        always_comb begin
            for (int s = 0; s < 4; s++) begin
                for (int f = 0; f < 4; f++) begin
                    win_fb[s][f] = mem_on && windowed[e] && fb_mine[f] && window_valid_q[e][s] &&
                        feedback_bits_i[f].id.part == mem_part(window_element_q[e][s], 3'd0);
                    win_vm[s][f] = mem_on && windowed[e] && vm_mine[f] && window_valid_q[e][s] &&
                        vmem_response_bits_i[f].id.part == mem_part(window_element_q[e][s], 3'd0);
                end
            end
        end

        always_comb begin
            for (int s = 0; s < 4; s++) begin
                win_send[s] = mem_on && window_offer[e] && window_slot[e][1:0] == 2'(s);
                win_new[s]  = win_send[s] && !window_valid_q[e][s];
                win_take[s] = mem_on && windowed[e] && memory_state_q[e] == M_WAIT && window_head[e] >= 0 &&
                    window_head[e][1:0] == 2'(s) && window_ready_q[e][s];
                win_drop[s] = mem_on && memory_state_q[e] == M_FINISH && !plan_q[e].store &&
                    window_valid_q[e][s] && (window_ready_q[e][s] || window_retry_q[e][s]);
            end
        end

        assign head_reply = window_response_q[e][window_head[e][1:0]];
        assign take_ok    = |win_take && ok && head_reply.status == NEO_STATUS_OK;
        assign take_bad   = |win_take && !(ok && head_reply.status == NEO_STATUS_OK);

        always_comb begin
            for (int s = 0; s < 4; s++)
                win_rest[s] = win_take[s] && take_ok && window_fallback_q[e][s] &&
                    window_element_q[e][s] + 16'(window_count_q[e][s]) < window_end_q[e][s];
        end

        // ----- memory steps -----
        assign more_field   = int'(field_q[e]) + 1 < int'(plan_q[e].nf);
        assign read_step    = mem_on && memory_state_q[e] == M_READ && memory_sources_ready[e];
        assign read_masked  = read_step && !(plan_q[e].store && !authorized_q[e]) && element_q[e] < plan_q[e].evl &&
            !desc_q[e].op.insn[25] && !plan_q[e].whole && !plan_q[e].mask_memory && !mask_q[e][element_q[e][7:0]];
        // mask has to be read first, so wait for memory_sources_ready
        assign issue_masked = mem_on && windowed[e] && memory_sources_ready[e] &&
            (memory_state_q[e] inside {M_READ, M_WAIT, M_COMMIT}) && ok && issue_element_q[e] < plan_q[e].evl &&
            !desc_q[e].op.insn[25] && !plan_q[e].whole && !mask_q[e][issue_element_q[e][7:0]];
        assign head_grant   = mem_on && ok && memory_state_q[e] == M_HEAD && head_service_valid_i[H] &&
            head_service_ready_o[H] && head_match[H] == e;
        assign head_queue   = mem_on && memory_state_q[e] == M_FINISH && plan_q[e].store && hd_push[H] &&
            next_hd[H].id == desc_q[e].op.id.arch;

        always_comb begin
            load_done = window_valid_q[e] == 0;
            for (int w = 0; w < 8; w++) if(w < int'(plan_q[e].words) && state_q[e*8+w] != DONE) load_done = 0;
        end

        // ----- basic -----
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)    valid_q[e] <= 0;
            else if(start) valid_q[e] <= 1;
            else
                for (int h = 0; h < 4; h++)
                    if(complete_valid_o[h] && complete_ready_i[h] && complete_fifo[h][CW+:4] == 4'(e) &&
                       complete_bits_o[h].kind == NEO_COMPLETION_KIND_TERMINAL)
                        valid_q[e] <= 0;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                             init_q[e] <= 0;
            else if(start)                          init_q[e] <= 1;
            else if(valid_q[e] && init_q[e] == 1) init_q[e] <= 2;
            else if(valid_q[e] && init_q[e] == 2) init_q[e] <= 0;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                desc_q[e]       <= '0;
                generation_q[e] <= 0;
            end
            else if(start) begin
                desc_q[e]       <= descriptor_bits_i[start_port];
                generation_q[e] <= generation_q[e] + 1'b1;
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                             plan_q[e] <= '0;
            else if(start)                          plan_q[e] <= '0;
            else if(valid_q[e] && init_q[e] == 1) plan_q[e] <= plan(desc_q[e]);
        end

        // ----- status -----
        // later line wins, cancel is the strongest
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                status_q[e] <= NEO_STATUS_OK;
                fault_q[e]  <= '0;
            end
            else if(start) begin
                status_q[e] <= NEO_STATUS_OK;
                fault_q[e]  <= '0;
            end
            else if(valid_q[e]) begin
                if(bad_insn) begin
                    status_q[e]      <= NEO_STATUS_FAULT;
                    fault_q[e].valid <= 1;
                    fault_q[e].cause <= 2;
                    fault_q[e].tval  <= 64'(desc_q[e].op.insn);
                end
                for (int r = 0; r < 6; r++) begin
                    if(read_bad[r]) status_q[e] <= read_response_bits_i[r].status;
                    if(read_bad[r] && read_response_bits_i[r].status == NEO_STATUS_FAULT) begin
                        fault_q[e].valid <= 1;
                        fault_q[e].cause <= 2;
                        fault_q[e].tval  <= 64'(desc_q[e].op.insn);
                    end
                end
                for (int f = 0; f < 4; f++)
                    if(fb_task[f] && ok && feedback_bits_i[f].status != NEO_STATUS_OK) begin
                        status_q[e] <= feedback_bits_i[f].status;
                        fault_q[e]  <= feedback_bits_i[f].fault;
                    end
                for (int f = 0; f < 4; f++)
                    if(vm_stop[f]) begin
                        status_q[e] <= vmem_response_bits_i[f].status;
                        fault_q[e]  <= vmem_response_bits_i[f].fault;
                    end
                if(take_bad && ok) begin
                    status_q[e] <= head_reply.status;
                    fault_q[e]  <= head_reply.fault;
                end
                for (int f = 0; f < 4; f++) begin
                    if(fb_shrink[f]) begin
                        status_q[e] <= NEO_STATUS_OK;
                        fault_q[e]  <= '0;
                    end
                    else if(fb_stop[f]) begin
                        status_q[e] <= feedback_bits_i[f].status;
                        fault_q[e]  <= feedback_bits_i[f].fault;
                    end
                end
                for (int p = 0; p < 8; p++)
                    if(part_bad[p]) begin
                        status_q[e] <= part_done_bits_i[p].status;
                        fault_q[e]  <= part_done_bits_i[p].fault;
                    end
                if(cancel) begin
                    status_q[e] <= NEO_STATUS_CANCELED;
                    fault_q[e]  <= '0;
                end
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                flags_q[e] <= 0;
                sat_q[e]   <= 0;
            end
            else if(start || (valid_q[e] && cancel)) begin
                flags_q[e] <= 0;
                sat_q[e]   <= 0;
            end
            else if(valid_q[e] && ok) begin
                logic [4:0] flags;
                logic       saturated;
                flags     = flags_q[e];
                saturated = sat_q[e];
                for (int f = 0; f < 4; f++)
                    if(fb_task[f] && feedback_bits_i[f].status == NEO_STATUS_OK) begin
                        flags     |= feedback_bits_i[f].fflags;
                        saturated |= feedback_bits_i[f].vxsat;
                    end
                flags_q[e] <= flags;
                sat_q[e]   <= saturated;
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                complete_queued_q[e] <= 0;
                prepared_q[e]        <= 0;
            end
            else if(start) begin
                complete_queued_q[e] <= 0;
                prepared_q[e]        <= 0;
            end
            else if(valid_q[e] && comp_push[H] && complete_choice[H] == e) begin
                if(prepare[H]) prepared_q[e]        <= 1;
                else           complete_queued_q[e] <= 1;
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                authorized_q[e]  <= 0;
                head_queued_q[e] <= 0;
            end
            else if(start) begin
                authorized_q[e]  <= 0;
                head_queued_q[e] <= 0;
            end
            else begin
                if(head_grant) authorized_q[e]  <= 1;
                if(head_queue) head_queued_q[e] <= 1;
            end
        end

        // where to restart, fault only first cuts vl
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)    restart_q[e] <= 0;
            else if(start) restart_q[e] <= 0;
            else begin
                if(|vm_stop || (take_bad && ok)) restart_q[e] <= element_q[e];
                for (int f = 0; f < 4; f++) if(fb_stop[f]) restart_q[e] <= (fb_shrink[f])? 16'd0 : element_q[e];
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                shrink_q[e] <= 0;
                new_vl_q[e] <= 0;
            end
            else if(start) begin
                shrink_q[e] <= 0;
                new_vl_q[e] <= 0;
            end
            else if(|fb_shrink) begin
                shrink_q[e] <= 1;
                new_vl_q[e] <= element_q[e];
            end
        end

        // ----- memory state -----
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                              memory_state_q[e] <= M_DONE;
            else if(start)                           memory_state_q[e] <= M_DONE;
            else if(activate[e] && plan_q[e].memory) memory_state_q[e] <= M_READ;
            else if(mem_on && !ok && ((memory_state_q[e] inside {M_READ, M_HEAD, M_ISSUE}) ||
                    (windowed[e] && memory_state_q[e] == M_WAIT)))
                memory_state_q[e] <= M_FINISH;
            else if(mem_on)
                case (memory_state_q[e])
                    M_READ:
                        if(read_step) begin
                            if(plan_q[e].store && !authorized_q[e])  memory_state_q[e] <= M_HEAD;
                            else if(element_q[e] >= plan_q[e].evl) memory_state_q[e] <= M_FINISH;
                            else if(!read_masked)                    memory_state_q[e] <= (windowed[e])? M_WAIT : M_ISSUE;
                        end
                    M_HEAD:  if(head_grant) memory_state_q[e] <= M_READ;
                    M_ISSUE: if(!windowed[e] && !mem_valid_q[H] && memory_choice[H] == e) memory_state_q[e] <= M_WAIT;
                    M_WAIT: begin
                        for (int f = 0; f < 4; f++) begin
                            if(vm_retry[f])     memory_state_q[e] <= M_ISSUE;
                            else if(vm_good[f]) memory_state_q[e] <= M_READ;
                            else if(vm_stop[f]) memory_state_q[e] <= M_FINISH;
                        end
                        for (int f = 0; f < 4; f++) begin
                            if(fb_retry[f])                       memory_state_q[e] <= M_ISSUE;
                            else if(fb_good[f] && more_field)     memory_state_q[e] <= M_ISSUE;
                            else if(fb_good[f] && plan_q[e].store) memory_state_q[e] <= M_READ;
                            else if(fb_good[f])                   memory_state_q[e] <= M_COMMIT;
                            else if(fb_stop[f])                   memory_state_q[e] <= M_FINISH;
                        end
                        if(take_ok)       memory_state_q[e] <= M_COMMIT;
                        else if(take_bad) memory_state_q[e] <= M_FINISH;
                    end
                    M_COMMIT: memory_state_q[e] <= M_READ;
                    M_FINISH: begin
                        if(plan_q[e].store && (!authorized_q[e] || head_queued_q[e] || head_queue))
                            memory_state_q[e] <= M_DONE;
                        else if(!plan_q[e].store && load_done) memory_state_q[e] <= M_DONE;
                    end
                    default: ;
                endcase
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)        memory_publish_q[e] <= 0;
            else if(start)     memory_publish_q[e] <= 0;
            else if(read_step) memory_publish_q[e] <= !plan_q[e].store;
        end

        // ----- element / field -----
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                                         element_q[e] <= 0;
            else if(start)                                      element_q[e] <= descriptor_bits_i[start_port].ctx.vstart;
            else if(mem_on && memory_state_q[e] == M_COMMIT)
                element_q[e] <= element_q[e] + (windowed[e] ? 16'(commit_count_q[e]) : 16'd1);
            else if(|fb_good && !more_field && plan_q[e].store) element_q[e] <= element_q[e] + 1'b1;
            else if(|vm_good)                                   element_q[e] <= element_q[e] + 16'(mem_count_q[H]);
            else if(read_masked)                                element_q[e] <= element_q[e] + 1'b1;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                                          field_q[e] <= 0;
            else if(start)                                       field_q[e] <= 0;
            else if(mem_on && memory_state_q[e] == M_COMMIT)   field_q[e] <= 0;
            else if(|fb_good && more_field)                      field_q[e] <= field_q[e] + 1'b1;
            else if((|fb_good && plan_q[e].store) || |vm_good || read_masked) field_q[e] <= 0;
        end

        // 沒有reset
        always_ff @(posedge clk_i) begin
            if(rst_ni && take_ok) fields_q[e][0] <= head_reply.data[63:0];
            for (int f = 0; f < 4; f++) if(rst_ni && fb_good[f]) fields_q[e][field_q[e]] <= feedback_bits_i[f].data[63:0];
        end

        // chunk store failed : these elements go one by one
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                     store_fallback_end_q[e] <= 0;
            else if(start)                  store_fallback_end_q[e] <= 0;
            else if(|(vm_mem & vm_split)) store_fallback_end_q[e] <= element_q[e] + 16'(mem_count_q[H]);
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                commit_chunk_q[e] <= 0;
                commit_count_q[e] <= 1;
                commit_data_q[e]  <= '0;
            end
            else if(start) begin
                commit_chunk_q[e] <= 0;
                commit_count_q[e] <= 1;
                commit_data_q[e]  <= '0;
            end
            else if(take_ok) begin
                commit_chunk_q[e] <= window_chunk_q[e][window_head[e][1:0]];
                commit_count_q[e] <= window_count_q[e][window_head[e][1:0]];
                commit_data_q[e]  <= head_reply.data;
            end
        end

        // ----- load window -----
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)           issue_element_q[e] <= 0;
            else if(start)        issue_element_q[e] <= descriptor_bits_i[start_port].ctx.vstart;
            else if(|win_new)     issue_element_q[e] <= issue_element_q[e] + 16'(offer_count[e]);
            else if(issue_masked) issue_element_q[e] <= issue_element_q[e] + 1'b1;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)    window_valid_q[e] <= 0;
            else if(start) window_valid_q[e] <= 0;
            else
                for (int s = 0; s < 4; s++) begin
                    if(win_drop[s])      window_valid_q[e][s] <= 0;
                    else if(win_take[s]) window_valid_q[e][s] <= win_rest[s];
                    else if(win_send[s]) window_valid_q[e][s] <= 1;
                end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)    window_ready_q[e] <= 0;
            else if(start) window_ready_q[e] <= 0;
            else
                for (int s = 0; s < 4; s++) begin
                    if(win_send[s]) window_ready_q[e][s] <= 0;
                    for (int f = 0; f < 4; f++) begin
                        if(win_fb[s][f] && feedback_bits_i[f].status != NEO_STATUS_RETRY) window_ready_q[e][s] <= 1;
                        if(win_vm[s][f] && !vm_again[f])                                   window_ready_q[e][s] <= 1;
                    end
                    if(win_take[s]) window_ready_q[e][s] <= 0;
                end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)    window_retry_q[e] <= 0;
            else if(start) window_retry_q[e] <= 0;
            else
                for (int s = 0; s < 4; s++) begin
                    if(win_send[s]) window_retry_q[e][s] <= 0;
                    for (int f = 0; f < 4; f++) begin
                        if(win_fb[s][f] && feedback_bits_i[f].status == NEO_STATUS_RETRY) window_retry_q[e][s] <= 1;
                        if(win_vm[s][f] && vm_again[f])                                    window_retry_q[e][s] <= 1;
                    end
                    if(win_rest[s]) window_retry_q[e][s] <= 1;
                end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)    window_fallback_q[e] <= 0;
            else if(start) window_fallback_q[e] <= 0;
            else
                for (int s = 0; s < 4; s++) begin
                    if(|(win_vm[s] & vm_split)) window_fallback_q[e][s] <= 1;
                    else if(win_new[s])           window_fallback_q[e][s] <= 0;
                end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)    window_chunk_q[e] <= 0;
            else if(start) window_chunk_q[e] <= 0;
            else
                for (int s = 0; s < 4; s++) if(win_send[s]) window_chunk_q[e][s] <= offer_chunk[e];
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)
                for (int s = 0; s < 4; s++) window_count_q[e][s] <= 1;
            else if(start)
                for (int s = 0; s < 4; s++) window_count_q[e][s] <= 1;
            else
                for (int s = 0; s < 4; s++) if(win_send[s]) window_count_q[e][s] <= 6'(offer_count[e]);
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)
                for (int s = 0; s < 4; s++) window_end_q[e][s] <= 0;
            else if(start)
                for (int s = 0; s < 4; s++) window_end_q[e][s] <= 0;
            else
                for (int s = 0; s < 4; s++)
                    if(win_new[s]) window_end_q[e][s] <= offer_element[e] + 16'(offer_count[e]);
        end

        // 沒有reset
        always_ff @(posedge clk_i) begin
            for (int s = 0; s < 4; s++) begin
                if(rst_ni && win_rest[s])
                    window_element_q[e][s] <= window_element_q[e][s] + 16'(window_count_q[e][s]);
                else if(rst_ni && win_send[s]) window_element_q[e][s] <= offer_element[e];
            end
        end

        always_ff @(posedge clk_i) begin
            for (int s = 0; s < 4; s++) begin
                for (int f = 0; f < 4; f++) if(rst_ni && win_fb[s][f]) window_response_q[e][s] <= feedback_bits_i[f];
                for (int f = 0; f < 4; f++)
                    if(rst_ni && win_vm[s][f] && !vm_again[f]) begin
                        window_response_q[e][s]        <= '0;
                        window_response_q[e][s].id     <= vmem_response_bits_i[f].id;
                        window_response_q[e][s].status <= vmem_response_bits_i[f].status;
                        window_response_q[e][s].fault  <= vmem_response_bits_i[f].fault;
                        window_response_q[e][s].data   <= vmem_response_bits_i[f].data;
                    end
            end
        end
    end

    // ========== Tasks ==========
    for (genvar t = 0; t < TASKS; t++) begin : g_task
        localparam int E = t / 8;       // desc
        localparam int W = t % 8;       // word
        logic          live;
        logic          setup;           // INITIAL, find the refs
        neo_phys_ref_t refp[0:3];
        logic [3:0]    zero;            // no register needed
        logic [3:0]    unsupported;
        logic [3:0]    req_d;
        logic [3:0]    wait_d;
        logic [5:0]    rsp_good;        // read data for this task
        logic          idle;            // no read on the way
        logic [3:0]    fb_mine;
        logic [3:0]    fb_good;
        logic          more_phase;
        logic          part_done;
        logic          commit;          // memory element goes into word_q
        logic          selected;
        logic [31:0]   enables;
        logic [255:0]  positioned;

        assign live  = valid_q[E] && state_q[t] != UNUSED && state_q[t] != DONE;
        assign setup = live && state_q[t] == INITIAL;

        always_comb begin
            for (int r = 0; r < 4; r++) begin
                refp[r] = operand_ref(desc_q[E], plan_q[E], W, int'(phase_q[t]), r, int'(element_q[E]));
                zero[r] = zero_operand(desc_q[E], plan_q[E], r, refp[r]) || (r == 3 && W != 0) ||
                    (plan_q[E].memory && W != 0 && r < 2);
                unsupported[r] = !zero[r] && !source_supported(desc_q[E], plan_q[E], r, refp[r]);
            end
        end

        // ----- read tracking -----
        // picked -> requested, RF takes it -> waiting, answer -> clear
        always_comb begin
            logic [1:0] role;
            role   = 0;
            req_d  = requested_q[t];
            wait_d = waiting_q[t];
            for (int r = 0; r < 6; r++) begin
                if(read_choice[r] >= 0 && read_pick_take[r] && (read_flat[r] >> 2) == t) req_d[read_flat[r][1:0]] = 1;
                if(read_valid_o[r] && read_ready_i[r] && read_bits_o[r].tag[8:2] == 7'(t) &&
                   read_bits_o[r].tag[31:9] == generation_q[E]) begin
                    req_d[read_bits_o[r].tag[1:0]]  = 0;
                    wait_d[read_bits_o[r].tag[1:0]] = 1;
                end
                role        = read_response_bits_i[r].tag[1:0];
                rsp_good[r] = 0;
                if(read_response_valid_i[r] && read_response_ready_o[r] && read_response_bits_i[r].tag[8:2] == 7'(t) &&
                   read_response_bits_i[r].tag[31:9] == generation_q[E] && wait_d[role]) begin
                    wait_d[role] = 0;
                    rsp_good[r]  = read_response_bits_i[r].status == NEO_STATUS_OK && status_q[E] == NEO_STATUS_OK &&
                        same_phys(read_response_bits_i[r].physical, refs_q[t][role]);
                end
            end
        end

        assign idle = req_d == 0 && wait_d == 0;

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni) begin
                requested_q[t] <= 0;
                waiting_q[t]   <= 0;
            end
            else if(activate[E]) begin
                requested_q[t] <= 0;
                waiting_q[t]   <= 0;
            end
            else if(live) begin
                requested_q[t] <= req_d;
                waiting_q[t]   <= wait_d;
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)
                for (int r = 0; r < 4; r++) refs_q[t][r] <= '0;
            else if(activate[E])
                for (int r = 0; r < 4; r++) refs_q[t][r] <= '0;
            else if(setup)
                for (int r = 0; r < 4; r++) refs_q[t][r] <= refp[r];
        end

        // same ref in the next phase keeps its data
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)          ready_q[t] <= 0;
            else if(activate[E]) ready_q[t] <= 0;
            else begin
                for (int r = 0; r < 4; r++) begin
                    if(setup && zero[r])                       ready_q[t][r] <= 1;
                    else if(setup && refp[r] != refs_q[t][r]) ready_q[t][r] <= 0;
                end
                for (int r = 0; r < 6; r++) if(live && rsp_good[r]) ready_q[t][read_response_bits_i[r].tag[1:0]] <= 1;
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                    task_bad_q[t] <= 0;
            else if(activate[E])           task_bad_q[t] <= 0;
            else if(setup && |unsupported) task_bad_q[t] <= 1;
        end

        // ----- operands -----
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)          a_q[t] <= 0;
            else if(activate[E]) a_q[t] <= 0;
            else begin
                if(setup && zero[0]) a_q[t] <= 0;
                for (int r = 0; r < 6; r++)
                    if(live && rsp_good[r] && read_response_bits_i[r].tag[1:0] == 0) a_q[t] <= read_response_bits_i[r].data;
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)          b_q[t] <= 0;
            else if(activate[E]) b_q[t] <= 0;
            else begin
                if(setup && zero[1]) b_q[t] <= 0;
                for (int r = 0; r < 6; r++)
                    if(live && rsp_good[r] && read_response_bits_i[r].tag[1:0] == 1) b_q[t] <= read_response_bits_i[r].data;
            end
        end

        if(W == 0) begin : g_mask
            always_ff @(posedge clk_i or negedge rst_ni) begin
                if(!rst_ni)          mask_q[E] <= 0;
                else if(activate[E]) mask_q[E] <= 0;
                else
                    for (int r = 0; r < 6; r++)
                        if(live && rsp_good[r] && read_response_bits_i[r].tag[1:0] == 3)
                            mask_q[E] <= read_response_bits_i[r].data;
            end
        end

        // ----- memory element -> word -----
        assign commit = live && plan_q[E].memory && !plan_q[E].store && memory_state_q[E] == M_COMMIT;

        always_comb begin
            int          ew;
            int          offset_byte;
            logic [63:0] value;
            ew          = int'(plan_q[E].dw);
            offset_byte = (int'(element_q[E]) << (log_width(ew) - 3)) & 31;
            value       = 0;
            selected    = 0;
            for (int field = 0; field < 8; field++)
                if(field < int'(plan_q[E].nf) &&
                   field * int'(plan_q[E].field_words) + ((int'(element_q[E]) << log_width(ew)) >> 8) == W) begin
                    value    |= fields_q[E][field];
                    selected = 1;
                end
            if(commit_chunk_q[E] && windowed[E]) begin
                positioned = commit_data_q[E] << (offset_byte * 8);
                enables    = (32'hffffffff >> (32 - int'(commit_count_q[E]) * (ew >> 3))) << offset_byte;
            end
            else begin
                positioned = 256'(value) << (offset_byte * 8);
                enables    = (32'hff >> (8 - (ew >> 3))) << offset_byte;
            end
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)          word_q[t] <= 0;
            else if(activate[E]) word_q[t] <= 0;
            else begin
                for (int r = 0; r < 6; r++)
                    if(live && rsp_good[r] && read_response_bits_i[r].tag[1:0] == 2)
                        word_q[t] <= read_response_bits_i[r].data;
                for (int b = 0; b < 32; b++)
                    if(commit && selected && enables[b]) word_q[t][b*8+:8] <= positioned[b*8+:8];
                for (int f = 0; f < 4; f++) if(fb_good[f]) word_q[t] <= feedback_bits_i[f].data;
            end
        end

        // ----- feedback -----
        always_comb begin
            for (int f = 0; f < 4; f++) begin
                fb_mine[f] = live && feedback_valid_i[f] && feedback_ready_o[f] &&
                    feedback_bits_i[f].id.arch == desc_q[E].op.id.arch &&
                    feedback_bits_i[f].id.part == 16'(W * 16 + int'(phase_q[t])) && (state_q[t] inside {EXECUTE, FEEDBACK});
                fb_good[f] = fb_mine[f] && status_q[E] == NEO_STATUS_OK && feedback_bits_i[f].status == NEO_STATUS_OK;
            end
        end

        assign more_phase = int'(phase_q[t]) + 1 < int'(plan_q[E].phases);

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                      phase_q[t] <= 0;
            else if(activate[E])             phase_q[t] <= 0;
            else if(|fb_good && more_phase) phase_q[t] <= phase_q[t] + 1'b1;
        end

        // ----- state -----
        always_comb begin
            part_done = 0;
            for (int p = 0; p < 8; p++)
                if(part_done_valid_i[p] && part_done_ready_o[p] && part_done_bits_i[p].id.arch == desc_q[E].op.id.arch &&
                   part_done_bits_i[p].id.part == (16'h8000 | 16'(W)))
                    part_done = 1;
        end

        // later line wins, an error waits until no read is on the way
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)          state_q[t] <= UNUSED;
            else if(activate[E]) state_q[t] <= (plan_q[E].legal && W < int'(plan_q[E].words))? INITIAL : UNUSED;
            else if(live) begin
                if(state_q[t] == INITIAL) state_q[t] <= READING;
                if(state_q[t] == READING && (&ready_q[t]) && requested_q[t] == 0 && waiting_q[t] == 0)
                    state_q[t] <= READY;
                if(W == 0 && memory_refresh[E]) state_q[t] <= INITIAL;
                if(plan_q[E].memory && memory_state_q[E] == M_FINISH && state_q[t] == READY) begin
                    if(!plan_q[E].store && memory_publish_q[E] && (status_q[E] inside {NEO_STATUS_OK, NEO_STATUS_FAULT}))
                        state_q[t] <= PUBLISH;
                    else if(idle) state_q[t] <= DONE;
                end
                for (int p = 0; p < 2; p++) begin
                    if(execute_choice[p] == t && ex_pick_advance[p]) state_q[t] <= EXECUTE;
                    if(execute_valid_o[p] && execute_ready_i[p] &&
                       execute_bits_o[p].op.id.arch == desc_q[E].op.id.arch &&
                       execute_bits_o[p].op.id.part == 16'(W * 16 + int'(phase_q[t])))
                        state_q[t] <= FEEDBACK;
                end
                for (int f = 0; f < 4; f++) begin
                    if(fb_good[f])      state_q[t] <= (more_phase)? INITIAL : PUBLISH;
                    else if(fb_mine[f]) state_q[t] <= DONE;
                end
                if(pub_push[E/4] && publish_choice[E/4] == t) state_q[t] <= PUBWAIT;
                if(part_done && state_q[t] == PUBWAIT)          state_q[t] <= DONE;
                if(status_q[E] != NEO_STATUS_OK && (state_q[t] inside {INITIAL, READING, READY, PUBLISH}) &&
                   !partial_ok[E] && idle)
                    state_q[t] <= DONE;
            end
        end
    end

endmodule
