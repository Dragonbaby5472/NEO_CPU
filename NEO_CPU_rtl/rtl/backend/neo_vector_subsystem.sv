// =====================================================================
// File        : neo_vector_subsystem.sv
// Author      : Neo Tsai
// Description : Vector part of the execution complex, mostly wiring.
//               u_seq     : cut a descriptor into phases, register reads,
//                           element memory ops and results
//               u_compute : 2 FMA + 1 permute / mask / reduction + 1 divider
//               u_prf     : vector registers (the FPR copy inside is not used,
//                           scalar FPR is in neo_fp_cluster)
//               * rename tells every new vector register (notice). They wait in a
//               queue, 8 per cycle go to the PRF. A descriptor can enter only when
//               its hart has no notice left, so the PRF knows every version.
//               * Read and result go by register file :
//               VR -> PRF, GPR -> gpr_*, FPR -> fpr_*, result GPR / FPR -> scalar_*
//               * Quiesce : sequencer first, then compute and PRF.
// Interface   : descriptors x4, rename publish, head (vector store), completion,
//               GPR / FPR reads x6, scalar result + ack x2, element memory ops x2,
//               chunk (vmem) req / rsp x2.
// Note        : ENABLE_CHUNKS=0 時 chunk port 不會動
//               seq / compute 還是 4 個 hart slot,slot 2 3 接 0
// =====================================================================
module neo_vector_subsystem (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Descriptor / Publish / Head ==========
    input  logic                                         descriptor_valid_i[0:3],
    input  neo_contract_types_pkg::neo_vec_descriptor_t  descriptor_bits_i[0:3],
    output logic                                         descriptor_ready_o[0:3],
    input  logic                                         publish_valid_i[0:1],
    input  neo_contract_types_pkg::neo_rename_publish_t  publish_bits_i[0:1],
    input  logic                                         head_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_head_req_t        head_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         head_done_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_head_rsp_t        head_done_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         head_done_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Completion ==========
    output logic                                         complete_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_completion_t      complete_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         complete_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== GPR / FPR Reads ==========
    output logic                                         gpr_read_valid_o[0:5],
    output neo_contract_types_pkg::neo_rf_read_req_t     gpr_read_bits_o[0:5],
    input  logic                                         gpr_read_ready_i[0:5],
    input  logic                                         gpr_response_valid_i[0:5],
    input  neo_contract_types_pkg::neo_rf_read_rsp_t     gpr_response_bits_i[0:5],
    output logic                                         gpr_response_ready_o[0:5],
    output logic                                         fpr_read_valid_o[0:5],
    output neo_contract_types_pkg::neo_rf_read_req_t     fpr_read_bits_o[0:5],
    input  logic                                         fpr_read_ready_i[0:5],
    input  logic                                         fpr_response_valid_i[0:5],
    input  neo_contract_types_pkg::neo_rf_read_rsp_t     fpr_response_bits_i[0:5],
    output logic                                         fpr_response_ready_o[0:5],

    // ========== Scalar Result / Ack ==========
    output logic                                         scalar_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_result_t          scalar_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         scalar_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         scalar_ack_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_completion_t      scalar_ack_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         scalar_ack_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Element Memory / Chunk ==========
    output logic                                         memory_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_mem_op_t          memory_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         memory_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         memory_result_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_result_t          memory_result_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         memory_result_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         chunk_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_vec_mem_req_t     chunk_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         chunk_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         chunk_response_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_vec_mem_rsp_t     chunk_response_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         chunk_response_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // ========== Allocation Notice ==========
    localparam int QD = 512;                            //notice queue depth
    neo_phys_ref_t        aq_ref[0:QD-1];
    logic [1:0]           aq_hart[0:QD-1];
    logic [9:0]           aq_head_q;
    logic [9:0]           aq_tail_q;
    logic [9:0]           aq_count_q;
    neo_phys_ref_t        push_ref[0:63];
    logic [1:0]           push_hart[0:63];
    int                   n_push;
    int                   n_pop;
    // to PRF, 8 per cycle
    logic                 av_q[0:7];
    neo_phys_ref_t        ab_q[0:7];
    logic [1:0]           ah_q[0:7];
    // notices of one hart not in PRF yet
    logic [9:0]           pend_q[0:NEO_HARTS-1];
    logic [9:0]           pend_d[0:NEO_HARTS-1];
    logic [9:0]           pend4[0:3];

    // ========== Init / Quiesce / Flush ==========
    logic                 seq_init;
    logic                 cmp_init;
    logic                 prf_init;
    logic [3:0]           seq_quiet;
    logic [3:0]           cmp_quiet;
    logic [NEO_HARTS-1:0] prf_quiet;
    logic [3:0]           seq_ack;
    logic [3:0]           cmp_ack;
    logic [NEO_HARTS-1:0] prf_ack;
    logic [3:0]           vq_req;
    logic [3:0]           child_quiesce;
    logic [NEO_HARTS-1:0] prf_quiesce;
    logic [3:0]           vfv;
    neo_flush_t           vflush[0:3];

    // ========== Descriptor ==========
    logic                 dh_v[0:3];                    //hold register
    neo_vec_descriptor_t  dh_b[0:3];
    logic                 dh_dead[0:3];                 //input is flushed
    logic                 desc_valid[0:3];
    logic                 desc_ready[0:3];
    neo_vec_descriptor_t  desc_bits[0:3];

    // ========== Sequencer, 4 Slots ==========
    // head service / done
    logic                 sq_hs_v[0:3];
    logic                 sq_hs_r[0:3];
    neo_head_req_t        sq_hs_b[0:3];
    logic                 sq_hd_v[0:3];
    logic                 sq_hd_r[0:3];
    neo_head_rsp_t        sq_hd_b[0:3];
    // completion
    logic                 sq_cm_v[0:3];
    logic                 sq_cm_r[0:3];
    neo_completion_t      sq_cm_b[0:3];
    // element memory op / result
    logic                 sq_mv[0:3];
    logic                 sq_mr[0:3];
    neo_mem_op_t          sq_mb[0:3];
    logic                 mr_v[0:3];
    logic                 mr_r[0:3];
    neo_result_t          mr_b[0:3];
    // chunk req / rsp
    logic                 sq_ck_v[0:3];
    logic                 sq_ck_r[0:3];
    neo_vec_mem_req_t     sq_ck_b[0:3];
    logic                 sq_ckr_v[0:3];
    logic                 sq_ckr_r[0:3];
    neo_vec_mem_rsp_t     sq_ckr_b[0:3];
    // scalar ack / ready
    logic                 sa_v[0:3];
    logic                 sa_r[0:3];
    neo_completion_t      sa_b[0:3];
    logic                 sc_r[0:3];

    // ========== Between Units ==========
    // execute
    logic                 ex_v[0:1];
    logic                 ex_r[0:1];
    neo_vector_exec_t     ex_b[0:1];
    // compute result, and feedback = compute + element memory
    logic                 cr_v[0:3];
    logic                 cr_r[0:3];
    neo_result_t          cr_b[0:3];
    logic                 fb_v[0:3];
    logic                 fb_r[0:3];
    neo_result_t          fb_b[0:3];
    // operand read
    logic                 rd_v[0:5];
    logic                 rd_r[0:5];
    neo_rf_read_req_t     rd_b[0:5];
    logic                 rd_vr[0:5];
    logic                 rd_gpr[0:5];
    logic                 rd_fpr[0:5];
    logic                 rs_v[0:5];
    logic                 rs_r[0:5];
    neo_rf_read_rsp_t     rs_b[0:5];
    // result write, and part done
    logic                 pb_v[0:3];
    logic                 pb_r[0:3];
    neo_result_t          pb_b[0:3];
    logic                 to_prf[0:3];
    logic                 pd_v[0:7];                    //0~3 PRF, 4~7 scalar
    logic                 pd_r[0:7];
    neo_completion_t      pd_b[0:7];

    // ========== PRF Ports ==========
    logic                 p_rv[0:7];
    logic                 p_rr[0:7];
    neo_rf_read_req_t     p_rb[0:7];
    logic                 p_sv[0:7];
    logic                 p_sr[0:7];
    neo_rf_read_rsp_t     p_sb[0:7];
    logic                 p_wv[0:3];
    logic                 p_wr[0:3];
    neo_result_t          p_wb[0:3];
    logic                 p_av[0:3];
    logic                 p_ar[0:3];
    neo_write_ack_t       p_ab[0:3];

    // ========== Notice Queue ==========
    //pick every VR destination in publish
    always_comb begin
        neo_phys_ref_t r;
        r      = neo_phys_ref_t'('0);
        n_push = 0;
        for (int i = 0; i < 64; i++) begin
            push_ref[i]  = '0;
            push_hart[i] = 0;
        end
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                for (int d = 0; d < 8; d++) begin
                    r = publish_bits_i[p].new_dst[n*8+d];
                    if(publish_valid_i[p] && n < int'(publish_bits_i[p].count) && r.valid && r.file == NEO_REGFILE_VR) begin
                        push_ref[n_push[5:0]]  = r;
                        push_hart[n_push[5:0]] = publish_bits_i[p].uops[n].id.arch.hart;
                        n_push++;
                    end
                end
    end

    assign n_pop = (int'(aq_count_q) >= 8)? 8 : int'(aq_count_q);

    always_ff @(posedge clk_i) begin
        if(rst_ni)
            for (int i = 0; i < 64; i++)
                if(i < n_push) aq_ref[$unsigned(9'((int'(aq_tail_q)+i)%QD))] <= push_ref[i];
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni)
            for (int i = 0; i < 64; i++)
                if(i < n_push) aq_hart[$unsigned(9'((int'(aq_tail_q)+i)%QD))] <= push_hart[i];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) aq_tail_q <= 0;
        else        aq_tail_q <= 10'((int'(aq_tail_q) + n_push) % QD);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) aq_head_q <= 0;
        else        aq_head_q <= 10'((int'(aq_head_q) + n_pop) % QD);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) aq_count_q <= 0;
        else        aq_count_q <= 10'(int'(aq_count_q) + n_push - n_pop);
    end

    // ========== Notice To PRF ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 8; i++) av_q[i] <= 0;
        else        for (int i = 0; i < 8; i++) av_q[i] <= i < n_pop;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 8; i++) ab_q[i] <= '0;
        else
            for (int i = 0; i < 8; i++)
                if(i < n_pop) ab_q[i] <= aq_ref[$unsigned(9'((int'(aq_head_q)+i)%QD))];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int i = 0; i < 8; i++) ah_q[i] <= 0;
        else
            for (int i = 0; i < 8; i++)
                if(i < n_pop) ah_q[i] <= aq_hart[$unsigned(9'((int'(aq_head_q)+i)%QD))];
    end

    //+1 when pushed, -1 when it goes into PRF
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            pend_d[h] = pend_q[h];
            for (int i = 0; i < 64; i++) if(i < n_push && push_hart[i] == 2'(h)) pend_d[h] = pend_d[h] + 10'd1;
            for (int i = 0; i < 8; i++)  if(av_q[i] && ah_q[i] == 2'(h))         pend_d[h] = pend_d[h] - 10'd1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) pend_q[h] <= 0;
        else        for (int h = 0; h < NEO_HARTS; h++) pend_q[h] <= pend_d[h];
    end

    // ========== 2 Harts -> 4 Slots ==========
    always_comb begin
        for (int h = 0; h < 4; h++) pend4[h] = '0;
        for (int h = 0; h < NEO_HARTS; h++) pend4[h] = pend_q[h];
    end

    always_comb begin
        vq_req = 0;
        for (int h = 0; h < NEO_HARTS; h++) vq_req[h] = ctrl_quiesce_req_i[h];
    end

    always_comb begin
        vfv = 0;
        for (int h = 0; h < NEO_HARTS; h++) vfv[h] = ctrl_flush_valid_i[h];
    end

    always_comb begin
        for (int h = 0; h < 4; h++) vflush[h] = '0;
        for (int h = 0; h < NEO_HARTS; h++) vflush[h] = ctrl_flush_i[h];
    end

    //compute and PRF stop after the sequencer is empty
    assign child_quiesce = vq_req & seq_quiet;
    assign prf_quiesce   = child_quiesce[NEO_HARTS-1:0];

    for (genvar h = 0; h < 4; h++) begin : g_slot
        if(h < NEO_HARTS) begin : g_hart
            assign sq_hs_v[h]                = head_valid_i[h] && head_bits_i[h].operation == NEO_HEAD_OP_VECTOR_STORE;
            assign sq_hs_b[h]                = head_bits_i[h];
            assign head_ready_o[h]           = sq_hs_r[h];
            assign head_done_valid_o[h]      = sq_hd_v[h];
            assign head_done_bits_o[h]       = sq_hd_b[h];
            assign sq_hd_r[h]                = head_done_ready_i[h];
            assign complete_valid_o[h]       = sq_cm_v[h];
            assign complete_bits_o[h]        = sq_cm_b[h];
            assign sq_cm_r[h]                = complete_ready_i[h];
            assign memory_valid_o[h]         = sq_mv[h];
            assign memory_bits_o[h]          = sq_mb[h];
            assign sq_mr[h]                  = memory_ready_i[h];
            assign chunk_valid_o[h]          = sq_ck_v[h];
            assign chunk_bits_o[h]           = sq_ck_b[h];
            assign sq_ck_r[h]                = chunk_ready_i[h];
            assign sq_ckr_v[h]               = chunk_response_valid_i[h];
            assign sq_ckr_b[h]               = chunk_response_bits_i[h];
            assign chunk_response_ready_o[h] = sq_ckr_r[h];
            assign mr_v[h]                   = memory_result_valid_i[h];
            assign mr_b[h]                   = memory_result_bits_i[h];
            assign memory_result_ready_o[h]  = mr_r[h];
            assign sa_v[h]                   = scalar_ack_valid_i[h];
            assign sa_b[h]                   = scalar_ack_bits_i[h];
            assign scalar_ack_ready_o[h]     = sa_r[h];
            assign sc_r[h]                   = scalar_ready_i[h];
        end
        else begin : g_none
            assign sq_hs_v[h]                = 0;
            assign sq_hs_b[h]                = '0;
            assign sq_hd_r[h]                = 0;
            assign sq_cm_r[h]                = 0;
            assign sq_mr[h]                  = 0;
            assign sq_ck_r[h]                = 0;
            assign sq_ckr_v[h]               = 0;
            assign sq_ckr_b[h]               = '0;
            assign mr_v[h]                   = 0;
            assign mr_b[h]                   = '0;
            assign sa_v[h]                   = 0;
            assign sa_b[h]                   = '0;
            assign sc_r[h]                   = 0;
        end
    end

    // ========== Descriptor Hold ==========
    // Same hart must enter in order. If a younger one fills all slots first, the older one can never enter (deadlock).
    // So wait when an older one is still at another input or in another hold register.
    for (genvar p = 0; p < 4; p++) begin : g_desc
        logic                st_v_q;
        neo_vec_descriptor_t st_q;
        logic [1:0]          ih;
        logic                clear;                     //all notices are in PRF
        logic                dead_in;
        logic                older_in;
        logic                older_hold;
        logic                take;

        assign ih      = descriptor_bits_i[p].op.id.arch.hart;
        assign clear   = pend4[ih] == 0;
        assign dead_in = killed(descriptor_bits_i[p].op.id.arch, vflush[ih], vfv[ih]);
        assign take    = descriptor_valid_i[p] && descriptor_ready_o[p] && !dead_in;

        always_comb begin
            older_in = 0;
            for (int q = 0; q < 4; q++)
                if(q != p && descriptor_valid_i[q] && !dh_dead[q] && descriptor_bits_i[q].op.id.arch.hart == ih &&
                   seq_younger(descriptor_bits_i[p].op.id.arch.seq, descriptor_bits_i[q].op.id.arch.seq))
                    older_in = 1;
        end

        always_comb begin
            older_hold = 0;
            for (int q = 0; q < 4; q++)
                if(q != p && dh_v[q] && dh_b[q].op.id.arch.hart == st_q.op.id.arch.hart &&
                   seq_younger(st_q.op.id.arch.seq, dh_b[q].op.id.arch.seq))
                    older_hold = 1;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)                              st_v_q <= 0;
            else if(take)                            st_v_q <= 1;
            else if(desc_valid[p] && desc_ready[p]) st_v_q <= 0;
        end

        always_ff @(posedge clk_i or negedge rst_ni) begin
            if(!rst_ni)   st_q <= '0;
            else if(take) st_q <= descriptor_bits_i[p];
        end

        //a flushed one is still offered, the sequencer drops it
        assign dh_v[p]               = st_v_q;
        assign dh_b[p]               = st_q;
        assign dh_dead[p]            = dead_in;
        assign descriptor_ready_o[p] = !st_v_q && (dead_in || (clear && !older_in));
        assign desc_valid[p]         = st_v_q && !older_hold;
        assign desc_bits[p]          = st_q;
    end

    // ========== Units ==========
    neo_vec_sequencer u_seq (
        .clk_i,
        .rst_ni,
        .init_done_o           (seq_init),
        .ctrl_quiesce_req_i    (vq_req),
        .ctrl_quiescent_o      (seq_quiet),
        .vmem_request_valid_o  (sq_ck_v),
        .vmem_request_bits_o   (sq_ck_b),
        .vmem_request_ready_i  (sq_ck_r),
        .vmem_response_valid_i (sq_ckr_v),
        .vmem_response_bits_i  (sq_ckr_b),
        .vmem_response_ready_o (sq_ckr_r),
        .ctrl_flush_i          (vflush),
        .ctrl_flush_valid_i    (vfv),
        .ctrl_flush_ack_o      (seq_ack),
        .descriptor_valid_i    (desc_valid),
        .descriptor_bits_i     (desc_bits),
        .descriptor_ready_o    (desc_ready),
        .execute_valid_o       (ex_v),
        .execute_bits_o        (ex_b),
        .execute_ready_i       (ex_r),
        .read_valid_o          (rd_v),
        .read_bits_o           (rd_b),
        .read_ready_i          (rd_r),
        .read_response_valid_i (rs_v),
        .read_response_bits_i  (rs_b),
        .read_response_ready_o (rs_r),
        .memory_valid_o        (sq_mv),
        .memory_bits_o         (sq_mb),
        .memory_ready_i        (sq_mr),
        .part_done_valid_i     (pd_v),
        .part_done_bits_i      (pd_b),
        .part_done_ready_o     (pd_r),
        .feedback_valid_i      (fb_v),
        .feedback_bits_i       (fb_b),
        .feedback_ready_o      (fb_r),
        .publish_valid_o       (pb_v),
        .publish_bits_o        (pb_b),
        .publish_ready_i       (pb_r),
        .complete_valid_o      (sq_cm_v),
        .complete_bits_o       (sq_cm_b),
        .complete_ready_i      (sq_cm_r),
        .head_service_valid_i  (sq_hs_v),
        .head_service_bits_i   (sq_hs_b),
        .head_service_ready_o  (sq_hs_r),
        .head_done_valid_o     (sq_hd_v),
        .head_done_bits_o      (sq_hd_b),
        .head_done_ready_i     (sq_hd_r)
    );

    neo_vec_compute u_compute (
        .clk_i,
        .rst_ni,
        .init_done_o        (cmp_init),
        .ctrl_quiesce_req_i (child_quiesce),
        .ctrl_quiescent_o   (cmp_quiet),
        .ctrl_flush_i       (vflush),
        .ctrl_flush_valid_i (vfv),
        .ctrl_flush_ack_o   (cmp_ack),
        .execute_valid_i    (ex_v),
        .execute_bits_i     (ex_b),
        .execute_ready_o    (ex_r),
        .result_valid_o     (cr_v),
        .result_bits_o      (cr_b),
        .result_ready_i     (cr_r)
    );

    neo_vector_prf #(
        .FLUSH_DEAD_ONLY (0)
    ) u_prf (
        .clk_i,
        .rst_ni,
        .init_done_o        (prf_init),
        .ctrl_quiesce_req_i (prf_quiesce),
        .ctrl_quiescent_o   (prf_quiet),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o   (prf_ack),
        .read_valid_i       (p_rv),
        .read_bits_i        (p_rb),
        .read_ready_o       (p_rr),
        .response_valid_o   (p_sv),
        .response_bits_o    (p_sb),
        .response_ready_i   (p_sr),
        .write_valid_i      (p_wv),
        .write_bits_i       (p_wb),
        .write_ready_o      (p_wr),
        .written_valid_o    (p_av),
        .written_bits_o     (p_ab),
        .written_ready_i    (p_ar),
        .allocate_valid_i   (av_q),
        .allocate_bits_i    (ab_q)
    );

    // ========== Operand Read ==========
    always_comb begin
        for (int r = 0; r < 6; r++) begin
            rd_vr[r]  = rd_b[r].physical.file == NEO_REGFILE_VR;
            rd_gpr[r] = rd_b[r].physical.file == NEO_REGFILE_GPR;
            rd_fpr[r] = rd_b[r].physical.file == NEO_REGFILE_FPR;
        end
    end

    //PRF lane 6 7 not used
    always_comb begin
        for (int r = 0; r < 8; r++) begin
            p_rv[r] = 0;
            p_rb[r] = '0;
        end
        for (int r = 0; r < 6; r++) begin
            p_rv[r] = rd_v[r] && rd_vr[r];
            p_rb[r] = rd_b[r];
        end
    end

    always_comb begin
        for (int r = 0; r < 6; r++) begin
            gpr_read_valid_o[r] = rd_v[r] && rd_gpr[r];
            gpr_read_bits_o[r]  = rd_b[r];
            fpr_read_valid_o[r] = rd_v[r] && rd_fpr[r];
            fpr_read_bits_o[r]  = rd_b[r];
        end
    end

    always_comb begin
        for (int r = 0; r < 6; r++) begin
            if(rd_vr[r])       rd_r[r] = p_rr[r];
            else if(rd_gpr[r]) rd_r[r] = gpr_read_ready_i[r];
            else               rd_r[r] = fpr_read_ready_i[r];
        end
    end

    //response : PRF > GPR > FPR
    always_comb begin
        for (int r = 0; r < 6; r++) begin
            rs_v[r] = p_sv[r] || gpr_response_valid_i[r] || fpr_response_valid_i[r];
            rs_b[r] = '0;
            if(p_sv[r])                      rs_b[r] = p_sb[r];
            else if(gpr_response_valid_i[r]) rs_b[r] = gpr_response_bits_i[r];
            else if(fpr_response_valid_i[r]) rs_b[r] = fpr_response_bits_i[r];
        end
    end

    always_comb begin
        for (int r = 0; r < 8; r++) p_sr[r] = 1;
        for (int r = 0; r < 6; r++) p_sr[r] = p_sv[r] && rs_r[r];
    end

    always_comb begin
        for (int r = 0; r < 6; r++) begin
            gpr_response_ready_o[r] = !p_sv[r] && gpr_response_valid_i[r] && rs_r[r];
            fpr_response_ready_o[r] = !p_sv[r] && !gpr_response_valid_i[r] && fpr_response_valid_i[r] && rs_r[r];
        end
    end

    // ========== Result Write ==========
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            to_prf[h] = pb_b[h].dst.file == NEO_REGFILE_VR;
            p_wv[h]   = pb_v[h] && to_prf[h];
            p_wb[h]   = pb_b[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            scalar_valid_o[h] = pb_v[h] && !to_prf[h];
            scalar_bits_o[h]  = pb_b[h];
        end
    end

    always_comb begin
        for (int h = 0; h < 4; h++) pb_r[h] = (to_prf[h])? p_wr[h] : sc_r[h];
    end

    //part done : 0~3 PRF, 4~7 scalar
    always_comb begin
        for (int h = 0; h < 4; h++) begin
            pd_v[h]        = p_av[h];
            pd_b[h]        = '0;
            pd_b[h].id     = p_ab[h].id;
            pd_b[h].status = p_ab[h].status;
            pd_b[h].kind   = NEO_COMPLETION_KIND_PART;
            pd_v[h+4]      = sa_v[h];
            pd_b[h+4]      = sa_b[h];
        end
    end

    always_comb begin
        for (int h = 0; h < 4; h++) begin
            p_ar[h] = pd_r[h];
            sa_r[h] = pd_r[h+4];
        end
    end

    // ========== Feedback ==========
    for (genvar h = 0; h < 4; h++) begin : g_feedback
        neo_rv_mux2 #(
            .T (neo_result_t)
        ) u_fb (
            .clk_i,
            .rst_ni,
            .a_valid_i (cr_v[h]),
            .a_ready_o (cr_r[h]),
            .a_bits_i  (cr_b[h]),
            .b_valid_i (mr_v[h]),
            .b_ready_o (mr_r[h]),
            .b_bits_i  (mr_b[h]),
            .valid_o   (fb_v[h]),
            .ready_i   (fb_r[h]),
            .bits_o    (fb_b[h])
        );
    end

    // ========== Init / Quiet / Flush Ack ==========
    assign init_done_o = seq_init && cmp_init && prf_init;

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            ctrl_quiescent_o[h] = seq_quiet[h] && cmp_quiet[h] && prf_quiet[h] && pend_q[h] == 0;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) ctrl_flush_ack_o[h] = seq_ack[h] && cmp_ack[h] && prf_ack[h];
    end

endmodule
