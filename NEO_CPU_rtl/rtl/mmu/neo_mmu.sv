// =====================================================================
// File        : neo_mmu.sv
// Author      : Neo Tsai
// Description : MMU subsystem: 2 instruction + 4 data micro-TLBs (lanes 0..1 / 2..5),
//               the shared L2 TLB, the page-table walker and the PMP/PMA unit (the
//               walker uses PMP lanes 0..1; lanes 2..7 of neo_pmp_pma are unused
//               here). SFENCE-style invalidates are broadcast to all eight translation
//               holders and acknowledged once every one has acknowledged. Walker line
//               requests use client 5; the atomic port provides Svadu compare-and-set
//               updates. Private per-hart non-leaf/G caches are inside the PTW.
// Interface   : 6 TLB request lanes (0..1 fetch, 2..5 data), 2 line ports and 1 atomic
//               port to the cache, one invalidate port, 4 load probes, L1D prefetch
//               translation, 2 fetch fast lookups.
// Note        : l1_dv / l1_dr, l2_dv / l2_dr, pt_dv / pt_dr are declared but
//               never used.
//               l1_db, l2_db, pt_db are connected but never read (the acks
//               are captured from the valid only).
//               PMP lanes 2..7 are tied off.
// =====================================================================
module neo_mmu #(
    parameter logic [55:0]  PMA_LO[0:3]   = neo_mmu_pkg::DEFAULT_PMA_LO,
    parameter logic [55:0]  PMA_HI[0:3]   = neo_mmu_pkg::DEFAULT_PMA_HI,
    parameter logic [7:0]   PMA_ATTR[0:3] = neo_mmu_pkg::DEFAULT_PMA_ATTR,
    parameter logic [3:0]   PMA_PERM[0:3] = neo_mmu_pkg::DEFAULT_PMA_PERM
) (
    // ========== Clock / Reset ==========
    input  logic                                                clk_i,
    input  logic                                                rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_quiescent_o,
    output logic                                                init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t                  ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]        ctrl_flush_ack_o,

    // ========== TLB Request / Response ==========
    input  logic                                                request_valid_i[0:5],
    input  neo_contract_types_pkg::neo_tlb_req_t                request_bits_i[0:5],
    output logic                                                request_ready_o[0:5],
    output logic                                                response_valid_o[0:5],
    output neo_contract_types_pkg::neo_tlb_rsp_t                response_bits_o[0:5],
    input  logic                                                response_ready_i[0:5],
    // ========== PTW Line Port ==========
    output logic                                                line_valid_o[0:1],
    output neo_contract_types_pkg::neo_line_req_t               line_bits_o[0:1],
    input  logic                                                line_ready_i[0:1],
    input  logic                                                line_response_valid_i[0:1],
    input  neo_contract_types_pkg::neo_line_rsp_t               line_response_bits_i[0:1],
    output logic                                                line_response_ready_o[0:1],
    // ========== Svadu Atomic ==========
    output logic                                                atomic_valid_o,
    output neo_contract_types_pkg::neo_mem_op_t                 atomic_bits_o,
    input  logic                                                atomic_ready_i,
    input  logic                                                atomic_result_valid_i,
    input  neo_contract_types_pkg::neo_result_t                 atomic_result_bits_i,
    output logic                                                atomic_result_ready_o,
    // ========== Invalidate ==========
    input  logic                                                invalidate_valid_i,
    input  neo_contract_types_pkg::neo_translation_invalidate_t invalidate_bits_i,
    output logic                                                invalidate_ready_o,
    output logic                                                invalidated_valid_o,
    output neo_contract_types_pkg::neo_order_rsp_t              invalidated_bits_o,
    input  logic                                                invalidated_ready_i,
    // ========== Context / PMP Config ==========
    input  neo_contract_types_pkg::neo_context_t                context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [63:0]                                         pmp_config_i[0:neo_contract_types_pkg::NEO_HARTS*80-1],
    // ========== Load Probe ==========
    // side-effect-free load lookups of the four data micro-TLBs (see neo_tlb_l1)
    input  logic                                                probe_valid_i[0:3],
    input  logic [1:0]                                          probe_hart_i[0:3],
    input  logic [63:0]                                         probe_va_i[0:3],
    input  logic [2:0]                                          probe_size_i[0:3],
    output logic                                                probe_hit_o[0:3],
    output logic [55:0]                                         probe_pa_o[0:3],
    output logic [7:0]                                          probe_pma_o[0:3],
    // ========== L1D Prefetch ==========
    // L1D prefetch translation (no walk, lowest priority; see neo_tlb_l2 PF): pf_tag_i comes back with the answer, a
    // line of a plain cacheable page the hart may read
    input  logic                                                pf_valid_i,
    input  logic [1:0]                                          pf_hart_i,
    input  logic [63:0]                                         pf_va_i,
    input  logic [15:0]                                         pf_tag_i,
    output logic                                                pf_ready_o,
    output logic                                                pf_rsp_valid_o,
    output logic [49:0]                                         pf_rsp_line_o,
    output logic [1:0]                                          pf_rsp_hart_o,
    output logic [15:0]                                         pf_rsp_tag_o,
    // ========== Fetch Fast Lookup ==========
    input  logic                                                fetch_lookup_valid_i[0:1],
    input  neo_contract_types_pkg::neo_tlb_req_t                fetch_lookup_bits_i[0:1],
    output neo_contract_types_pkg::neo_tlb_fast_t               fetch_result_o[0:1]
);
    // PF_FILL: L2 TLB prefetch answer also goes to the L1 TLB of the load unit that asked it (pf_tag_i[9:8])

    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // ========== L1 <-> L2 ==========
    logic                 l1_mv[0:5];
    logic                 l1_mr[0:5];
    logic                 l1_fv[0:5];
    logic                 l1_fr[0:5];
    neo_tlb_req_t         l1_mb[0:5];
    neo_tlb_rsp_t         l1_fb[0:5];
    logic                 l1_iv[0:5];
    logic                 l1_ir[0:5];
    logic                 l1_dv[0:5];   //not use
    logic                 l1_dr[0:5];   //not use
    neo_order_rsp_t       l1_db[0:5];
    logic [NEO_HARTS-1:0] l1_q[0:5];
    logic [NEO_HARTS-1:0] l1_a[0:5];
    logic                 l1_init[0:5];
    // ========== L2 <-> PTW ==========
    logic                 wv[0:3];
    logic                 wr[0:3];
    logic                 dv[0:3];
    logic                 dr[0:3];
    neo_tlb_req_t         wb[0:3];
    neo_tlb_rsp_t         db[0:3];
    logic                 l2_iv;
    logic                 l2_ir;
    logic                 l2_dv;   //not use
    logic                 l2_dr;   //not use
    neo_order_rsp_t       l2_db;
    logic [NEO_HARTS-1:0] l2_q;
    logic [NEO_HARTS-1:0] l2_a;
    logic                 l2_init;
    logic                 pt_iv;
    logic                 pt_ir;
    logic                 pt_dv;   //not use
    logic                 pt_dr;   //not use
    neo_order_rsp_t       pt_db;
    logic [NEO_HARTS-1:0] pt_q;
    logic [NEO_HARTS-1:0] pt_a;
    logic                 pt_init;
    // ========== PTW <-> PMP ==========
    logic                 pqv[0:1];
    logic                 pqr[0:1];
    logic                 prv[0:1];
    logic                 prr[0:1];
    neo_pmp_req_t         pqb[0:1];
    neo_tlb_rsp_t         prb[0:1];
    logic                 pm_rqv[0:7];
    logic                 pm_rqr[0:7];
    logic                 pm_rsv[0:7];
    logic                 pm_rsr[0:7];
    neo_pmp_req_t         pm_rqb[0:7];
    neo_tlb_rsp_t         pm_rsb[0:7];
    logic [NEO_HARTS-1:0] pm_q;
    logic [NEO_HARTS-1:0] pm_a;
    logic                 pm_init;

    // ========== Invalidate ==========
    logic                        ib_v_q;
    neo_translation_invalidate_t ib_q;
    logic [7:0]                  sent_q;
    logic [7:0]                  ack_q;
    logic                        out_v_q;
    neo_order_rsp_t              out_q;
    logic                        child_iv[0:7]; //0~5 L1, 6 L2, 7 PTW
    logic                        child_ir[0:7];
    logic                        child_ack[0:7];
    logic                        ib_take;
    logic                        ib_done;
    // ========== L1 Side Ports ==========
    neo_tlb_fast_t               l1_fast[0:5];
    logic [63:0]                 pf_rva;
    neo_tlb_rsp_t                pf_rbits;
    logic                        l1_ph[0:5];
    logic [55:0]                 l1_ppa[0:5];
    logic [7:0]                  l1_ppma[0:5];

    //lane0,1給PTW 其他tie off
    always_comb begin
        for (int l = 0; l < 8; l++) begin
            pm_rqv[l] = 0;
            pm_rqb[l] = '0;
            pm_rsr[l] = 1;
        end
        for (int l = 0; l < 2; l++) begin
            pm_rqv[l] = pqv[l];
            pm_rqb[l] = pqb[l];
            pm_rsr[l] = prr[l];
            pqr[l]    = pm_rqr[l];
            prv[l]    = pm_rsv[l];
            prb[l]    = pm_rsb[l];
        end
    end

    // ========== Invalidate Broadcast ==========
    // send to all 8 children, answer after every child acks
    assign ib_take = invalidate_valid_i && invalidate_ready_o;
    assign ib_done = ib_v_q && (&sent_q) && (&ack_q);

    always_comb begin
        for (int c = 0; c < 8; c++) child_iv[c] = ib_v_q && !sent_q[c];
    end

    always_comb begin
        for (int c = 0; c < 6; c++) child_ack[c] = l1_iv[c];
        child_ack[6] = l2_iv;
        child_ack[7] = pt_iv;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      ib_v_q <= 0;
        else if(ib_done) ib_v_q <= 0;
        else if(ib_take) ib_v_q <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      ib_q <= '0;
        else if(ib_take) ib_q <= invalidate_bits_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) sent_q <= '0;
        else begin
            if(ib_take) sent_q <= '0;
            for (int c = 0; c < 8; c++) if(child_iv[c] && child_ir[c]) sent_q[c] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ack_q <= '0;
        else begin
            if(ib_take) ack_q <= '0;
            for (int c = 0; c < 8; c++) if(child_ack[c]) ack_q[c] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                             out_v_q <= 0;
        else if(out_v_q && invalidated_ready_i) out_v_q <= 0;
        else if(ib_done)                        out_v_q <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) out_q <= '0;
        else if(ib_done) begin
            out_q        <= '0;
            out_q.tag    <= ib_q.transaction;
            out_q.status <= NEO_STATUS_OK;
        end
    end

    assign invalidate_ready_o  = init_done_o && !ib_v_q && !out_v_q;
    assign invalidated_valid_o = out_v_q;
    assign invalidated_bits_o  = (out_v_q)? out_q : '0;

    // always take the ack
    always_comb begin
        for (int c = 0; c < 6; c++) l1_ir[c] = 1;
    end

    assign l2_ir = 1'b1;
    assign pt_ir = 1'b1;

    // ========== L1 TLB ==========
    for (genvar p = 0; p < 2; p++) assign fetch_result_o[p] = l1_fast[p];
    //probe只接data的L1 (2..5)
    for (genvar k = 0; k < 4; k++) begin : g_probe
        assign probe_hit_o[k] = l1_ph[2+k];
        assign probe_pa_o[k]  = l1_ppa[2+k];
        assign probe_pma_o[k] = l1_ppma[2+k];
    end
    genvar g;
    generate
        for (g = 0; g < 6; g++) begin : g_l1
            neo_tlb_l1 #(
                .IS_FETCH (g < 2) //0,1 fetch
            ) u_l1 (
                .fast_lookup_valid_i (g < 2 ? fetch_lookup_valid_i[g<2?g:0] : 1'b0),
                .fast_lookup_bits_i  (g < 2 ? fetch_lookup_bits_i[g<2?g:0] : '0),
                .fast_block_i        (invalidate_valid_i || ib_v_q || out_v_q),
                .fast_result_o       (l1_fast[g]),
                .clk_i,
                .rst_ni,
                .init_done_o         (l1_init[g]),
                .ctrl_quiesce_req_i,
                .ctrl_quiescent_o    (l1_q[g]),
                .ctrl_flush_i,
                .ctrl_flush_valid_i,
                .ctrl_flush_ack_o    (l1_a[g]),
                .request_valid_i     (request_valid_i[g]),
                .request_bits_i      (request_bits_i[g]),
                .request_ready_o     (request_ready_o[g]),
                .response_valid_o    (response_valid_o[g]),
                .response_bits_o     (response_bits_o[g]),
                .response_ready_i    (response_ready_i[g]),
                .miss_valid_o        (l1_mv[g]),
                .miss_bits_o         (l1_mb[g]),
                .miss_ready_i        (l1_mr[g]),
                .refill_valid_i      (l1_fv[g]),
                .refill_bits_i       (l1_fb[g]),
                .refill_ready_o      (l1_fr[g]),
                .invalidate_valid_i  (child_iv[g]),
                .invalidate_bits_i   (ib_q),
                .invalidate_ready_o  (child_ir[g]),
                .invalidated_valid_o (l1_iv[g]),
                .invalidated_bits_o  (l1_db[g]),
                .invalidated_ready_i (l1_ir[g]),
                .context_i,
                .probe_valid_i (g >= 2 ? probe_valid_i[g>=2?g-2:0] : 1'b0),
                .probe_hart_i  (probe_hart_i[g>=2?g-2:0]),
                .probe_va_i    (probe_va_i[g>=2?g-2:0]),
                .probe_size_i  (probe_size_i[g>=2?g-2:0]),
                .probe_hit_o   (l1_ph[g]),
                .probe_pa_o    (l1_ppa[g]),
                .probe_pma_o   (l1_ppma[g]),
                .pfi_valid_i   (g >= 2 && pf_rsp_valid_o && pf_rsp_tag_o[9:8] == 2'(g - 2)),
                .pfi_hart_i    (pf_rsp_hart_o),
                .pfi_va_i      (pf_rva),
                .pfi_bits_i    (pf_rbits)
            );
        end
    endgenerate
    // ========== L2 TLB ==========
    logic         l2_rv[0:5];
    logic         l2_rr[0:5];
    logic         l2_sv[0:5];
    logic         l2_sr[0:5];
    neo_tlb_req_t l2_rb[0:5];
    neo_tlb_rsp_t l2_sb[0:5];

    always_comb begin
        for (int i = 0; i < 6; i++) begin
            l2_rv[i] = l1_mv[i];
            l2_rb[i] = l1_mb[i];
            l1_mr[i] = l2_rr[i];
            l1_fv[i] = l2_sv[i];
            l1_fb[i] = l2_sb[i];
            l2_sr[i] = l1_fr[i];
        end
    end

    neo_tlb_l2 u_l2 (
        .clk_i,
        .rst_ni,
        .init_done_o         (l2_init),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o    (l2_q),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o    (l2_a),
        .request_valid_i     (l2_rv),
        .request_bits_i      (l2_rb),
        .request_ready_o     (l2_rr),
        .response_valid_o    (l2_sv),
        .response_bits_o     (l2_sb),
        .response_ready_i    (l2_sr),
        .walk_valid_o        (wv),
        .walk_bits_o         (wb),
        .walk_ready_i        (wr),
        .walked_valid_i      (dv),
        .walked_bits_i       (db),
        .walked_ready_o      (dr),
        .invalidate_valid_i  (child_iv[6]),
        .invalidate_bits_i   (ib_q),
        .invalidate_ready_o  (child_ir[6]),
        .invalidated_valid_o (l2_iv),
        .invalidated_bits_o  (l2_db),
        .invalidated_ready_i (l2_ir),
        .context_i,
        .pf_valid_i,
        .pf_hart_i,
        .pf_va_i,
        .pf_tag_i,
        .pf_ready_o,
        .pf_rsp_valid_o,
        .pf_rsp_hart_o,
        .pf_rsp_tag_o,
        .pf_rsp_va_o         (pf_rva),
        .pf_rsp_bits_o       (pf_rbits)
    );
    assign pf_rsp_line_o = pf_rbits.pa[55:6];

    // ========== PTW ==========
    neo_ptw u_ptw (
        .clk_i,
        .rst_ni,
        .init_done_o          (pt_init),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o     (pt_q),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o     (pt_a),
        .walk_valid_i         (wv),
        .walk_bits_i          (wb),
        .walk_ready_o         (wr),
        .walked_valid_o       (dv),
        .walked_bits_o        (db),
        .walked_ready_i       (dr),
        .line_valid_o,
        .line_bits_o,
        .line_ready_i,
        .line_response_valid_i,
        .line_response_bits_i,
        .line_response_ready_o,
        .atomic_valid_o,
        .atomic_bits_o,
        .atomic_ready_i,
        .atomic_result_valid_i,
        .atomic_result_bits_i,
        .atomic_result_ready_o,
        .invalidate_valid_i   (child_iv[7]),
        .invalidate_bits_i    (ib_q),
        .invalidate_ready_o   (child_ir[7]),
        .invalidated_valid_o  (pt_iv),
        .invalidated_bits_o   (pt_db),
        .invalidated_ready_i  (pt_ir),
        .context_i,
        .pmp_request_valid_o  (pqv),
        .pmp_request_bits_o   (pqb),
        .pmp_request_ready_i  (pqr),
        .pmp_response_valid_i (prv),
        .pmp_response_bits_i  (prb),
        .pmp_response_ready_o (prr)
    );

    // ========== PMP / PMA ==========
    neo_pmp_pma #(
        .REG_LO   (PMA_LO),
        .REG_HI   (PMA_HI),
        .REG_ATTR (PMA_ATTR),
        .REG_PERM (PMA_PERM)
    ) u_pmp (
        .clk_i,
        .rst_ni,
        .init_done_o      (pm_init),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o (pm_q),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o (pm_a),
        .request_valid_i  (pm_rqv),
        .request_bits_i   (pm_rqb),
        .request_ready_o  (pm_rqr),
        .response_valid_o (pm_rsv),
        .response_bits_o  (pm_rsb),
        .response_ready_i (pm_rsr),
        .context_i,
        .pmp_config_i
    );

    // ========== Init / Quiesce / Flush ==========
    always_comb begin
        init_done_o = l2_init & pt_init & pm_init;
        for (int k = 0; k < 6; k++) init_done_o = init_done_o & l1_init[k];
    end

    always_comb begin
        ctrl_quiescent_o = l2_q & pt_q & pm_q & ~{NEO_HARTS{ib_v_q | out_v_q}};
        for (int k = 0; k < 6; k++) ctrl_quiescent_o = ctrl_quiescent_o & l1_q[k];
    end

    always_comb begin
        ctrl_flush_ack_o = l2_a & pt_a & pm_a;
        for (int k = 0; k < 6; k++) ctrl_flush_ack_o = ctrl_flush_ack_o & l1_a[k];
    end
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_mmu_checks.svh"
`endif
`endif

endmodule
