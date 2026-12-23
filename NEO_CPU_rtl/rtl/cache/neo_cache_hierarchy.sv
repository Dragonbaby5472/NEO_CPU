// =====================================================================
// File        : neo_cache_hierarchy.sv
// Author      : Neo Tsai
// Description : Cache hierarchy below the L1s: line-request router (client ingress ->
//               slice by PA[6]), two L2 slices, one ACE agent per slice, and the probe
//               fan-out that reaches the L1I (probe lane 0) and the L1D (probe lane
//               1). Probe lane 2 (a separate atomic client) is unused: atomics execute
//               inside the L1D. Ingress numbering (router): 0 = L1I, 1 / 2 = L1D, 3 =
//               atomic, 4 / 5 = page-table walker. An order request is executed by the
//               L2 slice first and then by its ACE agent.
// Interface   : line clients x6, probes to L1I / L1D, order (fence / maintenance) x2,
//               ACE x2 slices, machine errors, PMP / context for prefetch.
// Note        : probe lane 2 固定不發, response ready 綁1
// =====================================================================
module neo_cache_hierarchy #(
    parameter logic [55:0] PMA_LO[0:3]  = neo_mmu_pkg::DEFAULT_PMA_LO,
    parameter logic [55:0] PMA_HI[0:3]  = neo_mmu_pkg::DEFAULT_PMA_HI,
    parameter logic [7:0] PMA_ATTR[0:3] = neo_mmu_pkg::DEFAULT_PMA_ATTR,
    parameter logic [3:0] PMA_PERM[0:3] = neo_mmu_pkg::DEFAULT_PMA_PERM
) (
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

    // ========== Line Clients (L1I / L1D / atomic / PTW) ==========
    input  logic                                         client_valid_i[0:5],
    input  neo_contract_types_pkg::neo_line_req_t        client_bits_i[0:5],
    output logic                                         client_ready_o[0:5],
    output logic                                         response_valid_o[0:5],
    output neo_contract_types_pkg::neo_line_rsp_t        response_bits_o[0:5],
    input  logic                                         response_ready_i[0:5],
    // ========== Probes To L1 ==========
    output logic                                         probe_valid_o[0:2],
    output neo_contract_types_pkg::neo_probe_req_t       probe_bits_o[0:2],
    input  logic                                         probe_ready_i[0:2],
    input  logic                                         probe_response_valid_i[0:2],
    input  neo_contract_types_pkg::neo_probe_rsp_t       probe_response_bits_i[0:2],
    output logic                                         probe_response_ready_o[0:2],
    // ========== Order ==========
    input  logic                                         order_valid_i[0:1],
    input  neo_contract_types_pkg::neo_order_req_t       order_bits_i[0:1],
    output logic                                         order_ready_o[0:1],
    output logic                                         ordered_valid_o[0:1],
    output neo_contract_types_pkg::neo_order_rsp_t       ordered_bits_o[0:1],
    input  logic                                         ordered_ready_i[0:1],
    // ========== ACE (per slice) ==========
    output logic                                         aw_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_aw_t          aw_bits_o[0:1],
    input  logic                                         aw_ready_i[0:1],
    output logic                                         w_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_w_t           w_bits_o[0:1],
    input  logic                                         w_ready_i[0:1],
    input  logic                                         b_valid_i[0:1],
    input  neo_contract_types_pkg::neo_ace_b_t           b_bits_i[0:1],
    output logic                                         b_ready_o[0:1],
    output logic                                         ar_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_ar_t          ar_bits_o[0:1],
    input  logic                                         ar_ready_i[0:1],
    input  logic                                         r_valid_i[0:1],
    input  neo_contract_types_pkg::neo_ace_r_t           r_bits_i[0:1],
    output logic                                         r_ready_o[0:1],
    input  logic                                         ac_valid_i[0:1],
    input  neo_contract_types_pkg::neo_ace_ac_t          ac_bits_i[0:1],
    output logic                                         ac_ready_o[0:1],
    output logic                                         cr_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_cr_t          cr_bits_o[0:1],
    input  logic                                         cr_ready_i[0:1],
    output logic                                         cd_valid_o[0:1],
    output neo_contract_types_pkg::neo_ace_cd_t          cd_bits_o[0:1],
    input  logic                                         cd_ready_i[0:1],
    output logic                                         rack_o[0:1],
    output logic                                         wack_o[0:1],
    // ========== Error / Prefetch Ctrl ==========
    output logic                                         machine_error_valid_o[0:3],
    output neo_contract_types_pkg::neo_machine_error_t   machine_error_bits_o[0:3],
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [63:0]                                  pmp_config_i[0:neo_contract_types_pkg::NEO_HARTS*80-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] prefetch_clear_i
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam logic [2:0] O_IDLE = 0, O_L2 = 1, O_L2W = 2, O_ACE = 3, O_ACEW = 4, O_OUT = 5; //L2先,再ACE

    // ========== Prefetch <-> Router ==========
    logic                 pf_v[0:6];
    logic                 pf_r[0:6];
    neo_line_req_t        pf_b[0:6];
    logic                 pfr_v[0:6];
    logic                 pfr_r[0:6];
    neo_line_rsp_t        pfr_b[0:6];
    logic                 pf_busy;
    logic                 pf_pause;
    logic [NEO_HARTS-1:0] pf_clear;
    logic                 pf_inv[0:3];
    logic [55:0]          pf_pa[0:3];
    // ========== Router <-> L2 ==========
    logic                 rt_init;
    logic [NEO_HARTS-1:0] rt_q;
    logic [NEO_HARTS-1:0] rt_a;
    logic                 sv[0:1];
    logic                 sr[0:1];
    neo_line_req_t        sb[0:1];
    logic                 rv[0:1];
    logic                 rr[0:1];
    neo_line_rsp_t        rb[0:1];
    // ========== L2 <-> ACE ==========
    logic                 l2_init[0:1];
    logic [NEO_HARTS-1:0] l2_q[0:1];
    logic [NEO_HARTS-1:0] l2_a[0:1];
    logic                 ace_init[0:1];
    logic [NEO_HARTS-1:0] ace_q[0:1];
    logic                 mv[0:1];          // memory
    logic                 mr[0:1];
    neo_line_req_t        mb[0:1];
    logic                 mrv[0:1];
    logic                 mrr[0:1];
    neo_line_rsp_t        mrb[0:1];
    logic                 pv[0:1];          // probe from the bus
    logic                 pr[0:1];
    neo_probe_req_t       pb[0:1];
    logic                 prv[0:1];
    logic                 prr[0:1];
    neo_probe_rsp_t       prb[0:1];
    // ========== Probe L2 -> Fan-out -> L1 ==========
    logic                 fo_busy;
    logic                 uv[0:1];
    logic                 ur[0:1];
    neo_probe_req_t       ub[0:1];
    logic                 urv[0:1];
    logic                 urr[0:1];
    neo_probe_rsp_t       urb[0:1];
    logic                 l1_v[0:1];
    logic                 l1_r[0:1];
    neo_probe_req_t       l1_b[0:1];
    logic                 l1r_v[0:1];
    logic                 l1r_r[0:1];
    neo_probe_rsp_t       l1r_b[0:1];
    // ========== Order ==========
    logic [2:0]           os_q[0:1];
    neo_order_req_t       oq_q[0:1];
    neo_order_rsp_t       orq_q[0:1];
    logic                 l2_done[0:1];
    logic                 ace_done[0:1];
    logic                 lov[0:1];         // to the L2
    logic                 lor[0:1];
    neo_order_req_t       lob[0:1];
    logic                 lodv[0:1];
    logic                 lodr[0:1];
    neo_order_rsp_t       lodb[0:1];
    logic                 aov[0:1];         // to the ACE agent
    logic                 aor[0:1];
    neo_order_req_t       aob[0:1];
    logic                 aodv[0:1];
    logic                 aodr[0:1];
    neo_order_rsp_t       aodb[0:1];

    // ========== Prefetch ==========
    // stop when quiesce or an order is running
    always_comb begin
        pf_pause = |ctrl_quiesce_req_i;
        for (int s = 0; s < 2; s++) if(order_valid_i[s] || os_q[s] != O_IDLE) pf_pause = 1;
    end

    assign pf_clear = prefetch_clear_i | ctrl_flush_valid_i;

    //probe打到的line也要讓prefetch知道
    always_comb begin
        for (int s = 0; s < 2; s++) begin
            pf_inv[s]   = pv[s] && pr[s];
            pf_pa[s]    = pb[s].pa;
            pf_inv[2+s] = uv[s] && ur[s];
            pf_pa[2+s]  = ub[s].pa;
        end
    end

    neo_prefetch #(
        .PMA_LO   (PMA_LO),
        .PMA_HI   (PMA_HI),
        .PMA_ATTR (PMA_ATTR),
        .PMA_PERM (PMA_PERM)
    ) u_prefetch (
        .clk_i,
        .rst_ni,
        .enable_i               (rt_init),
        .pause_i                (pf_pause),
        .clear_i                (pf_clear),
        .context_i,
        .pmp_config_i,
        .invalidate_valid_i     (pf_inv),
        .invalidate_pa_i        (pf_pa),
        .request_valid_i        (client_valid_i),
        .request_i              (client_bits_i),
        .request_ready_o        (client_ready_o),
        .response_valid_o       (response_valid_o),
        .response_o             (response_bits_o),
        .response_ready_i       (response_ready_i),
        .lower_valid_o          (pf_v),
        .lower_o                (pf_b),
        .lower_ready_i          (pf_r),
        .lower_response_valid_i (pfr_v),
        .lower_response_i       (pfr_b),
        .lower_response_ready_o (pfr_r),
        .busy_o                 (pf_busy),
        .issued_o               (),
        .useful_o               (),
        .denied_o               (),
        .rejected_o             ()
    );

    // ========== Router ==========
    neo_cache_router u_router (
        .clk_i,
        .rst_ni,
        .init_done_o               (rt_init),
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o          (rt_q),
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o          (rt_a),
        .client_request_valid_i    (pf_v[0:5]),
        .client_request_bits_i     (pf_b[0:5]),
        .client_request_ready_o    (pf_r[0:5]),
        .client_response_valid_o   (pfr_v[0:5]),
        .client_response_bits_o    (pfr_b[0:5]),
        .client_response_ready_i   (pfr_r[0:5]),
        .prefetch_request_valid_i  (pf_v[6]),
        .prefetch_request_bits_i   (pf_b[6]),
        .prefetch_request_ready_o  (pf_r[6]),
        .prefetch_response_valid_o (pfr_v[6]),
        .prefetch_response_bits_o  (pfr_b[6]),
        .prefetch_response_ready_i (pfr_r[6]),
        .slice_request_valid_o     (sv),
        .slice_request_bits_o      (sb),
        .slice_request_ready_i     (sr),
        .slice_response_valid_i    (rv),
        .slice_response_bits_i     (rb),
        .slice_response_ready_o    (rr)
    );

    // ========== L2 Slices + ACE ==========
    for (genvar g = 0; g < 2; g++) begin : g_s
        neo_l2_slice u_l2 (
            .clk_i,
            .rst_ni,
            .init_done_o             (l2_init[g]),
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o        (l2_q[g]),
            .ctrl_flush_i,
            .ctrl_flush_valid_i,
            .ctrl_flush_ack_o        (l2_a[g]),
            .machine_error_valid_o   (machine_error_valid_o[g]),
            .machine_error_bits_o    (machine_error_bits_o[g]),
            .request_valid_i         (sv[g]),
            .request_bits_i          (sb[g]),
            .request_ready_o         (sr[g]),
            .response_valid_o        (rv[g]),
            .response_bits_o         (rb[g]),
            .response_ready_i        (rr[g]),
            .memory_valid_o          (mv[g]),
            .memory_bits_o           (mb[g]),
            .memory_ready_i          (mr[g]),
            .memory_response_valid_i (mrv[g]),
            .memory_response_bits_i  (mrb[g]),
            .memory_response_ready_o (mrr[g]),
            .probe_valid_i           (pv[g]),
            .probe_bits_i            (pb[g]),
            .probe_ready_o           (pr[g]),
            .probe_response_valid_o  (prv[g]),
            .probe_response_bits_o   (prb[g]),
            .probe_response_ready_i  (prr[g]),
            .upper_probe_valid_o     (uv[g]),
            .upper_probe_bits_o      (ub[g]),
            .upper_probe_ready_i     (ur[g]),
            .upper_response_valid_i  (urv[g]),
            .upper_response_bits_i   (urb[g]),
            .upper_response_ready_o  (urr[g]),
            .order_valid_i           (lov[g]),
            .order_bits_i            (lob[g]),
            .order_ready_o           (lor[g]),
            .ordered_valid_o         (lodv[g]),
            .ordered_bits_o          (lodb[g]),
            .ordered_ready_i         (lodr[g])
        );

        neo_ace_master u_ace (
            .clk_i,
            .rst_ni,
            .init_done_o            (ace_init[g]),
            .ctrl_quiesce_req_i,
            .ctrl_quiescent_o       (ace_q[g]),
            .machine_error_valid_o  (machine_error_valid_o[g+2]),
            .machine_error_bits_o   (machine_error_bits_o[g+2]),
            .request_valid_i        (mv[g]),
            .request_bits_i         (mb[g]),
            .request_ready_o        (mr[g]),
            .response_valid_o       (mrv[g]),
            .response_bits_o        (mrb[g]),
            .response_ready_i       (mrr[g]),
            .probe_valid_o          (pv[g]),
            .probe_bits_o           (pb[g]),
            .probe_ready_i          (pr[g]),
            .probe_response_valid_i (prv[g]),
            .probe_response_bits_i  (prb[g]),
            .probe_response_ready_o (prr[g]),
            .order_valid_i          (aov[g]),
            .order_bits_i           (aob[g]),
            .order_ready_o          (aor[g]),
            .ordered_valid_o        (aodv[g]),
            .ordered_bits_o         (aodb[g]),
            .ordered_ready_i        (aodr[g]),
            .aw_valid_o             (aw_valid_o[g]),
            .aw_bits_o              (aw_bits_o[g]),
            .aw_ready_i             (aw_ready_i[g]),
            .w_valid_o              (w_valid_o[g]),
            .w_bits_o               (w_bits_o[g]),
            .w_ready_i              (w_ready_i[g]),
            .b_valid_i              (b_valid_i[g]),
            .b_bits_i               (b_bits_i[g]),
            .b_ready_o              (b_ready_o[g]),
            .ar_valid_o             (ar_valid_o[g]),
            .ar_bits_o              (ar_bits_o[g]),
            .ar_ready_i             (ar_ready_i[g]),
            .r_valid_i              (r_valid_i[g]),
            .r_bits_i               (r_bits_i[g]),
            .r_ready_o              (r_ready_o[g]),
            .ac_valid_i             (ac_valid_i[g]),
            .ac_bits_i              (ac_bits_i[g]),
            .ac_ready_o             (ac_ready_o[g]),
            .cr_valid_o             (cr_valid_o[g]),
            .cr_bits_o              (cr_bits_o[g]),
            .cr_ready_i             (cr_ready_i[g]),
            .cd_valid_o             (cd_valid_o[g]),
            .cd_bits_o              (cd_bits_o[g]),
            .cd_ready_i             (cd_ready_i[g]),
            .rack_o                 (rack_o[g]),
            .wack_o                 (wack_o[g])
        );
    end

    // ========== Order ==========
    // L2 slice first, then its ACE agent
    always_comb begin
        for (int s = 0; s < 2; s++) begin
            order_ready_o[s]   = init_done_o && os_q[s] == O_IDLE;
            lov[s]             = os_q[s] == O_L2;
            lob[s]             = oq_q[s];
            lodr[s]            = 1'b1;
            l2_done[s]         = os_q[s] == O_L2W && lodv[s] && lodb[s].tag == oq_q[s].tag;
            aov[s]             = os_q[s] == O_ACE;
            aob[s]             = oq_q[s];
            aodr[s]            = 1'b1;
            ace_done[s]        = os_q[s] == O_ACEW && aodv[s] && aodb[s].tag == oq_q[s].tag;
            ordered_valid_o[s] = os_q[s] == O_OUT;
            ordered_bits_o[s]  = (os_q[s] == O_OUT)? orq_q[s] : '0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++) os_q[s] <= O_IDLE;
        else
            for (int s = 0; s < 2; s++)
                case (os_q[s])
                    O_IDLE:  if(order_valid_i[s] && order_ready_o[s]) os_q[s] <= O_L2;
                    O_L2:    if(lor[s])                               os_q[s] <= O_L2W;
                    O_L2W:   if(l2_done[s])                           os_q[s] <= O_ACE;
                    O_ACE:   if(aor[s])                               os_q[s] <= O_ACEW;
                    O_ACEW:  if(ace_done[s])                          os_q[s] <= O_OUT;
                    O_OUT:   if(ordered_ready_i[s])                   os_q[s] <= O_IDLE;
                    default: os_q[s] <= O_IDLE;
                endcase
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++) oq_q[s] <= '0;
        else
            for (int s = 0; s < 2; s++) if(order_valid_i[s] && order_ready_o[s]) oq_q[s] <= order_bits_i[s];
    end

    // any error stays in the answer
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++) orq_q[s] <= '0;
        else
            for (int s = 0; s < 2; s++) begin
                if(order_valid_i[s] && order_ready_o[s]) begin
                    orq_q[s]        <= '0;
                    orq_q[s].tag    <= order_bits_i[s].tag;
                    orq_q[s].status <= NEO_STATUS_OK;
                end
                else if(l2_done[s] && lodb[s].status != NEO_STATUS_OK)  orq_q[s].status <= lodb[s].status;
                else if(ace_done[s] && aodb[s].status != NEO_STATUS_OK) orq_q[s].status <= aodb[s].status;
            end
    end

    // ========== Probe Fan-out ==========
    neo_probe_fanout u_fan (
        .clk_i,
        .rst_ni,
        .up_valid_i  (uv),
        .up_bits_i   (ub),
        .up_ready_o  (ur),
        .ur_valid_o  (urv),
        .ur_bits_o   (urb),
        .ur_ready_i  (urr),
        .l1_valid_o  (l1_v),
        .l1_bits_o   (l1_b),
        .l1_ready_i  (l1_r),
        .l1r_valid_i (l1r_v),
        .l1r_bits_i  (l1r_b),
        .l1r_ready_o (l1r_r),
        .busy_o      (fo_busy)
    );

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            probe_valid_o[l]          = l1_v[l];
            probe_bits_o[l]           = l1_b[l];
            l1_r[l]                   = probe_ready_i[l];
            l1r_v[l]                  = probe_response_valid_i[l];
            l1r_b[l]                  = probe_response_bits_i[l];
            probe_response_ready_o[l] = l1r_r[l];
        end
        probe_valid_o[2]          = 0; //lane 2 not use
        probe_bits_o[2]           = '0;
        probe_response_ready_o[2] = 1;
    end

    // ========== Init / Quiesce / Flush Ack ==========
    assign init_done_o      = rt_init & l2_init[0] & ace_init[0] & l2_init[1] & ace_init[1];
    assign ctrl_flush_ack_o = rt_a & l2_a[0] & l2_a[1];

    always_comb begin
        ctrl_quiescent_o = rt_q & l2_q[0] & ace_q[0] & l2_q[1] & ace_q[1];
        if(fo_busy || pf_busy || os_q[0] != O_IDLE || os_q[1] != O_IDLE) ctrl_quiescent_o = 0;
    end
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_cache_hierarchy_checks.svh"
`endif
`endif

endmodule
