// =====================================================================
// File        : neo_probe_fanout.sv
// Author      : Neo Tsai
// Description : Private helper of neo_cache_hierarchy: connects the upper_probe /
//               upper_response ports of two L2 slices to the probe lanes of the L1I
//               (lane 0) and the L1D (lane 1).
//               * Slice tags are opaque except for the target mask in [15:14]. Four
//               independent slots per slice preserve the full context tag; towards L1
//               the tag names the allocated slot. Backpressure bounds the outstanding
//               set.
//               * The answers of the targeted L1s are merged into one probe_rsp
//               (present / dirty / shared OR-ed, data from the L1D when it supplied
//               some) and returned with the original tag.
// Interface   : upper probes / answers of 2 L2 slices <-> probe lanes of L1I (0) and
//               L1D (1), busy.
// Note        : slot 0~3 slice0, 4~7 slice1
// =====================================================================
module neo_probe_fanout (
    // ========== Clock / Reset ==========
    input  logic                                   clk_i,
    input  logic                                   rst_ni,

    // ========== From / To L2 Slices ==========
    input  logic                                   up_valid_i[0:1],
    input  neo_contract_types_pkg::neo_probe_req_t up_bits_i[0:1],
    output logic                                   up_ready_o[0:1],
    output logic                                   ur_valid_o[0:1],
    output neo_contract_types_pkg::neo_probe_rsp_t ur_bits_o[0:1],
    input  logic                                   ur_ready_i[0:1],
    // ========== To / From L1I, L1D ==========
    output logic                                   l1_valid_o[0:1],
    output neo_contract_types_pkg::neo_probe_req_t l1_bits_o[0:1],
    input  logic                                   l1_ready_i[0:1],
    input  logic                                   l1r_valid_i[0:1],
    input  neo_contract_types_pkg::neo_probe_rsp_t l1r_bits_i[0:1],
    output logic                                   l1r_ready_o[0:1],
    output logic                                   busy_o
);
    import neo_contract_types_pkg::*;

    // ========== Entries ==========
    // entry = {slice, ctx}.  i = L1I, d = L1D
    logic           ev_q[0:7]; // valid
    logic           ni_q[0:7]; // need
    logic           nd_q[0:7];
    logic           si_q[0:7]; // sent
    logic           sd_q[0:7];
    logic           gi_q[0:7]; // got answer
    logic           gd_q[0:7];
    neo_probe_req_t eq_q[0:7];
    neo_probe_rsp_t ri_q[0:7]; // answer
    neo_probe_rsp_t rd_q[0:7];
    logic           ov_q[0:1];
    neo_probe_rsp_t oq_q[0:1]; // output registers towards the slices
    logic           lv_q[0:1];
    neo_probe_req_t lq_q[0:1]; // output registers towards L1I (0) and L1D (1)
    // ========== Picks ==========
    int             free_slot[0:1]; // -1 = none
    logic           take[0:1];
    logic [2:0]     take_e[0:1];
    logic           wait_send[0:1][0:7];
    int             send_pick[0:1];
    logic           send[0:1];
    logic [2:0]     send_e[0:1];
    logic           ans[0:1];
    logic [2:0]     ans_e[0:1];
    logic           all_got[0:7];
    int             done_pick[0:1];
    logic           done[0:1];
    logic [2:0]     done_e[0:1];
    neo_probe_rsp_t merged[0:1];

    // ========== Slice Probe In ==========
    always_comb begin
        for (int s = 0; s < 2; s++) begin
            free_slot[s] = -1;
            for (int c = 3; c >= 0; c--) if(!ev_q[s*4+c]) free_slot[s] = s * 4 + c;
        end
    end

    always_comb begin
        for (int s = 0; s < 2; s++) begin
            up_ready_o[s] = free_slot[s] >= 0;
            take[s]       = up_valid_i[s] && up_ready_o[s];
            take_e[s]     = free_slot[s][2:0];
        end
    end

    // ========== Send To L1 ==========
    // lane 0 : L1I, lane 1 : L1D, lowest entry first
    always_comb begin
        for (int e = 0; e < 8; e++) begin
            wait_send[0][e] = ev_q[e] && ni_q[e] && !si_q[e];
            wait_send[1][e] = ev_q[e] && nd_q[e] && !sd_q[e];
        end
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            send_pick[l] = -1;
            for (int e = 7; e >= 0; e--) if(wait_send[l][e]) send_pick[l] = e;
        end
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            send[l]   = (!lv_q[l] || l1_ready_i[l]) && send_pick[l] >= 0;
            send_e[l] = send_pick[l][2:0];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) lv_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++) begin
                if(send[l])            lv_q[l] <= 1;
                else if(l1_ready_i[l]) lv_q[l] <= 0;
            end
    end

    //tag換成entry號
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) lq_q[l] <= '0;
        else
            for (int l = 0; l < 2; l++)
                if(send[l]) begin
                    lq_q[l]     <= eq_q[send_e[l]];
                    lq_q[l].tag <= 16'(send_e[l]);
                end
    end

    always_comb begin
        for (int l = 0; l < 2; l++) begin
            l1_valid_o[l]  = lv_q[l];
            l1_bits_o[l]   = (lv_q[l])? lq_q[l] : '0;
            l1r_ready_o[l] = 1;
        end
    end

    // ========== L1 Answer ==========
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            ans_e[l] = l1r_bits_i[l].tag[2:0];
            ans[l]   = l1r_valid_i[l] && ev_q[ans_e[l]];
        end
    end

    // ========== Merged Answer ==========
    always_comb begin
        for (int e = 0; e < 8; e++)
            all_got[e] = ev_q[e] && gi_q[e] && gd_q[e] && !(ni_q[e] && !si_q[e]) && !(nd_q[e] && !sd_q[e]);
    end

    always_comb begin
        for (int s = 0; s < 2; s++) begin
            done_pick[s] = -1;
            for (int c = 3; c >= 0; c--) if(all_got[s*4+c]) done_pick[s] = s * 4 + c;
        end
    end

    always_comb begin
        for (int s = 0; s < 2; s++) begin
            done[s]   = (!ov_q[s] || ur_ready_i[s]) && done_pick[s] >= 0;
            done_e[s] = done_pick[s][2:0];
        end
    end

    // data : L1D first
    always_comb begin
        neo_probe_rsp_t i;
        neo_probe_rsp_t d;
        for (int s = 0; s < 2; s++) begin
            i                    = ri_q[done_e[s]];
            d                    = rd_q[done_e[s]];
            merged[s]            = '0;
            merged[s].tag        = eq_q[done_e[s]].tag;
            merged[s].status     = NEO_STATUS_OK;
            if(ni_q[done_e[s]] && i.status != NEO_STATUS_OK) merged[s].status = i.status;
            if(nd_q[done_e[s]] && d.status != NEO_STATUS_OK) merged[s].status = d.status;
            merged[s].present    = i.present | d.present;
            merged[s].dirty      = i.dirty | d.dirty;
            merged[s].shared     = i.shared | d.shared;
            merged[s].data_valid = i.data_valid | d.data_valid;
            merged[s].data       = (d.data_valid)? d.data : i.data;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++) ov_q[s] <= 0;
        else
            for (int s = 0; s < 2; s++) begin
                if(done[s])            ov_q[s] <= 1;
                else if(ur_ready_i[s]) ov_q[s] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < 2; s++) oq_q[s] <= '0;
        else
            for (int s = 0; s < 2; s++) if(done[s]) oq_q[s] <= merged[s];
    end

    always_comb begin
        for (int s = 0; s < 2; s++) begin
            ur_valid_o[s] = ov_q[s];
            ur_bits_o[s]  = (ov_q[s])? oq_q[s] : '0;
        end
    end

    // ========== Entry Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < 8; e++) ev_q[e] <= 0;
        else begin
            for (int s = 0; s < 2; s++) if(take[s]) ev_q[take_e[s]] <= 1;
            for (int s = 0; s < 2; s++) if(done[s]) ev_q[done_e[s]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < 8; e++) begin
                eq_q[e] <= '0;
                ni_q[e] <= 0;
                nd_q[e] <= 0;
            end
        else
            for (int s = 0; s < 2; s++)
                if(take[s]) begin
                    eq_q[take_e[s]] <= up_bits_i[s];
                    ni_q[take_e[s]] <= up_bits_i[s].tag[14]; //need L1I
                    nd_q[take_e[s]] <= up_bits_i[s].tag[15]; //need L1D
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < 8; e++) begin
                si_q[e] <= 0;
                sd_q[e] <= 0;
            end
        else begin
            for (int s = 0; s < 2; s++)
                if(take[s]) begin
                    si_q[take_e[s]] <= 0;
                    sd_q[take_e[s]] <= 0;
                end
            if(send[0]) si_q[send_e[0]] <= 1;
            if(send[1]) sd_q[send_e[1]] <= 1;
        end
    end

    //no need = already got
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < 8; e++) begin
                gi_q[e] <= 0;
                gd_q[e] <= 0;
            end
        else begin
            for (int s = 0; s < 2; s++)
                if(take[s]) begin
                    gi_q[take_e[s]] <= !up_bits_i[s].tag[14];
                    gd_q[take_e[s]] <= !up_bits_i[s].tag[15];
                end
            if(ans[0]) gi_q[ans_e[0]] <= 1;
            if(ans[1]) gd_q[ans_e[1]] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int e = 0; e < 8; e++) begin
                ri_q[e] <= '0;
                rd_q[e] <= '0;
            end
        else begin
            for (int s = 0; s < 2; s++)
                if(take[s]) begin
                    ri_q[take_e[s]] <= '0;
                    rd_q[take_e[s]] <= '0;
                end
            if(ans[0]) ri_q[ans_e[0]] <= l1r_bits_i[0];
            if(ans[1]) rd_q[ans_e[1]] <= l1r_bits_i[1];
        end
    end

    always_comb begin
        busy_o = 0;
        for (int e = 0; e < 8; e++) if(ev_q[e]) busy_o = 1;
    end

endmodule
