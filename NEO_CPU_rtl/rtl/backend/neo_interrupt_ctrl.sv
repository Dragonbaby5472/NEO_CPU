// =====================================================================
// File        : neo_interrupt_ctrl.sv
// Author      : Neo Tsai
// Description : Per-hart RISC-V interrupt selection. Proposals are registered stable
//               RV tokens; interrupt_pending is the live privilege-qualified mask used
//               by commit to reject a proposal invalidated by deassertion, CSR changes
//               or an intervening trap. Selection first orders target privilege M > HS
//               > VS, then architectural cause priority. GEILEN=31; guest file zero
//               and bits above 31 are unimplemented.
// Interface   : irq lines + context / irq_control (CSR) in, one interrupt proposal per
//               hart to commit, pending mask and WFI wake out.
// =====================================================================
module neo_interrupt_ctrl (
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Interrupt Sources / CSR State ==========
    input  neo_contract_types_pkg::neo_irq_t             irq_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== To Commit ==========
    output logic                                         interrupt_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_interrupt_t       interrupt_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         interrupt_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_irq_control_t     irq_control_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [63:0]                                  interrupt_pending_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] wfi_wake_o
);

    import neo_contract_types_pkg::*;

    localparam int NC = 11; //number of causes

    logic           valid_q[0:NEO_HARTS-1];
    logic           found_c[0:NEO_HARTS-1];
    neo_interrupt_t proposal_q[0:NEO_HARTS-1];  //to commit
    neo_interrupt_t candidate_c[0:NEO_HARTS-1]; //picked this cycle
    logic [63:0]    guest[0:NEO_HARTS-1];       //guest external, bit 0 not used
    logic [63:0]    pend[0:NEO_HARTS-1];        //pending
    logic [63:0]    en[0:NEO_HARTS-1];          //pending and mie on
    logic [63:0]    mlvl[0:NEO_HARTS-1];        //to M
    logic [63:0]    hlvl[0:NEO_HARTS-1];        //to HS
    logic [63:0]    vlvl[0:NEO_HARTS-1];        //to VS
    logic           m_on[0:NEO_HARTS-1];        //can take in this mode
    logic           hs_on[0:NEO_HARTS-1];
    logic           vs_on[0:NEO_HARTS-1];
    logic [32:0]    rank[0:NEO_HARTS-1];        //0 = highest, M 0~10  HS 11~21  VS 22~32
    logic [32:0]    prefix1[0:NEO_HARTS-1];
    logic [32:0]    prefix2[0:NEO_HARTS-1];
    logic [32:0]    prefix4[0:NEO_HARTS-1];
    logic [32:0]    prefix8[0:NEO_HARTS-1];
    logic [32:0]    prefix16[0:NEO_HARTS-1];
    logic [32:0]    winner[0:NEO_HARTS-1];      //onehot
    logic [NC-1:0]  selected[0:NEO_HARTS-1];    //onehot, any level
    logic [5:0]     code[0:NEO_HARTS-1];

    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    //cause priority 11,3,7,9,1,5,12,10,2,6,13
    function automatic int cause_of(input int k);
        case (k)
            0: return 11;
            1: return 3;
            2: return 7;
            3: return 9;
            4: return 1;
            5: return 5;
            6: return 12;
            7: return 10;
            8: return 2;
            9: return 6;
            default: return 13;
        endcase
    endfunction

    // ========== Pending ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) guest[h] = irq_i[h].guest_ext & 64'h0000_0000_ffff_fffe;
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            pend[h]     = '0;
            pend[h][3]  = irq_i[h].msip; //3 msip 7 mtip 11 meip
            pend[h][7]  = irq_i[h].mtip;
            pend[h][11] = irq_i[h].meip;
            pend[h][1]  = irq_i[h].ssip | irq_control_i[h].hvip[1]; //1 5 9 = s level
            pend[h][5]  = (!context_i[h].menvcfg[63] && irq_i[h].stip) | irq_control_i[h].hvip[5];
            pend[h][9]  = irq_i[h].seip | irq_control_i[h].hvip[9];
            pend[h][2]  = irq_control_i[h].hvip[2]; //2 6 10 vs, 12 sgei, 13 lcof
            pend[h][6]  = irq_control_i[h].hvip[6];
            pend[h][10] = irq_control_i[h].hvip[10] |
                (irq_control_i[h].vgein != 0 && guest[h][irq_control_i[h].vgein]);
            pend[h][12] = |(guest[h] & irq_control_i[h].hgeie);
            pend[h][13] = irq_control_i[h].hvip[13];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) en[h] = pend[h] & irq_control_i[h].mie;
    end

    // WFI wake checks individual enables before global privilege masking.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) wfi_wake_o[h] = |en[h];
    end

    // ========== Level Enable ==========
    //lower priv always take, same priv check MIE/SIE
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            m_on[h]  = context_i[h].priv < 2'd3 || context_i[h].status[3]; // MIE
            hs_on[h] = context_i[h].virtualized ||
                (context_i[h].priv == 2'd1 ? context_i[h].status[1] : context_i[h].priv == 2'd0);
            vs_on[h] = context_i[h].virtualized &&
                (context_i[h].priv == 2'd1 ? context_i[h].vsstatus[1] : context_i[h].priv == 2'd0);
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            mlvl[h] = (m_on[h])?  en[h] & ~irq_control_i[h].mideleg : '0;
            hlvl[h] = (hs_on[h])? en[h] & irq_control_i[h].mideleg & ~irq_control_i[h].hideleg : '0;
            vlvl[h] = (vs_on[h])? en[h] & irq_control_i[h].mideleg & irq_control_i[h].hideleg : '0;
        end
    end

    // ========== Selection ==========
    // Parallel prefix: rank 0 is the highest-priority source. Five OR stages
    // replace a 33-entry serial priority chain and also qualify acceptance.
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < NC; k++) begin
                rank[h][k]      = mlvl[h][cause_of(k)];
                rank[h][NC+k]   = hlvl[h][cause_of(k)];
                rank[h][2*NC+k] = vlvl[h][cause_of(k)];
            end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            prefix1[h]  = rank[h] | (rank[h] << 1);
            prefix2[h]  = prefix1[h] | (prefix1[h] << 2);
            prefix4[h]  = prefix2[h] | (prefix2[h] << 4);
            prefix8[h]  = prefix4[h] | (prefix4[h] << 8);
            prefix16[h] = prefix8[h] | (prefix8[h] << 16);
        end
    end

    //win if no one before
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            winner[h]   = rank[h] & ~(prefix16[h] << 1);
            selected[h] = winner[h][10:0] | winner[h][21:11] | winner[h][32:22];
            found_c[h]  = |rank[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            code[h] = 0;
            for (int k = 0; k < NC; k++) if(selected[h][k]) code[h] |= 6'(cause_of(k)); //onehot, just or
        end
    end

    // ========== Candidate ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            candidate_c[h]                    = '0;
            candidate_c[h].hart               = 2'(h);
            candidate_c[h].cause              = {1'b1, 57'b0, code[h]};
            candidate_c[h].target_priv        = (|winner[h][10:0])? 2'd3 : 2'd1;
            candidate_c[h].target_virtualized = !(|winner[h][21:0]); //not M, not HS
        end
    end

    // ========== Proposal Register ==========
    //change only when empty or taken
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) valid_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(!valid_q[h] || interrupt_ready_i[h]) valid_q[h] <= init_done_o && found_c[h] && !ctrl_quiesce_req_i[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) proposal_q[h] <= '0;
        else
            for (int h = 0; h < NEO_HARTS; h++) if(!valid_q[h] || interrupt_ready_i[h]) proposal_q[h] <= candidate_c[h];
    end

    // ========== Outputs ==========
    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            interrupt_valid_o[h] = valid_q[h];
            interrupt_bits_o[h]  = (valid_q[h])? proposal_q[h] : '0;
            ctrl_quiescent_o[h]  = ctrl_quiesce_req_i[h] && !valid_q[h];
        end
    end

    always_comb begin
        for (int h = 0; h < NEO_HARTS; h++) begin
            interrupt_pending_o[h] = '0;
            for (int k = 0; k < NC; k++) interrupt_pending_o[h][cause_of(k)] = init_done_o && selected[h][k];
        end
    end
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_interrupt_ctrl_checks.svh"
`endif
`endif

endmodule
