// =====================================================================
// File        : neo_vector_gpr_port.sv
// Author      : Neo Tsai
// Description : Integer register reads of the vector sequencer through the scalar
//               register network (integration helper). The network echoes a 32-bit
//               tag; the operand gathers of the clusters use tags with bit 31 clear. A
//               vector read gets a tag with bit 31 set and a slot number, and the
//               original sequencer tag waits in a small per-lane table until the
//               response returns.
// Interface   : sequencer read req / rsp x6 (s_*) <-> register network req / rsp x6
//               (n_*).
// Note        : 一條lane最多8個在路上,滿了就不收
// =====================================================================
module neo_vector_gpr_port (
    // ========== Clock / Reset ==========
    input  logic                                     clk_i,
    input  logic                                     rst_ni,

    // ========== From / To Sequencer ==========
    input  logic                                     s_valid_i[0:5],
    input  neo_contract_types_pkg::neo_rf_read_req_t s_bits_i[0:5],
    output logic                                     s_ready_o[0:5],
    output logic                                     s_rsp_valid_o[0:5],
    output neo_contract_types_pkg::neo_rf_read_rsp_t s_rsp_bits_o[0:5],
    input  logic                                     s_rsp_ready_i[0:5],
    // ========== To / From Network ==========
    output logic                                     n_valid_o[0:5],
    output neo_contract_types_pkg::neo_rf_read_req_t n_bits_o[0:5],
    input  logic                                     n_ready_i[0:5],
    input  logic                                     n_rsp_valid_i[0:5],
    input  neo_contract_types_pkg::neo_rf_read_rsp_t n_rsp_bits_i[0:5],
    output logic                                     n_rsp_ready_o[0:5]
);

    import neo_contract_types_pkg::*;

    logic        used_q[0:5][0:7];  //[lane][slot]
    logic [31:0] tag_q[0:5][0:7];   //original tag
    int          free_slot[0:5];    //-1 = full
    logic        send[0:5];         //request sent
    logic        back[0:5];         //response taken
    logic [2:0]  back_slot[0:5];

    // ========== Slot ==========
    always_comb begin
        for (int p = 0; p < 6; p++) begin
            free_slot[p] = -1;
            for (int i = 7; i >= 0; i--) if(!used_q[p][i]) free_slot[p] = i; //small one first
        end
    end

    always_comb begin
        for (int p = 0; p < 6; p++) begin
            send[p]      = s_valid_i[p] && n_ready_i[p] && free_slot[p] >= 0;
            back[p]      = n_rsp_valid_i[p] && s_rsp_ready_i[p];
            back_slot[p] = n_rsp_bits_i[p].tag[2:0];
        end
    end

    // ========== To Network ==========
    always_comb begin
        for (int p = 0; p < 6; p++) begin
            n_valid_o[p]    = s_valid_i[p] && free_slot[p] >= 0;
            n_bits_o[p]     = s_bits_i[p];
            n_bits_o[p].tag = {1'b1, 28'b0, 3'(free_slot[p] >= 0 ? free_slot[p] : 0)}; //bit31=1 vector
            s_ready_o[p]    = n_ready_i[p] && free_slot[p] >= 0;
        end
    end

    // ========== Back To Sequencer ==========
    always_comb begin
        for (int p = 0; p < 6; p++) begin
            s_rsp_valid_o[p]    = n_rsp_valid_i[p];
            s_rsp_bits_o[p]     = n_rsp_bits_i[p];
            s_rsp_bits_o[p].tag = tag_q[p][back_slot[p]]; //original tag back
            n_rsp_ready_o[p]    = s_rsp_ready_i[p];
        end
    end

    // ========== Registers ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 6; p++) for (int i = 0; i < 8; i++) used_q[p][i] <= 0;
        else
            for (int p = 0; p < 6; p++)
                for (int i = 0; i < 8; i++) begin
                    if(send[p] && free_slot[p] == i)      used_q[p][i] <= 1;
                    else if(back[p] && back_slot[p] == i) used_q[p][i] <= 0;
                end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 6; p++) for (int i = 0; i < 8; i++) tag_q[p][i] <= 0;
        else
            for (int p = 0; p < 6; p++) if(send[p]) tag_q[p][free_slot[p][2:0]] <= s_bits_i[p].tag;
    end

endmodule
