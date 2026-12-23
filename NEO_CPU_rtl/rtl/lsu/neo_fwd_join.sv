// =====================================================================
// File        : neo_fwd_join.sv
// Author      : Neo Tsai
// Description : Private helper: fans one forward query out to the store queue and the
//               committed-store buffer in the same cycle (so both answers describe the
//               same instant) and merges the answers per byte. The store queue holds
//               the younger stores, so it wins; wait_unknown only comes from it.
// Interface   : one forward query in, store queue and committed-store buffer query /
//               answer out, merged answer back.
// Note        : Request ready needs both sides ready; the answer is valid
//               only when both answers are there.
// =====================================================================
module neo_fwd_join (
    // ========== Clock / Reset ==========
    input  logic                                     clk_i,
    input  logic                                     rst_ni,

    // ========== Request / Answer ==========
    input  logic                                     req_valid_i,
    output logic                                     req_ready_o,
    input  neo_contract_types_pkg::neo_forward_req_t req_bits_i,
    output logic                                     rsp_valid_o,
    input  logic                                     rsp_ready_i,
    output neo_contract_types_pkg::neo_forward_rsp_t rsp_bits_o,

    // ========== Store Queue Side ==========
    output logic                                     sq_req_valid_o,
    input  logic                                     sq_req_ready_i,
    output neo_contract_types_pkg::neo_forward_req_t sq_req_bits_o,
    input  logic                                     sq_rsp_valid_i,
    output logic                                     sq_rsp_ready_o,
    input  neo_contract_types_pkg::neo_forward_rsp_t sq_rsp_bits_i,

    // ========== Committed-Store Buffer Side ==========
    output logic                                     cb_req_valid_o,
    input  logic                                     cb_req_ready_i,
    output neo_contract_types_pkg::neo_forward_req_t cb_req_bits_o,
    input  logic                                     cb_rsp_valid_i,
    output logic                                     cb_rsp_ready_o,
    input  neo_contract_types_pkg::neo_forward_rsp_t cb_rsp_bits_i
);
    import neo_contract_types_pkg::*;

    // both sides must take / answer together
    assign req_ready_o    = sq_req_ready_i && cb_req_ready_i;
    assign sq_req_valid_o = req_valid_i && cb_req_ready_i;
    assign cb_req_valid_o = req_valid_i && sq_req_ready_i;
    assign sq_req_bits_o  = req_bits_i;
    assign cb_req_bits_o  = req_bits_i;

    assign rsp_valid_o    = sq_rsp_valid_i && cb_rsp_valid_i;
    assign sq_rsp_ready_o = rsp_ready_i && cb_rsp_valid_i;
    assign cb_rsp_ready_o = rsp_ready_i && sq_rsp_valid_i;

    // ========== Merge ==========
    always_comb begin
        rsp_bits_o = '0;
        if(rsp_valid_o) begin
            rsp_bits_o.id             = sq_rsp_bits_i.id;
            rsp_bits_o.wait_unknown   = sq_rsp_bits_i.wait_unknown;
            rsp_bits_o.supplier_valid = sq_rsp_bits_i.supplier_valid;
            rsp_bits_o.supplier_seq   = sq_rsp_bits_i.supplier_seq;
            rsp_bits_o.byte_valid     = sq_rsp_bits_i.byte_valid | cb_rsp_bits_i.byte_valid;
            //SQ store is younger, SQ first
            for (int b = 0; b < 16; b++) begin
                if(sq_rsp_bits_i.byte_valid[b])      rsp_bits_o.data[b*8+:8] = sq_rsp_bits_i.data[b*8+:8];
                else if(cb_rsp_bits_i.byte_valid[b]) rsp_bits_o.data[b*8+:8] = cb_rsp_bits_i.data[b*8+:8];
            end
        end
    end

endmodule
