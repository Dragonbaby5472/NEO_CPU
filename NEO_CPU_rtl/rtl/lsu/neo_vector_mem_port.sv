// =====================================================================
// File        : neo_vector_mem_port.sv
// Author      : Neo Tsai
// Description : Vector LSU boundary; four credited element transactions per hart.
// Interface   : same ports as neo_vector_mem_window.
// Note        : Only a wrapper around u_window; no logic here.
// =====================================================================
module neo_vector_mem_port #(
    parameter bit ENABLE_CHUNKS = 0
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Flush / Context ==========
    input  neo_contract_types_pkg::neo_flush_t           flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] flush_valid_i,
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         sq_empty_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] cb_empty_i,

    // ========== Element Request / Result ==========
    input  logic                                         req_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_mem_op_t          req_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         req_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         res_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_result_t          res_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         res_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Translation ==========
    output logic                                         tr_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_tlb_req_t         tr_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         tr_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         tr_rsp_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_tlb_rsp_t         tr_rsp_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         tr_rsp_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Atomic ==========
    output logic                                         at_valid_o,
    output neo_contract_types_pkg::neo_atomic_req_t      at_bits_o,
    input  logic                                         at_ready_i,
    input  logic                                         at_rsp_valid_i,
    input  neo_contract_types_pkg::neo_data_rsp_t        at_rsp_bits_i,
    output logic                                         at_rsp_ready_o,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] busy_o,

    // ========== Chunk ==========
    input  logic                                         chunk_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_vec_mem_req_t     chunk_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         chunk_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         chunk_response_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_vec_mem_rsp_t     chunk_response_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         chunk_response_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Cache ==========
    output logic                                         cache_valid_o,
    output neo_contract_types_pkg::neo_vec_cache_req_t   cache_bits_o,
    input  logic                                         cache_ready_i,
    input  logic                                         cache_response_valid_i,
    input  neo_contract_types_pkg::neo_vec_mem_rsp_t     cache_response_bits_i,
    output logic                                         cache_response_ready_o,

    // ========== NC ==========
    output logic                                         nc_valid_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    output neo_contract_types_pkg::neo_device_req_t      nc_bits_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         nc_ready_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         nc_response_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_data_rsp_t        nc_response_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    output logic                                         nc_response_ready_o[0:neo_contract_types_pkg::NEO_HARTS-1]
);

    neo_vector_mem_window #(
        .ENABLE_CHUNKS (ENABLE_CHUNKS)
    ) u_window (
        .clk_i,
        .rst_ni,
        .flush_i,
        .flush_valid_i,
        .context_i,
        .sq_empty_i,
        .cb_empty_i,
        .req_valid_i,
        .req_bits_i,
        .req_ready_o,
        .res_valid_o,
        .res_bits_o,
        .res_ready_i,
        .tr_valid_o,
        .tr_bits_o,
        .tr_ready_i,
        .tr_rsp_valid_i,
        .tr_rsp_bits_i,
        .tr_rsp_ready_o,
        .at_valid_o,
        .at_bits_o,
        .at_ready_i,
        .at_rsp_valid_i,
        .at_rsp_bits_i,
        .at_rsp_ready_o,
        .busy_o,
        .chunk_valid_i,
        .chunk_bits_i,
        .chunk_ready_o,
        .chunk_response_valid_o,
        .chunk_response_bits_o,
        .chunk_response_ready_i,
        .cache_valid_o,
        .cache_bits_o,
        .cache_ready_i,
        .cache_response_valid_i,
        .cache_response_bits_i,
        .cache_response_ready_o,
        .nc_valid_o,
        .nc_bits_o,
        .nc_ready_i,
        .nc_response_valid_i,
        .nc_response_bits_i,
        .nc_response_ready_o
    );

endmodule
