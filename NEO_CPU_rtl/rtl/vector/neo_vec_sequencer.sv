// =====================================================================
// File        : neo_vec_sequencer.sv
// Author      : Neo Tsai
// Description : Thin wrapper of neo_vec_sequencer_engine (same ports), plus the
//               optional assertion include.
// Interface   : descriptors x4 in, execute x2, RF read x6, memory ops x4, part done
//               x8, feedback x4, publish / complete / head service / head done x4,
//               vector memory request / response x4.
// Note        : 只是包一層,邏輯都在engine
// =====================================================================
module neo_vec_sequencer (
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

    // ========== Engine ==========
    neo_vec_sequencer_engine u_engine (
        .vmem_request_valid_o, //vmem放前面,原本就這樣
        .vmem_request_bits_o,
        .vmem_request_ready_i,
        .vmem_response_valid_i,
        .vmem_response_bits_i,
        .vmem_response_ready_o,
        .clk_i,
        .rst_ni,
        .ctrl_quiesce_req_i,
        .ctrl_quiescent_o,
        .init_done_o,
        .ctrl_flush_i,
        .ctrl_flush_valid_i,
        .ctrl_flush_ack_o,
        .descriptor_valid_i,
        .descriptor_bits_i,
        .descriptor_ready_o,
        .execute_valid_o,
        .execute_bits_o,
        .execute_ready_i,
        .read_valid_o,
        .read_bits_o,
        .read_ready_i,
        .read_response_valid_i,
        .read_response_bits_i,
        .read_response_ready_o,
        .memory_valid_o,
        .memory_bits_o,
        .memory_ready_i,
        .part_done_valid_i,
        .part_done_bits_i,
        .part_done_ready_o,
        .feedback_valid_i,
        .feedback_bits_i,
        .feedback_ready_o,
        .publish_valid_o,
        .publish_bits_o,
        .publish_ready_i,
        .complete_valid_o,
        .complete_bits_o,
        .complete_ready_i,
        .head_service_valid_i,
        .head_service_bits_i,
        .head_service_ready_o,
        .head_done_valid_o,
        .head_done_bits_o,
        .head_done_ready_i
    );
`ifndef SYNTHESIS
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_vec_sequencer_checks.svh"
`endif
`endif

endmodule
