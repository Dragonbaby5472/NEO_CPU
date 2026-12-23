// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_candidate
  neo_rv_channel_checker #(
    .WIDTH($bits(candidate_bits_i[neo_check_lane]))
  ) u_check_candidate (
    .clk_i,
    .rst_ni,
    .valid_i(candidate_valid_i[neo_check_lane]),
    .ready_i(candidate_ready_o[neo_check_lane]),
    .bits_i(candidate_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_prepared
  neo_rv_channel_checker #(
    .WIDTH($bits(prepared_bits_o[neo_check_lane]))
  ) u_check_prepared (
    .clk_i,
    .rst_ni,
    .valid_i(prepared_valid_o[neo_check_lane]),
    .ready_i(prepared_ready_i[neo_check_lane]),
    .bits_i(prepared_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_head
  neo_rv_channel_checker #(
    .WIDTH($bits(head_bits_i[neo_check_lane]))
  ) u_check_head (
    .clk_i,
    .rst_ni,
    .valid_i(head_valid_i[neo_check_lane]),
    .ready_i(head_ready_o[neo_check_lane]),
    .bits_i(head_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_head_done
  neo_rv_channel_checker #(
    .WIDTH($bits(head_done_bits_o[neo_check_lane]))
  ) u_check_head_done (
    .clk_i,
    .rst_ni,
    .valid_i(head_done_valid_o[neo_check_lane]),
    .ready_i(head_done_ready_i[neo_check_lane]),
    .bits_i(head_done_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_request
  neo_rv_channel_checker #(
    .WIDTH($bits(request_bits_o[neo_check_lane]))
  ) u_check_request (
    .clk_i,
    .rst_ni,
    .valid_i(request_valid_o[neo_check_lane]),
    .ready_i(request_ready_i[neo_check_lane]),
    .bits_i(request_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_response
  neo_rv_channel_checker #(
    .WIDTH($bits(response_bits_i[neo_check_lane]))
  ) u_check_response (
    .clk_i,
    .rst_ni,
    .valid_i(response_valid_i[neo_check_lane]),
    .ready_i(response_ready_o[neo_check_lane]),
    .bits_i(response_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_result
  neo_rv_channel_checker #(
    .WIDTH($bits(result_bits_o[neo_check_lane]))
  ) u_check_result (
    .clk_i,
    .rst_ni,
    .valid_i(result_valid_o[neo_check_lane]),
    .ready_i(result_ready_i[neo_check_lane]),
    .bits_i(result_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_complete
  neo_rv_channel_checker #(
    .WIDTH($bits(complete_bits_o[neo_check_lane]))
  ) u_check_complete (
    .clk_i,
    .rst_ni,
    .valid_i(complete_valid_o[neo_check_lane]),
    .ready_i(complete_ready_i[neo_check_lane]),
    .bits_i(complete_bits_o[neo_check_lane])
  );
end
