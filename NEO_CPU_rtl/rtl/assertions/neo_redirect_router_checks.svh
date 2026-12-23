// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2*neo_contract_types_pkg::NEO_HARTS+1; neo_check_lane++) begin : g_check_request
  neo_rv_channel_checker #(
    .WIDTH($bits(request_bits_i[neo_check_lane]))
  ) u_check_request (
    .clk_i,
    .rst_ni,
    .valid_i(request_valid_i[neo_check_lane]),
    .ready_i(request_ready_o[neo_check_lane]),
    .bits_i(request_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2*neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_response
  neo_rv_channel_checker #(
    .WIDTH($bits(response_bits_o[neo_check_lane]))
  ) u_check_response (
    .clk_i,
    .rst_ni,
    .valid_i(response_valid_o[neo_check_lane]),
    .ready_i(response_ready_i[neo_check_lane]),
    .bits_i(response_bits_o[neo_check_lane])
  );
end
