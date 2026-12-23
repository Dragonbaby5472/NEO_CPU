// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_address
  neo_rv_channel_checker #(
    .WIDTH($bits(address_bits_i[neo_check_lane]))
  ) u_check_address (
    .clk_i,
    .rst_ni,
    .valid_i(address_valid_i[neo_check_lane]),
    .ready_i(address_ready_o[neo_check_lane]),
    .bits_i(address_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_data
  neo_rv_channel_checker #(
    .WIDTH($bits(data_bits_i[neo_check_lane]))
  ) u_check_data (
    .clk_i,
    .rst_ni,
    .valid_i(data_valid_i[neo_check_lane]),
    .ready_i(data_ready_o[neo_check_lane]),
    .bits_i(data_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_forward
  neo_rv_channel_checker #(
    .WIDTH($bits(forward_bits_i[neo_check_lane]))
  ) u_check_forward (
    .clk_i,
    .rst_ni,
    .valid_i(forward_valid_i[neo_check_lane]),
    .ready_i(forward_ready_o[neo_check_lane]),
    .bits_i(forward_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_forwarded
  neo_rv_channel_checker #(
    .WIDTH($bits(forwarded_bits_o[neo_check_lane]))
  ) u_check_forwarded (
    .clk_i,
    .rst_ni,
    .valid_i(forwarded_valid_o[neo_check_lane]),
    .ready_i(forwarded_ready_i[neo_check_lane]),
    .bits_i(forwarded_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_authorize
  neo_rv_channel_checker #(
    .WIDTH($bits(authorize_bits_i[neo_check_lane]))
  ) u_check_authorize (
    .clk_i,
    .rst_ni,
    .valid_i(authorize_valid_i[neo_check_lane]),
    .ready_i(authorize_ready_o[neo_check_lane]),
    .bits_i(authorize_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_authorized
  neo_rv_channel_checker #(
    .WIDTH($bits(authorized_bits_o[neo_check_lane]))
  ) u_check_authorized (
    .clk_i,
    .rst_ni,
    .valid_i(authorized_valid_o[neo_check_lane]),
    .ready_i(authorized_ready_i[neo_check_lane]),
    .bits_i(authorized_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_committed
  neo_rv_channel_checker #(
    .WIDTH($bits(committed_bits_o[neo_check_lane]))
  ) u_check_committed (
    .clk_i,
    .rst_ni,
    .valid_i(committed_valid_o[neo_check_lane]),
    .ready_i(committed_ready_i[neo_check_lane]),
    .bits_i(committed_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_dirty_request
  neo_rv_channel_checker #(
    .WIDTH($bits(dirty_request_bits_o[neo_check_lane]))
  ) u_check_dirty_request (
    .clk_i,
    .rst_ni,
    .valid_i(dirty_request_valid_o[neo_check_lane]),
    .ready_i(dirty_request_ready_i[neo_check_lane]),
    .bits_i(dirty_request_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_dirty_response
  neo_rv_channel_checker #(
    .WIDTH($bits(dirty_response_bits_i[neo_check_lane]))
  ) u_check_dirty_response (
    .clk_i,
    .rst_ni,
    .valid_i(dirty_response_valid_i[neo_check_lane]),
    .ready_i(dirty_response_ready_o[neo_check_lane]),
    .bits_i(dirty_response_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_device_candidate
  neo_rv_channel_checker #(
    .WIDTH($bits(device_candidate_bits_o[neo_check_lane]))
  ) u_check_device_candidate (
    .clk_i,
    .rst_ni,
    .valid_i(device_candidate_valid_o[neo_check_lane]),
    .ready_i(device_candidate_ready_i[neo_check_lane]),
    .bits_i(device_candidate_bits_o[neo_check_lane])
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
