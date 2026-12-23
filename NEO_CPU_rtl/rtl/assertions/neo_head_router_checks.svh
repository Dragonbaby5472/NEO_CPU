// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_request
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

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_response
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

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_execute
  neo_rv_channel_checker #(
    .WIDTH($bits(execute_bits_o[neo_check_lane]))
  ) u_check_execute (
    .clk_i,
    .rst_ni,
    .valid_i(execute_valid_o[neo_check_lane]),
    .ready_i(execute_ready_i[neo_check_lane]),
    .bits_i(execute_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_executed
  neo_rv_channel_checker #(
    .WIDTH($bits(executed_bits_i[neo_check_lane]))
  ) u_check_executed (
    .clk_i,
    .rst_ni,
    .valid_i(executed_valid_i[neo_check_lane]),
    .ready_i(executed_ready_o[neo_check_lane]),
    .bits_i(executed_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_system
  neo_rv_channel_checker #(
    .WIDTH($bits(system_bits_o[neo_check_lane]))
  ) u_check_system (
    .clk_i,
    .rst_ni,
    .valid_i(system_valid_o[neo_check_lane]),
    .ready_i(system_ready_i[neo_check_lane]),
    .bits_i(system_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_system_done
  neo_rv_channel_checker #(
    .WIDTH($bits(system_done_bits_i[neo_check_lane]))
  ) u_check_system_done (
    .clk_i,
    .rst_ni,
    .valid_i(system_done_valid_i[neo_check_lane]),
    .ready_i(system_done_ready_o[neo_check_lane]),
    .bits_i(system_done_bits_i[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(frontend_bits_o))
) u_check_frontend (
  .clk_i,
  .rst_ni,
  .valid_i(frontend_valid_o),
  .ready_i(frontend_ready_i),
  .bits_i(frontend_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(frontend_done_bits_i))
) u_check_frontend_done (
  .clk_i,
  .rst_ni,
  .valid_i(frontend_done_valid_i),
  .ready_i(frontend_done_ready_o),
  .bits_i(frontend_done_bits_i)
);
