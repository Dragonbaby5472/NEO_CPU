// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_enqueue
  neo_rv_channel_checker #(
    .WIDTH($bits(enqueue_bits_i[neo_check_lane]))
  ) u_check_enqueue (
    .clk_i,
    .rst_ni,
    .valid_i(enqueue_valid_i[neo_check_lane]),
    .ready_i(enqueue_ready_o[neo_check_lane]),
    .bits_i(enqueue_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_issue
  neo_rv_channel_checker #(
    .WIDTH($bits(issue_bits_o[neo_check_lane]))
  ) u_check_issue (
    .clk_i,
    .rst_ni,
    .valid_i(issue_valid_o[neo_check_lane]),
    .ready_i(issue_ready_i[neo_check_lane]),
    .bits_i(issue_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_response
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

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_store_resolved
  neo_rv_channel_checker #(
    .WIDTH($bits(store_resolved_bits_i[neo_check_lane]))
  ) u_check_store_resolved (
    .clk_i,
    .rst_ni,
    .valid_i(store_resolved_valid_i[neo_check_lane]),
    .ready_i(store_resolved_ready_o[neo_check_lane]),
    .bits_i(store_resolved_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_replay
  neo_rv_channel_checker #(
    .WIDTH($bits(replay_bits_o[neo_check_lane]))
  ) u_check_replay (
    .clk_i,
    .rst_ni,
    .valid_i(replay_valid_o[neo_check_lane]),
    .ready_i(replay_ready_i[neo_check_lane]),
    .bits_i(replay_bits_o[neo_check_lane])
  );
end
