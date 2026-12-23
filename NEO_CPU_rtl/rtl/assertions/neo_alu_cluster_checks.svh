// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_dispatch
  neo_rv_channel_checker #(
    .WIDTH($bits(dispatch_bits_i[neo_check_lane]))
  ) u_check_dispatch (
    .clk_i,
    .rst_ni,
    .valid_i(dispatch_valid_i[neo_check_lane]),
    .ready_i(dispatch_ready_o[neo_check_lane]),
    .bits_i(dispatch_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_external_result
  neo_rv_channel_checker #(
    .WIDTH($bits(external_result_bits_i[neo_check_lane]))
  ) u_check_external_result (
    .clk_i,
    .rst_ni,
    .valid_i(external_result_valid_i[neo_check_lane]),
    .ready_i(external_result_ready_o[neo_check_lane]),
    .bits_i(external_result_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 16; neo_check_lane++) begin : g_check_complete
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
