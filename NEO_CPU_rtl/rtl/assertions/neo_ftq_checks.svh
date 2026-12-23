// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_prediction
  neo_rv_channel_checker #(
    .WIDTH($bits(prediction_bits_i[neo_check_lane]))
  ) u_check_prediction (
    .clk_i,
    .rst_ni,
    .valid_i(prediction_valid_i[neo_check_lane]),
    .ready_i(prediction_ready_o[neo_check_lane]),
    .bits_i(prediction_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_fetch
  neo_rv_channel_checker #(
    .WIDTH($bits(fetch_bits_o[neo_check_lane]))
  ) u_check_fetch (
    .clk_i,
    .rst_ni,
    .valid_i(fetch_valid_o[neo_check_lane]),
    .ready_i(fetch_ready_i[neo_check_lane]),
    .bits_i(fetch_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_resolved
  neo_rv_channel_checker #(
    .WIDTH($bits(resolved_bits_i[neo_check_lane]))
  ) u_check_resolved (
    .clk_i,
    .rst_ni,
    .valid_i(resolved_valid_i[neo_check_lane]),
    .ready_i(resolved_ready_o[neo_check_lane]),
    .bits_i(resolved_bits_i[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(repair_bits_i))
) u_check_repair (
  .clk_i,
  .rst_ni,
  .valid_i(repair_valid_i),
  .ready_i(repair_ready_o),
  .bits_i(repair_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(correct_bits_o))
) u_check_correct (
  .clk_i,
  .rst_ni,
  .valid_i(correct_valid_o),
  .ready_i(correct_ready_i),
  .bits_i(correct_bits_o)
);
