// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_lookup
  neo_rv_channel_checker #(
    .WIDTH($bits(lookup_bits_i[neo_check_lane]))
  ) u_check_lookup (
    .clk_i,
    .rst_ni,
    .valid_i(lookup_valid_i[neo_check_lane]),
    .ready_i(lookup_ready_o[neo_check_lane]),
    .bits_i(lookup_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_prediction
  neo_rv_channel_checker #(
    .WIDTH($bits(prediction_bits_o[neo_check_lane]))
  ) u_check_prediction (
    .clk_i,
    .rst_ni,
    .valid_i(prediction_valid_o[neo_check_lane]),
    .ready_i(prediction_ready_i[neo_check_lane]),
    .bits_i(prediction_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_update
  neo_rv_channel_checker #(
    .WIDTH($bits(update_bits_i[neo_check_lane]))
  ) u_check_update (
    .clk_i,
    .rst_ni,
    .valid_i(update_valid_i[neo_check_lane]),
    .ready_i(update_ready_o[neo_check_lane]),
    .bits_i(update_bits_i[neo_check_lane])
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
