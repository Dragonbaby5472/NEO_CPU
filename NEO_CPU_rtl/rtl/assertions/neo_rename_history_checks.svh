// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 8; neo_check_lane++) begin : g_check_restore
  neo_rv_channel_checker #(
    .WIDTH($bits(restore_bits_o[neo_check_lane]))
  ) u_check_restore (
    .clk_i,
    .rst_ni,
    .valid_i(restore_valid_o[neo_check_lane]),
    .ready_i(restore_ready_i[neo_check_lane]),
    .bits_i(restore_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 8; neo_check_lane++) begin : g_check_release
  neo_rv_channel_checker #(
    .WIDTH($bits(release_bits_o[neo_check_lane]))
  ) u_check_release (
    .clk_i,
    .rst_ni,
    .valid_i(release_valid_o[neo_check_lane]),
    .ready_i(release_ready_i[neo_check_lane]),
    .bits_i(release_bits_o[neo_check_lane])
  );
end
