// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 8; neo_check_lane++) begin : g_check_release
  neo_rv_channel_checker #(
    .WIDTH($bits(release_bits_i[neo_check_lane]))
  ) u_check_release (
    .clk_i,
    .rst_ni,
    .valid_i(release_valid_i[neo_check_lane]),
    .ready_i(release_ready_o[neo_check_lane]),
    .bits_i(release_bits_i[neo_check_lane])
  );
end
