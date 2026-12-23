// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < NCP; neo_check_lane++) begin : g_check_complete
  neo_rv_channel_checker #(
    .WIDTH($bits(complete_bits_i[neo_check_lane]))
  ) u_check_complete (
    .clk_i,
    .rst_ni,
    .valid_i(complete_valid_i[neo_check_lane]),
    .ready_i(complete_ready_o[neo_check_lane]),
    .bits_i(complete_bits_i[neo_check_lane])
  );
end
