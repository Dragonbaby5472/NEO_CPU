// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2*neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_redirect
  neo_rv_channel_checker #(
    .WIDTH($bits(redirect_bits_i[neo_check_lane]))
  ) u_check_redirect (
    .clk_i,
    .rst_ni,
    .valid_i(redirect_valid_i[neo_check_lane]),
    .ready_i(redirect_ready_o[neo_check_lane]),
    .bits_i(redirect_bits_i[neo_check_lane])
  );
end
