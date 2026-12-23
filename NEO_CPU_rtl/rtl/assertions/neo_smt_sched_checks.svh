// Generated from module contracts; safety checks are simulation/formal only.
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

neo_rv_channel_checker #(
  .WIDTH($bits(repair_bits_i))
) u_check_repair (
  .clk_i,
  .rst_ni,
  .valid_i(repair_valid_i),
  .ready_i(repair_ready_o),
  .bits_i(repair_bits_i)
);
