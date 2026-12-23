// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_fragment
  neo_rv_channel_checker #(
    .WIDTH($bits(fragment_bits_i[neo_check_lane]))
  ) u_check_fragment (
    .clk_i,
    .rst_ni,
    .valid_i(fragment_valid_i[neo_check_lane]),
    .ready_i(fragment_ready_o[neo_check_lane]),
    .bits_i(fragment_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_decoded
  neo_rv_channel_checker #(
    .WIDTH($bits(decoded_bits_o[neo_check_lane]))
  ) u_check_decoded (
    .clk_i,
    .rst_ni,
    .valid_i(decoded_valid_o[neo_check_lane]),
    .ready_i(decoded_ready_i[neo_check_lane]),
    .bits_i(decoded_bits_o[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(repair_bits_o))
) u_check_repair (
  .clk_i,
  .rst_ni,
  .valid_i(repair_valid_o),
  .ready_i(repair_ready_i),
  .bits_i(repair_bits_o)
);
