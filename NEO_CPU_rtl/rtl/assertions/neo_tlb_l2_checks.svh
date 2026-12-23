// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 6; neo_check_lane++) begin : g_check_request
  neo_rv_channel_checker #(
    .WIDTH($bits(request_bits_i[neo_check_lane]))
  ) u_check_request (
    .clk_i,
    .rst_ni,
    .valid_i(request_valid_i[neo_check_lane]),
    .ready_i(request_ready_o[neo_check_lane]),
    .bits_i(request_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 6; neo_check_lane++) begin : g_check_response
  neo_rv_channel_checker #(
    .WIDTH($bits(response_bits_o[neo_check_lane]))
  ) u_check_response (
    .clk_i,
    .rst_ni,
    .valid_i(response_valid_o[neo_check_lane]),
    .ready_i(response_ready_i[neo_check_lane]),
    .bits_i(response_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_walk
  neo_rv_channel_checker #(
    .WIDTH($bits(walk_bits_o[neo_check_lane]))
  ) u_check_walk (
    .clk_i,
    .rst_ni,
    .valid_i(walk_valid_o[neo_check_lane]),
    .ready_i(walk_ready_i[neo_check_lane]),
    .bits_i(walk_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_walked
  neo_rv_channel_checker #(
    .WIDTH($bits(walked_bits_i[neo_check_lane]))
  ) u_check_walked (
    .clk_i,
    .rst_ni,
    .valid_i(walked_valid_i[neo_check_lane]),
    .ready_i(walked_ready_o[neo_check_lane]),
    .bits_i(walked_bits_i[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(invalidate_bits_i))
) u_check_invalidate (
  .clk_i,
  .rst_ni,
  .valid_i(invalidate_valid_i),
  .ready_i(invalidate_ready_o),
  .bits_i(invalidate_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(invalidated_bits_o))
) u_check_invalidated (
  .clk_i,
  .rst_ni,
  .valid_i(invalidated_valid_o),
  .ready_i(invalidated_ready_i),
  .bits_i(invalidated_bits_o)
);
