// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_walk
  neo_rv_channel_checker #(
    .WIDTH($bits(walk_bits_i[neo_check_lane]))
  ) u_check_walk (
    .clk_i,
    .rst_ni,
    .valid_i(walk_valid_i[neo_check_lane]),
    .ready_i(walk_ready_o[neo_check_lane]),
    .bits_i(walk_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_walked
  neo_rv_channel_checker #(
    .WIDTH($bits(walked_bits_o[neo_check_lane]))
  ) u_check_walked (
    .clk_i,
    .rst_ni,
    .valid_i(walked_valid_o[neo_check_lane]),
    .ready_i(walked_ready_i[neo_check_lane]),
    .bits_i(walked_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_line
  neo_rv_channel_checker #(
    .WIDTH($bits(line_bits_o[neo_check_lane]))
  ) u_check_line (
    .clk_i,
    .rst_ni,
    .valid_i(line_valid_o[neo_check_lane]),
    .ready_i(line_ready_i[neo_check_lane]),
    .bits_i(line_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_line_response
  neo_rv_channel_checker #(
    .WIDTH($bits(line_response_bits_i[neo_check_lane]))
  ) u_check_line_response (
    .clk_i,
    .rst_ni,
    .valid_i(line_response_valid_i[neo_check_lane]),
    .ready_i(line_response_ready_o[neo_check_lane]),
    .bits_i(line_response_bits_i[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(atomic_bits_o))
) u_check_atomic (
  .clk_i,
  .rst_ni,
  .valid_i(atomic_valid_o),
  .ready_i(atomic_ready_i),
  .bits_i(atomic_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(atomic_result_bits_i))
) u_check_atomic_result (
  .clk_i,
  .rst_ni,
  .valid_i(atomic_result_valid_i),
  .ready_i(atomic_result_ready_o),
  .bits_i(atomic_result_bits_i)
);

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

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_pmp_request
  neo_rv_channel_checker #(
    .WIDTH($bits(pmp_request_bits_o[neo_check_lane]))
  ) u_check_pmp_request (
    .clk_i,
    .rst_ni,
    .valid_i(pmp_request_valid_o[neo_check_lane]),
    .ready_i(pmp_request_ready_i[neo_check_lane]),
    .bits_i(pmp_request_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_pmp_response
  neo_rv_channel_checker #(
    .WIDTH($bits(pmp_response_bits_i[neo_check_lane]))
  ) u_check_pmp_response (
    .clk_i,
    .rst_ni,
    .valid_i(pmp_response_valid_i[neo_check_lane]),
    .ready_i(pmp_response_ready_o[neo_check_lane]),
    .bits_i(pmp_response_bits_i[neo_check_lane])
  );
end
