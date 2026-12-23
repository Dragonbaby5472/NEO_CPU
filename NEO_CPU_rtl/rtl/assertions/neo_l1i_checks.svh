// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_request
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

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_response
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

neo_rv_channel_checker #(
  .WIDTH($bits(line_request_bits_o))
) u_check_line_request (
  .clk_i,
  .rst_ni,
  .valid_i(line_request_valid_o),
  .ready_i(line_request_ready_i),
  .bits_i(line_request_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(line_response_bits_i))
) u_check_line_response (
  .clk_i,
  .rst_ni,
  .valid_i(line_response_valid_i),
  .ready_i(line_response_ready_o),
  .bits_i(line_response_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(probe_bits_i))
) u_check_probe (
  .clk_i,
  .rst_ni,
  .valid_i(probe_valid_i),
  .ready_i(probe_ready_o),
  .bits_i(probe_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(probe_response_bits_o))
) u_check_probe_response (
  .clk_i,
  .rst_ni,
  .valid_i(probe_response_valid_o),
  .ready_i(probe_response_ready_i),
  .bits_i(probe_response_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(maintenance_bits_i))
) u_check_maintenance (
  .clk_i,
  .rst_ni,
  .valid_i(maintenance_valid_i),
  .ready_i(maintenance_ready_o),
  .bits_i(maintenance_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(maintained_bits_o))
) u_check_maintained (
  .clk_i,
  .rst_ni,
  .valid_i(maintained_valid_o),
  .ready_i(maintained_ready_i),
  .bits_i(maintained_bits_o)
);
