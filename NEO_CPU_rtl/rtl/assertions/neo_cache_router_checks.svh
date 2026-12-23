// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 6; neo_check_lane++) begin : g_check_client_request
  neo_rv_channel_checker #(
    .WIDTH($bits(client_request_bits_i[neo_check_lane]))
  ) u_check_client_request (
    .clk_i,
    .rst_ni,
    .valid_i(client_request_valid_i[neo_check_lane]),
    .ready_i(client_request_ready_o[neo_check_lane]),
    .bits_i(client_request_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 6; neo_check_lane++) begin : g_check_client_response
  neo_rv_channel_checker #(
    .WIDTH($bits(client_response_bits_o[neo_check_lane]))
  ) u_check_client_response (
    .clk_i,
    .rst_ni,
    .valid_i(client_response_valid_o[neo_check_lane]),
    .ready_i(client_response_ready_i[neo_check_lane]),
    .bits_i(client_response_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_slice_request
  neo_rv_channel_checker #(
    .WIDTH($bits(slice_request_bits_o[neo_check_lane]))
  ) u_check_slice_request (
    .clk_i,
    .rst_ni,
    .valid_i(slice_request_valid_o[neo_check_lane]),
    .ready_i(slice_request_ready_i[neo_check_lane]),
    .bits_i(slice_request_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_slice_response
  neo_rv_channel_checker #(
    .WIDTH($bits(slice_response_bits_i[neo_check_lane]))
  ) u_check_slice_response (
    .clk_i,
    .rst_ni,
    .valid_i(slice_response_valid_i[neo_check_lane]),
    .ready_i(slice_response_ready_o[neo_check_lane]),
    .bits_i(slice_response_bits_i[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(prefetch_request_bits_i))
) u_check_prefetch_request (
  .clk_i,
  .rst_ni,
  .valid_i(prefetch_request_valid_i),
  .ready_i(prefetch_request_ready_o),
  .bits_i(prefetch_request_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(prefetch_response_bits_o))
) u_check_prefetch_response (
  .clk_i,
  .rst_ni,
  .valid_i(prefetch_response_valid_o),
  .ready_i(prefetch_response_ready_i),
  .bits_i(prefetch_response_bits_o)
);
