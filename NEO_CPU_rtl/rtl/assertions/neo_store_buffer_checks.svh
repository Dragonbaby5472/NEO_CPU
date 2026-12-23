// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_enqueue
  neo_rv_channel_checker #(
    .WIDTH($bits(enqueue_bits_i[neo_check_lane]))
  ) u_check_enqueue (
    .clk_i,
    .rst_ni,
    .valid_i(enqueue_valid_i[neo_check_lane]),
    .ready_i(enqueue_ready_o[neo_check_lane]),
    .bits_i(enqueue_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_write
  neo_rv_channel_checker #(
    .WIDTH($bits(write_bits_o[neo_check_lane]))
  ) u_check_write (
    .clk_i,
    .rst_ni,
    .valid_i(write_valid_o[neo_check_lane]),
    .ready_i(write_ready_i[neo_check_lane]),
    .bits_i(write_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_response
  neo_rv_channel_checker #(
    .WIDTH($bits(response_bits_i[neo_check_lane]))
  ) u_check_response (
    .clk_i,
    .rst_ni,
    .valid_i(response_valid_i[neo_check_lane]),
    .ready_i(response_ready_o[neo_check_lane]),
    .bits_i(response_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_forward
  neo_rv_channel_checker #(
    .WIDTH($bits(forward_bits_i[neo_check_lane]))
  ) u_check_forward (
    .clk_i,
    .rst_ni,
    .valid_i(forward_valid_i[neo_check_lane]),
    .ready_i(forward_ready_o[neo_check_lane]),
    .bits_i(forward_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_forwarded
  neo_rv_channel_checker #(
    .WIDTH($bits(forwarded_bits_o[neo_check_lane]))
  ) u_check_forwarded (
    .clk_i,
    .rst_ni,
    .valid_i(forwarded_valid_o[neo_check_lane]),
    .ready_i(forwarded_ready_i[neo_check_lane]),
    .bits_i(forwarded_bits_o[neo_check_lane])
  );
end
