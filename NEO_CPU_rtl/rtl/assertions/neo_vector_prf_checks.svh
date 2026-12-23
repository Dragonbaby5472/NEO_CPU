// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 8; neo_check_lane++) begin : g_check_read
  neo_rv_channel_checker #(
    .WIDTH($bits(read_bits_i[neo_check_lane]))
  ) u_check_read (
    .clk_i,
    .rst_ni,
    .valid_i(read_valid_i[neo_check_lane]),
    .ready_i(read_ready_o[neo_check_lane]),
    .bits_i(read_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 8; neo_check_lane++) begin : g_check_response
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

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_write
  neo_rv_channel_checker #(
    .WIDTH($bits(write_bits_i[neo_check_lane]))
  ) u_check_write (
    .clk_i,
    .rst_ni,
    .valid_i(write_valid_i[neo_check_lane]),
    .ready_i(write_ready_o[neo_check_lane]),
    .bits_i(write_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_written
  neo_rv_channel_checker #(
    .WIDTH($bits(written_bits_o[neo_check_lane]))
  ) u_check_written (
    .clk_i,
    .rst_ni,
    .valid_i(written_valid_o[neo_check_lane]),
    .ready_i(written_ready_i[neo_check_lane]),
    .bits_i(written_bits_o[neo_check_lane])
  );
end
