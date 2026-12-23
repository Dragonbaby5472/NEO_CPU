// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_read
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

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_read_response
  neo_rv_channel_checker #(
    .WIDTH($bits(read_response_bits_o[neo_check_lane]))
  ) u_check_read_response (
    .clk_i,
    .rst_ni,
    .valid_i(read_response_valid_o[neo_check_lane]),
    .ready_i(read_response_ready_i[neo_check_lane]),
    .bits_i(read_response_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_write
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

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_write_response
  neo_rv_channel_checker #(
    .WIDTH($bits(write_response_bits_o[neo_check_lane]))
  ) u_check_write_response (
    .clk_i,
    .rst_ni,
    .valid_i(write_response_valid_o[neo_check_lane]),
    .ready_i(write_response_ready_i[neo_check_lane]),
    .bits_i(write_response_bits_o[neo_check_lane])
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

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_probe
  neo_rv_channel_checker #(
    .WIDTH($bits(probe_bits_i[neo_check_lane]))
  ) u_check_probe (
    .clk_i,
    .rst_ni,
    .valid_i(probe_valid_i[neo_check_lane]),
    .ready_i(probe_ready_o[neo_check_lane]),
    .bits_i(probe_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_probe_response
  neo_rv_channel_checker #(
    .WIDTH($bits(probe_response_bits_o[neo_check_lane]))
  ) u_check_probe_response (
    .clk_i,
    .rst_ni,
    .valid_i(probe_response_valid_o[neo_check_lane]),
    .ready_i(probe_response_ready_i[neo_check_lane]),
    .bits_i(probe_response_bits_o[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(atomic_bits_i))
) u_check_atomic (
  .clk_i,
  .rst_ni,
  .valid_i(atomic_valid_i),
  .ready_i(atomic_ready_o),
  .bits_i(atomic_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(atomic_response_bits_o))
) u_check_atomic_response (
  .clk_i,
  .rst_ni,
  .valid_i(atomic_response_valid_o),
  .ready_i(atomic_response_ready_i),
  .bits_i(atomic_response_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(vector_bits_i))
) u_check_vector (
  .clk_i,
  .rst_ni,
  .valid_i(vector_valid_i),
  .ready_i(vector_ready_o),
  .bits_i(vector_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(vector_response_bits_o))
) u_check_vector_response (
  .clk_i,
  .rst_ni,
  .valid_i(vector_response_valid_o),
  .ready_i(vector_response_ready_i),
  .bits_i(vector_response_bits_o)
);
