// Generated from module contracts; safety checks are simulation/formal only.
neo_rv_channel_checker #(
  .WIDTH($bits(request_bits_i))
) u_check_request (
  .clk_i,
  .rst_ni,
  .valid_i(request_valid_i),
  .ready_i(request_ready_o),
  .bits_i(request_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(response_bits_o))
) u_check_response (
  .clk_i,
  .rst_ni,
  .valid_i(response_valid_o),
  .ready_i(response_ready_i),
  .bits_i(response_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(memory_bits_o))
) u_check_memory (
  .clk_i,
  .rst_ni,
  .valid_i(memory_valid_o),
  .ready_i(memory_ready_i),
  .bits_i(memory_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(memory_response_bits_i))
) u_check_memory_response (
  .clk_i,
  .rst_ni,
  .valid_i(memory_response_valid_i),
  .ready_i(memory_response_ready_o),
  .bits_i(memory_response_bits_i)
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
  .WIDTH($bits(upper_probe_bits_o))
) u_check_upper_probe (
  .clk_i,
  .rst_ni,
  .valid_i(upper_probe_valid_o),
  .ready_i(upper_probe_ready_i),
  .bits_i(upper_probe_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(upper_response_bits_i))
) u_check_upper_response (
  .clk_i,
  .rst_ni,
  .valid_i(upper_response_valid_i),
  .ready_i(upper_response_ready_o),
  .bits_i(upper_response_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(order_bits_i))
) u_check_order (
  .clk_i,
  .rst_ni,
  .valid_i(order_valid_i),
  .ready_i(order_ready_o),
  .bits_i(order_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(ordered_bits_o))
) u_check_ordered (
  .clk_i,
  .rst_ni,
  .valid_i(ordered_valid_o),
  .ready_i(ordered_ready_i),
  .bits_i(ordered_bits_o)
);
