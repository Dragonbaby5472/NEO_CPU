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
  .WIDTH($bits(miss_bits_o))
) u_check_miss (
  .clk_i,
  .rst_ni,
  .valid_i(miss_valid_o),
  .ready_i(miss_ready_i),
  .bits_i(miss_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(refill_bits_i))
) u_check_refill (
  .clk_i,
  .rst_ni,
  .valid_i(refill_valid_i),
  .ready_i(refill_ready_o),
  .bits_i(refill_bits_i)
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
