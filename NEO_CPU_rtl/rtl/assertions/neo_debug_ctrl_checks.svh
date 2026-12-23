// Generated from module contracts; safety checks are simulation/formal only.
neo_rv_channel_checker #(
  .WIDTH($bits(command_bits_i))
) u_check_command (
  .clk_i,
  .rst_ni,
  .valid_i(command_valid_i),
  .ready_i(command_ready_o),
  .bits_i(command_bits_i)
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
  .WIDTH($bits(redirect_bits_o))
) u_check_redirect (
  .clk_i,
  .rst_ni,
  .valid_i(redirect_valid_o),
  .ready_i(redirect_ready_i),
  .bits_i(redirect_bits_o)
);
