// Generated from module contracts; safety checks are simulation/formal only.
neo_rv_channel_checker #(
  .WIDTH($bits(execute_bits_i))
) u_check_execute (
  .clk_i,
  .rst_ni,
  .valid_i(execute_valid_i),
  .ready_i(execute_ready_o),
  .bits_i(execute_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(result_bits_o))
) u_check_result (
  .clk_i,
  .rst_ni,
  .valid_i(result_valid_o),
  .ready_i(result_ready_i),
  .bits_i(result_bits_o)
);
