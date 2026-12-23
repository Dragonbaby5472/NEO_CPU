// Generated from module contracts; safety checks are simulation/formal only.
neo_rv_channel_checker #(
  .WIDTH($bits(counter_write_bits_i))
) u_check_counter_write (
  .clk_i,
  .rst_ni,
  .valid_i(counter_write_valid_i),
  .ready_i(counter_write_ready_o),
  .bits_i(counter_write_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(counter_written_bits_o))
) u_check_counter_written (
  .clk_i,
  .rst_ni,
  .valid_i(counter_written_valid_o),
  .ready_i(counter_written_ready_i),
  .bits_i(counter_written_bits_o)
);
