// Generated from module contracts; safety checks are simulation/formal only.
neo_rv_channel_checker #(
  .WIDTH($bits(memory_bits_i))
) u_check_memory (
  .clk_i,
  .rst_ni,
  .valid_i(memory_valid_i),
  .ready_i(memory_ready_o),
  .bits_i(memory_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(translation_bits_o))
) u_check_translation (
  .clk_i,
  .rst_ni,
  .valid_i(translation_valid_o),
  .ready_i(translation_ready_i),
  .bits_i(translation_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(translated_bits_i))
) u_check_translated (
  .clk_i,
  .rst_ni,
  .valid_i(translated_valid_i),
  .ready_i(translated_ready_o),
  .bits_i(translated_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(read_bits_o))
) u_check_read (
  .clk_i,
  .rst_ni,
  .valid_i(read_valid_o),
  .ready_i(read_ready_i),
  .bits_i(read_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(read_response_bits_i))
) u_check_read_response (
  .clk_i,
  .rst_ni,
  .valid_i(read_response_valid_i),
  .ready_i(read_response_ready_o),
  .bits_i(read_response_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(forward_bits_o))
) u_check_forward (
  .clk_i,
  .rst_ni,
  .valid_i(forward_valid_o),
  .ready_i(forward_ready_i),
  .bits_i(forward_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(forwarded_bits_i))
) u_check_forwarded (
  .clk_i,
  .rst_ni,
  .valid_i(forwarded_valid_i),
  .ready_i(forwarded_ready_o),
  .bits_i(forwarded_bits_i)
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

neo_rv_channel_checker #(
  .WIDTH($bits(device_candidate_bits_o))
) u_check_device_candidate (
  .clk_i,
  .rst_ni,
  .valid_i(device_candidate_valid_o),
  .ready_i(device_candidate_ready_i),
  .bits_i(device_candidate_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(launched_bits_o))
) u_check_launched (
  .clk_i,
  .rst_ni,
  .valid_i(launched_valid_o),
  .ready_i(launched_ready_i),
  .bits_i(launched_bits_o)
);
