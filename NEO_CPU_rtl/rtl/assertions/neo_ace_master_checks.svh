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
  .WIDTH($bits(probe_bits_o))
) u_check_probe (
  .clk_i,
  .rst_ni,
  .valid_i(probe_valid_o),
  .ready_i(probe_ready_i),
  .bits_i(probe_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(probe_response_bits_i))
) u_check_probe_response (
  .clk_i,
  .rst_ni,
  .valid_i(probe_response_valid_i),
  .ready_i(probe_response_ready_o),
  .bits_i(probe_response_bits_i)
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

neo_rv_channel_checker #(
  .WIDTH($bits(aw_bits_o))
) u_check_aw (
  .clk_i,
  .rst_ni,
  .valid_i(aw_valid_o),
  .ready_i(aw_ready_i),
  .bits_i(aw_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(w_bits_o))
) u_check_w (
  .clk_i,
  .rst_ni,
  .valid_i(w_valid_o),
  .ready_i(w_ready_i),
  .bits_i(w_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(b_bits_i))
) u_check_b (
  .clk_i,
  .rst_ni,
  .valid_i(b_valid_i),
  .ready_i(b_ready_o),
  .bits_i(b_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(ar_bits_o))
) u_check_ar (
  .clk_i,
  .rst_ni,
  .valid_i(ar_valid_o),
  .ready_i(ar_ready_i),
  .bits_i(ar_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(r_bits_i))
) u_check_r (
  .clk_i,
  .rst_ni,
  .valid_i(r_valid_i),
  .ready_i(r_ready_o),
  .bits_i(r_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(ac_bits_i))
) u_check_ac (
  .clk_i,
  .rst_ni,
  .valid_i(ac_valid_i),
  .ready_i(ac_ready_o),
  .bits_i(ac_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(cr_bits_o))
) u_check_cr (
  .clk_i,
  .rst_ni,
  .valid_i(cr_valid_o),
  .ready_i(cr_ready_i),
  .bits_i(cr_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(cd_bits_o))
) u_check_cd (
  .clk_i,
  .rst_ni,
  .valid_i(cd_valid_o),
  .ready_i(cd_ready_i),
  .bits_i(cd_bits_o)
);
