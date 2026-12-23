// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_request
  neo_rv_channel_checker #(
    .WIDTH($bits(request_bits_i[neo_check_lane]))
  ) u_check_request (
    .clk_i,
    .rst_ni,
    .valid_i(request_valid_i[neo_check_lane]),
    .ready_i(request_ready_o[neo_check_lane]),
    .bits_i(request_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_response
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
