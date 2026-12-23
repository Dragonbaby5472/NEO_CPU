// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_head
  neo_rv_channel_checker #(
    .WIDTH($bits(head_bits_i[neo_check_lane]))
  ) u_check_head (
    .clk_i,
    .rst_ni,
    .valid_i(head_valid_i[neo_check_lane]),
    .ready_i(head_ready_o[neo_check_lane]),
    .bits_i(head_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_done
  neo_rv_channel_checker #(
    .WIDTH($bits(done_bits_o[neo_check_lane]))
  ) u_check_done (
    .clk_i,
    .rst_ni,
    .valid_i(done_valid_o[neo_check_lane]),
    .ready_i(done_ready_i[neo_check_lane]),
    .bits_i(done_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_order
  neo_rv_channel_checker #(
    .WIDTH($bits(order_bits_o[neo_check_lane]))
  ) u_check_order (
    .clk_i,
    .rst_ni,
    .valid_i(order_valid_o[neo_check_lane]),
    .ready_i(order_ready_i[neo_check_lane]),
    .bits_i(order_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_ordered
  neo_rv_channel_checker #(
    .WIDTH($bits(ordered_bits_i[neo_check_lane]))
  ) u_check_ordered (
    .clk_i,
    .rst_ni,
    .valid_i(ordered_valid_i[neo_check_lane]),
    .ready_i(ordered_ready_o[neo_check_lane]),
    .bits_i(ordered_bits_i[neo_check_lane])
  );
end
