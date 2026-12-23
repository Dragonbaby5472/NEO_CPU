// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_interrupt
  neo_rv_channel_checker #(
    .WIDTH($bits(interrupt_bits_o[neo_check_lane]))
  ) u_check_interrupt (
    .clk_i,
    .rst_ni,
    .valid_i(interrupt_valid_o[neo_check_lane]),
    .ready_i(interrupt_ready_i[neo_check_lane]),
    .bits_i(interrupt_bits_o[neo_check_lane])
  );
end
