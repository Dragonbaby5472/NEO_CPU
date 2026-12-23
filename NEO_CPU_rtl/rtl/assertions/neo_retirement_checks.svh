// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < NCP; neo_check_lane++) begin : g_check_complete
  neo_rv_channel_checker #(
    .WIDTH($bits(complete_bits_i[neo_check_lane]))
  ) u_check_complete (
    .clk_i,
    .rst_ni,
    .valid_i(complete_valid_i[neo_check_lane]),
    .ready_i(complete_ready_o[neo_check_lane]),
    .bits_i(complete_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_head
  neo_rv_channel_checker #(
    .WIDTH($bits(head_bits_o[neo_check_lane]))
  ) u_check_head (
    .clk_i,
    .rst_ni,
    .valid_i(head_valid_o[neo_check_lane]),
    .ready_i(head_ready_i[neo_check_lane]),
    .bits_i(head_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_head_done
  neo_rv_channel_checker #(
    .WIDTH($bits(head_done_bits_i[neo_check_lane]))
  ) u_check_head_done (
    .clk_i,
    .rst_ni,
    .valid_i(head_done_valid_i[neo_check_lane]),
    .ready_i(head_done_ready_o[neo_check_lane]),
    .bits_i(head_done_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_interrupt
  neo_rv_channel_checker #(
    .WIDTH($bits(interrupt_bits_i[neo_check_lane]))
  ) u_check_interrupt (
    .clk_i,
    .rst_ni,
    .valid_i(interrupt_valid_i[neo_check_lane]),
    .ready_i(interrupt_ready_o[neo_check_lane]),
    .bits_i(interrupt_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_trap
  neo_rv_channel_checker #(
    .WIDTH($bits(trap_bits_o[neo_check_lane]))
  ) u_check_trap (
    .clk_i,
    .rst_ni,
    .valid_i(trap_valid_o[neo_check_lane]),
    .ready_i(trap_ready_i[neo_check_lane]),
    .bits_i(trap_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_trap_done
  neo_rv_channel_checker #(
    .WIDTH($bits(trap_done_bits_i[neo_check_lane]))
  ) u_check_trap_done (
    .clk_i,
    .rst_ni,
    .valid_i(trap_done_valid_i[neo_check_lane]),
    .ready_i(trap_done_ready_o[neo_check_lane]),
    .bits_i(trap_done_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_redirect
  neo_rv_channel_checker #(
    .WIDTH($bits(redirect_bits_o[neo_check_lane]))
  ) u_check_redirect (
    .clk_i,
    .rst_ni,
    .valid_i(redirect_valid_o[neo_check_lane]),
    .ready_i(redirect_ready_i[neo_check_lane]),
    .bits_i(redirect_bits_o[neo_check_lane])
  );
end
