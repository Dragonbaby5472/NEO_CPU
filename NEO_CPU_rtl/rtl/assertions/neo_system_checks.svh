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

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_head_done
  neo_rv_channel_checker #(
    .WIDTH($bits(head_done_bits_o[neo_check_lane]))
  ) u_check_head_done (
    .clk_i,
    .rst_ni,
    .valid_i(head_done_valid_o[neo_check_lane]),
    .ready_i(head_done_ready_i[neo_check_lane]),
    .bits_i(head_done_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_csr_operation
  neo_rv_channel_checker #(
    .WIDTH($bits(csr_operation_bits_i[neo_check_lane]))
  ) u_check_csr_operation (
    .clk_i,
    .rst_ni,
    .valid_i(csr_operation_valid_i[neo_check_lane]),
    .ready_i(csr_operation_ready_o[neo_check_lane]),
    .bits_i(csr_operation_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_csr_result
  neo_rv_channel_checker #(
    .WIDTH($bits(csr_result_bits_o[neo_check_lane]))
  ) u_check_csr_result (
    .clk_i,
    .rst_ni,
    .valid_i(csr_result_valid_o[neo_check_lane]),
    .ready_i(csr_result_ready_i[neo_check_lane]),
    .bits_i(csr_result_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_csr_prepared
  neo_rv_channel_checker #(
    .WIDTH($bits(csr_prepared_bits_o[neo_check_lane]))
  ) u_check_csr_prepared (
    .clk_i,
    .rst_ni,
    .valid_i(csr_prepared_valid_o[neo_check_lane]),
    .ready_i(csr_prepared_ready_i[neo_check_lane]),
    .bits_i(csr_prepared_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_trap
  neo_rv_channel_checker #(
    .WIDTH($bits(trap_bits_i[neo_check_lane]))
  ) u_check_trap (
    .clk_i,
    .rst_ni,
    .valid_i(trap_valid_i[neo_check_lane]),
    .ready_i(trap_ready_o[neo_check_lane]),
    .bits_i(trap_bits_i[neo_check_lane])
  );
end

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

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_trap_done
  neo_rv_channel_checker #(
    .WIDTH($bits(trap_done_bits_o[neo_check_lane]))
  ) u_check_trap_done (
    .clk_i,
    .rst_ni,
    .valid_i(trap_done_valid_o[neo_check_lane]),
    .ready_i(trap_done_ready_i[neo_check_lane]),
    .bits_i(trap_done_bits_o[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(redirect_bits_o))
) u_check_redirect (
  .clk_i,
  .rst_ni,
  .valid_i(redirect_valid_o),
  .ready_i(redirect_ready_i),
  .bits_i(redirect_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(invalidate_bits_o))
) u_check_invalidate (
  .clk_i,
  .rst_ni,
  .valid_i(invalidate_valid_o),
  .ready_i(invalidate_ready_i),
  .bits_i(invalidate_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(invalidated_bits_i))
) u_check_invalidated (
  .clk_i,
  .rst_ni,
  .valid_i(invalidated_valid_i),
  .ready_i(invalidated_ready_o),
  .bits_i(invalidated_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(debug_command_bits_i))
) u_check_debug_command (
  .clk_i,
  .rst_ni,
  .valid_i(debug_command_valid_i),
  .ready_i(debug_command_ready_o),
  .bits_i(debug_command_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(debug_response_bits_o))
) u_check_debug_response (
  .clk_i,
  .rst_ni,
  .valid_i(debug_response_valid_o),
  .ready_i(debug_response_ready_i),
  .bits_i(debug_response_bits_o)
);
