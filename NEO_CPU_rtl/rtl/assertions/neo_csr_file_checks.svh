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

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_operation
  neo_rv_channel_checker #(
    .WIDTH($bits(operation_bits_i[neo_check_lane]))
  ) u_check_operation (
    .clk_i,
    .rst_ni,
    .valid_i(operation_valid_i[neo_check_lane]),
    .ready_i(operation_ready_o[neo_check_lane]),
    .bits_i(operation_bits_i[neo_check_lane])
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

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_result
  neo_rv_channel_checker #(
    .WIDTH($bits(result_bits_o[neo_check_lane]))
  ) u_check_result (
    .clk_i,
    .rst_ni,
    .valid_i(result_valid_o[neo_check_lane]),
    .ready_i(result_ready_i[neo_check_lane]),
    .bits_i(result_bits_o[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(fence_i_bits_o))
) u_check_fence_i (
  .clk_i,
  .rst_ni,
  .valid_i(fence_i_valid_o),
  .ready_i(fence_i_ready_i),
  .bits_i(fence_i_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(fence_i_done_bits_i))
) u_check_fence_i_done (
  .clk_i,
  .rst_ni,
  .valid_i(fence_i_done_valid_i),
  .ready_i(fence_i_done_ready_o),
  .bits_i(fence_i_done_bits_i)
);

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
  .WIDTH($bits(counter_write_bits_o))
) u_check_counter_write (
  .clk_i,
  .rst_ni,
  .valid_i(counter_write_valid_o),
  .ready_i(counter_write_ready_i),
  .bits_i(counter_write_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(counter_written_bits_i))
) u_check_counter_written (
  .clk_i,
  .rst_ni,
  .valid_i(counter_written_valid_i),
  .ready_i(counter_written_ready_o),
  .bits_i(counter_written_bits_i)
);

for (genvar neo_check_lane = 0; neo_check_lane < neo_contract_types_pkg::NEO_HARTS; neo_check_lane++) begin : g_check_prepared
  neo_rv_channel_checker #(
    .WIDTH($bits(prepared_bits_o[neo_check_lane]))
  ) u_check_prepared (
    .clk_i,
    .rst_ni,
    .valid_i(prepared_valid_o[neo_check_lane]),
    .ready_i(prepared_ready_i[neo_check_lane]),
    .bits_i(prepared_bits_o[neo_check_lane])
  );
end
