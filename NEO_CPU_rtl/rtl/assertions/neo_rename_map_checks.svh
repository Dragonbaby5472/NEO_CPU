// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 8; neo_check_lane++) begin : g_check_restore
  neo_rv_channel_checker #(
    .WIDTH($bits(restore_bits_i[neo_check_lane]))
  ) u_check_restore (
    .clk_i,
    .rst_ni,
    .valid_i(restore_valid_i[neo_check_lane]),
    .ready_i(restore_ready_o[neo_check_lane]),
    .bits_i(restore_bits_i[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(snapshot_bits_i))
) u_check_snapshot (
  .clk_i,
  .rst_ni,
  .valid_i(snapshot_valid_i),
  .ready_i(snapshot_ready_o),
  .bits_i(snapshot_bits_i)
);
