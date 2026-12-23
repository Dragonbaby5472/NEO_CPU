// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_decoded
  neo_rv_channel_checker #(
    .WIDTH($bits(decoded_bits_o[neo_check_lane]))
  ) u_check_decoded (
    .clk_i,
    .rst_ni,
    .valid_i(decoded_valid_o[neo_check_lane]),
    .ready_i(decoded_ready_i[neo_check_lane]),
    .bits_i(decoded_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_branch_update
  neo_rv_channel_checker #(
    .WIDTH($bits(branch_update_bits_i[neo_check_lane]))
  ) u_check_branch_update (
    .clk_i,
    .rst_ni,
    .valid_i(branch_update_valid_i[neo_check_lane]),
    .ready_i(branch_update_ready_o[neo_check_lane]),
    .bits_i(branch_update_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_translation
  neo_rv_channel_checker #(
    .WIDTH($bits(translation_bits_o[neo_check_lane]))
  ) u_check_translation (
    .clk_i,
    .rst_ni,
    .valid_i(translation_valid_o[neo_check_lane]),
    .ready_i(translation_ready_i[neo_check_lane]),
    .bits_i(translation_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_translated
  neo_rv_channel_checker #(
    .WIDTH($bits(translated_bits_i[neo_check_lane]))
  ) u_check_translated (
    .clk_i,
    .rst_ni,
    .valid_i(translated_valid_i[neo_check_lane]),
    .ready_i(translated_ready_o[neo_check_lane]),
    .bits_i(translated_bits_i[neo_check_lane])
  );
end

neo_rv_channel_checker #(
  .WIDTH($bits(line_bits_o))
) u_check_line (
  .clk_i,
  .rst_ni,
  .valid_i(line_valid_o),
  .ready_i(line_ready_i),
  .bits_i(line_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(line_response_bits_i))
) u_check_line_response (
  .clk_i,
  .rst_ni,
  .valid_i(line_response_valid_i),
  .ready_i(line_response_ready_o),
  .bits_i(line_response_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(probe_bits_i))
) u_check_probe (
  .clk_i,
  .rst_ni,
  .valid_i(probe_valid_i),
  .ready_i(probe_ready_o),
  .bits_i(probe_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(probe_response_bits_o))
) u_check_probe_response (
  .clk_i,
  .rst_ni,
  .valid_i(probe_response_valid_o),
  .ready_i(probe_response_ready_i),
  .bits_i(probe_response_bits_o)
);

neo_rv_channel_checker #(
  .WIDTH($bits(maintenance_bits_i))
) u_check_maintenance (
  .clk_i,
  .rst_ni,
  .valid_i(maintenance_valid_i),
  .ready_i(maintenance_ready_o),
  .bits_i(maintenance_bits_i)
);

neo_rv_channel_checker #(
  .WIDTH($bits(maintained_bits_o))
) u_check_maintained (
  .clk_i,
  .rst_ni,
  .valid_i(maintained_valid_o),
  .ready_i(maintained_ready_i),
  .bits_i(maintained_bits_o)
);
