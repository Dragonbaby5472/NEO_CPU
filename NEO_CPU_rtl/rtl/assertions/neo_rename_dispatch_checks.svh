// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_decoded
  neo_rv_channel_checker #(
    .WIDTH($bits(decoded_bits_i[neo_check_lane]))
  ) u_check_decoded (
    .clk_i,
    .rst_ni,
    .valid_i(decoded_valid_i[neo_check_lane]),
    .ready_i(decoded_ready_o[neo_check_lane]),
    .bits_i(decoded_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_vector_descriptor
  neo_rv_channel_checker #(
    .WIDTH($bits(vector_descriptor_bits_o[neo_check_lane]))
  ) u_check_vector_descriptor (
    .clk_i,
    .rst_ni,
    .valid_i(vector_descriptor_valid_o[neo_check_lane]),
    .ready_i(vector_descriptor_ready_i[neo_check_lane]),
    .bits_i(vector_descriptor_bits_o[neo_check_lane])
  );
end
