// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_fetch
  neo_rv_channel_checker #(
    .WIDTH($bits(fetch_bits_i[neo_check_lane]))
  ) u_check_fetch (
    .clk_i,
    .rst_ni,
    .valid_i(fetch_valid_i[neo_check_lane]),
    .ready_i(fetch_ready_o[neo_check_lane]),
    .bits_i(fetch_bits_i[neo_check_lane])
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

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_cache_request
  neo_rv_channel_checker #(
    .WIDTH($bits(cache_request_bits_o[neo_check_lane]))
  ) u_check_cache_request (
    .clk_i,
    .rst_ni,
    .valid_i(cache_request_valid_o[neo_check_lane]),
    .ready_i(cache_request_ready_i[neo_check_lane]),
    .bits_i(cache_request_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_cache_response
  neo_rv_channel_checker #(
    .WIDTH($bits(cache_response_bits_i[neo_check_lane]))
  ) u_check_cache_response (
    .clk_i,
    .rst_ni,
    .valid_i(cache_response_valid_i[neo_check_lane]),
    .ready_i(cache_response_ready_o[neo_check_lane]),
    .bits_i(cache_response_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_fragment
  neo_rv_channel_checker #(
    .WIDTH($bits(fragment_bits_o[neo_check_lane]))
  ) u_check_fragment (
    .clk_i,
    .rst_ni,
    .valid_i(fragment_valid_o[neo_check_lane]),
    .ready_i(fragment_ready_i[neo_check_lane]),
    .bits_i(fragment_bits_o[neo_check_lane])
  );
end
