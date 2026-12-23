// Generated from module contracts; safety checks are simulation/formal only.
for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_descriptor
  neo_rv_channel_checker #(
    .WIDTH($bits(descriptor_bits_i[neo_check_lane]))
  ) u_check_descriptor (
    .clk_i,
    .rst_ni,
    .valid_i(descriptor_valid_i[neo_check_lane]),
    .ready_i(descriptor_ready_o[neo_check_lane]),
    .bits_i(descriptor_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 2; neo_check_lane++) begin : g_check_execute
  neo_rv_channel_checker #(
    .WIDTH($bits(execute_bits_o[neo_check_lane]))
  ) u_check_execute (
    .clk_i,
    .rst_ni,
    .valid_i(execute_valid_o[neo_check_lane]),
    .ready_i(execute_ready_i[neo_check_lane]),
    .bits_i(execute_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 6; neo_check_lane++) begin : g_check_read
  neo_rv_channel_checker #(
    .WIDTH($bits(read_bits_o[neo_check_lane]))
  ) u_check_read (
    .clk_i,
    .rst_ni,
    .valid_i(read_valid_o[neo_check_lane]),
    .ready_i(read_ready_i[neo_check_lane]),
    .bits_i(read_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 6; neo_check_lane++) begin : g_check_read_response
  neo_rv_channel_checker #(
    .WIDTH($bits(read_response_bits_i[neo_check_lane]))
  ) u_check_read_response (
    .clk_i,
    .rst_ni,
    .valid_i(read_response_valid_i[neo_check_lane]),
    .ready_i(read_response_ready_o[neo_check_lane]),
    .bits_i(read_response_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_memory
  neo_rv_channel_checker #(
    .WIDTH($bits(memory_bits_o[neo_check_lane]))
  ) u_check_memory (
    .clk_i,
    .rst_ni,
    .valid_i(memory_valid_o[neo_check_lane]),
    .ready_i(memory_ready_i[neo_check_lane]),
    .bits_i(memory_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 8; neo_check_lane++) begin : g_check_part_done
  neo_rv_channel_checker #(
    .WIDTH($bits(part_done_bits_i[neo_check_lane]))
  ) u_check_part_done (
    .clk_i,
    .rst_ni,
    .valid_i(part_done_valid_i[neo_check_lane]),
    .ready_i(part_done_ready_o[neo_check_lane]),
    .bits_i(part_done_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_feedback
  neo_rv_channel_checker #(
    .WIDTH($bits(feedback_bits_i[neo_check_lane]))
  ) u_check_feedback (
    .clk_i,
    .rst_ni,
    .valid_i(feedback_valid_i[neo_check_lane]),
    .ready_i(feedback_ready_o[neo_check_lane]),
    .bits_i(feedback_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_publish
  neo_rv_channel_checker #(
    .WIDTH($bits(publish_bits_o[neo_check_lane]))
  ) u_check_publish (
    .clk_i,
    .rst_ni,
    .valid_i(publish_valid_o[neo_check_lane]),
    .ready_i(publish_ready_i[neo_check_lane]),
    .bits_i(publish_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_complete
  neo_rv_channel_checker #(
    .WIDTH($bits(complete_bits_o[neo_check_lane]))
  ) u_check_complete (
    .clk_i,
    .rst_ni,
    .valid_i(complete_valid_o[neo_check_lane]),
    .ready_i(complete_ready_i[neo_check_lane]),
    .bits_i(complete_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_head_service
  neo_rv_channel_checker #(
    .WIDTH($bits(head_service_bits_i[neo_check_lane]))
  ) u_check_head_service (
    .clk_i,
    .rst_ni,
    .valid_i(head_service_valid_i[neo_check_lane]),
    .ready_i(head_service_ready_o[neo_check_lane]),
    .bits_i(head_service_bits_i[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_head_done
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

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_vmem_request
  neo_rv_channel_checker #(
    .WIDTH($bits(vmem_request_bits_o[neo_check_lane]))
  ) u_check_vmem_request (
    .clk_i,
    .rst_ni,
    .valid_i(vmem_request_valid_o[neo_check_lane]),
    .ready_i(vmem_request_ready_i[neo_check_lane]),
    .bits_i(vmem_request_bits_o[neo_check_lane])
  );
end

for (genvar neo_check_lane = 0; neo_check_lane < 4; neo_check_lane++) begin : g_check_vmem_response
  neo_rv_channel_checker #(
    .WIDTH($bits(vmem_response_bits_i[neo_check_lane]))
  ) u_check_vmem_response (
    .clk_i,
    .rst_ni,
    .valid_i(vmem_response_valid_i[neo_check_lane]),
    .ready_i(vmem_response_ready_o[neo_check_lane]),
    .bits_i(vmem_response_bits_i[neo_check_lane])
  );
end
