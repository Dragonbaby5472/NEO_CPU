// =====================================================================
// File        : neo_cache_rr_select.sv
// Author      : Neo Tsai
// Description : Pure combinational circular priority selection. State advances at the
//               caller's ownership transfer, so periodic downstream stalls cannot pin
//               a fixed winner.
// Interface   : request bits + cursor in, one-hot grant + index out (-1 = none).
// =====================================================================
module neo_cache_rr_select #(
    parameter int N = 18,
    CW              = $clog2(N)
) (
    input  logic [N-1:0]  request_i,
    input  logic [CW-1:0] cursor_i,
    output logic [N-1:0]  grant_o,
    output int            index_o
);
    logic [N-1:0] upper; //>= cursor
    logic [N-1:0] active;
    logic [N-1:0] prefix[0:CW];

    // no one after the cursor -> start again from 0
    always_comb begin
        for (int n = 0; n < N; n++) upper[n] = request_i[n] && n >= int'(cursor_i);
    end

    assign active = (|upper)? upper : request_i;

    // prefix[CW][n] : someone in 0~n
    always_comb begin
        prefix[0] = active;
        for (int level_ = 0; level_ < CW; level_++)
            for (int n = 0; n < N; n++)
                prefix[level_+1][n] = prefix[level_][n] ||
                    (n >= (1 << level_) ? prefix[level_][n-(1<<level_)] : 1'b0);
    end

    always_comb begin
        for (int n = 0; n < N; n++) grant_o[n] = active[n] && (n == 0 || !prefix[CW][n-1]);
    end

    always_comb begin
        index_o = 0;
        for (int n = 0; n < N; n++) index_o |= int'(grant_o[n]) * n;
        if(!(|grant_o)) index_o = -1; //沒人要
    end

endmodule
