// =====================================================================
// File        : neo_l1d_miss_admit.sv
// Author      : Neo Tsai
// Description : NORMAL ordinary requesters followed by atomic. Four admissions/cycle,
//               one waiter append per MSHR. Slots 14/15 are reserved for atomic, which
//               may also borrow general slots. Normal requesters rotate; duplicate
//               lines coalesce on the following cycle rather than racing two
//               count/payload updates to one MSHR.
// Interface   : requests (NORMAL + atomic), lines, cursor, MSHR occupancy / room /
//               lines -> grant, new, slot.
// Note        : request index NORMAL 就是 atomic
// =====================================================================
module neo_l1d_miss_admit #(
    parameter int NORMAL = 6
) (
    input  logic [NORMAL:0] request_i,
    input  logic [49:0]     line_i[0:NORMAL],
    input  logic [2:0]      cursor_i,
    input  logic [15:0]     occupied_i,
    input  logic [15:0]     room_i,
    input  logic [49:0]     mshr_line_i[0:15],
    output logic [NORMAL:0] grant_o,
    output logic [NORMAL:0] new_o,
    output logic [3:0]      slot_o[0:NORMAL]
);
    int                match_[0:NORMAL];        // MSHR with the same line, -1 = none
    logic [NORMAL:0]   eligible;
    int                atomic_slot;             // -1 = none
    logic              atomic_go;
    logic [15:0]       free_;
    logic [15:0]       general_free;            // free slot 0~13 after atomic
    int                free_count;
    int                free_rank[0:13];         // how many free slots below this one
    int                priority_[0:NORMAL-1];   // 0 = first
    logic [NORMAL-1:0] unique_;
    int                new_rank[0:NORMAL-1];
    logic [NORMAL-1:0] can_;
    logic [NORMAL-1:0] normal_go;

    function automatic int population(input logic [15:0] value); //popcount tree
        logic [4:0] tree[1:31];
        for (int n = 0; n < 16; n++) tree[16+n] = {4'b0, value[n]};
        for (int n = 15; n > 0; n--) tree[n] = tree[n*2] + tree[n*2+1];
        return int'(tree[1]);
    endfunction

    // ========== MSHR Match ==========
    always_comb begin
        for (int p = 0; p <= NORMAL; p++) begin
            match_[p] = -1;
            for (int m = 0; m < 16; m++) if(occupied_i[m] && mshr_line_i[m] == line_i[p]) match_[p] = m;
        end
    end

    //line is in MSHR but no room -> wait
    always_comb begin
        for (int p = 0; p <= NORMAL; p++)
            eligible[p] = request_i[p] && (match_[p] < 0 || room_i[match_[p][3:0]]);
    end

    // ========== Atomic ==========
    // same line first, then its own slot 14/15, then the lowest general slot
    assign free_ = ~occupied_i;

    always_comb begin
        atomic_slot = -1;
        if(match_[NORMAL] >= 0) atomic_slot = match_[NORMAL];
        else if(free_[14])      atomic_slot = 14;
        else if(free_[15])      atomic_slot = 15;
        else
            for (int n = 13; n >= 0; n--) if(free_[n]) atomic_slot = n;
    end

    assign atomic_go = eligible[NORMAL] && atomic_slot >= 0;

    // ========== Free Slots ==========
    always_comb begin
        general_free = free_ & 16'h3fff;
        if(atomic_go) general_free[atomic_slot[3:0]] = 0;
    end

    assign free_count = population(general_free);

    always_comb begin
        for (int m = 0; m < 14; m++)
            free_rank[m] = population(general_free & 16'(32'h0000ffff >> (16 - m)));
    end

    // ========== Normal Requests ==========
    always_comb begin
        for (int p = 0; p < NORMAL; p++)
            priority_[p] = (p >= int'(cursor_i))? p - int'(cursor_i) : p + NORMAL - int'(cursor_i);
    end

    //same line in one cycle : only the first one goes
    always_comb begin
        for (int p = 0; p < NORMAL; p++) begin
            unique_[p] = eligible[p] && !(atomic_go && line_i[p] == line_i[NORMAL]);
            for (int a = 0; a < NORMAL; a++)
                if(eligible[a] && priority_[a] < priority_[p] && line_i[a] == line_i[p]) unique_[p] = 0;
        end
    end

    // the n-th new line needs the n-th free slot
    always_comb begin
        logic [15:0] ahead;
        for (int p = 0; p < NORMAL; p++) begin
            ahead = '0;
            for (int a = 0; a < NORMAL; a++) ahead[a] = unique_[a] && match_[a] < 0 && priority_[a] < priority_[p];
            new_rank[p] = population(ahead);
        end
    end

    always_comb begin
        for (int p = 0; p < NORMAL; p++) can_[p] = unique_[p] && (match_[p] >= 0 || new_rank[p] < free_count);
    end

    //最多4個, atomic也算一個
    always_comb begin
        logic [15:0] ahead;
        for (int p = 0; p < NORMAL; p++) begin
            ahead = '0;
            for (int a = 0; a < NORMAL; a++) ahead[a] = can_[a] && priority_[a] < priority_[p];
            normal_go[p] = can_[p] && population(ahead) < 4 - int'(atomic_go);
        end
    end

    // ========== Outputs ==========
    assign grant_o = {atomic_go, normal_go};

    always_comb begin
        for (int p = 0; p <= NORMAL; p++) new_o[p] = grant_o[p] && match_[p] < 0;
    end

    always_comb begin
        for (int p = 0; p < NORMAL; p++) begin
            slot_o[p] = 0;
            if(normal_go[p] && match_[p] >= 0) slot_o[p] = 4'(match_[p]);
            else if(normal_go[p])
                for (int m = 0; m < 14; m++)
                    if(general_free[m] && free_rank[m] == new_rank[p]) slot_o[p] |= 4'(m);
        end
        slot_o[NORMAL] = (atomic_go)? 4'(atomic_slot) : 4'd0;
    end

endmodule
