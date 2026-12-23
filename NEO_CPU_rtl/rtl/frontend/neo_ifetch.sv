// =====================================================================
// File        : neo_ifetch.sv
// Author      : Neo Tsai
// Description : Translation: one credited offer drives both the dedicated fetch CAM
//               and VIPT stage A. Clean fixed results keep the slot waiting for SRAM;
//               every other result returns its cache reservation and retries the
//               general TLB. The reservation count includes held offers and killed
//               transactions until their actual reply, never resets on flush.
//               Direct fragment: a synchronous cache hit can write decode F in the
//               response cycle. The plan reads only the registered cache owner, slot
//               order and F quota; existing offers reserve that quota first. Data
//               passes through the cache alignment and FIFO, then a lane mux. A
//               stalled direct offer is captured unchanged in the normal output. Eight
//               source cells per hart. A copy transfers the completed
//               payload to an existing immutable output register on copy: the source
//               cell can be reused before F acceptance. Draining that output never
//               touches its former source index. Output registers still count toward
//               quiescence; raw cache credits return only on callback.
//               Forwarding: source requests are registered by sched/FTQ.
//               Empty cache lanes forward them without a second payload register. A
//               stalled first offer is captured verbatim in cq; cache ownership
//               reserves on the first offer and returns only on the real callback. No
//               source/credit capacity changes. External offers come from registers or
//               immutable registered-ingress forwarding. FAST_DRAIN = 0: slots are
//               retained through late responses and final fragment acceptance,
//               including kill, so a flush is acknowledged only after every
//               outstanding translation/cache round trip has returned (~17 cycles).
//               FAST_DRAIN = 1: a flush releases every slot of the hart at once,
//               except fragments already offered downstream (they must be held until
//               accepted). Tags are never reused, so a late translation/cache reply of
//               a released slot matches nothing and is dropped; an offer that is still
//               pending when its slot is released is delivered anyway (the channel
//               stays stable) but no longer touches the slot. Fetch requests that
//               arrive during the flush are consumed and dropped; decode discards
//               stale fragments by epoch, so no canceled fragment is needed.
//               split_head: a predicted 32-bit branch whose first halfword is the last
//               halfword of the line cannot be complete in its block. ifetch then
//               allocates a second slot right behind it for the two bytes at the start
//               of the next line (the "tail" fragment: request.tail = 1, tag = tag ^
//               32'h80000000, never predicted); decode appends it only while it is
//               waiting for that branch to finish and drops it otherwise. WHOLE_BLOCK
//               = 1: a block inside one 32-byte aligned region is translated and read
//               from the L1I in a single round trip. The translation range is [pa, pa
//               + 2^ceil(log2 bytes)), at most twice the block; if the translation
//               reports anything but a clean answer the slot falls back to the
//               naturally aligned power-of-two segments (WHOLE_BLOCK = 0), which keeps
//               the old PMP/PMA range handling. Without it, a block that starts at an
//               odd 4/8-byte offset needs two to four sequential round trips.
//               Early fetch: a redirect captures a per-hart pending restart and
//               allocates its slot after processing late replies. Empty translation
//               lanes read the pending registers in the following cycle, ahead of
//               normal candidates. Four simultaneous restarts survive two-lane
//               contention. A stalled pending offer moves into tq unchanged; no
//               redirect replaces an existing valid translation/cache offer. A
//               continued child flush cancels old slots only once. The early slot
//               cannot emit a fragment until the FTQ claims it with a matching VA,
//               epoch and context, a range that fits and no split tail. A nonmatching
//               request or quiesce removes the unclaimed slot.
//               All blocks carry FTQ generation identity. A local
//               ticket cut cancels only its suffix; two q identity queries preserve
//               older held requests across epoch changes. Slot release never returns
//               cache ownership before the real fast result/cache callback.
// Interface   : fetch requests in, fragments out to decode; translation and L1I
//               request / response on the memory side.
// Note        : The cache reservation count includes held offers and killed
//               transactions; it is never reset on flush.
// =====================================================================
module neo_ifetch #(
    parameter int CACHE_CREDITS            = 32,
    // Experiment: do not offer the two cache lanes blocks in the same 32-byte half of different lines in one cycle.
    // 1 = full compare after the pick (serial); 2 = steer: a slot pick may use only the lane equal to its 32-byte half
    // bit, and ingress compares registered half bits only; 3 = the same slot steering, ingress also lets same-line pairs through;
    // 4 = 3, and a backlog closes direct ingress only on lanes that waiting slots need.
    parameter int AVOID_BANK_CONFLICT      = 0) (
    // ========== Clock / Reset ==========
    input  logic                                          clk_i,
    input  logic                                          rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]  ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]  ctrl_quiescent_o,
    output logic                                          init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t            ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]  ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0]  ctrl_flush_ack_o,

    // ========== Fetch In ==========
    input  logic                                          fetch_valid_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_req_t        fetch_bits_i[0:1],
    output logic                                          fetch_ready_o[0:1],

    // ========== Translation ==========
    output logic                                          translation_valid_o[0:1],
    output neo_contract_types_pkg::neo_tlb_req_t          translation_bits_o[0:1],
    input  logic                                          translation_ready_i[0:1],
    input  logic                                          translated_valid_i[0:1],
    input  neo_contract_types_pkg::neo_tlb_rsp_t          translated_bits_i[0:1],
    output logic                                          translated_ready_o[0:1],

    // ========== L1I Request / Response ==========
    output logic                                          cache_request_valid_o[0:1],
    output neo_contract_types_pkg::neo_ifetch_cache_req_t cache_request_bits_o[0:1],
    input  logic                                          cache_request_ready_i[0:1],
    input  logic                                          cache_response_valid_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_rsp_t        cache_response_bits_i[0:1],
    output logic                                          cache_response_ready_o[0:1],

    // ========== Fragment Out ==========
    output logic                                          fragment_valid_o[0:1],
    output neo_contract_types_pkg::neo_fetch_rsp_t        fragment_bits_o[0:1],
    input  logic                                          fragment_ready_i[0:1],

    // ========== Early / Context ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0]  early_valid_i,
    input  neo_contract_types_pkg::neo_fetch_req_t        early_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_context_t          context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                          cache_response_bypass_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_req_t        cache_response_owner_i[0:1],
    input  logic [2:0]                                    fragment_capacity_i[0:neo_contract_types_pkg::NEO_HARTS-1],

    // ========== Fast Lookup / FTQ ==========
    output logic                                          fast_lookup_valid_o[0:1],
    output neo_contract_types_pkg::neo_tlb_req_t          fast_lookup_bits_o[0:1],
    input  neo_contract_types_pkg::neo_tlb_fast_t         fast_result_i[0:1],
    input  neo_contract_types_pkg::neo_fetch_cut_t        block_cut_i,
    input  logic [15:0]                                   ftq_epoch_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_fetch_verdict_t    lookup_verdict_i[0:1],
    output logic [3:0]                                    free_o[0:neo_contract_types_pkg::NEO_HARTS-1]
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int HART_CACHE_CREDITS = CACHE_CREDITS / 4;
    localparam int NSLOT              = 8 * NEO_HARTS;          // hart h owns [h*8, h*8+7], used as a ring
    localparam int CREDIT_W           = $clog2(CACHE_CREDITS+1); //credit bits

    typedef enum logic [3:0] {
        FREE,
        XLATE,          // needs the general TLB
        RESTART,        // early fetch waits for a cache lane
        LOOKUP,         // first try, VIPT + fast TLB
        XLATE_OFFER,
        XLATE_WAIT,
        CACHE,          // has the PA
        CACHE_OFFER,
        CACHE_WAIT,
        DONE,
        FRAGMENT
    } state_t;

    typedef struct packed {
        logic [255:0] data;
        logic [31:0]  byte_valid;
        neo_fault_t   fault;
        neo_status_t  status;
    } payload_t;

    typedef struct packed {
        state_t         state;
        neo_fetch_req_t request;
        payload_t       response;
        logic [63:0]    va;             // of this segment
        logic [55:0]    pa;
        logic [15:0]    ctx;
        logic [7:0]     attributes;
        logic [5:0]     remaining;
        logic [5:0]     offset;
        logic [5:0]     segment;        // bytes of this segment
        logic           canceled;
        logic           whole;          // one segment is the full block
        logic           early;          // early fetch, no FTQ request yet
        logic           adopted;        // was early, replies use etag_q
        logic           xl;             // TLB lane, same as the lane that missed
    } slot_t;

    // Each cycle : replies -> new blocks -> pick
    //   slot_q -> slot_rsp -> slot_new -> slot_d
    // ========== Slots ==========
    slot_t                 slot_q[0:NSLOT-1];
    slot_t                 slot_rsp[0:NSLOT-1];
    slot_t                 slot_new[0:NSLOT-1];
    slot_t                 slot_d[0:NSLOT-1];
    logic                  clear_slot[0:NSLOT-1];       // flush or cut
    // ========== Ring ==========
    // a = after flush + direct fragment + early, b = after new blocks
    logic [2:0]            head_q[0:NEO_HARTS-1];
    logic [2:0]            head_a[0:NEO_HARTS-1];
    logic [2:0]            head_pick[0:NEO_HARTS-1];
    logic [2:0]            head_d[0:NEO_HARTS-1];
    logic [2:0]            tail_q[0:NEO_HARTS-1];
    logic [2:0]            tail_a[0:NEO_HARTS-1];
    logic [2:0]            tail_b[0:NEO_HARTS-1];
    logic [2:0]            tail_d[0:NEO_HARTS-1];
    logic [3:0]            count_q[0:NEO_HARTS-1];
    logic [3:0]            count_a[0:NEO_HARTS-1];
    logic [3:0]            count_b[0:NEO_HARTS-1];
    logic [3:0]            count_d[0:NEO_HARTS-1];
    logic [31:0]           alive_a;
    logic [31:0]           alive_b;
    logic [31:0]           alive_d;
    logic [NEO_HARTS-1:0]  occupied;
    logic [NEO_HARTS-1:0]  occupied_d;
    // ========== Flush / Epoch ==========
    logic [NEO_HARTS-1:0]  flush_seen_q;
    logic [15:0]           flush_txn_q[0:NEO_HARTS-1];
    logic [NEO_HARTS-1:0]  flush_event;
    logic [15:0]           lookup_epoch_q[0:NEO_HARTS-1];
    // ========== Early Fetch ==========
    logic                  early_go[0:NEO_HARTS-1];
    logic [4:0]            early_place[0:NEO_HARTS-1];
    logic                  early_drop[0:NEO_HARTS-1];
    logic [2:0]            young[0:NEO_HARTS-1];        // newest slot
    logic [31:0]           etag_q[0:NEO_HARTS-1];
    logic [31:0]           etag_d[0:NEO_HARTS-1];
    logic [27:0]           eseq_q;
    logic [27:0]           eseq_d;
    // restart request waits here for an empty cache lane
    logic [NEO_HARTS-1:0]  restart_q;
    logic [4:0]            restart_slot_q[0:NEO_HARTS-1];
    neo_ifetch_cache_req_t restart_cache_q[0:NEO_HARTS-1];
    int                    restart_pick[0:1];
    // ========== New Block ==========
    logic                  drop_req[0:1];               // flush or old epoch, just take it
    logic                  claim[0:1];                  // early slot is the right one
    logic                  evict[0:1];                  // early slot is wrong
    logic                  claim_go[0:1];
    logic                  evict_go[0:1];
    logic                  new_go[0:1];
    logic [4:0]            young_place[0:1];
    logic [4:0]            new_place[0:1];
    logic [4:0]            tail_place[0:1];             // second slot of a split branch
    logic                  ingress_cache_plan[0:1];     // new block goes to the cache now
    logic                  ingress_send[0:1];
    neo_ifetch_cache_req_t ingress_req[0:1];
    logic [NEO_HARTS-1:0]  backlog;
    logic [NEO_HARTS-1:0]  has_early;
    logic [1:0]            lane_need;
    // ========== Cache Credit ==========
    // held offers + every lookup sent. Comes back only with the real answer
    logic [CREDIT_W-1:0]   cache_owned_q;
    logic [CREDIT_W-1:0]   cache_owned_d;
    logic [CREDIT_W-1:0]   cache_hart_owned_q[0:NEO_HARTS-1];
    logic [CREDIT_W-1:0]   cache_hart_owned_d[0:NEO_HARTS-1];
    int                    cache_reservations;          // used in this cycle before the pick
    int                    hart_reservations[0:NEO_HARTS-1];
    logic                  expected_valid_q[0:1];       // fast TLB answer comes now
    neo_ifetch_cache_req_t expected_q[0:1];
    logic                  fast_clean[0:1];
    // ========== Pick ==========
    logic [4:0]            rr_q;
    logic [4:0]            rr_d;
    int                    pick_x[0:1];                 // translation
    int                    pick_c[0:1];                 // cache
    int                    pick_f[0:1];                 // fragment
    // ========== Translation Lane ==========
    logic                  tv_q[0:1];
    neo_tlb_req_t          tq[0:1];
    logic [4:0]            ts_q[0:1];
    // ========== Cache Lane ==========
    logic                  cv_q[0:1];
    logic                  cv_hold[0:1];                // before the pick
    neo_ifetch_cache_req_t cq[0:1];
    neo_ifetch_cache_req_t cq_hold[0:1];
    logic [4:0]            cs_q[0:1];
    logic [4:0]            cs_hold[0:1];
    // ========== Fragment Lane ==========
    logic                  ov_q[0:1];
    logic                  ov_hold[0:1];
    logic                  ov_d[0:1];
    neo_fetch_rsp_t        oq[0:1];
    neo_fetch_rsp_t        oq_hold[0:1];
    neo_fetch_rsp_t        od[0:1];
    int                    direct_slot[0:1];            // cache data goes out directly
    int                    direct_lane[0:1];
    logic [31:0]           direct_mask[0:1];
    logic                  direct_fire[0:1];

    // ========== Helpers ==========
    // request of an old epoch, and its FTQ entry is gone
    function automatic logic lookup_dead(input neo_fetch_req_t req, input int lane);
        return req.ftq_valid && req.epoch != lookup_epoch_q[req.hart] &&
            !(lookup_verdict_i[lane].valid && lookup_verdict_i[lane].generation == req.ftq_gen);
    endfunction

    function automatic logic cache_credit_available(input int h, input int reserved_, input int hart_reserved_);
        return int'(cache_owned_q) + reserved_ < CACHE_CREDITS && int'(cache_hart_owned_q[h]) + hart_reserved_ < HART_CACHE_CREDITS;
    endfunction

    // tag used on the TLB and cache side
    function automatic logic [31:0] xtag(input slot_t sl, input logic [31:0] etag);
        return (sl.adopted)? etag : sl.request.tag;
    endfunction

    function automatic logic [31:0] range_mask(input logic [5:0] bytes);
        return (bytes >= 32)? 32'hffffffff : (32'd1 << bytes) - 32'd1;
    endfunction

    // biggest aligned power of 2, so line and page are never crossed
    function automatic logic [5:0] segment_bytes(input logic [63:0] va, input logic [5:0] remaining);
        int span;
        span = 1;
        for (int k = 0; k < 6; k++)
            if(int'(remaining) >= (1 << k) && (va & ((64'd1 << k) - 1)) == 0) span = 1 << k;
        return 6'(span);
    endfunction

    function automatic logic [2:0] cover_size(input logic [5:0] bytes); // log2, round up
        int k;
        k = 0;
        for (int i = 5; i > 0; i--) if(int'(bytes) > (1 << (i - 1)) && k == 0) k = i;
        return 3'(k);
    endfunction

    function automatic logic [2:0] segment_size(input logic [5:0] bytes);
        case (bytes)
            1:       return 0;
            2:       return 1;
            4:       return 2;
            8:       return 3;
            16:      return 4;
            32:      return 5;
            default: return 0;
        endcase
    endfunction

    // block is inside 32 bytes, one lookup is enough
    function automatic logic one_piece(input logic [63:0] va, input logic [5:0] bytes);
        return bytes > 1 && bytes <= 32 && int'(va[4:0]) + int'(bytes) <= 32 && !va[0];
    endfunction

    function automatic logic bank_conflict(input logic [63:0] a, input logic [63:0] b);
        return (AVOID_BANK_CONFLICT == 2)? a[5] == b[5] : AVOID_BANK_CONFLICT != 0 && a[5] == b[5] && a[11:6] != b[11:6];
    endfunction

    function automatic neo_fault_t access_fault(input neo_fault_t f, input logic [63:0] va);
        access_fault       = f;
        access_fault.valid = 1;
        access_fault.cause = 1;
        access_fault.tval  = va;
    endfunction

    function automatic slot_t start_slot(input neo_fetch_req_t req, input logic [15:0] ctx);
        start_slot                 = '0;
        start_slot.state           = LOOKUP;
        start_slot.request         = req;
        start_slot.response.status = NEO_STATUS_OK;
        start_slot.ctx             = ctx;
        start_slot.va              = req.va;
        start_slot.remaining       = req.bytes;
        start_slot.whole           = one_piece(req.va, req.bytes);
        start_slot.segment         = (one_piece(req.va, req.bytes))? req.bytes : segment_bytes(req.va, req.bytes);
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack #(
        .TRACK_TRANSACTION (1)
    ) u_ack (
        .clk_i,
        .rst_ni,
        .valid_i       (ctrl_flush_valid_i),
        .transaction_i (neo_rtl_pkg::flush_transactions(ctrl_flush_i)),
        .blocked_i     (occupied_d),
        .ack_o         (ctrl_flush_ack_o)
    );

    // ========== Flush / Epoch ==========
    // flush can stay many cycles, event is only the first one
    for (genvar h = 0; h < NEO_HARTS; h++)
        assign flush_event[h] = ctrl_flush_valid_i[h] && (!flush_seen_q[h] || flush_txn_q[h] != ctrl_flush_i[h].transaction);

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            flush_seen_q <= 0;
            for (int h = 0; h < NEO_HARTS; h++) flush_txn_q[h] <= 0;
        end
        else begin
            flush_seen_q <= ctrl_flush_valid_i;
            for (int h = 0; h < NEO_HARTS; h++) if(ctrl_flush_valid_i[h]) flush_txn_q[h] <= ctrl_flush_i[h].transaction;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) lookup_epoch_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(ctrl_flush_valid_i[h])                                 lookup_epoch_q[h] <= ctrl_flush_i[h].fetch_epoch;
                else if(block_cut_i.valid && block_cut_i.hart == 2'(h)) lookup_epoch_q[h] <= block_cut_i.epoch;
            end
    end

    // ========== Fast TLB ==========
    // virtual lookup asks the fast TLB too, answer next cycle
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            fast_lookup_valid_o[l]            = cache_request_valid_o[l] && cache_request_ready_i[l] && cache_request_bits_o[l].virtual_lookup;
            fast_lookup_bits_o[l]             = '0;
            fast_lookup_bits_o[l].tag         = cache_request_bits_o[l].fetch.tag;
            fast_lookup_bits_o[l].hart        = cache_request_bits_o[l].fetch.hart;
            fast_lookup_bits_o[l].va          = cache_request_bits_o[l].fetch.va;
            fast_lookup_bits_o[l].ctx_version = cache_request_bits_o[l].ctx_version;
            fast_lookup_bits_o[l].size        = cover_size(cache_request_bits_o[l].fetch.bytes);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) begin
                expected_valid_q[l] <= 0;
                expected_q[l]       <= '0;
            end
        else
            for (int l = 0; l < 2; l++) begin
                expected_valid_q[l] <= fast_lookup_valid_o[l];
                if(fast_lookup_valid_o[l]) expected_q[l] <= cache_request_bits_o[l];
            end
    end

    always_comb begin
        for (int l = 0; l < 2; l++)
            fast_clean[l] = fast_result_i[l].valid && fast_result_i[l].fast_hit &&
                fast_result_i[l].id == expected_q[l].fetch.tag && fast_result_i[l].hart == expected_q[l].fetch.hart &&
                fast_result_i[l].ctx_version == expected_q[l].ctx_version &&
                context_i[expected_q[l].fetch.hart].ctx_version == expected_q[l].ctx_version;
    end

    // ========== Direct Fragment ==========
    // SRAM data of the oldest slot -> decode in the same cycle.
    // Plan only uses registers, the owner tells which slot the data belongs to
    always_comb begin
        int         quota[0:NEO_HARTS-1];
        int         older[0:NEO_HARTS-1];
        logic [1:0] used;
        int         h;
        used = 0;
        h    = 0;
        for (int i = 0; i < NEO_HARTS; i++) begin
            quota[i] = int'(fragment_capacity_i[i]);
            older[i] = 0;
            for (int p = 0; p < 2; p++) if(ov_q[p] && oq[p].request.hart == 2'(i)) quota[i]--;
        end
        for (int p = 0; p < 2; p++) begin
            direct_slot[p] = -1;
            direct_lane[p] = -1;
            direct_mask[p] = 0;
            for (int c = 0; c < 2; c++)
                for (int s = 0; s < NSLOT; s++) begin
                    h = s / 8;
                    if(!ov_q[p] && direct_slot[p] < 0 && !used[c] && cache_response_bypass_i[c] && quota[h] > 0 &&
                       slot_q[s].state == CACHE_WAIT && !slot_q[s].early && !slot_q[s].canceled &&
                       slot_q[s].offset == 0 && slot_q[s].remaining == slot_q[s].segment &&
                       3'(s%8) == head_q[h] + 3'(older[h]) && !(p == 0 && ov_q[1] && oq[1].request.hart == 2'(h)) &&
                       xtag(slot_q[s], etag_q[h]) == cache_response_owner_i[c].tag &&
                       slot_q[s].request.hart == cache_response_owner_i[c].hart &&
                       slot_q[s].request.epoch == cache_response_owner_i[c].epoch &&
                       slot_q[s].va == cache_response_owner_i[c].va) begin
                        direct_slot[p] = s;
                        direct_lane[p] = c;
                        direct_mask[p] = range_mask(slot_q[s].request.bytes);
                        used[c]        = 1;
                        quota[h]--;
                        older[h]++;
                    end
                end
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            direct_fire[p]      = direct_slot[p] >= 0 && cache_response_valid_i[direct_lane[p]];
            fragment_valid_o[p] = ov_q[p];
            fragment_bits_o[p]  = (ov_q[p])? oq[p] : '0;
            if(direct_slot[p] >= 0) begin
                fragment_valid_o[p]           = cache_response_valid_i[direct_lane[p]];
                fragment_bits_o[p]            = '0;
                fragment_bits_o[p].request    = slot_q[direct_slot[p]].request;
                fragment_bits_o[p].data       = cache_response_bits_i[direct_lane[p]].data;
                fragment_bits_o[p].byte_valid = direct_mask[p];
                fragment_bits_o[p].status     = NEO_STATUS_OK;
            end
        end
    end

    // ========== Restart Send ==========
    // early fetch has the first turn on an empty cache lane
    always_comb begin
        logic [NEO_HARTS-1:0] chosen;
        int                   total;
        int                   each[0:NEO_HARTS-1];
        chosen = 0;
        total  = 0;
        for (int h = 0; h < NEO_HARTS; h++) each[h] = 0;
        for (int p = 0; p < 2; p++) begin
            restart_pick[p] = -1;
            for (int h = 0; h < NEO_HARTS; h++)
                if(!cv_q[p] && cache_credit_available(h, total, each[h]) && restart_pick[p] < 0 && restart_q[h] && !chosen[h]) begin
                    restart_pick[p] = h;
                    chosen[h]       = 1;
                end
            if(restart_pick[p] >= 0) begin
                total++;
                each[restart_pick[p]]++;
            end
        end
    end

    // ========== Direct Ingress ==========
    // nobody waits -> a new block can use the cache lane in the same cycle
    always_comb begin
        backlog   = 0;
        has_early = 0;
        lane_need = 0;
        for (int s = 0; s < NSLOT; s++) begin
            if((slot_q[s].state inside {LOOKUP, CACHE}) && !slot_q[s].canceled && cache_credit_available(s/8, 0, 0)) begin
                backlog[s/8]              = 1;
                lane_need[slot_q[s].va[5]] = 1;
            end
            if(slot_q[s].state != FREE && slot_q[s].early) has_early[s/8] = 1;
        end
    end

    always_comb begin
        int   cells[0:NEO_HARTS-1];
        int   raw[0:NEO_HARTS-1];
        int   total;
        int   h;
        int   sl;
        logic duplicate_;
        logic lane_open;
        total      = 0;
        h          = 0;
        sl         = 0;
        duplicate_ = 0;
        lane_open  = 0;
        for (int i = 0; i < NEO_HARTS; i++) begin
            cells[i] = 0;
            raw[i]   = 0;
        end
        for (int p = 0; p < 2; p++) begin
            h          = int'(fetch_bits_i[p].hart);
            sl         = h * 8 + int'(3'(tail_q[h] + 3'(cells[h])));
            duplicate_ = p == 1 && fetch_valid_i[0] && fetch_bits_i[0].tag == fetch_bits_i[1].tag;
            for (int q = 0; q < NSLOT; q++)
                if(slot_q[q].state != FREE && slot_q[q].request.tag == fetch_bits_i[p].tag) duplicate_ = 1;
            lane_open  = !cv_q[p] && (!(|backlog) ||
                (AVOID_BANK_CONFLICT >= 4 && !lane_need[p] && fetch_bits_i[p].va[5] == 1'(p)));
            ingress_cache_plan[p] = init_done_o && fetch_valid_i[p] && restart_q == 0 && lane_open && !has_early[h] &&
                !duplicate_ && !fetch_bits_i[p].split_head && one_piece(fetch_bits_i[p].va, fetch_bits_i[p].bytes) &&
                int'(count_q[h]) + cells[h] < 8 && slot_q[sl].state == FREE && cache_credit_available(h, total, raw[h]);
            // same hart keeps the order
            if(p == 1 && fetch_valid_i[0] && fetch_bits_i[0].hart == fetch_bits_i[p].hart && !ingress_cache_plan[0])
                ingress_cache_plan[p] = 0;
            if(cv_q[1-p] && bank_conflict(cq[1-p].fetch.va, fetch_bits_i[p].va)) ingress_cache_plan[p] = 0;
            if(p == 1 && ingress_cache_plan[0] && bank_conflict(fetch_bits_i[0].va, fetch_bits_i[1].va)) ingress_cache_plan[1] = 0;
            if(fetch_valid_i[p]) cells[h] += (fetch_bits_i[p].split_head)? 2 : 1;
            if(ingress_cache_plan[p]) begin
                total++;
                raw[h]++;
            end
        end
    end

    // ========== Step 1 : Replies ==========
    always_comb begin
        for (int s = 0; s < NSLOT; s++)
            clear_slot[s] = (flush_event[s/8] && slot_q[s].state != FREE && slot_q[s].state != FRAGMENT) ||
                (block_cut_i.valid && fetch_cut_contains(slot_q[s].request, block_cut_i) && slot_q[s].state != FRAGMENT);
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            translated_ready_o[p]     = init_done_o;
            cache_response_ready_o[p] = init_done_o;
        end
    end

    // reply with no matching slot is just dropped
    always_comb begin
        neo_tlb_rsp_t   xr;
        neo_fetch_rsp_t cr;
        logic           xbad;
        logic           cbad;
        logic [31:0]    tag;
        xr   = '0;
        cr   = '0;
        xbad = 0;
        cbad = 0;
        tag  = 0;
        for (int s = 0; s < NSLOT; s++) begin
            slot_rsp[s] = slot_q[s];
            tag         = xtag(slot_q[s], etag_q[s/8]);
            if(flush_event[s/8] && slot_q[s].state == FRAGMENT) slot_rsp[s].canceled = 1;
            if(clear_slot[s]) slot_rsp[s] = '0;
            // ----- offer taken -----
            for (int p = 0; p < 2; p++) begin
                if(restart_pick[p] >= 0 && restart_slot_q[restart_pick[p]] == 5'(s) && slot_rsp[s].state == RESTART &&
                   xtag(slot_q[s], etag_q[restart_pick[p]]) == restart_cache_q[restart_pick[p]].fetch.tag)
                    slot_rsp[s].state = (cache_request_ready_i[p])? CACHE_WAIT : CACHE_OFFER;
                if(tv_q[p] && translation_ready_i[p] && ts_q[p] == 5'(s) && slot_rsp[s].state == XLATE_OFFER && tag == tq[p].tag)
                    slot_rsp[s].state = XLATE_WAIT;
                if(cv_q[p] && cache_request_ready_i[p] && cs_q[p] == 5'(s) && slot_rsp[s].state == CACHE_OFFER && tag == cq[p].fetch.tag)
                    slot_rsp[s].state = CACHE_WAIT;
            end
            for (int p = 0; p < 2; p++) begin
                xr   = translated_bits_i[p];
                cr   = cache_response_bits_i[p];
                xbad = xr.fault.valid || xr.status != NEO_STATUS_OK;
                cbad = cr.fault.valid || cr.status != NEO_STATUS_OK;
                // ----- fast TLB : hit -> keep the PA, miss -> general TLB on the same lane -----
                if(expected_valid_q[p] && !clear_slot[s] && slot_q[s].state == CACHE_WAIT && tag == expected_q[p].fetch.tag &&
                   slot_q[s].request.hart == expected_q[p].fetch.hart && slot_q[s].va == expected_q[p].fetch.va) begin
                    if(fast_clean[p]) begin
                        slot_rsp[s].pa         = fast_result_i[p].pa;
                        slot_rsp[s].attributes = fast_result_i[p].attributes;
                    end
                    else begin
                        slot_rsp[s].state = XLATE;
                        slot_rsp[s].xl    = 1'(p);
                        slot_rsp[s].ctx   = context_i[slot_q[s].request.hart].ctx_version;
                    end
                end
                // ----- general TLB -----
                if(translated_valid_i[p] && translated_ready_o[p] && !clear_slot[s] && slot_q[s].state == XLATE_WAIT && tag == xr.tag) begin
                    if(slot_rsp[s].canceled || xr.status == NEO_STATUS_CANCELED) begin
                        slot_rsp[s].state           = DONE;
                        slot_rsp[s].response.status = NEO_STATUS_CANCELED;
                        slot_rsp[s].response.fault  = '0;
                    end
                    else if((xr.status inside {NEO_STATUS_RETRY, NEO_STATUS_STALE}) || xr.ctx_version != slot_q[s].ctx)
                        slot_rsp[s].state = XLATE;
                    // big range is bad -> try smaller, the first instructions may still be good
                    else if(slot_q[s].whole && (xbad || xr.pma == 1)) begin
                        slot_rsp[s].state   = XLATE;
                        slot_rsp[s].whole   = 0;
                        slot_rsp[s].segment = segment_bytes(slot_q[s].va, slot_q[s].remaining);
                    end
                    else if(slot_q[s].segment > 1 && xbad && (!xr.fault.valid || xr.fault.cause == 1)) begin
                        slot_rsp[s].state   = XLATE;
                        slot_rsp[s].segment = slot_q[s].segment >> 1;
                    end
                    else if(xbad) begin
                        slot_rsp[s].state           = DONE;
                        slot_rsp[s].response.status = NEO_STATUS_FAULT;
                        slot_rsp[s].response.fault  = (xr.fault.valid)? xr.fault : access_fault(xr.fault, slot_q[s].va);
                    end
                    else if(xr.pma == 1) begin
                        slot_rsp[s].state           = DONE;
                        slot_rsp[s].response.status = NEO_STATUS_FAULT;
                        slot_rsp[s].response.fault  = access_fault(slot_rsp[s].response.fault, slot_q[s].va);
                    end
                    else begin
                        slot_rsp[s].state      = CACHE;
                        slot_rsp[s].pa         = xr.pa;
                        slot_rsp[s].attributes = xr.pma;
                    end
                end
                // ----- cache -----
                if(cache_response_valid_i[p] && cache_response_ready_o[p] && !clear_slot[s] && slot_q[s].state == CACHE_WAIT &&
                   tag == cr.request.tag && slot_q[s].va == cr.request.va && slot_q[s].request.hart == cr.request.hart &&
                   slot_q[s].request.epoch == cr.request.epoch) begin
                    if(slot_rsp[s].canceled || cr.status == NEO_STATUS_CANCELED) begin
                        slot_rsp[s].state           = DONE;
                        slot_rsp[s].response.status = NEO_STATUS_CANCELED;
                        slot_rsp[s].response.fault  = '0;
                    end
                    else if(cr.status inside {NEO_STATUS_RETRY, NEO_STATUS_STALE}) slot_rsp[s].state = CACHE;
                    else begin
                        for (int b = 0; b < 32; b++)
                            if(b < int'(slot_q[s].segment)) begin
                                slot_rsp[s].response.data[(int'(slot_q[s].offset)+b)*8+:8]             = cr.data[b*8+:8];
                                slot_rsp[s].response.byte_valid[$unsigned(5'(int'(slot_q[s].offset)+b))] = cr.byte_valid[b];
                            end
                        if(cbad) begin
                            slot_rsp[s].state           = DONE;
                            slot_rsp[s].response.status = NEO_STATUS_FAULT;
                            slot_rsp[s].response.fault  = (cr.fault.valid)? cr.fault : access_fault(cr.fault, slot_q[s].va);
                        end
                        else if(slot_q[s].remaining == slot_q[s].segment) slot_rsp[s].state = DONE;
                        else begin // next segment
                            slot_rsp[s].state     = XLATE;
                            slot_rsp[s].va        = slot_q[s].va + 64'(slot_q[s].segment);
                            slot_rsp[s].offset    = slot_q[s].offset + slot_q[s].segment;
                            slot_rsp[s].remaining = slot_q[s].remaining - slot_q[s].segment;
                            slot_rsp[s].segment   = segment_bytes(slot_rsp[s].va, slot_rsp[s].remaining);
                        end
                    end
                end
            end
        end
    end

    // ========== Step 2 : Ring ==========
    // flush -> empty. Direct fragment frees the head. Then the early fetch takes a slot
    always_comb begin
        int h;
        h = 0;
        for (int i = 0; i < NEO_HARTS; i++) begin
            head_a[i]  = head_q[i];
            tail_a[i]  = (flush_event[i])? head_q[i] : tail_q[i];
            count_a[i] = (flush_event[i])? 4'd0 : count_q[i];
            young[i]   = tail_q[i] - 3'd1;
        end
        alive_a = '0;
        for (int s = 0; s < NSLOT; s++) alive_a[s] = slot_q[s].state != FREE && !clear_slot[s];
        for (int p = 0; p < 2; p++) begin
            h = direct_slot[p] / 8;
            if(direct_fire[p] && alive_a[direct_slot[p]]) begin
                alive_a[direct_slot[p]] = 0;
                head_a[h]++;
                count_a[h]--;
            end
        end
        for (int i = 0; i < NEO_HARTS; i++) begin
            early_place[i] = 5'(i * 8 + int'(tail_a[i]));
            early_go[i]    = early_valid_i[i] && ctrl_flush_valid_i[i] && !ctrl_quiesce_req_i[i] && init_done_o &&
                count_a[i] < 8 && !early_bits_i[i].va[0] && !alive_a[early_place[i]];
            if(early_go[i]) begin
                alive_a[early_place[i]] = 1;
                tail_a[i]               = tail_a[i] + 3'd1;
                count_a[i]++;
            end
        end
        // quiesce : nobody will claim the early slot, remove it
        for (int i = 0; i < NEO_HARTS; i++) begin
            early_drop[i] = ctrl_quiesce_req_i[i] && !ctrl_flush_valid_i[i] && count_q[i] != 0 &&
                slot_q[i*8+int'(young[i])].early && alive_a[i*8+int'(young[i])] &&
                !(fetch_valid_i[0] && fetch_bits_i[0].hart == 2'(i)) && !(fetch_valid_i[1] && fetch_bits_i[1].hart == 2'(i));
            if(early_drop[i]) begin
                alive_a[i*8+int'(young[i])] = 0;
                tail_a[i]                   = tail_a[i] - 3'd1;
                count_a[i]--;
            end
        end
    end

    // ========== Step 2 : New Block ==========
    // only uses a slot that was free last cycle. Lane 0 first
    always_comb begin
        logic [1:0] h;
        logic       duplicate;
        logic       room;
        h         = 0;
        duplicate = 0;
        room      = 0;
        alive_b   = alive_a;
        for (int i = 0; i < NEO_HARTS; i++) begin
            tail_b[i]  = tail_a[i];
            count_b[i] = count_a[i];
        end
        for (int p = 0; p < 2; p++) begin
            h              = fetch_bits_i[p].hart;
            new_place[p]   = {h, tail_b[h]};
            tail_place[p]  = {h, 3'(tail_b[h] + 3'd1)};
            young_place[p] = {h, young[h]};
            drop_req[p]    = ctrl_flush_valid_i[h] || lookup_dead(fetch_bits_i[p], p);
            // ----- room for one, or two if split -----
            duplicate = p == 1 && fetch_valid_i[0] && fetch_ready_o[0] && fetch_bits_i[0].tag == fetch_bits_i[1].tag;
            for (int s = 0; s < NSLOT; s++)
                if(slot_q[s].state != FREE && (slot_q[s].request.tag == fetch_bits_i[p].tag ||
                   (fetch_bits_i[p].split_head && slot_q[s].request.tag == (fetch_bits_i[p].tag ^ 32'h80000000))))
                    duplicate = 1;
            room = count_q[h] < 8 && count_b[h] < 8 && slot_q[new_place[p]].state == FREE && !alive_b[new_place[p]];
            if(fetch_bits_i[p].split_head)
                room = room && count_q[h] < 7 && count_b[h] < 7 && slot_q[tail_place[p]].state == FREE && !alive_b[tail_place[p]];
            // ----- first request after an early fetch : same block -> claim, else remove it -----
            claim[p] = 0;
            evict[p] = 0;
            if(count_q[h] != 0 && slot_q[young_place[p]].early &&
               !(p == 1 && fetch_valid_i[0] && fetch_bits_i[0].hart == fetch_bits_i[1].hart)) begin
                claim[p] = slot_q[young_place[p]].request.va == fetch_bits_i[p].va &&
                    slot_q[young_place[p]].request.epoch == fetch_bits_i[p].epoch && fetch_bits_i[p].bytes != 0 &&
                    fetch_bits_i[p].bytes <= slot_q[young_place[p]].request.bytes && !fetch_bits_i[p].split_head &&
                    slot_q[young_place[p]].ctx == context_i[h].ctx_version;
                evict[p] = !claim[p];
            end
            // ----- ready -----
            if(drop_req[p] || claim[p]) fetch_ready_o[p] = init_done_o;
            else                        fetch_ready_o[p] = init_done_o && !evict[p] && room && !duplicate;
            if(p == 1 && fetch_valid_i[0] && fetch_bits_i[0].hart == fetch_bits_i[1].hart && !fetch_ready_o[0])
                fetch_ready_o[p] = 0;
            claim_go[p] = fetch_valid_i[p] && !drop_req[p] && claim[p] && alive_b[young_place[p]];
            evict_go[p] = fetch_valid_i[p] && !drop_req[p] && evict[p] && alive_b[young_place[p]];
            new_go[p]   = fetch_valid_i[p] && !drop_req[p] && !claim[p] && !evict[p] && fetch_ready_o[p];
            // ----- ring -----
            if(evict_go[p]) begin
                alive_b[young_place[p]] = 0;
                tail_b[h]               = tail_b[h] - 3'd1;
                count_b[h]--;
            end
            if(new_go[p]) begin
                alive_b[new_place[p]] = 1;
                tail_b[h]             = tail_b[h] + 3'd1;
                count_b[h]++;
            end
            if(new_go[p] && fetch_bits_i[p].split_head) begin
                alive_b[tail_place[p]] = 1;
                tail_b[h]              = tail_b[h] + 3'd1;
                count_b[h]++;
            end
        end
    end

    always_comb begin
        for (int p = 0; p < 2; p++) begin
            ingress_send[p]               = new_go[p] && ingress_cache_plan[p];
            ingress_req[p]                = '0;
            ingress_req[p].fetch          = fetch_bits_i[p];
            ingress_req[p].virtual_lookup = 1;
            ingress_req[p].ctx_version    = context_i[fetch_bits_i[p].hart].ctx_version;
        end
    end

    // ----- write the new slots -----
    always_comb begin
        neo_fetch_req_t r;
        r = '0;
        for (int s = 0; s < NSLOT; s++) slot_new[s] = slot_rsp[s];
        for (int p = 0; p < 2; p++)
            if(direct_fire[p] && slot_q[direct_slot[p]].state != FREE && !clear_slot[direct_slot[p]])
                slot_new[direct_slot[p]].state = FREE;
        for (int h = 0; h < NEO_HARTS; h++) begin
            r      = early_bits_i[h];
            r.hart = 2'(h);
            r.tag  = etag_d[h];
            if(early_go[h]) begin
                slot_new[early_place[h]]       = start_slot(r, context_i[h].ctx_version);
                slot_new[early_place[h]].state = RESTART;
                slot_new[early_place[h]].early = 1;
            end
            if(early_drop[h]) slot_new[h*8+int'(young[h])] = '0;
        end
        for (int p = 0; p < 2; p++) begin
            r = fetch_bits_i[p];
            if(evict_go[p]) slot_new[young_place[p]] = '0;
            if(claim_go[p]) begin
                slot_new[young_place[p]].request = r;
                slot_new[young_place[p]].early   = 0;
                slot_new[young_place[p]].adopted = 1;
            end
            if(new_go[p]) begin
                slot_new[new_place[p]] = start_slot(r, context_i[r.hart].ctx_version);
                if(ingress_send[p]) slot_new[new_place[p]].state = (cache_request_ready_i[p])? CACHE_WAIT : CACHE_OFFER;
                // bad request, fault without a lookup
                if(r.va[0] || r.bytes == 0 || r.bytes > 32) begin
                    slot_new[new_place[p]].state                = DONE;
                    slot_new[new_place[p]].response.status      = NEO_STATUS_FAULT;
                    slot_new[new_place[p]].response.fault.valid = 1;
                    slot_new[new_place[p]].response.fault.cause = (r.va[0])? 0 : 1;
                    slot_new[new_place[p]].response.fault.tval  = r.va;
                end
            end
            // second half of the split branch, 2 bytes in the next line
            if(new_go[p] && r.split_head) begin
                r.tag              = r.tag ^ 32'h80000000;
                r.va               = r.va + 64'(r.bytes);
                r.bytes            = 6'd2;
                r.predicted_taken  = 0;
                r.taken_halfword   = 0;
                r.predicted_target = '0;
                r.split_head       = 0;
                r.tail             = 1;
                slot_new[tail_place[p]]         = start_slot(r, context_i[r.hart].ctx_version);
                slot_new[tail_place[p]].segment = 6'd2;
                slot_new[tail_place[p]].whole   = 1;
            end
        end
    end

    // ========== Early Fetch State ==========
    always_comb begin
        eseq_d = eseq_q;
        for (int h = 0; h < NEO_HARTS; h++) begin
            etag_d[h] = etag_q[h];
            if(early_go[h]) begin
                etag_d[h] = {2'b11, eseq_q, 2'(h)};
                eseq_d    = eseq_q + 28'd1;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            eseq_q <= 0;
            for (int h = 0; h < NEO_HARTS; h++) etag_q[h] <= 0;
        end
        else begin
            eseq_q <= eseq_d;
            for (int h = 0; h < NEO_HARTS; h++) etag_q[h] <= etag_d[h];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) restart_q <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++) if(flush_event[h]) restart_q[h] <= 0;
            for (int p = 0; p < 2; p++) if(restart_pick[p] >= 0) restart_q[restart_pick[p]] <= 0;
            for (int h = 0; h < NEO_HARTS; h++) begin
                if(early_go[h])        restart_q[h] <= 1;
                else if(early_drop[h]) restart_q[h] <= 0;
            end
            for (int p = 0; p < 2; p++) if(evict_go[p]) restart_q[fetch_bits_i[p].hart] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                restart_slot_q[h]  <= 0;
                restart_cache_q[h] <= '0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(early_go[h]) begin
                    restart_slot_q[h]                 <= early_place[h];
                    restart_cache_q[h]                <= '0;
                    restart_cache_q[h].fetch          <= early_bits_i[h];
                    restart_cache_q[h].fetch.hart     <= 2'(h);
                    restart_cache_q[h].fetch.tag      <= etag_d[h];
                    restart_cache_q[h].fetch.bytes    <= (one_piece(early_bits_i[h].va, early_bits_i[h].bytes))?
                        early_bits_i[h].bytes : segment_bytes(early_bits_i[h].va, early_bits_i[h].bytes);
                    restart_cache_q[h].virtual_lookup <= 1;
                    restart_cache_q[h].ctx_version    <= context_i[h].ctx_version;
                end
    end

    // ========== Step 3 : Pick ==========
    // credits used by restart and new blocks this cycle
    always_comb begin
        cache_reservations = 0;
        for (int h = 0; h < NEO_HARTS; h++) hart_reservations[h] = 0;
        for (int p = 0; p < 2; p++) begin
            if(restart_pick[p] >= 0) begin
                cache_reservations++;
                hart_reservations[restart_pick[p]]++;
            end
            if(ingress_send[p]) begin
                cache_reservations++;
                hart_reservations[int'(fetch_bits_i[p].hart)]++;
            end
        end
    end

    // each lane : one translation, one cache request, one fragment
    always_comb begin
        logic [31:0] xlate_;
        logic [31:0] lookup_;
        logic [31:0] cache_;
        logic [31:0] fragment_;
        logic [31:0] taken;         // cache pick of lane 0
        int          total;
        int          each[0:NEO_HARTS-1];
        int          ca;
        logic        credit_ok;
        logic        half_ok;
        taken     = '0;
        total     = cache_reservations;
        ca        = -1;
        credit_ok = 0;
        half_ok   = 0;
        for (int h = 0; h < NEO_HARTS; h++) begin
            each[h]      = hart_reservations[h];
            head_pick[h] = head_a[h];
        end
        for (int p = 0; p < 2; p++) begin
            xlate_    = '0;
            lookup_   = '0;
            cache_    = '0;
            fragment_ = '0;
            for (int s = 0; s < NSLOT; s++) begin
                credit_ok    = cache_credit_available(s/8, total, each[s/8]);
                half_ok      = !(AVOID_BANK_CONFLICT >= 2 && slot_new[s].va[5] != 1'(p));
                xlate_[s]    = slot_new[s].state == XLATE && !slot_new[s].canceled && slot_new[s].xl == 1'(p);
                lookup_[s]   = slot_new[s].state == LOOKUP && !slot_new[s].canceled && !taken[s] && credit_ok && half_ok;
                cache_[s]    = slot_new[s].state == CACHE && !slot_new[s].canceled && !taken[s] && credit_ok && half_ok;
                fragment_[s] = slot_new[s].state == DONE && !slot_new[s].early && 3'(s) == head_pick[s/8] &&
                    !(p == 0 && ov_hold[1] && oq_hold[1].request.hart == 2'(s/8));
            end
            pick_x[p] = (tv_q[p] && !translation_ready_i[p])? -1 : onehot_index32(rr_first32(xlate_, rr_q));
            // CACHE goes before LOOKUP
            ca = onehot_index32(rr_first32(cache_, rr_q));
            if(ca < 0) ca = onehot_index32(rr_first32(lookup_, rr_q));
            if(AVOID_BANK_CONFLICT == 1 && p == 1 && ca >= 0 && (cv_hold[0] || pick_c[0] >= 0) &&
               bank_conflict((pick_c[0] >= 0)? slot_new[pick_c[0][4:0]].va : cq_hold[0].fetch.va, slot_new[ca[4:0]].va))
                ca = -1;
            pick_c[p] = (cv_hold[p] || ingress_cache_plan[p] || restart_pick[p] >= 0 || restart_q != 0)? -1 : ca;
            if(pick_c[p] >= 0) begin
                taken[pick_c[p][4:0]] = 1;
                total++;
                each[pick_c[p]/8]++;
            end
            pick_f[p] = (ov_hold[p])? -1 : onehot_index32(rr_first32(fragment_, rr_q));
            if(pick_f[p] >= 0) head_pick[pick_f[p]/8]++;
        end
    end

    always_comb begin
        for (int s = 0; s < NSLOT; s++) slot_d[s] = slot_new[s];
        for (int p = 0; p < 2; p++) begin
            if(pick_x[p] >= 0) begin
                slot_d[pick_x[p][4:0]].state = XLATE_OFFER;
                slot_d[pick_x[p][4:0]].ctx   = context_i[slot_new[pick_x[p][4:0]].request.hart].ctx_version;
            end
            if(pick_c[p] >= 0) slot_d[pick_c[p][4:0]].state = CACHE_OFFER;
            if(pick_f[p] >= 0) slot_d[pick_f[p][4:0]].state = FREE;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < NSLOT; s++) begin
                slot_q[s].state    <= FREE;
                slot_q[s].canceled <= 0;
                slot_q[s].early    <= 0;
                slot_q[s].adopted  <= 0;
            end
        else
            for (int s = 0; s < NSLOT; s++) slot_q[s] <= slot_d[s];
    end

    always_comb begin
        rr_d = rr_q;
        for (int p = 0; p < 2; p++) if(ingress_send[p]) rr_d = new_place[p] + 5'd1;
        for (int p = 0; p < 2; p++) begin
            if(pick_x[p] >= 0) rr_d = 5'(pick_x[p] + 1);
            if(pick_c[p] >= 0) rr_d = 5'(pick_c[p] + 1);
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rr_q <= 0;
        else        rr_q <= rr_d;
    end

    // ========== Ring Update ==========
    // tail = after the last live slot. Use the state before the pick, then minus the picked ones
    always_comb begin
        int last_;
        int nfree;
        int s;
        s       = 0;
        alive_d = alive_b;
        for (int p = 0; p < 2; p++) if(pick_f[p] >= 0) alive_d[pick_f[p][4:0]] = 0;
        for (int h = 0; h < NEO_HARTS; h++) begin
            last_ = -1;
            for (int off = 0; off < 8; off++) begin
                s = h * 8 + int'(3'(head_a[h] + off));
                if(off < int'(count_b[h]) && alive_b[s]) last_ = off;
            end
            nfree      = int'(3'(head_pick[h] - head_a[h]));
            last_      = (last_ >= nfree)? last_ - nfree : -1;
            head_d[h]  = head_pick[h];
            count_d[h] = 4'(last_ + 1);
            tail_d[h]  = head_pick[h] + 3'(last_ + 1);
            // hole at the head, skip one each cycle
            if(count_d[h] != 0 && slot_q[h*8+int'(head_q[h])].state == FREE && !alive_d[h*8+int'(head_pick[h])] &&
               head_pick[h] == head_q[h]) begin
                head_d[h]++;
                count_d[h]--;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) begin
                head_q[h]  <= 0;
                tail_q[h]  <= 0;
                count_q[h] <= 0;
            end
        else
            for (int h = 0; h < NEO_HARTS; h++) begin
                head_q[h]  <= head_d[h];
                tail_q[h]  <= tail_d[h];
                count_q[h] <= count_d[h];
            end
    end

    for (genvar h = 0; h < NEO_HARTS; h++) assign free_o[h] = 4'd8 - count_q[h];

    // ========== Translation Lane ==========
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            translation_valid_o[p] = tv_q[p];
            translation_bits_o[p]  = (tv_q[p])? tq[p] : '0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) tv_q[p] <= 0;
        else
            for (int p = 0; p < 2; p++) begin
                if(pick_x[p] >= 0)              tv_q[p] <= 1;
                else if(translation_ready_i[p]) tv_q[p] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        slot_t sl;
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                tq[p]   <= '0;
                ts_q[p] <= 0;
            end
        else
            for (int p = 0; p < 2; p++) begin
                sl = slot_new[pick_x[p][4:0]];
                if(pick_x[p] >= 0) begin
                    tq[p]             <= '0;
                    tq[p].tag         <= xtag(sl, etag_d[pick_x[p]/8]);
                    tq[p].hart        <= sl.request.hart;
                    tq[p].va          <= sl.va;
                    tq[p].access      <= 0;
                    tq[p].size        <= (sl.whole)? cover_size(sl.segment) : segment_size(sl.segment);
                    tq[p].ctx_version <= context_i[sl.request.hart].ctx_version;
                    ts_q[p]           <= 5'(pick_x[p]);
                end
            end
    end

    // ========== Cache Lane ==========
    // held one > restart > new block. If the cache is not ready, keep it in cq
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            cache_request_valid_o[p] = cv_q[p];
            cache_request_bits_o[p]  = (cv_q[p])? cq[p] : '0;
            cs_hold[p]               = cs_q[p];
            if(restart_pick[p] >= 0) begin
                cache_request_valid_o[p] = 1;
                cache_request_bits_o[p]  = restart_cache_q[restart_pick[p]];
                cs_hold[p]               = restart_slot_q[restart_pick[p]];
            end
            if(ingress_send[p]) begin
                cache_request_valid_o[p] = 1;
                cache_request_bits_o[p]  = ingress_req[p];
                cs_hold[p]               = new_place[p];
            end
            cv_hold[p] = cache_request_valid_o[p] && !cache_request_ready_i[p];
            cq_hold[p] = (cv_hold[p])? cache_request_bits_o[p] : cq[p];
            if(!cv_hold[p]) cs_hold[p] = cs_q[p];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) cv_q[p] <= 0;
        else
            for (int p = 0; p < 2; p++) cv_q[p] <= cv_hold[p] || pick_c[p] >= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        slot_t sl;
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                cq[p]   <= '0;
                cs_q[p] <= 0;
            end
        else
            for (int p = 0; p < 2; p++) begin
                sl      = slot_new[pick_c[p][4:0]];
                cq[p]   <= cq_hold[p];
                cs_q[p] <= cs_hold[p];
                if(pick_c[p] >= 0) begin
                    cq[p].fetch          <= sl.request;
                    cq[p].fetch.tag      <= xtag(sl, etag_d[pick_c[p]/8]);
                    cq[p].fetch.va       <= sl.va;
                    cq[p].fetch.bytes    <= sl.segment;
                    cq[p].pa             <= sl.pa;
                    cq[p].attributes     <= sl.attributes;
                    cq[p].virtual_lookup <= sl.state == LOOKUP;
                    cq[p].ctx_version    <= sl.ctx;
                    cs_q[p]              <= 5'(pick_c[p]);
                end
            end
    end

    // ----- credit -----
    // fast miss has no cache answer, so give it back here
    always_comb begin
        cache_owned_d = cache_owned_q + CREDIT_W'(cache_reservations);
        for (int h = 0; h < NEO_HARTS; h++) cache_hart_owned_d[h] = cache_hart_owned_q[h] + CREDIT_W'(hart_reservations[h]);
        for (int p = 0; p < 2; p++) begin
            if(expected_valid_q[p] && !fast_clean[p]) begin
                cache_owned_d--;
                cache_hart_owned_d[expected_q[p].fetch.hart]--;
            end
            if(cache_response_valid_i[p] && init_done_o) begin
                cache_owned_d--;
                cache_hart_owned_d[cache_response_bits_i[p].request.hart]--;
            end
            if(pick_c[p] >= 0) begin
                cache_owned_d++;
                cache_hart_owned_d[pick_c[p]/8]++;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            cache_owned_q <= 0;
            for (int h = 0; h < NEO_HARTS; h++) cache_hart_owned_q[h] <= 0;
        end
        else begin
            cache_owned_q <= cache_owned_d;
            for (int h = 0; h < NEO_HARTS; h++) cache_hart_owned_q[h] <= cache_hart_owned_d[h];
        end
    end

    // ========== Fragment Lane ==========
    always_comb begin
        for (int p = 0; p < 2; p++) begin
            ov_hold[p] = (ov_q[p] || direct_fire[p]) && !fragment_ready_i[p];
            oq_hold[p] = (direct_fire[p] && !fragment_ready_i[p])? fragment_bits_o[p] : oq[p];
        end
    end

    // claimed early fetch can be longer than the request, cut the extra bytes and faults
    always_comb begin
        slot_t sl;
        for (int p = 0; p < 2; p++) begin
            sl      = slot_new[pick_f[p][4:0]];
            ov_d[p] = ov_hold[p] || pick_f[p] >= 0;
            od[p]   = oq_hold[p];
            if(pick_f[p] >= 0) begin
                od[p].request    = sl.request;
                od[p].data       = sl.response.data;
                od[p].byte_valid = sl.response.byte_valid;
                od[p].fault      = sl.response.fault;
                od[p].status     = sl.response.status;
                if(sl.adopted) od[p].byte_valid = sl.response.byte_valid & range_mask(sl.request.bytes);
                if(sl.adopted && sl.response.status == NEO_STATUS_FAULT &&
                   sl.response.fault.tval >= sl.request.va + 64'(sl.request.bytes)) begin
                    od[p].status = NEO_STATUS_OK;
                    od[p].fault  = '0;
                end
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int p = 0; p < 2; p++) begin
                ov_q[p] <= 0;
                oq[p]   <= '0;
            end
        else
            for (int p = 0; p < 2; p++) begin
                ov_q[p] <= ov_d[p];
                oq[p]   <= od[p];
            end
    end

    // ========== Quiesce ==========
    // requests still inside the L1I are not counted here
    always_comb begin
        occupied = 0;
        for (int s = 0; s < NSLOT; s++) if(slot_q[s].state != FREE) occupied[s/8] = 1;
        for (int p = 0; p < 2; p++) if(ov_q[p]) occupied[oq[p].request.hart] = 1;
    end

    always_comb begin
        occupied_d = 0;
        for (int s = 0; s < NSLOT; s++) if(alive_d[s]) occupied_d[s/8] = 1;
        for (int p = 0; p < 2; p++) if(ov_d[p]) occupied_d[od[p].request.hart] = 1;
    end

    always_comb begin
        ctrl_quiescent_o = ctrl_quiesce_req_i & ~occupied;
        for (int p = 0; p < 2; p++) if(fetch_valid_i[p]) ctrl_quiescent_o[fetch_bits_i[p].hart] = 0;
    end

`ifndef SYNTHESIS
    initial assert(CACHE_CREDITS>=4 && CACHE_CREDITS<=128 && (CACHE_CREDITS&(CACHE_CREDITS-1))==0);
    for (genvar h = 0; h < NEO_HARTS; h++) assert property (@(posedge clk_i) disable iff(!rst_ni) cache_hart_owned_q[h]<=HART_CACHE_CREDITS);
    assert property (@(posedge clk_i) disable iff (!rst_ni) cache_owned_q<=CACHE_CREDITS);
    for (genvar h = 0; h < NEO_HARTS; h++)
        assert property (@(posedge clk_i) disable iff (!rst_ni) count_q[h] <= 8);
    // The parallel fork may drain canceled offers out of order. Live fetch
    // obligations, including final refetches, must enter this hart's ring in
    // monotonically increasing ticket order regardless of their lane.
    logic [20:0] accepted_ticket_check[0:NEO_HARTS-1];
    bit          accepted_ticket_valid_check[0:NEO_HARTS-1];
    always @(posedge clk_i) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) accepted_ticket_valid_check[h] = 0;
        else for (int p = 0; p < 2; p++)
            if(fetch_valid_i[p] && fetch_ready_o[p] && fetch_bits_i[p].ftq_valid &&
               !ctrl_flush_valid_i[fetch_bits_i[p].hart] && !lookup_dead(fetch_bits_i[p],p) &&
                  !fetch_cut_contains(fetch_bits_i[p],block_cut_i)) begin
                int          h;
                logic [20:0] ticket_;
                logic [20:0] delta_;
                h       = int'(fetch_bits_i[p].hart);
                ticket_ = {fetch_bits_i[p].ftq_gen,fetch_bits_i[p].ftq_idx};
                delta_  = ticket_-accepted_ticket_check[h];
                if(accepted_ticket_valid_check[h])
                    assert(delta_!=0 && !delta_[20]) else $fatal(1,"live fetch ticket reordered h=%0d old=%h new=%h lane=%0d",h,accepted_ticket_check[h],ticket_,p);
                accepted_ticket_check[h]       = ticket_;
                accepted_ticket_valid_check[h] = 1;
            end
    end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_ifetch_checks.svh"
`endif
`endif

endmodule
