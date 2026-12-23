// =====================================================================
// File        : neo_l1d.sv
// Author      : Neo Tsai
// Description : Write-back, write-allocate L1 data cache: 64 sets x 16 ways x 64 B (64
//               KiB), physically indexed by PA[11:6] (equal to VA[11:6] for 4 KiB
//               pages), PLRU replacement, ACE-style line states I/SC/UC/SD/UD, 16
//               MSHRs with 8 ordered waiters each, 8 writeback buffers. Four queued
//               read lanes (resident latency 3) and two write lanes.
//               Ordering rule that the load/store queues rely on: a request to a line
//               that has any active MSHR waits for or joins that MSHR's waiter list,
//               so younger accesses never overtake an older miss on the same line.
//               Data lives in sixteen SP SRAM banks (neo_l1d_banks) without a buffer
//               in front: the transaction planner (fills, evictions, probes, replays,
//               store/atomic/vector writes, read lanes) performs at most one line
//               operation per cycle and reads lines through a one-line register. Fast
//               load ports (load_*): the hit path of the load pipelines. LS0 names the
//               virtual set, chunk and a VA hash; a micro-tag (8-bit hash per way)
//               predicts the way and the banks are granted from registered state only.
//               LS1 takes the physical line and answers hit + the 16-byte chunk: the
//               predicted way holds that line, no MSHR is active on it and the planner
//               did not write that index in the cycle the banks were read. Anything
//               else is the read lanes' business (the load pipe's slow path, with the
//               ordered MSHR waiters). A read-lane request carries its VA hash in
//               tag[24:16] (valid bit 24); its hit (or its served waiter) trains the
//               micro-tag, which is kept unique within a set. Only Normal-RAM
//               attribute 0 is cached; other attributes return a fault status. Atomics
//               (LR/SC/AMO) execute here on the L1D's own line: AMO/SC need Unique
//               ownership, LR any valid copy; the LR reservation (one per hart, 64 B
//               granule) is cleared when the line is invalidated, evicted, written by
//               anyone or touched by another atomic. The caller must not issue an
//               atomic while older stores are still waiting in the committed-store
//               buffer.
// Interface   : line requests / refills / probes, read lanes x4, write lanes x2, fast
//               load ports x4, atomics, vector chunks, prefetch, store hints,
//               micro-TLB / MSHR events.
// Note        : One plan each cycle, order is line response -> install / probe /
//               replay (one of 3) -> vector -> write -> atomic -> read -> load miss /
//               prefetch. A later one waits if its set is already used.
//               Request number : 0 1 write, 2-5 read, 6 vector, 7 load miss /
//               prefetch, 8 atomic.
// =====================================================================
module neo_l1d #(
    parameter int FF_N             = 2,
    parameter int PF_RESERVE       = 4,
    parameter int PF_MAX           = 8
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control / Init ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Read Lanes ==========
    input  logic                                         read_valid_i[0:3],
    input  neo_contract_types_pkg::neo_data_read_req_t   read_bits_i[0:3],
    output logic                                         read_ready_o[0:3],
    output logic                                         read_response_valid_o[0:3],
    output neo_contract_types_pkg::neo_data_rsp_t        read_response_bits_o[0:3],
    input  logic                                         read_response_ready_i[0:3],

    // ========== Write Lanes ==========
    input  logic                                         write_valid_i[0:1],
    input  neo_contract_types_pkg::neo_data_write_req_t  write_bits_i[0:1],
    output logic                                         write_ready_o[0:1],
    output logic                                         write_response_valid_o[0:1],
    output neo_contract_types_pkg::neo_data_rsp_t        write_response_bits_o[0:1],
    input  logic                                         write_response_ready_i[0:1],

    // ========== Line / Refill ==========
    output logic                                         line_valid_o[0:1],
    output neo_contract_types_pkg::neo_line_req_t        line_bits_o[0:1],
    input  logic                                         line_ready_i[0:1],
    input  logic                                         line_response_valid_i[0:1],
    input  neo_contract_types_pkg::neo_line_rsp_t        line_response_bits_i[0:1],
    output logic                                         line_response_ready_o[0:1],

    // ========== Probe ==========
    input  logic                                         probe_valid_i[0:1],
    input  neo_contract_types_pkg::neo_probe_req_t       probe_bits_i[0:1],
    output logic                                         probe_ready_o[0:1],
    output logic                                         probe_response_valid_o[0:1],
    output neo_contract_types_pkg::neo_probe_rsp_t       probe_response_bits_o[0:1],
    input  logic                                         probe_response_ready_i[0:1],

    // ========== Atomic ==========
    input  logic                                         atomic_valid_i,
    input  neo_contract_types_pkg::neo_atomic_req_t      atomic_bits_i,
    output logic                                         atomic_ready_o,
    output logic                                         atomic_response_valid_o,
    output neo_contract_types_pkg::neo_data_rsp_t        atomic_response_bits_o,
    input  logic                                         atomic_response_ready_i,
    output logic                                         machine_error_valid_o,
    output neo_contract_types_pkg::neo_machine_error_t   machine_error_bits_o,
    input  logic                                         vector_valid_i,
    input  neo_contract_types_pkg::neo_vec_cache_req_t   vector_bits_i,
    output logic                                         vector_ready_o,
    output logic                                         vector_response_valid_o,
    output neo_contract_types_pkg::neo_vec_mem_rsp_t     vector_response_bits_o,
    input  logic                                         vector_response_ready_i,
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] reservation_clear_i,

    // ========== Fast Load Ports ==========
    input  logic                                         load_valid_i[0:3],
    input  logic [5:0]                                   load_set_i[0:3],
    input  logic [1:0]                                   load_chunk_i[0:3],
    input  logic [7:0]                                   load_hash_i[0:3],
    output logic                                         load_grant_o[0:3],
    // the micro-tag names a way (no grant without one: the line is then most likely absent, a miss for the slow path)
    output logic                                         load_predicted_o[0:3],
    input  logic [49:0]                                  load_line_i[0:3],
    // LS1: the bytes the load reads in its 16-byte chunk
    input  logic [15:0]                                  load_be_i[0:3],
    output logic                                         load_hit_o[0:3],
    // LS1: the line is there but the planner wrote one of the load's bytes of that index in the read cycle; the load
    // retries (a one-cycle conflict). A write to other bytes of the line does not change what the load read.
    output logic                                         load_retry_o[0:3],
    output logic [127:0]                                 load_data_o[0:3],
    // LS1: a miss on this line is in progress (a load the micro-tag missed waits for the fill instead of the slow path);
    // utag_train_o: the micro-tag learned a line in the last cycle (wakes such loads)
    output logic                                         load_pending_o[0:3],
    output logic                                         utag_train_o,
    // LS1: the MSHR that holds the miss in progress on the load's line (with load_pending_o); mshr_release_o: the MSHRs
    // that were released in the last cycle (registered, one-hot: at most one per cycle). A load waiting for a fill sleeps
    // until its own MSHR is released, then retries and hits.
    output logic [3:0]                                   load_pending_mshr_o[0:3],
    output logic [15:0]                                  mshr_release_o,
    // Load-miss allocation (one request per load pipe, held until answered): an LS1 miss whose line has no MSHR asks for
    // one without a waiter; the load sleeps in its replay buffer until that MSHR is released. One request is taken per
    // cycle (rotating) through the miss admission, like a read lane's miss. The answer (registered, for the request taken
    // in the last cycle): 1 = wait for MSHR lalloc_mshr_o (allocated now or already active on the line), 2 = the line is
    // present (the micro-tag did not know it: the load takes the slow path, whose hit trains it), 0 = try again. A
    // waiter-less MSHR frees itself after its fill is installed (or failed), trains the micro-tag with the requester's hash
    // and reports the release.
    input  logic                                         lalloc_valid_i[0:3],
    input  logic [49:0]                                  lalloc_line_i[0:3],
    input  logic [7:0]                                   lalloc_hash_i[0:3],
    input  logic [1:0]                                   lalloc_hart_i[0:3],
    output logic                                         lalloc_ack_o[0:3],
    output logic [1:0]                                   lalloc_res_o[0:3],
    output logic [3:0]                                   lalloc_mshr_o[0:3],
    // LS1: the hit line was brought in by a prefetch and no demand load has hit it on a fast port yet
    output logic                                         load_pfhit_o[0:3],

    // ========== Prefetch ==========
    // prefetch request (a line of a page the trigger load translated; pf_hash: the trigger's micro-tag hash) and the
    // slot answer: pf_take_o = the request is consumed in this cycle (allocated or dropped); otherwise it is offered
    // again. pf_take_o depends on registers only (no load-miss allocation this cycle, MSHR room in the last cycle).
    input  logic                                         pf_valid_i,
    input  logic [49:0]                                  pf_line_i,
    input  logic [7:0]                                   pf_hash_i,
    input  logic [1:0]                                   pf_hart_i,
    // the request carries a micro-tag hash (0: a store-prefetch line: fetched unique, no micro-tag training, not marked
    // prefetched)
    input  logic                                         pf_hv_i,
    output logic                                         pf_take_o
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    localparam int SETS  = 64;
    localparam int WAYS  = 16;
    localparam int MSHRS = 16;
    localparam int NW    = 8;           // waiters of one MSHR
    localparam int WBN   = 8;           // writeback buffers
    // line state
    localparam logic [2:0] ST_I  = 0;
    localparam logic [2:0] ST_SC = 1;
    localparam logic [2:0] ST_UC = 2;
    localparam logic [2:0] ST_SD = 3;
    localparam logic [2:0] ST_UD = 4;
    // MSHR state
    localparam logic [2:0] M_FREE   = 0;
    localparam logic [2:0] M_REQ    = 1;
    localparam logic [2:0] M_WAIT   = 2;
    localparam logic [2:0] M_REPLAY = 3; // line is here, serve the waiters
    localparam logic [2:0] M_UREQ   = 4; // ask for ownership
    localparam logic [2:0] M_UWAIT  = 5;
    localparam logic [2:0] M_FILLED = 6; // data is here, not in the bank
    // replay action
    localparam logic [3:0] RP_READ     = 2;
    localparam logic [3:0] RP_RD_FAULT = 3;
    localparam logic [3:0] RP_WRITE    = 4;
    localparam logic [3:0] RP_WR_FAULT = 5;
    localparam logic [3:0] RP_FETCH    = 6; // line is gone, fetch again
    localparam logic [3:0] RP_UPG      = 7; // needs ownership
    localparam logic [3:0] RP_RD_KILL  = 8;
    localparam logic [3:0] RP_ATOM     = 9;
    localparam logic [3:0] RP_SC_FAIL  = 10;
    localparam logic [3:0] RP_AT_FAULT = 11;
    localparam logic [3:0] RP_VEC      = 12;
    localparam logic [3:0] RP_VC_FAULT = 13;
    localparam logic [3:0] RP_VC_KILL  = 14;

    typedef struct packed {
        logic                vec;
        logic [3:0]          vector_slot;
        logic                wr;
        logic                atm;
        logic [1:0]          lane;
        neo_data_read_req_t  rd;
        neo_data_write_req_t wq;
        neo_atomic_req_t     at;
    } waiter_t;

    typedef struct packed {
        logic [127:0] chunk;
        logic [63:0]  old;
        logic         wrote;
        logic         retry;
    } at_res_t;

    // ========== Array ==========
    logic [2:0]           st_q[0:SETS-1][0:WAYS-1];
    logic [43:0]          tg_q[0:SETS-1][0:WAYS-1];
    logic [14:0]          plru_q[0:SETS-1];
    // ========== MSHR ==========
    logic [2:0]           ms_q[0:MSHRS-1];
    logic [49:0]          mline_q[0:MSHRS-1];
    logic                 muniq_q[0:MSHRS-1];
    logic                 minv_q[0:MSHRS-1];
    logic                 mlost_q[0:MSHRS-1];
    logic                 mfault_q[0:MSHRS-1];
    logic [3:0]           mway_q[0:MSHRS-1];
    logic [511:0]         mfd_q[0:MSHRS-1];
    logic [2:0]           mfs_q[0:MSHRS-1];
    logic [3:0]           mnw_q[0:MSHRS-1];
    logic [3:0]           mrp_q[0:MSHRS-1];
    waiter_t              wt_q[0:MSHRS-1][0:NW-1];
    logic [1:0]           morigin_q[0:MSHRS-1];
    logic [7:0]           mhash_q[0:MSHRS-1];
    logic                 mhv_q[0:MSHRS-1];
    logic                 mpf_q[0:MSHRS-1];
    int                   reap_m;
    logic [MSHRS-1:0]     rel_q;
    // ========== Writeback Buffer ==========
    logic                 wbv_q[0:WBN-1];
    logic                 wbd_q[0:WBN-1];        // dirty
    logic                 wbi_q[0:WBN-1];        // sent to L2
    logic                 wbp_q[0:WBN-1];        // data already given to a probe
    logic [49:0]          wbl_q[0:WBN-1];
    logic [511:0]         wbdata_q[0:WBN-1];
    // ========== Requests ==========
    // 0 1 write, 2-5 read, 6 vector, 7 load miss / prefetch, 8 atomic
    logic                 read_head_valid[0:3];
    logic                 read_head_ready[0:3];
    neo_data_read_req_t   read_head[0:3];
    logic [NEO_HARTS-1:0] read_queued_harts[0:3];
    logic [49:0]          miss_line[0:8];
    logic                 rq_valid[0:8];
    logic                 rq_uniq[0:8];          // needs ownership
    int                   hit_way[0:8];
    int                   hit_msh[0:8];
    logic                 hit_own[0:8];          // way has ownership
    logic [8:0]           miss_want;
    logic [8:0]           miss_grant;
    logic [8:0]           miss_new;
    logic [3:0]           miss_slot[0:8];
    logic [15:0]          miss_occupied;
    logic [15:0]          miss_room;
    logic [2:0]           miss_rr_q;
    logic [7:0]           miss_fired;
    // ----- miss accepted -----
    logic                 mp_v[0:8];
    int                   mp_msh[0:8];
    logic                 mp_new[0:8];           // new MSHR, 0 joins an old one
    logic                 mp_upg[0:8];
    logic                 mp_uniq[0:8];
    logic [1:0]           mp_hart[0:8];
    waiter_t              mp_wt[0:8];
    // ========== Plan ==========
    // sets already used in this cycle
    logic [63:0]          svc_ack;
    logic [63:0]          svc_meta;
    logic [63:0]          svc_vec;
    // data bank can write once each cycle
    logic                 dw_meta;
    logic                 dw_vec;
    logic                 dw_wr;
    logic [1:0]           metadata_rr_q;
    logic [2:0]           metadata_want;
    logic [2:0]           metadata_grant;
    int                   metadata_pick;
    // ----- line response -----
    // kind : 1 writeback done, 2 fill, 3 error, 4 upgrade done
    logic                 ack_fire;
    logic                 ack_rr_q;
    int                   ack_lane;
    int                   ack_kind;
    int                   ack_m;
    neo_line_rsp_t        ack_x;
    logic                 ack_retry;
    logic                 ack_drop;              // line was invalidated on the way
    logic                 ack_lost;              // upgrade, but the shared copy is gone
    logic                 ack_plain;             // all waiters are loads
    int                   ack_way;
    // ----- install -----
    logic [3:0]           install_rr_q;
    int                   install_candidate;
    logic [3:0]           install_way;
    logic                 install_dirty;
    logic                 inst_ok;
    logic                 inst_fire;
    int                   inst_m;
    int                   inst_wb;
    int                   inst_vway;
    logic [5:0]           inst_set;
    logic [2:0]           inst_old;              // state of the victim
    // ----- probe -----
    logic [49:0]          pb_line[0:1];
    int                   pb_way[0:1];
    int                   pb_msh[0:1];
    int                   pb_wb[0:1];
    logic                 pb_inval[0:1];
    logic                 pb_early[0:1];
    logic                 pb_ok[0:1];
    // kind : 0 not here, 1 in the cache, 2 in writeback buffer
    logic                 probe_rr_q;
    logic                 probe_fire;
    int                   probe_lane;
    int                   probe_kind;
    int                   probe_way;
    int                   probe_idx;
    neo_probe_req_t       probe_x;
    logic [49:0]          probe_line;
    logic                 probe_inval;
    logic                 probe_own;
    logic                 probe_dirty;
    neo_probe_rsp_t       probe_rsp;
    logic                 probe_st_v;
    logic [2:0]           probe_st;
    // ----- replay -----
    logic [3:0]           replay_rr_q;
    int                   replay_candidate;
    logic                 rp_fire;
    int                   rp_m;
    logic [3:0]           rp_act;
    logic                 rp_sel;
    logic                 rp_ok;
    waiter_t              rp_wt;
    logic [5:0]           rp_set;
    logic [3:0]           rp_way;
    logic                 rp_has;
    logic                 rp_own;
    logic                 rp_resv;
    logic                 rp_dead;
    logic                 rp_done;               // this waiter is finished
    logic                 rp_last;
    at_res_t              rp_at;
    logic                 rp_lane_used[0:3];
    logic                 rp_wlane_used[0:1];
    logic                 rp_av_used;
    // ----- vector -----
    logic                 vc_turn_q;
    logic                 vc_fire;
    logic                 vc_hit;
    logic                 vc_mp;
    logic                 vc_dead;
    logic                 vc_lookup_dead;
    logic                 vc_complete;
    logic                 vc_geometry;
    logic                 vc_pending;
    neo_vec_cache_req_t   vc_req;
    neo_vec_cache_req_t   vc_lookup;
    neo_vec_mem_rsp_t     vc_completion;
    logic [3:0]           vc_slot;
    logic [3:0]           vc_lookup_slot;
    logic [3:0]           vc_complete_slot;
    logic [NEO_HARTS-1:0] vc_busy;
    int                   vc_way;
    logic                 vc_go;
    logic                 vc_here;
    logic                 scalar_pending;
    // ----- write -----
    logic                 wr_fire[0:1];
    logic                 wr_hit[0:1];
    logic                 wr_mp[0:1];
    logic                 wr_flt[0:1];
    int                   wr_way[0:1];
    // ----- atomic -----
    logic                 at_fire;
    logic                 at_hit;
    logic                 at_mp;
    logic                 at_fail;
    logic                 at_cbo;
    int                   at_way;
    logic                 at_conflict;
    logic                 at_room;
    logic                 at_resv;
    at_res_t              at_res;
    // ----- read -----
    logic                 rd_dead[0:3];
    logic                 rd_fire[0:3];
    logic                 rd_hit[0:3];
    logic                 rd_mp[0:3];
    logic                 rd_flt[0:3];
    logic                 rd_cancel[0:3];
    int                   rd_way[0:3];
    logic                 s1_adv[0:3];
    // ----- load miss / prefetch -----
    logic                 la_v;
    logic [1:0]           la_k;
    logic [1:0]           la_rr_q;
    logic                 la_ack_q[0:3];
    logic [1:0]           la_res_q[0:3];
    logic [3:0]           la_m_q[0:3];
    logic                 la_fire;
    logic [1:0]           la_res;
    logic [3:0]           la_m;
    logic                 pf_sel;
    logic                 pf_fire;
    logic                 pf_ok_q;
    logic                 pfb_q[0:SETS-1][0:WAYS-1];
    logic                 pfc_v_q[0:3];
    logic [5:0]           pfc_set_q[0:3];
    logic [3:0]           pfc_way_q[0:3];
    logic                 sl_conflict;
    logic                 pfc_go[0:3];
    // ========== Data Bank ==========
    logic                 data_req[0:11];
    logic                 data_hit[0:11];
    logic [9:0]           data_index[0:11];
    logic [511:0]         data_value[0:11];
    logic                 data_busy;
    logic                 bk_write;
    logic [9:0]           bk_windex;
    logic [511:0]         bk_wdata;
    logic [63:0]          bk_wbe;
    logic [511:0]         bk_read;
    logic                 bk_eop_write;
    logic [9:0]           bk_eop_index;
    logic [63:0]          bk_eop_be;
    logic [511:0]         bk_eop_wd;
    // ========== Fast Load ==========
    logic                 lp_valid[0:3];
    logic [3:0]           lp_way[0:3];
    logic                 lp_grant[0:3];
    logic [127:0]         lp_data[0:3];
    logic [7:0]           ut_q[0:SETS-1][0:WAYS-1];
    logic [WAYS-1:0]      utv_q[0:SETS-1];
    logic                 lq_v_q[0:3];
    logic [5:0]           lq_set_q[0:3];
    logic [3:0]           lq_way_q[0:3];
    logic [1:0]           lq_chunk_q[0:3];
    logic                 lq_bk_q[0:3];
    int                   lp_hit[0:3];
    int                   ld_msh[0:3];
    logic [9:0]           ld_idx[0:3];
    logic                 ld_here[0:3];
    logic                 ld_stale[0:3];
    logic                 wbyp[0:3];
    logic [127:0]         lpd[0:3];
    // ----- micro tag training -----
    logic                 tr_v[0:5];
    logic [5:0]           tr_set[0:5];
    logic [3:0]           tr_way[0:5];
    logic [7:0]           tr_hash[0:5];
    logic                 itr_v_q;
    logic [5:0]           itr_set_q;
    logic [3:0]           itr_way_q;
    logic [7:0]           itr_hash_q;
    // ----- fresh fill -----
    logic                 ff_v_q[0:FF_N-1];
    logic                 ff_hv_q[0:FF_N-1];
    logic                 ff_inst_q[0:FF_N-1];
    logic [49:0]          ff_line_q[0:FF_N-1];
    logic [7:0]           ff_hash_q[0:FF_N-1];
    logic [511:0]         ff_data_q[0:FF_N-1];
    logic [9:0]           ff_idx_q[0:FF_N-1];
    logic [1:0]           ff_age_q[0:FF_N-1];
    logic                 ff_rr_q;
    logic                 ffp[0:3];
    logic                 ff_hit1[0:3];
    logic [127:0]         ff_chunk[0:3];
    logic                 ff_take;
    logic                 ff_pre;
    int                   ff_slot;
    logic                 ff_kill[0:FF_N-1];
    logic                 ff_in[0:FF_N-1];
    // ========== Output ==========
    logic                 s1v_q[0:3];
    neo_data_rsp_t        s1_q[0:3];
    logic                 rv_q[0:3];
    neo_data_rsp_t        rr_q[0:3];
    logic                 wv_q[0:1];
    neo_data_rsp_t        wr_q[0:1];
    logic                 av_q;
    neo_data_rsp_t        aq_q;
    logic                 pv_q[0:1];
    neo_probe_rsp_t       pq_q[0:1];
    logic                 lv_q[0:1];
    neo_line_req_t        lq_q[0:1];
    // ----- line request -----
    logic [3:0]           issue_rr_q;
    logic [2:0]           wb_rr_q;
    int                   iss_m;
    logic                 iss_go;
    logic                 iss_la;
    neo_line_req_t        iss_b;
    int                   wbs_i;
    logic                 wbs_go;
    neo_line_req_t        wbs_b;
    // ----- LR reservation -----
    logic                 resv_q[0:NEO_HARTS-1];
    logic [49:0]          resl_q[0:NEO_HARTS-1];
    logic                 rc_v[0:8];
    logic [49:0]          rc_line[0:8];
    // ========== Control ==========
    logic [NEO_HARTS-1:0] blocked_h;
    logic [NEO_HARTS-1:0] busy_h;

    // ========== Functions : Lookup ==========
    // -1 = not found
    function automatic int find_way(input logic [5:0] set, input logic [43:0] tag);
        logic [31:0] hit_;
        hit_ = '0;
        for (int i = 0; i < WAYS; i++) hit_[i] = st_q[set][i] != ST_I && tg_q[set][i] == tag;
        return onehot_index32(first32(hit_));
    endfunction

    function automatic int find_msh(input logic [49:0] line);
        logic [31:0] hit_;
        hit_ = '0;
        for (int i = 0; i < MSHRS; i++) hit_[i] = ms_q[i] != M_FREE && mline_q[i] == line;
        return onehot_index32(first32(hit_));
    endfunction

    function automatic int find_wb(input logic [49:0] line);
        logic [31:0] hit_;
        hit_ = '0;
        for (int i = 0; i < WBN; i++) hit_[i] = wbv_q[i] && wbl_q[i] == line;
        return onehot_index32(first32(hit_));
    endfunction

    function automatic int free_wb();
        logic [31:0] free_;
        free_ = '0;
        for (int i = 0; i < WBN; i++) free_[i] = !wbv_q[i];
        return onehot_index32(first32(free_));
    endfunction

    // ========== Functions : Victim ==========
    // line with an upgrade on the way can not be the victim, or L2 forgets our ownership
    function automatic logic way_pinned(input logic [5:0] set, input int way);
        for (int m = 0; m < MSHRS; m++)
            if((ms_q[m] == M_UREQ || ms_q[m] == M_UWAIT || ms_q[m] == M_REPLAY) && mline_q[m][5:0] == set &&
               st_q[set][way[3:0]] != ST_I && tg_q[set][way[3:0]] == mline_q[m][49:6])
                return 1;
        return 0;
    endfunction

    // empty way first, then PLRU, then the next one that is not pinned
    function automatic int victim_way(input logic [5:0] set);
        int         w;
        int         i;
        int         alt;
        logic [3:0] node;
        w = -1;
        for (int k = 0; k < WAYS; k++) if(w < 0 && st_q[set][k] == ST_I) w = k;
        if(w < 0) begin
            node = 1;
            for (int l = 0; l < 4; l++) node = {node[2:0], plru_q[set][$unsigned(4'(node-1))]};
            w = int'(node[3:0]);
        end
        if(w >= 0 && st_q[set][w[3:0]] != ST_I && way_pinned(set, w)) begin
            alt = -1;
            for (int k = 1; k < WAYS; k++) begin
                i = (w + k) % WAYS;
                if(alt < 0 && !way_pinned(set, i)) alt = i;
            end
            w = alt;
        end
        return w;
    endfunction

    function automatic logic [14:0] plru_touch(input logic [14:0] t, input int way);
        logic [14:0] r;
        logic [3:0]  node;
        r    = t;
        node = 1;
        for (int l = 3; l >= 0; l--) begin
            r[$unsigned(4'(node-1))] = ~logic'(way[l]);
            node                     = {node[2:0], logic'(way[l])};
        end
        return r;
    endfunction

    // ========== Functions : State ==========
    function automatic logic dirty(input logic [2:0] s);
        return s == ST_SD || s == ST_UD;
    endfunction

    function automatic logic unique_st(input logic [2:0] s);
        return s == ST_UC || s == ST_UD;
    endfunction

    function automatic logic inval_snoop(input logic [3:0] s);
        return s == 4'd7 || s == 4'd9 || s == 4'd13;
    endfunction

    function automatic logic retry_st(input neo_status_t s);
        return s == NEO_STATUS_RETRY || s == NEO_STATUS_STALE;
    endfunction

    function automatic logic [127:0] chunk_of(input logic [511:0] line, input logic [1:0] c);
        return line[c*128+:128];
    endfunction

    // ========== Functions : Response ==========
    function automatic neo_data_rsp_t read_rsp(input neo_data_read_req_t q, input logic [127:0] d, input neo_status_t s);
        neo_data_rsp_t r;
        r        = '0;
        r.tag    = q.tag;
        r.id     = q.id;
        r.data   = d;
        r.status = s;
        if(s == NEO_STATUS_FAULT) begin
            r.fault.valid = 1;
            r.fault.cause = 5;
        end
        return r;
    endfunction

    function automatic neo_data_rsp_t write_rsp(input neo_data_write_req_t q, input neo_status_t s);
        neo_data_rsp_t r;
        r        = '0;
        r.tag    = q.tag;
        r.id     = q.id;
        r.status = s;
        if(s == NEO_STATUS_FAULT) begin
            r.fault.valid = 1;
            r.fault.cause = 7;
        end
        return r;
    endfunction

    function automatic neo_data_rsp_t atomic_rsp(input neo_atomic_req_t q, input logic [63:0] v, input neo_status_t st);
        neo_data_rsp_t r;
        r            = '0;
        r.tag        = q.tag;
        r.id         = q.id;
        r.data[63:0] = v;
        r.status     = st;
        if(st == NEO_STATUS_FAULT) begin
            r.fault.valid = 1;
            r.fault.cause = 7;
        end
        return r;
    endfunction

    function automatic neo_vec_mem_rsp_t chunk_rsp(input neo_vec_cache_req_t r, input neo_status_t status, input logic split_,
                                                   input logic [511:0] data_);
        neo_vec_mem_rsp_t v;
        v        = '0;
        v.id     = r.id;
        v.tag    = r.tag;
        v.status = status;
        v.split  = split_;
        if(status == NEO_STATUS_OK && !split_) begin
            v.prefix_bytes = r.bytes;
            for (int b = 0; b < 32; b++) if(!r.store && b < int'(r.bytes)) v.data[b*8+:8] = data_[(int'(r.pa[5:0])+b)*8+:8];
        end
        if(status == NEO_STATUS_FAULT) begin
            v.fault.valid = 1;
            v.fault.cause = (r.store)? 7 : 5;
        end
        return v;
    endfunction

    // at most 32 bytes and in one line
    function automatic logic chunk_geometry(input neo_vec_cache_req_t r);
        return r.bytes > 0 && r.bytes <= 32 && int'(r.pa[5:0]) + int'(r.bytes) <= 64;
    endfunction

    function automatic logic [63:0] chunk_be(input neo_vec_cache_req_t r);
        return (64'(r.be) & ((64'd1 << r.bytes) - 1)) << int'(r.pa[5:0]);
    endfunction

    // ========== Functions : Atomic ==========
    // LR and vector load (27) do not write
    function automatic logic at_ro(input logic [4:0] op);
        return op == 5'd2 || op == 5'd27;
    endfunction

    function automatic logic [63:0] amo_alu(input logic [4:0] op, input logic [63:0] a, input logic [63:0] b, input logic w);
        logic [63:0] x;
        logic [63:0] y;
        logic        lt;
        logic        ltu;
        x   = a;
        y   = (w)? {{32{b[31]}}, b[31:0]} : b;
        lt  = $signed(x) < $signed(y);
        ltu = (w)? (x[31:0] < y[31:0]) : (x < y);
        case (op)
            5'd0:    return x + y;
            5'd1:    return y;
            5'd4:    return x ^ y;
            5'd8:    return x | y;
            5'd12:   return x & y;
            5'd16:   return (lt)? x : y;
            5'd20:   return (lt)? y : x;
            5'd24:   return (ltu)? x : y;
            5'd28:   return (ltu)? y : x;
            default: return y;
        endcase
    endfunction

    // do one atomic on the 16 byte chunk. SC reservation is checked before
    function automatic at_res_t atomic_apply(input logic [127:0] chunk, input neo_atomic_req_t q);
        at_res_t      r;
        logic         w;
        int           off;
        logic [63:0]  old;
        logic [63:0]  nw;
        logic [127:0] sh;
        r.chunk = chunk;
        r.wrote = 0;
        r.retry = 0;
        w       = q.size == 2'd2;
        off     = int'(q.pa[3:0]);
        old     = (w)? {{32{chunk[$unsigned(7'(off*8+31))]}}, chunk[off*8+:32]} : chunk[off*8+:64];
        r.old   = old;
        sh      = chunk >> (off * 8);
        nw      = (q.op == 5'd3)? q.data : amo_alu(q.op, old, q.data, w);
        case (q.op)
            5'd2: ;                                 // LR
            5'd27: begin                            // vector load
                case (q.size)
                    2'd0:    r.old = 64'(sh[7:0]);
                    2'd1:    r.old = 64'(sh[15:0]);
                    2'd2:    r.old = 64'(sh[31:0]);
                    default: r.old = sh[63:0];
                endcase
            end
            5'd26: begin                            // vector store
                for (int b = 0; b < 8; b++) if(b < (1 << int'(q.size)) && off + b < 16) r.chunk[(off+b)*8+:8] = q.data[b*8+:8];
                r.old   = 64'b0;
                r.wrote = 1;
            end
            5'd30: begin                            // cbo.zero, caller clears the line
                r.old   = 64'b0;
                r.wrote = 1;
            end
            5'd31: begin                            // CAS
                if(old == q.expected && w) r.chunk[off*8+:32] = q.data[31:0];
                else if(old == q.expected) r.chunk[off*8+:64] = q.data;
                r.wrote = old == q.expected;
                r.retry = old != q.expected;
            end
            default: begin                          // SC, AMO
                if(w) r.chunk[off*8+:32] = nw[31:0];
                else  r.chunk[off*8+:64] = nw;
                if(q.op == 5'd3) r.old = 64'b0;     // SC success
                r.wrote = 1;
            end
        endcase
        return r;
    endfunction

    // ========== Init / Flush Ack ==========
    neo_init_guard u_init (
        .clk_i,
        .rst_ni,
        .init_done_o
    );

    neo_flush_ack u_ack (
        .clk_i,
        .rst_ni,
        .valid_i   (ctrl_flush_valid_i),
        .blocked_i (blocked_h),
        .ack_o     (ctrl_flush_ack_o)
    );

    // ========== Read Queue ==========
    for (genvar r = 0; r < 4; r++) begin : g_ingress
        neo_l1d_read_pipe u_read (
            .clk_i,
            .rst_ni,
            .enable_i        (init_done_o),
            .request_valid_i (read_valid_i[r]),
            .request_i       (read_bits_i[r]),
            .request_ready_o (read_ready_o[r]),
            .head_valid_o    (read_head_valid[r]),
            .head_o          (read_head[r]),
            .head_ready_i    (read_head_ready[r]),
            .ahead_valid_o   (),
            .ahead_o         (),
            .busy_harts_o    (read_queued_harts[r])
        );
    end

    // ========== Load Miss / Prefetch Pick ==========
    // load pipes take turns, not the one that has its answer now. Prefetch uses the slot when no load wants it
    always_comb begin
        logic [1:0] k;
        la_v = 0;
        la_k = 0;
        for (int o = 3; o >= 0; o--) begin
            k = la_rr_q + 2'(o);
            if(lalloc_valid_i[k] && !la_ack_q[k]) begin
                la_v = 1;
                la_k = k;
            end
        end
        pf_take_o = !la_v && pf_ok_q;
        pf_sel    = pf_take_o && pf_valid_i && init_done_o && !ctrl_flush_valid_i[pf_hart_i] && !ctrl_quiesce_req_i[pf_hart_i];
    end

    // ========== Lookup ==========
    always_comb begin
        for (int l = 0; l < 2; l++) miss_line[l] = write_bits_i[l].pa[55:6];
        for (int r = 0; r < 4; r++) miss_line[2+r] = read_head[r].pa[55:6];
        miss_line[6] = vc_req.pa[55:6];
        miss_line[7] = (la_v)? lalloc_line_i[la_k] : pf_line_i;
        miss_line[8] = atomic_bits_i.pa[55:6];
    end

    always_comb begin
        for (int p = 0; p < 9; p++) begin
            hit_way[p] = find_way(miss_line[p][5:0], miss_line[p][49:6]);
            hit_msh[p] = find_msh(miss_line[p]);
            hit_own[p] = unique_st(st_q[miss_line[p][5:0]][hit_way[p][3:0]]);
        end
    end

    always_comb begin
        neo_arch_id_t id;
        for (int r = 0; r < 4; r++) begin
            id         = read_head[r].id.arch;
            rd_dead[r] = killed(id, ctrl_flush_i[id.hart], ctrl_flush_valid_i[id.hart]);
        end
    end

    // SC without reservation and cbo.flush do not need the line
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            rq_valid[l] = write_valid_i[l] && 2'(write_bits_i[l].attributes) == 0;
            rq_uniq[l]  = 1;
        end
        for (int r = 0; r < 4; r++) begin
            rq_valid[2+r] = read_head_valid[r] && !rd_dead[r] && 2'(read_head[r].attributes) == 0;
            rq_uniq[2+r]  = 0;
        end
        rq_valid[6] = vc_pending && !vc_dead && chunk_geometry(vc_req);
        rq_uniq[6]  = vc_req.store;
        rq_valid[7] = (la_v || pf_sel) && hit_msh[7] < 0 && find_wb(miss_line[7]) < 0;
        rq_uniq[7]  = 0;
        rq_valid[8] = atomic_valid_i && atomic_bits_i.op != 29 && !(atomic_bits_i.op == 3 && !at_resv);
        rq_uniq[8]  = !at_ro(atomic_bits_i.op);
    end

    assign at_resv = resv_q[atomic_bits_i.id.arch.hart] && resl_q[atomic_bits_i.id.arch.hart] == atomic_bits_i.pa[55:6];

    // ----- miss admit -----
    always_comb begin
        for (int p = 0; p < 9; p++)
            miss_want[p] = rq_valid[p] && (hit_msh[p] >= 0 || hit_way[p] < 0 || (rq_uniq[p] && !hit_own[p]));
        for (int m = 0; m < MSHRS; m++) begin
            miss_occupied[m] = ms_q[m] != M_FREE;
            miss_room[m]     = ms_q[m] != M_REPLAY && mnw_q[m] < 4'(NW);
        end
    end

    neo_l1d_miss_admit #(
        .NORMAL (8)
    ) u_admit (
        .request_i   (miss_want),
        .line_i      (miss_line),
        .cursor_i    (miss_rr_q),
        .occupied_i  (miss_occupied),
        .room_i      (miss_room),
        .mshr_line_i (mline_q),
        .grant_o     (miss_grant),
        .new_o       (miss_new),
        .slot_o      (miss_slot)
    );

    always_comb begin
        miss_fired = {la_fire || pf_fire, mp_v[6], mp_v[5], mp_v[4], mp_v[3], mp_v[2], mp_v[1], mp_v[0]};
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) miss_rr_q <= 0;
        else
            for (int off = 0; off < 8; off++) if(miss_fired[3'(miss_rr_q+3'(off))]) miss_rr_q <= miss_rr_q + 3'(off) + 3'd1;
    end

    // ========== Data Bank ==========
    // reads do not look at the final accept, so no loop with valid / ready
    always_comb begin
        for (int p = 0; p < 12; p++) begin
            data_req[p]   = 0;
            data_index[p] = 0;
        end
        for (int r = 0; r < 4; r++)
            if(hit_way[2+r] >= 0) begin
                data_req[r]   = read_head_valid[r];
                data_index[r] = {4'(hit_way[2+r]), miss_line[2+r][5:0]};
            end
        for (int l = 0; l < 2; l++) if(hit_way[l] >= 0) data_index[4+l] = {4'(hit_way[l]), miss_line[l][5:0]};
        if(hit_way[8] >= 0) begin
            data_req[6]   = atomic_valid_i;
            data_index[6] = {4'(hit_way[8]), miss_line[8][5:0]};
        end
        if(replay_candidate >= 0) begin
            data_req[7]   = st_q[rp_set][rp_way] != ST_I;
            data_index[7] = {rp_way, rp_set};
        end
        for (int l = 0; l < 2; l++)
            if(pb_way[l] >= 0) begin
                data_req[8+l]   = probe_valid_i[l];
                data_index[8+l] = {4'(pb_way[l]), pb_line[l][5:0]};
            end
        if(install_candidate >= 0) begin
            data_req[10]   = install_dirty;
            data_index[10] = {install_way, mline_q[install_candidate[3:0]][5:0]};
        end
        if(hit_way[6] >= 0) begin
            data_req[11]   = vc_pending;
            data_index[11] = {4'(hit_way[6]), miss_line[6][5:0]};
        end
    end

    neo_l1d_banks #(
        .NR (12)
    ) u_data (
        .clk_i,
        .rst_ni,
        .read_valid_i  (data_req[0:11]),
        .read_index_i  (data_index[0:11]),
        .read_hit_o    (data_hit[0:11]),
        .read_data_o   (bk_read),
        .write_valid_i (bk_write),
        .write_index_i (bk_windex),
        .write_data_i  (bk_wdata),
        .write_be_i    (bk_wbe),
        .lp_valid_i    (lp_valid),
        .lp_set_i      (load_set_i),
        .lp_chunk_i    (load_chunk_i),
        .lp_way_i      (lp_way),
        .lp_grant_o    (lp_grant),
        .lp_data_o     (lp_data),
        .eop_write_o   (bk_eop_write),
        .eop_index_o   (bk_eop_index),
        .eop_be_o      (bk_eop_be),
        .eop_wdata_o   (bk_eop_wd),
        .busy_o        (data_busy)
    );

    always_comb begin
        for (int p = 0; p < 12; p++) data_value[p] = bk_read;
    end

    // ----- write -----
    // one line each cycle : vector, fill, replay, store, atomic
    always_comb begin
        bk_write  = 1;
        bk_windex = '0;
        bk_wdata  = '0;
        bk_wbe    = '0;
        if(vc_fire && vc_hit && vc_req.store) begin
            bk_windex = data_index[11];
            bk_wdata  = 512'(vc_req.data) << (8 * int'(vc_req.pa[5:0]));
            bk_wbe    = chunk_be(vc_req);
        end
        else if(inst_fire) begin
            bk_windex = data_index[10];
            bk_wdata  = mfd_q[inst_m[3:0]];
            bk_wbe    = '1;
        end
        else if(rp_fire && rp_act == RP_WRITE) begin
            bk_windex = data_index[7];
            bk_wdata  = 512'(rp_wt.wq.data) << (128 * int'(rp_wt.wq.pa[5:4]));
            bk_wbe    = 64'(rp_wt.wq.byte_enable) << (16 * int'(rp_wt.wq.pa[5:4]));
        end
        else if(rp_fire && rp_act == RP_VEC && vc_lookup.store) begin
            bk_windex = data_index[7];
            bk_wdata  = 512'(vc_lookup.data) << (8 * int'(vc_lookup.pa[5:0]));
            bk_wbe    = chunk_be(vc_lookup);
        end
        else if(rp_fire && rp_act == RP_ATOM && rp_at.wrote) begin
            bk_windex = data_index[7];
            bk_wdata  = (rp_wt.at.op == 30)? 512'b0 : 512'(rp_at.chunk) << (128 * int'(rp_wt.at.pa[5:4]));
            bk_wbe    = (rp_wt.at.op == 30)? '1 : 64'hffff << (16 * int'(rp_wt.at.pa[5:4]));
        end
        else if(wr_fire[0] && wr_hit[0]) begin
            bk_windex = data_index[4];
            bk_wdata  = 512'(write_bits_i[0].data) << (128 * int'(write_bits_i[0].pa[5:4]));
            bk_wbe    = 64'(write_bits_i[0].byte_enable) << (16 * int'(write_bits_i[0].pa[5:4]));
        end
        else if(wr_fire[1] && wr_hit[1]) begin
            bk_windex = data_index[5];
            bk_wdata  = 512'(write_bits_i[1].data) << (128 * int'(write_bits_i[1].pa[5:4]));
            bk_wbe    = 64'(write_bits_i[1].byte_enable) << (16 * int'(write_bits_i[1].pa[5:4]));
        end
        else if(at_fire && at_hit && at_res.wrote) begin
            bk_windex = data_index[6];
            bk_wdata  = (atomic_bits_i.op == 30)? 512'b0 : 512'(at_res.chunk) << (128 * int'(atomic_bits_i.pa[5:4]));
            bk_wbe    = (atomic_bits_i.op == 30)? '1 : 64'hffff << (16 * int'(atomic_bits_i.pa[5:4]));
        end
        else bk_write = 0;
    end

    // ========== Plan 1 : Line Response ==========
    // one each cycle, 2 lanes take turns, so writeback done never waits behind a fill
    always_comb begin
        ack_fire = line_response_valid_i[0] || line_response_valid_i[1];
        ack_lane = -1;
        if(line_response_valid_i[ack_rr_q])       ack_lane = int'(ack_rr_q);
        else if(line_response_valid_i[!ack_rr_q]) ack_lane = int'(!ack_rr_q);
        ack_x = line_response_bits_i[ack_lane[0:0]];
        ack_m = (ack_fire && !ack_x.tag[15])? int'(ack_x.tag[3:0]) : -1;
        if(!ack_fire)                             ack_kind = 0;
        else if(ack_x.tag[15])                    ack_kind = 1;
        else if(ack_x.status != NEO_STATUS_OK) ack_kind = 3;
        else if(ms_q[ack_m[3:0]] == M_UWAIT)   ack_kind = 4;
        else                                       ack_kind = 2;
    end

    always_comb begin
        for (int l = 0; l < 2; l++) line_response_ready_o[l] = ack_fire && ack_lane == l;
        svc_ack = 0;
        if(ack_kind == 4) svc_ack[mline_q[ack_m[3:0]][5:0]] = 1;
    end

    always_comb begin
        ack_retry = retry_st(ack_x.status);
        ack_way   = find_way(mline_q[ack_m[3:0]][5:0], mline_q[ack_m[3:0]][49:6]);
        ack_lost  = ack_way < 0 || mlost_q[ack_m[3:0]];
        ack_drop  = minv_q[ack_m[3:0]] || (probe_fire && probe_line == mline_q[ack_m[3:0]] && probe_inval);
        ack_plain = 1;
        for (int i = 0; i < NW; i++)
            if(4'(i) < mnw_q[ack_m[3:0]] && (wt_q[ack_m[3:0]][i].wr || wt_q[ack_m[3:0]][i].atm || wt_q[ack_m[3:0]][i].vec)) ack_plain = 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)       ack_rr_q <= 0;
        else if(ack_fire) ack_rr_q <= ~1'(ack_lane);
    end

    always_comb begin
        machine_error_valid_o = ack_fire && ack_kind == 1 && ack_x.status != NEO_STATUS_OK && !ack_retry;
        machine_error_bits_o  = '0;
        if(machine_error_valid_o) begin
            machine_error_bits_o.valid  = 1;
            machine_error_bits_o.source = 2;
            machine_error_bits_o.pa     = {wbl_q[ack_x.tag[2:0]], 6'b0};
            machine_error_bits_o.status = ack_x.status;
        end
    end

    // ========== Plan 2 : Install ==========
    // needs a victim, and a writeback buffer if the victim is not empty
    always_comb begin
        int         v;
        logic [3:0] m;
        logic [5:0] set;
        install_candidate = -1;
        install_way       = 0;
        install_dirty     = 0;
        for (int off = 0; off < MSHRS; off++) begin
            m   = install_rr_q + 4'(off);
            set = mline_q[m][5:0];
            v   = victim_way(set);
            if(install_candidate < 0 && ms_q[m] == M_FILLED && v >= 0 && (st_q[set][v[3:0]] == ST_I || free_wb() >= 0)) begin
                install_candidate = int'(m);
                install_way       = 4'(v);
                install_dirty     = dirty(st_q[set][v[3:0]]);
            end
        end
    end

    always_comb begin
        inst_ok   = install_candidate >= 0 && !svc_ack[mline_q[install_candidate[3:0]][5:0]] && (!install_dirty || data_hit[10]);
        inst_m    = (inst_ok)? install_candidate : -1;
        inst_vway = (inst_ok)? int'(install_way) : -1;
        inst_set  = mline_q[inst_m[3:0]][5:0];
        inst_old  = st_q[inst_set][inst_vway[3:0]];
        inst_wb   = free_wb();
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)        install_rr_q <= 0;
        else if(inst_fire) install_rr_q <= 4'(inst_m + 1);
    end

    // ========== Plan 3 : Probe ==========
    // Writeback buffer answers first. If there is a miss, probe waits for it because the grant is coming, but not when
    // (1) L2 did not give the upgrade yet : give the shared copy now, upgrade comes back as a new fill
    // (2) we have nothing and it is invalidate : drop the late fill and fetch again
    always_comb begin
        for (int l = 0; l < 2; l++) begin
            pb_line[l]  = probe_bits_i[l].pa[55:6];
            pb_way[l]   = find_way(pb_line[l][5:0], pb_line[l][49:6]);
            pb_msh[l]   = find_msh(pb_line[l]);
            pb_wb[l]    = find_wb(pb_line[l]);
            pb_inval[l] = inval_snoop(probe_bits_i[l].snoop);
            pb_early[l] = !probe_bits_i[l].l1d_owned &&
                (ms_q[pb_msh[l][3:0]] == M_UREQ || ms_q[pb_msh[l][3:0]] == M_UWAIT ||
                 (pb_way[l] < 0 && pb_inval[l] && (ms_q[pb_msh[l][3:0]] == M_REQ || ms_q[pb_msh[l][3:0]] == M_WAIT)));
        end
    end

    always_comb begin
        for (int l = 0; l < 2; l++)
            pb_ok[l] = probe_valid_i[l] && (!pv_q[l] || probe_response_ready_i[l]) && !svc_ack[pb_line[l][5:0]] &&
                (pb_wb[l] >= 0 || pb_msh[l] < 0 || pb_early[l]) && (pb_wb[l] >= 0 || pb_way[l] < 0 || data_hit[$unsigned(4'(8+l))]);
    end

    always_comb begin
        probe_lane = -1;
        if(pb_ok[probe_rr_q])       probe_lane = int'(probe_rr_q);
        else if(pb_ok[!probe_rr_q]) probe_lane = int'(!probe_rr_q);
        probe_x     = probe_bits_i[probe_lane[0:0]];
        probe_line  = pb_line[probe_lane[0:0]];
        probe_inval = pb_inval[probe_lane[0:0]];
        probe_way   = pb_way[probe_lane[0:0]];
        probe_idx   = pb_wb[probe_lane[0:0]];
        if(probe_idx >= 0)       probe_kind = 2;
        else if(probe_way >= 0) probe_kind = 1;
        else                      probe_kind = 0;
    end

    always_comb begin
        for (int l = 0; l < 2; l++) probe_ready_o[l] = probe_fire && probe_lane == l;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)         probe_rr_q <= 0;
        else if(probe_fire) probe_rr_q <= ~1'(probe_lane);
    end

    // ----- answer -----
    // snoop : 0 ReadOnce, 1 2 3 ReadShared / Clean / NotSharedDirty, 7 ReadUnique, 8 CleanShared, 9 CleanInvalid, 13 MakeInvalid
    always_comb begin
        probe_rsp        = '0;
        probe_rsp.tag    = probe_x.tag;
        probe_rsp.status = NEO_STATUS_OK;
        probe_own        = unique_st(st_q[probe_line[5:0]][probe_way[3:0]]);
        probe_dirty      = dirty(st_q[probe_line[5:0]][probe_way[3:0]]);
        probe_st_v       = 0;
        probe_st         = ST_I;
        if(probe_kind == 1) begin
            probe_rsp.present = 1;
            probe_rsp.data    = data_value[$unsigned(4'(8+probe_lane))];
            probe_st_v        = 1;
            case (probe_x.snoop)
                4'd0: begin
                    probe_rsp.data_valid = 1;
                    probe_rsp.shared     = !probe_own;
                    probe_st_v           = 0;
                end
                4'd1, 4'd2, 4'd3: begin
                    probe_rsp.data_valid = 1;
                    probe_rsp.dirty      = probe_dirty;
                    probe_rsp.shared     = 1;
                    probe_st             = ST_SC;
                end
                4'd7: begin
                    probe_rsp.data_valid = 1;
                    probe_rsp.dirty      = probe_dirty;
                end
                4'd8: begin
                    probe_rsp.data_valid = probe_dirty;
                    probe_rsp.dirty      = probe_dirty;
                    probe_rsp.shared     = !probe_own || probe_dirty;
                    probe_st_v           = probe_dirty;
                    probe_st             = ST_SC;
                end
                4'd9: begin
                    probe_rsp.data_valid = probe_dirty;
                    probe_rsp.dirty      = probe_dirty;
                end
                default: ;
            endcase
        end
        else if(probe_kind == 2) begin
            // clean one has no data, L2 has it. Dirty data can be given only once
            probe_rsp.present    = 1;
            probe_rsp.data       = wbdata_q[probe_idx[2:0]];
            probe_rsp.data_valid = wbd_q[probe_idx[2:0]] && !wbp_q[probe_idx[2:0]] && probe_x.snoop != 4'd13;
            probe_rsp.dirty      = wbd_q[probe_idx[2:0]] && !wbp_q[probe_idx[2:0]] && probe_x.snoop != 4'd0 && probe_x.snoop != 4'd13;
        end
    end

    // ========== Plan 4 : Replay ==========
    // first MSHR that has a waiter, and its response register is free
    always_comb begin
        logic [3:0] m;
        logic       room;
        waiter_t    w;
        replay_candidate = -1;
        for (int off = 0; off < MSHRS; off++) begin
            m = replay_rr_q + 4'(off);
            w = wt_q[m][mrp_q[m][2:0]];
            if(w.vec)      room = 1;
            else if(w.atm) room = !av_q;
            else if(w.wr)  room = !wv_q[w.lane[0]];
            else           room = !rv_q[w.lane];
            if(replay_candidate < 0 && ms_q[m] == M_REPLAY && mrp_q[m] < mnw_q[m] && room) replay_candidate = int'(m);
        end
    end

    always_comb begin
        logic [3:0] m;
        m       = replay_candidate[3:0];
        rp_wt   = wt_q[m][mrp_q[m][2:0]];
        rp_set  = mline_q[m][5:0];
        rp_way  = mway_q[m];
        rp_has  = st_q[rp_set][rp_way] != ST_I && tg_q[rp_set][rp_way] == mline_q[m][49:6];
        rp_own  = unique_st(st_q[rp_set][rp_way]);
        rp_resv = resv_q[rp_wt.at.id.arch.hart] && resl_q[rp_wt.at.id.arch.hart] == mline_q[m];
        rp_dead = killed(rp_wt.rd.id.arch, ctrl_flush_i[rp_wt.rd.id.arch.hart], ctrl_flush_valid_i[rp_wt.rd.id.arch.hart]);
    end

    always_comb begin
        rp_sel = replay_candidate >= 0 && !svc_ack[rp_set];
        rp_m   = (rp_sel)? replay_candidate : -1;
    end

    always_comb begin
        rp_act = 0;
        if(rp_sel && rp_wt.vec) begin
            if(vc_lookup_dead)                          rp_act = RP_VC_KILL;
            else if(mfault_q[rp_m[3:0]])                rp_act = RP_VC_FAULT;
            else if(!rp_has)                             rp_act = RP_FETCH;
            else if(vc_lookup.store && !rp_own)        rp_act = RP_UPG;
            else                                          rp_act = RP_VEC;
        end
        else if(rp_sel && rp_wt.atm) begin
            if(mfault_q[rp_m[3:0]])                      rp_act = RP_AT_FAULT;
            else if(rp_wt.at.op == 5'd3 && !rp_resv) rp_act = RP_SC_FAIL;
            else if(!rp_has)                             rp_act = RP_FETCH;
            else if(!at_ro(rp_wt.at.op) && !rp_own)   rp_act = RP_UPG;
            else                                          rp_act = RP_ATOM;
        end
        else if(rp_sel && rp_wt.wr) begin
            if(mfault_q[rp_m[3:0]])                      rp_act = RP_WR_FAULT;
            else if(!rp_has)                             rp_act = RP_FETCH;
            else if(!rp_own)                             rp_act = RP_UPG;
            else                                          rp_act = RP_WRITE;
        end
        else if(rp_sel) begin
            if(mfault_q[rp_m[3:0]])                      rp_act = RP_RD_FAULT;
            else if(rp_dead)                             rp_act = RP_RD_KILL;
            else if(!rp_has)                             rp_act = RP_FETCH;
            else                                          rp_act = RP_READ;
        end
    end

    always_comb begin
        rp_ok = rp_sel && (data_hit[7] || !(rp_act == RP_READ || rp_act == RP_WRITE || rp_act == RP_ATOM || rp_act == RP_VEC));
        rp_at = atomic_apply(chunk_of(data_value[7], rp_wt.at.pa[5:4]), rp_wt.at);
    end

    always_comb begin
        rp_done    = rp_fire && rp_act != RP_FETCH && rp_act != RP_UPG;
        rp_last    = rp_done && mrp_q[rp_m[3:0]] + 4'd1 == mnw_q[rp_m[3:0]];
        rp_av_used = rp_fire && (rp_act == RP_ATOM || rp_act == RP_SC_FAIL || rp_act == RP_AT_FAULT);
        for (int r = 0; r < 4; r++)
            rp_lane_used[r] = rp_fire && (rp_act == RP_READ || rp_act == RP_RD_FAULT || rp_act == RP_RD_KILL) && int'(rp_wt.lane) == r;
        for (int l = 0; l < 2; l++)
            rp_wlane_used[l] = rp_fire && (rp_act == RP_WRITE || rp_act == RP_WR_FAULT) && int'(rp_wt.lane[0]) == l;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)      replay_rr_q <= 0;
        else if(rp_fire) replay_rr_q <= 4'(rp_m + 1);
    end

    // MSHR without waiter, free it here. Lowest one first
    always_comb begin
        reap_m = -1;
        for (int m = MSHRS - 1; m >= 0; m--) if(ms_q[m] == M_REPLAY && mnw_q[m] == 0) reap_m = m;
    end

    // ========== Plan 5 : One of 2 3 4 ==========
    assign metadata_want = {rp_ok, pb_ok[0] || pb_ok[1], inst_ok};

    neo_cache_rr_select #(
        .N (3)
    ) u_metadata (
        .request_i (metadata_want),
        .cursor_i  (metadata_rr_q),
        .grant_o   (metadata_grant),
        .index_o   (metadata_pick)
    );

    always_comb begin
        inst_fire  = inst_ok && metadata_grant[0];
        probe_fire = (pb_ok[0] || pb_ok[1]) && metadata_grant[1];
        rp_fire    = rp_ok && metadata_grant[2];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                      metadata_rr_q <= 0;
        else if(inst_fire || probe_fire || rp_fire) metadata_rr_q <= (metadata_pick == 2)? 2'd0 : 2'(metadata_pick + 1);
    end

    always_comb begin
        svc_meta = svc_ack;
        if(inst_fire)  svc_meta[inst_set]        = 1;
        if(probe_fire) svc_meta[probe_line[5:0]] = 1;
        if(rp_fire)    svc_meta[rp_set]          = 1;
        dw_meta = inst_fire || (rp_fire && (rp_act == RP_WRITE || rp_act == RP_ATOM || rp_act == RP_VEC));
    end

    // ========== Plan 6 : Vector ==========
    neo_l1d_vector_slots u_vector (
        .clk_i,
        .rst_ni,
        .enable_i            (init_done_o),
        .flush_i             (ctrl_flush_i),
        .flush_valid_i       (ctrl_flush_valid_i),
        .request_valid_i     (vector_valid_i),
        .request_i           (vector_bits_i),
        .request_ready_o     (vector_ready_o),
        .dispatch_valid_o    (vc_pending),
        .dispatch_o          (vc_req),
        .dispatch_slot_o     (vc_slot),
        .dispatch_canceled_o (vc_dead),
        .dispatch_ready_i    (vc_fire),
        .lookup_slot_i       (vc_lookup_slot),
        .lookup_o            (vc_lookup),
        .lookup_canceled_o   (vc_lookup_dead),
        .complete_valid_i    (vc_complete),
        .complete_slot_i     (vc_complete_slot),
        .complete_i          (vc_completion),
        .response_valid_o    (vector_response_valid_o),
        .response_o          (vector_response_bits_o),
        .response_ready_i    (vector_response_ready_i),
        .busy_harts_o        (vc_busy)
    );

    // takes turns with scalar requests
    always_comb begin
        scalar_pending = atomic_valid_i || write_valid_i[0] || write_valid_i[1];
        for (int r = 0; r < 4; r++) scalar_pending |= read_head_valid[r];
        vc_geometry = chunk_geometry(vc_req);
        vc_way      = hit_way[6];
        vc_here     = hit_msh[6] < 0 && find_wb(miss_line[6]) < 0 && vc_way >= 0 && (!vc_req.store || hit_own[6]);
        vc_go       = vc_pending && !svc_meta[miss_line[6][5:0]] && (vc_turn_q || !scalar_pending) &&
            !(rp_fire && (rp_act == RP_VEC || rp_act == RP_VC_FAULT || rp_act == RP_VC_KILL));
    end

    always_comb begin
        vc_hit  = vc_go && !vc_dead && vc_geometry && vc_here && data_hit[11] && !(vc_req.store && dw_meta);
        vc_mp   = vc_go && !vc_dead && vc_geometry && !vc_here && miss_grant[6];
        vc_fire = vc_hit || vc_mp || (vc_go && (vc_dead || !vc_geometry));
        svc_vec = svc_meta;
        if(vc_fire) svc_vec[miss_line[6][5:0]] = 1;
        dw_vec  = dw_meta || (vc_hit && vc_req.store);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) vc_turn_q <= 1;
        else        vc_turn_q <= !vc_fire;
    end

    always_comb begin
        vc_lookup_slot = 0;
        if(replay_candidate >= 0) vc_lookup_slot = rp_wt.vector_slot;
    end

    always_comb begin
        vc_complete      = 0;
        vc_complete_slot = vc_slot;
        vc_completion    = '0;
        if(rp_fire && (rp_act == RP_VEC || rp_act == RP_VC_FAULT || rp_act == RP_VC_KILL)) begin
            vc_complete      = 1;
            vc_complete_slot = vc_lookup_slot;
            if(rp_act == RP_VC_KILL)       vc_completion = chunk_rsp(vc_lookup, NEO_STATUS_CANCELED, 1'b0, data_value[7]);
            else if(rp_act == RP_VC_FAULT) vc_completion = chunk_rsp(vc_lookup, NEO_STATUS_FAULT, 1'b0, data_value[7]);
            else                             vc_completion = chunk_rsp(vc_lookup, NEO_STATUS_OK, 1'b0, data_value[7]);
        end
        else if(vc_fire && !vc_mp) begin
            vc_complete = 1;
            if(vc_dead) vc_completion = chunk_rsp(vc_req, NEO_STATUS_CANCELED, 1'b0, data_value[11]);
            else        vc_completion = chunk_rsp(vc_req, NEO_STATUS_OK, !vc_geometry, data_value[11]);
        end
    end

    // ========== Plan 7 : Write ==========
    // lane 1 waits if lane 0 writes the same line
    always_comb begin
        logic go;
        logic can;
        logic here;
        logic dw;
        dw = dw_vec;
        for (int l = 0; l < 2; l++) begin
            go        = write_valid_i[l] && !svc_vec[miss_line[l][5:0]] && !(l == 1 && wr_fire[0] && miss_line[0] == miss_line[1]);
            can       = (!wv_q[l] || write_response_ready_i[l]) && !rp_wlane_used[l];
            here      = hit_msh[l] < 0 && hit_way[l] >= 0 && hit_own[l];
            wr_flt[l] = go && write_bits_i[l].attributes != 0 && can;
            wr_hit[l] = go && write_bits_i[l].attributes == 0 && here && can && !dw;
            wr_mp[l]  = go && write_bits_i[l].attributes == 0 && !here && miss_grant[l];
            wr_way[l] = hit_way[l];
            dw        = dw || wr_hit[l];
            wr_fire[l] = wr_flt[l] || wr_hit[l] || wr_mp[l];
        end
        dw_wr = dw;
    end

    always_comb begin
        for (int l = 0; l < 2; l++) write_ready_o[l] = wr_fire[l];
    end

    // ========== Plan 8 : Atomic ==========
    // 29 is cbo.flush / clean / inval : write the line back and drop it
    always_comb begin
        at_conflict = svc_vec[miss_line[8][5:0]];
        for (int l = 0; l < 2; l++) if(wr_fire[l] && miss_line[l] == miss_line[8]) at_conflict = 1;
        at_room = (!av_q || atomic_response_ready_i) && !rp_av_used;
        at_way  = hit_way[8];
    end

    always_comb begin
        at_cbo  = 0;
        at_fail = 0;
        at_hit  = 0;
        at_mp   = 0;
        if(!atomic_valid_i || at_conflict) at_cbo = 0;
        else if(atomic_bits_i.op == 5'd29)
            at_cbo = at_room && (!inst_fire || inst_old == ST_I) && hit_msh[8] < 0 && find_wb(miss_line[8]) < 0 &&
                (at_way < 0 || (free_wb() >= 0 && data_hit[6]));
        else if(atomic_bits_i.op == 5'd3 && !at_resv)
            at_fail = at_room;
        else if(hit_msh[8] < 0 && at_way >= 0 && (at_ro(atomic_bits_i.op) || hit_own[8]))
            at_hit = at_room && data_hit[6] && (at_ro(atomic_bits_i.op) || !dw_wr);
        else
            at_mp = miss_grant[8];
        at_fire = at_cbo || at_fail || at_hit || at_mp;
    end

    always_comb begin
        atomic_ready_o = at_fire;
        at_res         = atomic_apply(chunk_of(data_value[6], atomic_bits_i.pa[5:4]), atomic_bits_i);
    end

    // ========== Plan 9 : Read ==========
    always_comb begin
        for (int r = 0; r < 4; r++) s1_adv[r] = s1v_q[r] && (!rv_q[r] || read_response_ready_i[r]) && !rp_lane_used[r];
    end

    always_comb begin
        logic go;
        logic can;
        logic here;
        for (int r = 0; r < 4; r++) begin
            go = read_head_valid[r] && !svc_vec[miss_line[2+r][5:0]] && !(at_fire && miss_line[8] == miss_line[2+r]);
            for (int l = 0; l < 2; l++) if(wr_fire[l] && miss_line[l] == miss_line[2+r]) go = 0;
            can          = !s1v_q[r] || s1_adv[r];
            here         = hit_msh[2+r] < 0 && hit_way[2+r] >= 0;
            rd_cancel[r] = go && rd_dead[r] && can;
            rd_flt[r]    = go && !rd_dead[r] && read_head[r].attributes != 0 && can;
            rd_hit[r]    = go && !rd_dead[r] && read_head[r].attributes == 0 && here && can && data_hit[r];
            rd_mp[r]     = go && !rd_dead[r] && read_head[r].attributes == 0 && !here && miss_grant[2+r];
            rd_way[r]    = hit_way[2+r];
            rd_fire[r]   = rd_cancel[r] || rd_flt[r] || rd_hit[r] || rd_mp[r];
        end
    end

    always_comb begin
        for (int r = 0; r < 4; r++) read_head_ready[r] = rd_fire[r];
    end

    // ========== Plan 10 : Load Miss / Prefetch ==========
    // last one, only takes a new MSHR. res : 0 try again, 1 wait for MSHR la_m, 2 line is here
    always_comb begin
        sl_conflict = svc_vec[miss_line[7][5:0]];
        for (int p = 0; p < 9; p++) if(mp_v[p] && miss_line[p] == miss_line[7]) sl_conflict = 1;
    end

    always_comb begin
        la_fire = la_v && hit_msh[7] < 0 && hit_way[7] < 0 && miss_grant[7] && miss_new[7] && !sl_conflict;
        pf_fire = pf_sel && miss_grant[7] && miss_new[7] && !sl_conflict;
        la_res  = 0;
        la_m    = 0;
        if(la_v && hit_msh[7] >= 0) begin
            la_res = 1;
            la_m   = 4'(hit_msh[7]);
        end
        else if(la_v && hit_way[7] >= 0) la_res = 2;
        else if(la_fire) begin
            la_res = 1;
            la_m   = miss_slot[7];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)   la_rr_q <= 0;
        else if(la_v) la_rr_q <= la_k + 2'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 4; k++) la_ack_q[k] <= 0;
        else
            for (int k = 0; k < 4; k++) la_ack_q[k] <= la_v && la_k == 2'(k);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 4; k++) begin
                la_res_q[k] <= 0;
                la_m_q[k]   <= 0;
            end
        else begin
            la_res_q[la_k] <= la_res;
            la_m_q[la_k]   <= la_m;
        end
    end

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            lalloc_ack_o[k]  = la_ack_q[k];
            lalloc_res_o[k]  = la_res_q[k];
            lalloc_mshr_o[k] = la_m_q[k];
        end
    end

    // ========== Miss Accepted ==========
    // [7] has no waiter, it is written by la_fire / pf_fire
    always_comb begin
        for (int p = 0; p < 9; p++) begin
            mp_v[p]    = 0;
            mp_msh[p]  = int'(miss_slot[p]);
            mp_new[p]  = miss_new[p];
            mp_uniq[p] = rq_uniq[p];
            mp_upg[p]  = rq_uniq[p] && hit_way[p] >= 0;
            mp_hart[p] = 0;
            mp_wt[p]   = '0;
        end
        for (int l = 0; l < 2; l++) begin
            mp_v[l]       = wr_mp[l];
            mp_hart[l]    = write_bits_i[l].id.arch.hart;
            mp_wt[l].wr   = 1;
            mp_wt[l].lane = 2'(l);
            mp_wt[l].wq   = write_bits_i[l];
        end
        for (int r = 0; r < 4; r++) begin
            mp_v[2+r]       = rd_mp[r];
            mp_hart[2+r]    = read_head[r].id.arch.hart;
            mp_wt[2+r].lane = 2'(r);
            mp_wt[2+r].rd   = read_head[r];
        end
        mp_v[6]              = vc_mp;
        mp_hart[6]           = vc_req.id.arch.hart;
        mp_wt[6].vec         = 1;
        mp_wt[6].vector_slot = vc_slot;
        mp_v[8]              = at_mp;
        mp_hart[8]           = atomic_bits_i.id.arch.hart;
        mp_wt[8].atm         = 1;
        mp_wt[8].at          = atomic_bits_i;
    end

    // ========== MSHR : Request ==========
    // write order in this part : load miss -> free -> vector -> line response -> install -> probe -> replay -> others
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) begin
                mline_q[m]   <= '0;
                morigin_q[m] <= 0;
            end
        else begin
            if(la_fire || pf_fire) begin
                mline_q[miss_slot[7]]   <= miss_line[7];
                morigin_q[miss_slot[7]] <= (la_fire)? lalloc_hart_i[la_k] : pf_hart_i;
            end
            if(mp_v[6] && mp_new[6]) begin
                mline_q[mp_msh[6][3:0]]   <= miss_line[6];
                morigin_q[mp_msh[6][3:0]] <= mp_hart[6];
            end
            for (int p = 0; p < 9; p++)
                if(p != 6 && mp_v[p] && mp_new[p]) begin
                    mline_q[mp_msh[p][3:0]]   <= miss_line[p];
                    morigin_q[mp_msh[p][3:0]] <= mp_hart[p];
                end
        end
    end

    // micro tag hash. Store prefetch has no hash
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) mhash_q[m] <= 0;
        else if(la_fire || pf_fire) mhash_q[miss_slot[7]] <= (la_fire)? lalloc_hash_i[la_k] : pf_hash_i;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) mhv_q[m] <= 0;
        else begin
            if(la_fire || pf_fire) mhv_q[miss_slot[7]] <= la_fire || pf_hv_i;
            if(reap_m >= 0)          mhv_q[reap_m[3:0]]  <= 0;
            if(rp_last)               mhv_q[rp_m[3:0]]    <= 0;
        end
    end

    // from a prefetch. A real load that joins makes it a normal miss
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) mpf_q[m] <= 0;
        else begin
            for (int m = 0; m < MSHRS; m++) if(ms_q[m] == M_FREE) mpf_q[m] <= 0;
            if(la_v && !la_fire && la_res == 1) mpf_q[la_m] <= 0;
            for (int r = 0; r < 4; r++) if(rd_mp[r] && !mp_new[2+r]) mpf_q[mp_msh[2+r][3:0]] <= 0;
            if(pf_fire) mpf_q[miss_slot[7]] <= 1;
        end
    end

    // ========== MSHR : State ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) ms_q[m] <= M_FREE;
        else begin
            if(la_fire || pf_fire)    ms_q[miss_slot[7]]   <= M_REQ;
            if(reap_m >= 0)             ms_q[reap_m[3:0]]    <= M_FREE;
            if(mp_v[6] && mp_new[6]) ms_q[mp_msh[6][3:0]] <= (mp_upg[6])? M_UREQ : M_REQ;
            // line response
            if(ack_kind == 2 && ack_drop)                                       ms_q[ack_m[3:0]] <= M_REQ;
            else if(ack_kind == 2)                                               ms_q[ack_m[3:0]] <= M_FILLED;
            else if(ack_kind == 3 && !ack_retry)                                ms_q[ack_m[3:0]] <= M_REPLAY;
            else if(ack_kind == 3 && ms_q[ack_m[3:0]] == M_UWAIT)             ms_q[ack_m[3:0]] <= M_UREQ;
            else if(ack_kind == 3)                                               ms_q[ack_m[3:0]] <= M_REQ;
            else if(ack_kind == 4)                                               ms_q[ack_m[3:0]] <= (ack_lost)? M_FILLED : M_REPLAY;
            if(inst_fire) ms_q[inst_m[3:0]] <= M_REPLAY;
            // replay
            if(rp_last)                                ms_q[rp_m[3:0]] <= M_FREE;
            else if(rp_fire && rp_act == RP_FETCH) ms_q[rp_m[3:0]] <= M_REQ;
            else if(rp_fire && rp_act == RP_UPG)   ms_q[rp_m[3:0]] <= M_UREQ;
            for (int p = 0; p < 9; p++) if(p != 6 && mp_v[p] && mp_new[p]) ms_q[mp_msh[p][3:0]] <= (mp_upg[p])? M_UREQ : M_REQ;
            // request goes to L2
            if(iss_go)      ms_q[iss_m[3:0]] <= (ms_q[iss_m[3:0]] == M_UREQ)? M_UWAIT : M_WAIT;
            else if(iss_la) ms_q[la_m]       <= M_WAIT;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) muniq_q[m] <= 0;
        else begin
            if(la_fire || pf_fire)                      muniq_q[miss_slot[7]]   <= !la_fire && !pf_hv_i;
            if(reap_m >= 0)                               muniq_q[reap_m[3:0]]    <= 0;
            if(mp_v[6] && (mp_new[6] || mp_uniq[6])) muniq_q[mp_msh[6][3:0]] <= mp_uniq[6];
            if(rp_last) muniq_q[rp_m[3:0]] <= 0;
            else if(rp_fire && rp_act == RP_FETCH)
                muniq_q[rp_m[3:0]] <= rp_wt.wr || (rp_wt.atm && !at_ro(rp_wt.at.op)) || (rp_wt.vec && vc_lookup.store) ||
                    muniq_q[rp_m[3:0]];
            for (int p = 0; p < 9; p++) if(p != 6 && mp_v[p] && (mp_new[p] || mp_uniq[p])) muniq_q[mp_msh[p][3:0]] <= mp_uniq[p];
        end
    end

    // invalidated on the way, drop the fill
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) minv_q[m] <= 0;
        else begin
            if(la_fire || pf_fire)          minv_q[miss_slot[7]]   <= 0;
            if(mp_v[6] && mp_new[6])       minv_q[mp_msh[6][3:0]] <= 0;
            if(ack_kind == 2 && ack_drop) minv_q[ack_m[3:0]]     <= 0;
            if(probe_fire && probe_kind == 0 && probe_inval && pb_msh[probe_lane[0:0]] >= 0 &&
               (ms_q[pb_msh[probe_lane[0:0]][3:0]] == M_REQ || ms_q[pb_msh[probe_lane[0:0]][3:0]] == M_WAIT) &&
               !(ack_kind == 2 && ack_m == pb_msh[probe_lane[0:0]]))
                minv_q[pb_msh[probe_lane[0:0]][3:0]] <= 1;
            for (int p = 0; p < 9; p++) if(p != 6 && mp_v[p] && mp_new[p]) minv_q[mp_msh[p][3:0]] <= 0;
        end
    end

    // upgrade on the way, but a probe took the shared copy
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) mlost_q[m] <= 0;
        else begin
            if(la_fire || pf_fire)          mlost_q[miss_slot[7]]   <= 0;
            if(mp_v[6] && mp_new[6])       mlost_q[mp_msh[6][3:0]] <= 0;
            if(ack_kind == 4 && ack_lost) mlost_q[ack_m[3:0]]     <= 0;
            if(probe_fire && probe_kind == 1 && probe_inval && pb_msh[probe_lane[0:0]] >= 0 &&
               (ms_q[pb_msh[probe_lane[0:0]][3:0]] == M_UREQ || ms_q[pb_msh[probe_lane[0:0]][3:0]] == M_UWAIT))
                mlost_q[pb_msh[probe_lane[0:0]][3:0]] <= 1;
            for (int p = 0; p < 9; p++) if(p != 6 && mp_v[p] && mp_new[p]) mlost_q[mp_msh[p][3:0]] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) mfault_q[m] <= 0;
        else begin
            if(la_fire || pf_fire)           mfault_q[miss_slot[7]]   <= 0;
            if(reap_m >= 0)                    mfault_q[reap_m[3:0]]    <= 0;
            if(mp_v[6] && mp_new[6])        mfault_q[mp_msh[6][3:0]] <= 0;
            if(ack_kind == 3 && !ack_retry) mfault_q[ack_m[3:0]]     <= 1;
            if(rp_last)                         mfault_q[rp_m[3:0]]      <= 0;
            for (int p = 0; p < 9; p++) if(p != 6 && mp_v[p] && mp_new[p]) mfault_q[mp_msh[p][3:0]] <= 0;
        end
    end

    // ========== MSHR : Waiter ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) mnw_q[m] <= 0;
        else begin
            if(la_fire || pf_fire) mnw_q[miss_slot[7]]   <= 0;
            if(mp_v[6])              mnw_q[mp_msh[6][3:0]] <= (mp_new[6])? 4'd1 : mnw_q[mp_msh[6][3:0]] + 4'd1;
            if(rp_last)               mnw_q[rp_m[3:0]]      <= 0;
            for (int p = 0; p < 9; p++)
                if(p != 6 && mp_v[p]) mnw_q[mp_msh[p][3:0]] <= (mp_new[p])? 4'd1 : mnw_q[mp_msh[p][3:0]] + 4'd1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) mrp_q[m] <= 0;
        else begin
            if(la_fire || pf_fire)    mrp_q[miss_slot[7]]   <= 0;
            if(reap_m >= 0)             mrp_q[reap_m[3:0]]    <= 0;
            if(mp_v[6] && mp_new[6]) mrp_q[mp_msh[6][3:0]] <= 0;
            if(rp_last)                  mrp_q[rp_m[3:0]]      <= 0;
            else if(rp_done)             mrp_q[rp_m[3:0]]      <= mrp_q[rp_m[3:0]] + 4'd1;
            for (int p = 0; p < 9; p++) if(p != 6 && mp_v[p] && mp_new[p]) mrp_q[mp_msh[p][3:0]] <= 0;
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            if(mp_v[6]) wt_q[mp_msh[6][3:0]][(mp_new[6])? 3'd0 : mnw_q[mp_msh[6][3:0]][2:0]] <= mp_wt[6];
            for (int p = 0; p < 9; p++)
                if(p != 6 && mp_v[p]) wt_q[mp_msh[p][3:0]][(mp_new[p])? 3'd0 : mnw_q[mp_msh[p][3:0]][2:0]] <= mp_wt[p];
        end
    end

    // ========== MSHR : Fill Data ==========
    always_ff @(posedge clk_i) begin
        if(rst_ni && ((ack_kind == 2 && !ack_drop) || (ack_kind == 4 && ack_lost))) mfd_q[ack_m[3:0]] <= ack_x.data;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) mfs_q[m] <= 0;
        else if(ack_kind == 2 && !ack_drop) mfs_q[ack_m[3:0]] <= ack_x.state;
        else if(ack_kind == 4 && ack_lost)  mfs_q[ack_m[3:0]] <= ST_UC;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int m = 0; m < MSHRS; m++) mway_q[m] <= 0;
        else begin
            if(ack_kind == 4 && !ack_lost) mway_q[ack_m[3:0]]  <= 4'(ack_way);
            if(inst_fire)                    mway_q[inst_m[3:0]] <= 4'(inst_vway);
        end
    end

    // ========== MSHR : Release ==========
    // loads that sleep on this MSHR can try again
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) rel_q <= '0;
        else begin
            rel_q <= '0;
            if(rp_last)                                        rel_q[rp_m[3:0]]   <= 1;
            if(reap_m >= 0)                                   rel_q[reap_m[3:0]] <= 1;
            if(inst_fire && mnw_q[inst_m[3:0]] == 0) rel_q[inst_m[3:0]] <= 1;
        end
    end

    always_comb begin
        mshr_release_o = rel_q;
        if(ff_pre) mshr_release_o[ack_m[3:0]] = 1;
    end

    // ========== Array : State / Tag ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < SETS; s++)
                for (int w = 0; w < WAYS; w++) st_q[s][w] <= ST_I;
        end
        else begin
            if(vc_hit && vc_req.store) st_q[miss_line[6][5:0]][vc_way[3:0]] <= ST_UD;
            if(ack_kind == 4 && !ack_lost)
                st_q[mline_q[ack_m[3:0]][5:0]][ack_way[3:0]] <=
                    (dirty(st_q[mline_q[ack_m[3:0]][5:0]][ack_way[3:0]]))? ST_UD : ST_UC;
            if(inst_fire)                                           st_q[inst_set][inst_vway[3:0]]        <= mfs_q[inst_m[3:0]];
            if(probe_fire && probe_st_v)                          st_q[probe_line[5:0]][probe_way[3:0]] <= probe_st;
            if(rp_fire && rp_act == RP_WRITE)                    st_q[rp_set][rp_way]                    <= ST_UD;
            if(rp_fire && rp_act == RP_ATOM && rp_at.wrote)    st_q[rp_set][rp_way]                    <= ST_UD;
            if(rp_fire && rp_act == RP_VEC && vc_lookup.store) st_q[rp_set][rp_way]                    <= ST_UD;
            for (int l = 0; l < 2; l++) if(wr_hit[l]) st_q[miss_line[l][5:0]][wr_way[l][3:0]] <= ST_UD;
            if(at_cbo && at_way >= 0)  st_q[miss_line[8][5:0]][at_way[3:0]] <= ST_I;
            if(at_hit && at_res.wrote) st_q[miss_line[8][5:0]][at_way[3:0]] <= ST_UD;
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni && inst_fire) tg_q[inst_set][inst_vway[3:0]] <= mline_q[inst_m[3:0]][49:6];
    end

    // ========== Array : PLRU ==========
    // first hit of a prefetched line also touches, or it leaves too early. It is the lowest priority
    always_comb begin
        logic done_;
        done_ = 0;
        for (int k = 0; k < 4; k++) begin
            pfc_go[k] = !done_ && pfc_v_q[k] && pfb_q[pfc_set_q[k]][pfc_way_q[k]];
            done_     = done_ || pfc_go[k];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < SETS; s++) plru_q[s] <= 0;
        else begin
            for (int k = 0; k < 4; k++) if(pfc_go[k]) plru_q[pfc_set_q[k]] <= plru_touch(plru_q[pfc_set_q[k]], int'(pfc_way_q[k]));
            if(vc_hit)    plru_q[miss_line[6][5:0]] <= plru_touch(plru_q[miss_line[6][5:0]], vc_way);
            if(inst_fire) plru_q[inst_set]          <= plru_touch(plru_q[inst_set], inst_vway);
            if(rp_fire && (rp_act == RP_READ || rp_act == RP_WRITE || rp_act == RP_ATOM || rp_act == RP_VEC))
                plru_q[rp_set] <= plru_touch(plru_q[rp_set], int'(rp_way));
            for (int l = 0; l < 2; l++) if(wr_hit[l]) plru_q[miss_line[l][5:0]] <= plru_touch(plru_q[miss_line[l][5:0]], wr_way[l]);
            for (int r = 0; r < 4; r++) if(rd_hit[r]) plru_q[miss_line[2+r][5:0]] <= plru_touch(plru_q[miss_line[2+r][5:0]], rd_way[r]);
            if(at_hit) plru_q[miss_line[8][5:0]] <= plru_touch(plru_q[miss_line[8][5:0]], at_way);
        end
    end

    // ========== Writeback Buffer ==========
    // from install (victim) or cbo.flush
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < WBN; i++) wbv_q[i] <= 0;
        else begin
            if(ack_kind == 1 && !ack_retry)    wbv_q[ack_x.tag[2:0]] <= 0;
            if(inst_fire && inst_old != ST_I) wbv_q[inst_wb[2:0]]   <= 1;
            if(at_cbo && at_way >= 0)          wbv_q[inst_wb[2:0]]   <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < WBN; i++) wbi_q[i] <= 0;
        else begin
            if(ack_kind == 1 && ack_retry)     wbi_q[ack_x.tag[2:0]] <= 0;
            if(inst_fire && inst_old != ST_I) wbi_q[inst_wb[2:0]]   <= 0;
            if(at_cbo && at_way >= 0)          wbi_q[inst_wb[2:0]]   <= 0;
            if(wbs_go)                            wbi_q[wbs_i[2:0]]     <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < WBN; i++) wbp_q[i] <= 0;
        else begin
            if(inst_fire && inst_old != ST_I)                          wbp_q[inst_wb[2:0]]   <= 0;
            if(probe_fire && probe_kind == 2 && probe_rsp.dirty) wbp_q[probe_idx[2:0]] <= 1;
            if(at_cbo && at_way >= 0)                                   wbp_q[inst_wb[2:0]]   <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int i = 0; i < WBN; i++) begin
                wbl_q[i] <= '0;
                wbd_q[i] <= 0;
            end
        else begin
            if(inst_fire && inst_old != ST_I) begin
                wbl_q[inst_wb[2:0]] <= {tg_q[inst_set][inst_vway[3:0]], inst_set};
                wbd_q[inst_wb[2:0]] <= dirty(inst_old);
            end
            if(at_cbo && at_way >= 0) begin
                wbl_q[inst_wb[2:0]] <= {tg_q[miss_line[8][5:0]][at_way[3:0]], miss_line[8][5:0]};
                wbd_q[inst_wb[2:0]] <= dirty(st_q[miss_line[8][5:0]][at_way[3:0]]);
            end
        end
    end

    always_ff @(posedge clk_i) begin
        if(rst_ni) begin
            if(inst_fire && inst_old != ST_I) wbdata_q[inst_wb[2:0]] <= (dirty(inst_old))? data_value[10] : 512'b0;
            if(at_cbo && at_way >= 0)          wbdata_q[inst_wb[2:0]] <= data_value[6];
        end
    end

    // ========== Line Request : Miss ==========
    // do not ask for a line that is still in the writeback buffer
    always_comb begin
        logic [3:0] m;
        iss_m = -1;
        for (int off = 0; off < MSHRS; off++) begin
            m = issue_rr_q + 4'(off);
            if(iss_m < 0 && (ms_q[m] == M_REQ || ms_q[m] == M_UREQ) && find_wb(mline_q[m]) < 0) iss_m = int'(m);
        end
        iss_go = (!lv_q[0] || line_ready_i[0]) && iss_m >= 0;
        iss_la = (!lv_q[0] || line_ready_i[0]) && iss_m < 0 && la_fire;
    end

    // no one waits -> the new load miss goes out in the same cycle
    always_comb begin
        iss_b        = '0;
        iss_b.client = 4'd0;
        if(iss_go) begin
            iss_b.tag         = 16'(iss_m);
            iss_b.pa          = {mline_q[iss_m[3:0]], 6'b0};
            iss_b.origin_hart = morigin_q[iss_m[3:0]];
            if(ms_q[iss_m[3:0]] == M_UREQ) iss_b.op = NEO_LINE_OP_UPGRADE;
            else if(muniq_q[iss_m[3:0]])    iss_b.op = NEO_LINE_OP_READ_UNIQUE;
            else                              iss_b.op = NEO_LINE_OP_READ_SHARED;
        end
        else begin
            iss_b.tag         = 16'(la_m);
            iss_b.pa          = {lalloc_line_i[la_k], 6'b0};
            iss_b.origin_hart = lalloc_hart_i[la_k];
            iss_b.op          = NEO_LINE_OP_READ_SHARED;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)     issue_rr_q <= 0;
        else if(iss_go) issue_rr_q <= 4'(iss_m + 1);
    end

    // ========== Line Request : Writeback ==========
    always_comb begin
        logic [2:0] i;
        wbs_i = -1;
        for (int off = 0; off < WBN; off++) begin
            i = wb_rr_q + 3'(off);
            if(wbs_i < 0 && wbv_q[i] && !wbi_q[i]) wbs_i = int'(i);
        end
        wbs_go = (!lv_q[1] || line_ready_i[1]) && wbs_i >= 0;
    end

    always_comb begin
        wbs_b        = '0;
        wbs_b.tag    = {1'b1, 12'b0, 3'(wbs_i)};
        wbs_b.client = 4'd0;
        wbs_b.pa     = {wbl_q[wbs_i[2:0]], 6'b0};
        wbs_b.op     = NEO_LINE_OP_EVICT;
        if(wbd_q[wbs_i[2:0]] && !wbp_q[wbs_i[2:0]]) begin
            wbs_b.op          = NEO_LINE_OP_WRITEBACK;
            wbs_b.data        = wbdata_q[wbs_i[2:0]];
            wbs_b.byte_enable = '1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)     wb_rr_q <= 0;
        else if(wbs_go) wb_rr_q <= 3'(wbs_i + 1);
    end

    // ----- output register -----
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            lv_q[0] <= 0;
            lv_q[1] <= 0;
        end
        else begin
            if(iss_go || iss_la)                  lv_q[0] <= 1;
            else if(lv_q[0] && line_ready_i[0]) lv_q[0] <= 0;
            if(wbs_go)                             lv_q[1] <= 1;
            else if(lv_q[1] && line_ready_i[1]) lv_q[1] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            lq_q[0] <= '0;
            lq_q[1] <= '0;
        end
        else begin
            if(iss_go || iss_la) lq_q[0] <= iss_b;
            if(wbs_go)            lq_q[1] <= wbs_b;
        end
    end

    // ========== Response : Read ==========
    // s1 = hit, then the response register. Replay writes the response register directly
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 4; r++) s1v_q[r] <= 0;
        else
            for (int r = 0; r < 4; r++) begin
                if(rd_fire[r] && !rd_mp[r]) s1v_q[r] <= 1;
                else if(s1_adv[r])           s1v_q[r] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 4; r++) s1_q[r] <= '0;
        else
            for (int r = 0; r < 4; r++) begin
                if(rd_cancel[r])   s1_q[r] <= read_rsp(read_head[r], '0, NEO_STATUS_CANCELED);
                else if(rd_flt[r]) s1_q[r] <= read_rsp(read_head[r], '0, NEO_STATUS_FAULT);
                else if(rd_hit[r]) s1_q[r] <= read_rsp(read_head[r], chunk_of(data_value[r], read_head[r].pa[5:4]), NEO_STATUS_OK);
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 4; r++) rv_q[r] <= 0;
        else
            for (int r = 0; r < 4; r++) begin
                if(s1_adv[r] || rp_lane_used[r])              rv_q[r] <= 1;
                else if(rv_q[r] && read_response_ready_i[r]) rv_q[r] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int r = 0; r < 4; r++) rr_q[r] <= '0;
        else
            for (int r = 0; r < 4; r++) begin
                if(rp_lane_used[r] && rp_act == RP_READ)
                    rr_q[r] <= read_rsp(rp_wt.rd, chunk_of(data_value[7], rp_wt.rd.pa[5:4]), NEO_STATUS_OK);
                else if(rp_lane_used[r] && rp_act == RP_RD_FAULT) rr_q[r] <= read_rsp(rp_wt.rd, '0, NEO_STATUS_FAULT);
                else if(rp_lane_used[r])                             rr_q[r] <= read_rsp(rp_wt.rd, '0, NEO_STATUS_CANCELED);
                else if(s1_adv[r])                                    rr_q[r] <= s1_q[r];
            end
    end

    // ========== Response : Write ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) wv_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++) begin
                if(wr_flt[l] || wr_hit[l] || rp_wlane_used[l]) wv_q[l] <= 1;
                else if(wv_q[l] && write_response_ready_i[l])  wv_q[l] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) wr_q[l] <= '0;
        else
            for (int l = 0; l < 2; l++) begin
                if(wr_flt[l])               wr_q[l] <= write_rsp(write_bits_i[l], NEO_STATUS_FAULT);
                else if(wr_hit[l])          wr_q[l] <= write_rsp(write_bits_i[l], NEO_STATUS_OK);
                else if(rp_wlane_used[l]) wr_q[l] <= write_rsp(rp_wt.wq, (rp_act == RP_WRITE) ? NEO_STATUS_OK : NEO_STATUS_FAULT);
            end
    end

    // ========== Response : Atomic ==========
    // SC : 0 success, 1 fail
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                     av_q <= 0;
        else if((at_fire && !at_mp) || rp_av_used) av_q <= 1;
        else if(av_q && atomic_response_ready_i)     av_q <= 0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                     aq_q <= '0;
        else if(at_cbo)                                aq_q <= atomic_rsp(atomic_bits_i, 64'd0, NEO_STATUS_OK);
        else if(at_fail)                               aq_q <= atomic_rsp(atomic_bits_i, 64'd1, NEO_STATUS_OK);
        else if(at_hit && at_res.retry)              aq_q <= atomic_rsp(atomic_bits_i, at_res.old, NEO_STATUS_RETRY);
        else if(at_hit)                                aq_q <= atomic_rsp(atomic_bits_i, at_res.old, NEO_STATUS_OK);
        else if(rp_av_used && rp_act == RP_AT_FAULT) aq_q <= atomic_rsp(rp_wt.at, 64'b0, NEO_STATUS_FAULT);
        else if(rp_av_used && rp_act == RP_SC_FAIL)  aq_q <= atomic_rsp(rp_wt.at, 64'd1, NEO_STATUS_OK);
        else if(rp_av_used && rp_at.retry)           aq_q <= atomic_rsp(rp_wt.at, rp_at.old, NEO_STATUS_RETRY);
        else if(rp_av_used)                            aq_q <= atomic_rsp(rp_wt.at, rp_at.old, NEO_STATUS_OK);
    end

    // ========== Response : Probe ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) pv_q[l] <= 0;
        else
            for (int l = 0; l < 2; l++) begin
                if(probe_ready_o[l])                              pv_q[l] <= 1;
                else if(pv_q[l] && probe_response_ready_i[l]) pv_q[l] <= 0;
            end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int l = 0; l < 2; l++) pq_q[l] <= '0;
        else
            for (int l = 0; l < 2; l++) if(probe_ready_o[l]) pq_q[l] <= probe_rsp;
    end

    // ----- output -----
    always_comb begin
        for (int r = 0; r < 4; r++) begin
            read_response_valid_o[r] = rv_q[r];
            read_response_bits_o[r]  = (rv_q[r])? rr_q[r] : '0;
        end
        for (int l = 0; l < 2; l++) begin
            write_response_valid_o[l] = wv_q[l];
            write_response_bits_o[l]  = (wv_q[l])? wr_q[l] : '0;
            line_valid_o[l]           = lv_q[l];
            line_bits_o[l]            = (lv_q[l])? lq_q[l] : '0;
            probe_response_valid_o[l] = pv_q[l];
            probe_response_bits_o[l]  = (pv_q[l])? pq_q[l] : '0;
        end
        atomic_response_valid_o = av_q;
        atomic_response_bits_o  = (av_q)? aq_q : '0;
    end

    // ========== LR Reservation ==========
    // lines that are written, evicted or invalidated now
    always_comb begin
        rc_v[0]    = wr_hit[0];
        rc_line[0] = miss_line[0];
        rc_v[1]    = wr_hit[1];
        rc_line[1] = miss_line[1];
        rc_v[2]    = rp_fire && rp_act == RP_WRITE;
        rc_line[2] = mline_q[rp_m[3:0]];
        rc_v[3]    = rp_fire && rp_act == RP_ATOM && !at_ro(rp_wt.at.op);
        rc_line[3] = mline_q[rp_m[3:0]];
        rc_v[4]    = (at_hit || at_cbo) && !at_ro(atomic_bits_i.op);
        rc_line[4] = miss_line[8];
        rc_v[5]    = inst_fire && inst_old != ST_I;
        rc_line[5] = {tg_q[inst_set][inst_vway[3:0]], inst_set};
        rc_v[6]    = probe_fire && probe_kind == 1 && probe_inval;
        rc_line[6] = probe_line;
        rc_v[7]    = vc_hit && vc_req.store;
        rc_line[7] = miss_line[6];
        rc_v[8]    = rp_fire && rp_act == RP_VEC && vc_lookup.store;
        rc_line[8] = mline_q[rp_m[3:0]];
    end

    // SC uses it up when it is done, not when it starts an upgrade. New LR is after the clear
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) resv_q[h] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++)
                for (int i = 0; i < 9; i++) if(rc_v[i] && resv_q[h] && resl_q[h] == rc_line[i]) resv_q[h] <= 0;
            if(at_fire && !at_mp && atomic_bits_i.op == 5'd3)          resv_q[atomic_bits_i.id.arch.hart] <= 0;
            if(rp_av_used && rp_wt.at.op == 5'd3)                       resv_q[rp_wt.at.id.arch.hart]      <= 0;
            if(at_hit && atomic_bits_i.op == 5'd2)                       resv_q[atomic_bits_i.id.arch.hart] <= 1;
            if(rp_fire && rp_act == RP_ATOM && rp_wt.at.op == 5'd2) resv_q[rp_wt.at.id.arch.hart]      <= 1;
            for (int h = 0; h < NEO_HARTS; h++) if(reservation_clear_i[h]) resv_q[h] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int h = 0; h < NEO_HARTS; h++) resl_q[h] <= '0;
        else begin
            if(at_hit && atomic_bits_i.op == 5'd2)                       resl_q[atomic_bits_i.id.arch.hart] <= miss_line[8];
            if(rp_fire && rp_act == RP_ATOM && rp_wt.at.op == 5'd2) resl_q[rp_wt.at.id.arch.hart]      <= mline_q[rp_m[3:0]];
        end
    end

    // ========== Fast Load : LS0 ==========
    // micro tag (8 bit hash) guesses the way. A fresh fill has the line before the bank does
    always_comb begin
        logic [31:0] hit_;
        for (int k = 0; k < 4; k++) begin
            hit_ = '0;
            for (int i = 0; i < WAYS; i++) hit_[i] = utv_q[load_set_i[k]][i] && ut_q[load_set_i[k]][i] == load_hash_i[k];
            lp_hit[k] = onehot_index32(first32(hit_));
            ffp[k]    = 0;
            for (int f = 0; f < FF_N; f++)
                if(ff_v_q[f] && ff_hv_q[f] && ff_line_q[f][5:0] == load_set_i[k] && ff_hash_q[f] == load_hash_i[k]) ffp[k] = 1;
        end
    end

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            lp_valid[k]         = load_valid_i[k] && lp_hit[k] >= 0 && !ffp[k] && init_done_o;
            lp_way[k]           = 4'((lp_hit[k] < 0)? 0 : lp_hit[k]);
            load_predicted_o[k] = lp_hit[k] >= 0 || ffp[k];
        end
    end

    always_comb begin
        for (int k = 0; k < 4; k++) load_grant_o[k] = lp_grant[k] || (load_valid_i[k] && ffp[k] && init_done_o);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 4; k++) begin
                lq_v_q[k]  <= 0;
                lq_bk_q[k] <= 0;
            end
        else
            for (int k = 0; k < 4; k++) begin
                lq_v_q[k]  <= load_grant_o[k];
                lq_bk_q[k] <= lp_grant[k];
            end
    end

    always_ff @(posedge clk_i) begin
        for (int k = 0; k < 4; k++) begin
            lq_set_q[k]   <= load_set_i[k];
            lq_way_q[k]   <= lp_way[k];
            lq_chunk_q[k] <= load_chunk_i[k];
        end
    end

    // ========== Fast Load : LS1 ==========
    // ----- fresh fill -----
    always_comb begin
        for (int k = 0; k < 4; k++) begin
            ff_hit1[k]  = 0;
            ff_chunk[k] = '0;
            for (int f = 0; f < FF_N; f++)
                if(lq_v_q[k] && ff_v_q[f] && ff_line_q[f] == load_line_i[k]) begin
                    ff_hit1[k]  = 1;
                    ff_chunk[k] = ff_data_q[f][128*int'(lq_chunk_q[k])+:128];
                end
        end
    end

    // ----- bank -----
    // a store writes the same chunk now -> use the new bytes. A fill writes the whole line -> may be another line, retry
    always_comb begin
        for (int k = 0; k < 4; k++) begin
            ld_idx[k] = {lq_way_q[k], lq_set_q[k]};
            wbyp[k]   = bk_eop_write && bk_eop_index == ld_idx[k] && bk_eop_be != '1;
            lpd[k]    = lp_data[k];
            for (int b = 0; b < 16; b++)
                if(wbyp[k] && bk_eop_be[16*int'(lq_chunk_q[k])+b]) lpd[k][b*8+:8] = bk_eop_wd[128*int'(lq_chunk_q[k])+b*8+:8];
            load_data_o[k] = (ff_hit1[k])? ff_chunk[k] : lpd[k];
        end
    end

    always_comb begin
        for (int k = 0; k < 4; k++) begin
            ld_msh[k]              = find_msh(load_line_i[k]);
            load_pending_o[k]      = ld_msh[k] >= 0 && !ff_hit1[k];
            load_pending_mshr_o[k] = 4'(ld_msh[k]);
            ld_here[k]             = lq_v_q[k] && lq_bk_q[k] && load_line_i[k][5:0] == lq_set_q[k] && !load_pending_o[k] &&
                st_q[lq_set_q[k]][lq_way_q[k]] != ST_I && tg_q[lq_set_q[k]][lq_way_q[k]] == load_line_i[k][49:6];
            ld_stale[k]            = !wbyp[k] && bk_eop_write && bk_eop_index == ld_idx[k] &&
                (bk_eop_be[16*int'(lq_chunk_q[k])+:16] & load_be_i[k]) != 0;
            load_hit_o[k]          = ff_hit1[k] || (ld_here[k] && !ld_stale[k]);
            load_retry_o[k]        = !ff_hit1[k] && ld_here[k] && ld_stale[k];
            load_pfhit_o[k]        = lq_bk_q[k] && !ff_hit1[k] && pfb_q[lq_set_q[k]][lq_way_q[k]];
        end
    end

    // ========== Micro Tag ==========
    // learns from a read hit, a replayed read, and an install (one cycle later)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) itr_v_q <= 0;
        else        itr_v_q <= inst_fire && mhv_q[inst_m[3:0]];
    end

    always_ff @(posedge clk_i) begin
        itr_set_q  <= inst_set;
        itr_way_q  <= 4'(inst_vway);
        itr_hash_q <= mhash_q[inst_m[3:0]];
    end

    always_comb begin
        for (int r = 0; r < 4; r++) begin
            tr_v[r]    = rd_hit[r] && read_head[r].tag[24];
            tr_set[r]  = read_head[r].pa[11:6];
            tr_way[r]  = 4'(rd_way[r]);
            tr_hash[r] = read_head[r].tag[23:16];
        end
        tr_v[4]    = rp_fire && rp_act == RP_READ && rp_wt.rd.tag[24];
        tr_set[4]  = rp_set;
        tr_way[4]  = rp_way;
        tr_hash[4] = rp_wt.rd.tag[23:16];
        tr_v[5]    = itr_v_q;
        tr_set[5]  = itr_set_q;
        tr_way[5]  = itr_way_q;
        tr_hash[5] = itr_hash_q;
    end

    // one hash can only be in one way of the set
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int s = 0; s < SETS; s++) utv_q[s] <= '0;
        else
            for (int t = 0; t < 6; t++)
                if(tr_v[t]) begin
                    for (int i = 0; i < WAYS; i++) if(ut_q[tr_set[t]][i] == tr_hash[t] && 4'(i) != tr_way[t]) utv_q[tr_set[t]][i] <= 0;
                    utv_q[tr_set[t]][tr_way[t]] <= 1;
                end
    end

    always_ff @(posedge clk_i) begin
        for (int t = 0; t < 6; t++) if(tr_v[t]) ut_q[tr_set[t]][tr_way[t]] <= tr_hash[t];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) utag_train_o <= 0;
        else        utag_train_o <= tr_v[0] || tr_v[1] || tr_v[2] || tr_v[3] || tr_v[4] || tr_v[5];
    end

    // ========== Prefetch ==========
    // needs free MSHRs, and not too many prefetches at the same time. Last 2 MSHRs do not count
    always_ff @(posedge clk_i or negedge rst_ni) begin
        int nfree;
        int npf;
        if(!rst_ni) pf_ok_q <= 0;
        else begin
            nfree = 0;
            npf   = 0;
            for (int m = 0; m < 14; m++) nfree += int'(ms_q[m] == M_FREE);
            for (int m = 0; m < MSHRS; m++) npf += int'(ms_q[m] != M_FREE && mpf_q[m]);
            pf_ok_q <= nfree > PF_RESERVE && npf < PF_MAX;
        end
    end

    // line came from a prefetch, until its first hit
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) begin
            for (int s = 0; s < SETS; s++)
                for (int w = 0; w < WAYS; w++) pfb_q[s][w] <= 0;
        end
        else begin
            for (int k = 0; k < 4; k++) if(pfc_v_q[k]) pfb_q[pfc_set_q[k]][pfc_way_q[k]] <= 0;
            if(inst_fire) pfb_q[inst_set][inst_vway[3:0]] <= mpf_q[inst_m[3:0]] && mnw_q[inst_m[3:0]] == 0 && mhv_q[inst_m[3:0]];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int k = 0; k < 4; k++) pfc_v_q[k] <= 0;
        else
            for (int k = 0; k < 4; k++) pfc_v_q[k] <= lq_v_q[k] && lq_bk_q[k] && !ff_hit1[k] && (load_hit_o[k] || load_retry_o[k]);
    end

    always_ff @(posedge clk_i) begin
        for (int k = 0; k < 4; k++)
            if(rst_ni) begin
                pfc_set_q[k] <= lq_set_q[k];
                pfc_way_q[k] <= lq_way_q[k];
            end
    end

    // ========== Fresh Fill ==========
    // copy of a fill that only loads wait for, so they do not wait for the install.
    // ff_pre : tell them already when the line is accepted (status is late, if it is bad they just sleep again)
    always_comb begin
        ff_pre  = ack_fire && ack_m >= 0 && ms_q[ack_m[3:0]] == M_WAIT && !minv_q[ack_m[3:0]] && !muniq_q[ack_m[3:0]] && ack_plain;
        ff_take = ack_kind == 2 && !minv_q[ack_m[3:0]] && !muniq_q[ack_m[3:0]] && ack_plain &&
            !(probe_fire && probe_line == mline_q[ack_m[3:0]]);
        ff_slot = int'(ff_rr_q);
        for (int f = FF_N - 1; f >= 0; f--) if(!ff_v_q[f]) ff_slot = f;
    end

    // ends with a probe, any write of this line, or 3 cycles after its install
    always_comb begin
        for (int f = 0; f < FF_N; f++) begin
            ff_in[f]   = ff_v_q[f] && !ff_inst_q[f] && inst_fire && mline_q[inst_m[3:0]] == ff_line_q[f];
            ff_kill[f] = (probe_fire && probe_line == ff_line_q[f]) || (at_fire && miss_line[8] == ff_line_q[f]) ||
                (wr_fire[0] && miss_line[0] == ff_line_q[f]) || (wr_fire[1] && miss_line[1] == ff_line_q[f]) ||
                (vc_fire && vc_req.store && miss_line[6] == ff_line_q[f]);
            if(ff_inst_q[f] && (ff_age_q[f] == 0 || (bk_write && bk_windex == ff_idx_q[f]) ||
               (inst_fire && {4'(inst_vway), inst_set} == ff_idx_q[f]))) ff_kill[f] = 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < FF_N; f++) ff_v_q[f] <= 0;
        else begin
            for (int f = 0; f < FF_N; f++) if(ff_v_q[f] && ff_kill[f]) ff_v_q[f] <= 0;
            if(ff_take) ff_v_q[ff_slot] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < FF_N; f++) begin
                ff_inst_q[f] <= 0;
                ff_age_q[f]  <= 0;
            end
        else begin
            for (int f = 0; f < FF_N; f++) begin
                if(ff_in[f]) begin
                    ff_inst_q[f] <= 1;
                    ff_age_q[f]  <= 2'd3;
                end
                else if(ff_v_q[f] && ff_inst_q[f] && ff_age_q[f] != 0) ff_age_q[f] <= ff_age_q[f] - 2'd1;
            end
            if(ff_take) begin
                ff_inst_q[ff_slot] <= 0;
                ff_age_q[ff_slot]  <= 0;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < FF_N; f++) ff_idx_q[f] <= '0;
        else
            for (int f = 0; f < FF_N; f++) if(ff_in[f]) ff_idx_q[f] <= {4'(inst_vway), inst_set};
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)
            for (int f = 0; f < FF_N; f++) begin
                ff_hv_q[f]   <= 0;
                ff_line_q[f] <= '0;
                ff_hash_q[f] <= '0;
            end
        else if(ff_take) begin
            ff_hv_q[ff_slot]   <= mhv_q[ack_m[3:0]];
            ff_line_q[ff_slot] <= mline_q[ack_m[3:0]];
            ff_hash_q[ff_slot] <= mhash_q[ack_m[3:0]];
        end
    end

    always_ff @(posedge clk_i) begin
        if(ff_take) ff_data_q[ff_slot] <= ack_x.data;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)                                    ff_rr_q <= 0;
        else if(ff_take && ff_slot == int'(ff_rr_q)) ff_rr_q <= !ff_rr_q;
    end

    // ========== Quiesce ==========
    always_comb begin
        blocked_h = vc_busy & ctrl_flush_valid_i;
        for (int r = 0; r < 4; r++) begin
            blocked_h |= read_queued_harts[r] & ctrl_flush_valid_i;
            if(s1v_q[r] && ctrl_flush_valid_i[s1_q[r].id.arch.hart]) blocked_h[s1_q[r].id.arch.hart] = 1;
            if(rv_q[r] && ctrl_flush_valid_i[rr_q[r].id.arch.hart])  blocked_h[rr_q[r].id.arch.hart] = 1;
        end
    end

    always_comb begin
        busy_h = vc_busy;
        for (int r = 0; r < 4; r++) begin
            busy_h |= read_queued_harts[r];
            if(s1v_q[r]) busy_h[s1_q[r].id.arch.hart] = 1;
            if(rv_q[r])  busy_h[rr_q[r].id.arch.hart] = 1;
        end
        for (int l = 0; l < 2; l++) if(wv_q[l]) busy_h[wr_q[l].id.arch.hart] = 1;
        if(av_q) busy_h[aq_q.id.arch.hart] = 1;
        for (int m = 0; m < MSHRS; m++) begin
            for (int w = 0; w < NW; w++)
                if(ms_q[m] != M_FREE && w < int'(mnw_q[m]) && w >= int'(mrp_q[m]) && !wt_q[m][w].vec) begin
                    if(wt_q[m][w].atm)     busy_h[wt_q[m][w].at.id.arch.hart] = 1;
                    else if(wt_q[m][w].wr) busy_h[wt_q[m][w].wq.id.arch.hart] = 1;
                    else                    busy_h[wt_q[m][w].rd.id.arch.hart] = 1;
                end
            // no waiter, but the fill is still coming
            if(ms_q[m] != M_FREE && (mhv_q[m] || mpf_q[m])) busy_h[morigin_q[m]] = 1;
        end
        for (int i = 0; i < WBN; i++) if(wbv_q[i]) busy_h = '1;
        for (int l = 0; l < 2; l++) if(lv_q[l] || pv_q[l]) busy_h = '1;
        if(data_busy) busy_h = '1;
        ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy_h;
    end

`ifndef SYNTHESIS
    function automatic logic [511:0] peek_line(input int set_, way_);
        return u_data.peek_line({4'(way_), 6'(set_)});
    endfunction
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_l1d_checks.svh"
`endif
`endif

endmodule
