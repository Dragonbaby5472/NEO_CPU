// =====================================================================
// File        : neo_rename.sv
// Author      : Neo Tsai
// Description : Rename, two stages, with one instruction buffer per hart in front.
//               Buffer : decode groups enter when the registered free space is
//                        enough. R1 reads up to 8 instructions per cycle from the
//                        buffer heads. What R1 does not take stays in the buffer.
//               R1     : lane 0 = first four of one hart, lane 1 = first four of
//                        the other hart, or the next four of the same hart when the
//                        other has nothing. Each lane takes the longest prefix that
//                        fits (ROB, tag, issue queue, history, memory token, vector
//                        ring), gives seq numbers, picks the cluster and issue
//                        port, and reads the RAT with bypass from R2 and lane 0.
//                        A lane stops after a serializing instruction.
//               R2     : publish from registers to ROB, history / RAT and pool, and
//                        send each uop to its issue queue (a store sends address
//                        part and data part).
//               No request / grant: ROB and pool give a window of free entries, R1
//               masks what it took last cycle.
//               Steering: a uop follows the cluster of its first GPR source. A
//               non-memory uop moves to the least loaded cluster when its own has
//               too many ready uops (QB, BAL). Clusters 0+1 and 2+3 are pairs
//               without bypass delay, so the partner is also ok. A uop that follows
//               its producer waits there when it is full.
//               Register copy takes the source mapping, no issue and no new tag.
//               Flush: R2 of the hart is canceled, the buffer is emptied.
// Interface   : decode groups x2 in; publish / map delta x2, issue ports x16 + FP
//               lanes x4, vector descriptors x4 out; ROB / pool windows, RAT image,
//               history credits, retire, flush, MDP training.
// Note        : load_stale_i 從 2026-12-17 起都是0,先留著
// =====================================================================
module neo_rename #(
    parameter int LOAD_CREDITS               = 64,   //loads in flight per hart
    parameter int STORE_CREDITS              = 32,
    // cluster is overloaded: ready uops >= QB and >= another cluster + BAL
    parameter int BAL                        = 3,
    parameter int QB                         = 4,
    // partner goes first when it has more than PAIR_MARGIN extra free entries
    parameter int PAIR_MARGIN                = 0,
    parameter int IB                         = 16    //instruction buffer entries per hart
) (
    // ========== Clock / Reset ==========
    input  logic                                         clk_i,
    input  logic                                         rst_ni,

    // ========== Control ==========
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiesce_req_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_quiescent_o,
    output logic                                         init_done_o,

    // ========== Flush ==========
    input  neo_contract_types_pkg::neo_flush_t           ctrl_flush_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_valid_i,
    output logic [neo_contract_types_pkg::NEO_HARTS-1:0] ctrl_flush_ack_o,

    // ========== Decode In / Publish Out ==========
    input  logic                                         decoded_valid_i[0:1],
    input  neo_contract_types_pkg::neo_decode_group_t    decoded_bits_i[0:1],
    output logic                                         decoded_ready_o[0:1],
    output logic                                         publish_valid_o[0:1],
    output neo_contract_types_pkg::neo_rename_publish_t  publish_bits_o[0:1],
    output logic                                         map_commit_valid_o[0:1],
    output neo_contract_types_pkg::neo_map_delta_t       map_commit_bits_o[0:1],
    output logic                                         vector_descriptor_valid_o[0:3],
    output neo_contract_types_pkg::neo_vec_descriptor_t  vector_descriptor_bits_o[0:3],
    input  logic                                         vector_descriptor_ready_i[0:3],
    // ========== Credits / Windows / RAT ==========
    input  neo_contract_types_pkg::neo_context_t         context_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_history_credit_t  history_credit_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic                                         retire_valid_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  neo_contract_types_pkg::neo_retire_t          retire_bits_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // retired stores still in the store queue, they also use STORE_CREDITS
    input  logic [5:0]                                   store_senior_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    input  logic [5:0]                                   load_stale_i[0:neo_contract_types_pkg::NEO_HARTS-1],     //now always 0
    input  neo_contract_types_pkg::neo_rob_slot_t        rob_window_i[0:31],
    input  neo_contract_types_pkg::neo_phys_ref_t        pool_window_i[0:143],
    output logic                                         pool_take_valid_o[0:143],
    output neo_contract_types_pkg::neo_phys_ref_t        pool_take_bits_o[0:143],
    input  neo_contract_types_pkg::neo_rat_image_t       image_i[0:neo_contract_types_pkg::NEO_HARTS-1],
    // next seq number after this cycle's R1 (flush fence = this - 1)
    output logic [31:0]                                  next_seq_o[0:neo_contract_types_pkg::NEO_HARTS-1],
    // ========== Issue ==========
    // port q*2+e goes to integer queue q = cluster*2 + slot, e = 0 is older. Plus four FP lanes.
    output logic                                         issue_valid_o[0:15],
    output neo_contract_types_pkg::neo_uop_t             issue_bits_o[0:15],
    input  logic [4:0]                                   issue_free_i[0:7],
    output logic                                         fp_issue_valid_o[0:3],
    output neo_contract_types_pkg::neo_uop_t             fp_issue_bits_o[0:3],
    input  logic [5:0]                                   fp_issue_free_i,
    // FP free entries per class {store data, FADD/MISC/DIV, FMA}, not connected = no limit
    input  logic [17:0]                                  fp_class_free_i
`ifndef SYNTHESIS
        = '1
`endif
    ,
    // ========== Steering Hints ==========
    // ready but not issued uops per integer queue
    input  logic [4:0]                                  issue_ready_i[0:7],
    // load pressure per cluster
    input  logic [6:0]                                  load_press_i[0:3]
`ifndef SYNTHESIS
        = '{default: 7'd0}
`endif
    ,
    input  logic                                         decoded_old_i[0:1],
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] admission_open_i,
    // hart is running (not asleep)
    input  logic [neo_contract_types_pkg::NEO_HARTS-1:0] hart_active_i,
    // GPR ready bits, 0 = still in flight
    input  logic [511:0]                                 gpr_ready_i,
    // ========== MDP Training ==========
    // kind 0 : memory order violation
    //      1 : predicted load, no forward (useless wait)
    //      2 : predicted load, forwarded
    //      3 : renamed / shadow load, right value
    //      4 : shadow load, wrong value
    //      5 : renamed load, wrong value
    //      6 : load without prediction had to wait for store data
    input  logic                                         mdp_train_valid_i,
    input  logic [2:0]                                   mdp_train_kind_i,
    input  logic [63:0]                                  mdp_train_load_pc_i,
    input  logic [63:0]                                  mdp_train_store_pc_i
);
    import neo_contract_types_pkg::*;
    import neo_rtl_pkg::*;

    // ========== Types ==========
    // a load / store token: taken at publish, given back at retire or squash
    localparam int MEM_TOKENS = LOAD_CREDITS + STORE_CREDITS;
    localparam int IBW = $clog2(IB);
    localparam int VQ = 8;             //vector descriptor ring size
    localparam int ENQ = 2;            //enqueue ports per integer queue
    localparam int NI = 8 * ENQ;       //integer issue ports
    localparam int NP = NI + 4;        //integer + FP issue ports
    localparam int SSIT_N = 256;
    typedef struct packed {
        logic         valid;
        logic         store;
        neo_arch_id_t id;
    } memory_token_t;
    typedef neo_rename_definitions_t definitions_t;
    // what one R2 lane took: hart and credits
    typedef struct packed {
        logic       valid;
        logic [1:0] hart;
        logic [5:0] scalar;
        logic [5:0] vector;
        logic [5:0] loads;
        logic [5:0] stores;
        logic [5:0] vectors;
    } stage_t;
    // youngest published store of a hart, while its base and data registers are still mapped
    typedef struct packed {
        logic          valid;
        neo_phys_ref_t base;
        neo_phys_ref_t data;
        logic [63:0]   imm;
        logic [1:0]    size;
    } store_pair_t;

    // ========== Memory Token ==========
    memory_token_t         memory_q[0:NEO_HARTS-1][0:MEM_TOKENS-1];
    memory_token_t         memory_d[0:NEO_HARTS-1][0:MEM_TOKENS-1];
    logic                  token_killed[0:NEO_HARTS-1][0:MEM_TOKENS-1];
    logic                  token_retired[0:NEO_HARTS-1][0:MEM_TOKENS-1];
    logic [MEM_TOKENS-1:0] token_free[0:NEO_HARTS-1];
    logic [MEM_TOKENS-1:0] killed_load[0:NEO_HARTS-1];
    logic [7:0]            token_request[0:NEO_HARTS-1];
    int                    request_rank[0:NEO_HARTS-1][0:7];
    int                    token_rank[0:NEO_HARTS-1][0:MEM_TOKENS-1];
    logic [6:0]            loads_q[0:NEO_HARTS-1];
    logic [6:0]            loads_d[0:NEO_HARTS-1];
    logic [6:0]            stores_q[0:NEO_HARTS-1];
    logic [6:0]            stores_d[0:NEO_HARTS-1];
    logic [6:0]            load_killed[0:NEO_HARTS-1];
    logic [6:0]            load_killed1_q[0:NEO_HARTS-1];   //killed loads still count for 2 cycles
    logic [6:0]            load_killed2_q[0:NEO_HARTS-1];
    logic [31:0]           seq_q[0:NEO_HARTS-1];
    logic [31:0]           seq_d[0:NEO_HARTS-1];
    logic                  barrier_q[0:NEO_HARTS-1];
    logic                  barrier_d[0:NEO_HARTS-1];
    logic                  barrier_set[0:NEO_HARTS-1];
    logic                  barrier_end[0:NEO_HARTS-1];
    neo_arch_id_t          barrier_id_q[0:NEO_HARTS-1];
    neo_arch_id_t          barrier_id_d[0:NEO_HARTS-1];

    // ========== Instruction Buffer ==========
    neo_decoded_t   ib_q[0:NEO_HARTS-1][0:IB-1];
    logic [IBW-1:0] ib_head_q[0:NEO_HARTS-1];
    logic [IBW:0]   ib_cnt_q[0:NEO_HARTS-1];
    int             ib_taken[0:NEO_HARTS-1];
    int             ib_put[0:NEO_HARTS-1];
    logic [IBW-1:0] ib_slot[0:1][0:3];                 //buffer entry of a new instruction
    logic [1:0]     ib_rr_q;
    logic           decode_same;                       //both decode groups are one hart
    int             decode_need[0:1];
    logic           accept[0:1];
    neo_decoded_t   inc[0:NEO_HARTS-1][0:7];           //enter the buffer at this edge
    int             vcnt[0:NEO_HARTS-1];               //in buffer + entering
    neo_decoded_t   head_window[0:NEO_HARTS-1][0:7];

    // ========== Lane Plan ==========
    logic [3:0]        has;                            //hart has instructions
    int                first_h;                        //hart of lane 0, -1 no
    int                second_h;                       //other hart with work, -1 no
    logic              one_hart8;                      //one hart uses both lanes
    logic [1:0]        lane_hart[0:1];
    logic [3:0]        lane_first[0:1];
    logic [2:0]        lane_count[0:1];
    logic              lane_valid[0:1];
    logic              lane_same;
    neo_decoded_t      lane_raw[0:1][0:3];
    neo_decode_group_t lane_group[0:1];

    // ========== R2 State ==========
    stage_t              stage_q[0:1];
    stage_t              stage_d[0:1];
    neo_rename_publish_t publication_q[0:1];
    neo_rename_publish_t publication_d[0:1];
    neo_map_delta_t      delta_q[0:1];
    neo_vec_descriptor_t vector_q[0:1][0:3];
    definitions_t        definition_q[0:1];
    definitions_t        definition_d[0:1];
    logic                publish[0:1];
    logic                publish_uop[0:1][0:3];        //published and no fault
    store_pair_t         spair_q[0:NEO_HARTS-1];
    store_pair_t         spair_d[0:NEO_HARTS-1];
    store_pair_t         pair_use[0:1][0:3];
    logic                pair_hit[0:1][0:3];
    neo_uop_t            r2_uop[0:1][0:3];
    // window slots R2 took: ROB (k*16+bank) and pool (see neo_phys_pool)
    logic                rob_took_q[0:31];
    logic                rob_took_d[0:31];
    logic [8:0]          rob_slot_q[0:31];
    logic [8:0]          rob_slot_d[0:31];
    logic                pool_took_q[0:143];
    logic                pool_took_d[0:143];
    logic                pool_lane_q[0:143];
    logic                pool_lane_d[0:143];
    neo_phys_ref_t       pool_ref_q[0:143];
    neo_phys_ref_t       pool_ref_d[0:143];

    // ========== Issue Route ==========
    // port q (0..15 integer, 16..19 FP) sends part (1 = store data) of uop pos of a lane.
    // issued_q: sent last cycle, the queue count does not have it yet
    logic       route_v_q[0:NP-1];
    logic       route_v_d[0:NP-1];
    logic       route_lane_q[0:NP-1];
    logic       route_lane_d[0:NP-1];
    logic [1:0] route_pos_q[0:NP-1];
    logic [1:0] route_pos_d[0:NP-1];
    logic       route_part_q[0:NP-1];
    logic       route_part_d[0:NP-1];
    logic       issued_q[0:NP-1];
    logic [1:0] route_cls_q[0:3];                      //FP class of the port
    logic [1:0] route_cls_d[0:3];
    logic [1:0] issued_cls_q[0:3];
    logic       port_v[0:NP-1];
    neo_uop_t   port_raw[0:NP-1];
    neo_uop_t   port_op[0:NP-1];

    // ========== Vector Ring ==========
    neo_vec_descriptor_t ring_q[0:VQ-1];
    neo_vec_descriptor_t ring_d[0:VQ-1];
    logic                ring_live_q[0:VQ-1];
    logic                ring_live_d[0:VQ-1];
    logic                ring_keep[0:VQ-1];            //live and not killed
    logic                ring_pop[0:VQ-1];
    logic [3:0]          ring_pops;
    logic                ring_push[0:1][0:3];
    logic [2:0]          ring_slot[0:1][0:3];
    logic [3:0]          ring_pushes;
    logic [2:0]          ring_head_q;
    logic [2:0]          ring_tail_q;
    logic [3:0]          ring_count_q;
    logic                vector_valid_q[0:3];
    logic                vector_valid_d[0:3];
    neo_vec_descriptor_t vector_output_q[0:3];
    neo_vec_descriptor_t vector_output_d[0:3];
    logic                out_hold[0:3];
    logic                out_load[0:3];
    logic [2:0]          out_sel[0:3];
    logic [NEO_HARTS-1:0] blocked;                     //flush waits a killed descriptor
    logic [NEO_HARTS-1:0] busy;

    // ========== R1 Resources ==========
    logic [31:0]       rob_free;
    logic [15:0]       tag_free[0:1][0:3];             //[GPR/FPR][cluster]
    logic [15:0]       vr_free;
    int                rob_count;
    int                vr_count;
    logic [4:0]        tag_count[0:1][0:3];
    int                rob_rank[0:7];                  //index of the n-th free one
    int                tag_rank[0:1][0:3][0:7];
    int                vr_rank[0:15];
    int                scalar_start[0:NEO_HARTS-1];
    int                vector_start[0:NEO_HARTS-1];
    logic [2:0]        packets_start[0:NEO_HARTS-1][0:1];
    int                loads_start[0:NEO_HARTS-1];
    int                stores_start[0:NEO_HARTS-1];
    int                ring_start;
    // issue queue room: free - (R2 + issue stage)
    logic [2:0]        iq_reserved[0:7];
    logic signed [5:0] iq_left[0:7];
    logic [4:0]        iq_room[0:7][0:3];              //room after u enqueues
    logic [7:0]        fp_reserved;
    logic signed [7:0] fp_left;
    logic signed [7:0] fpc_left[0:2];
    // cluster balance
    logic signed [6:0]    cfree[0:3];
    logic [5:0]           cready[0:3];
    logic [3:0]           lighter[0:3];
    logic [3:0]           cl_equal[0:3];
    logic [3:0]           overloaded;
    logic [1:0]           balanced[0:NEO_HARTS-1];     //least loaded cluster
    logic [NEO_HARTS-1:0] lone_hart;
    // FP load balance: clusters sorted by load pressure
    logic [1:0]        lrot_q;                         //tie rotate
    logic [3:0]        lpub_q[0:3];                    //loads sent last cycle
    logic [3:0]        lpub_d[0:3];
    logic [7:0]        lsc[0:3];
    logic [7:0]        lsc_min;
    logic [1:0]        lord[0:3];
    logic [3:0]        lnear;
    logic              partner_free[0:NEO_HARTS-1];
    logic [3:0]        amask[0:NEO_HARTS-1];           //clusters the hart may use
    logic [2:0]        nal[0:NEO_HARTS-1];
    logic [1:0]        alw[0:NEO_HARTS-1][0:3];        //same clusters, sorted

    // ========== R1 Lane ==========
    logic [3:0][3:0]   scalar_term[0:1];
    logic [3:0][3:0]   vector_term[0:1];
    logic [3:0]        load_mask[0:1];
    logic [3:0]        store_mask[0:1];
    logic [3:0]        vec_mask[0:1];
    logic [5:0]        scalar_prefix[0:1][0:4];        //sum of the first n uops
    logic [5:0]        vector_prefix[0:1][0:4];
    logic [2:0]        load_prefix[0:1][0:4];
    logic [2:0]        store_prefix[0:1][0:4];
    logic [2:0]        vec_prefix[0:1][0:4];
    int                base_scalar[0:1];               //left at lane start
    int                base_vector[0:1];
    int                base_loads[0:1];
    int                base_stores[0:1];
    int                base_ring[0:1];
    int                base_rob[0:1];
    int                base_vr[0:1];
    int                base_seq[0:1];
    logic              lane_wait[0:1];
    logic              live[0:1];
    logic              take_valid[0:1];
    logic [2:0]        take_count[0:1];
    neo_arch_id_t      lane_ids[0:1][0:3];
    neo_phys_ref_t     lane_dst[0:1][0:31];
    definitions_t      lane_definitions[0:1][0:7];
    neo_rename_publish_t prepared_publication[0:1];
    neo_map_delta_t      prepared_delta[0:1];
    neo_vec_descriptor_t prepared_vector[0:1][0:3];
    // why the lane stopped (only for probes): 0 issue queue, 1 ROB, 2 credits, 3 tag
    logic [3:0]        stop_why[0:1];

    // ========== R1 Uop ==========
    // decode of one uop
    neo_decoded_t      insn[0:1][0:3];
    logic              u_load[0:1][0:3];
    logic              u_store[0:1][0:3];
    logic              u_vec[0:1][0:3];
    logic              u_fpr[0:1][0:3];                //FPR destination
    logic              u_fp_load[0:1][0:3];
    logic              u_mem[0:1][0:3];
    logic              u_src0[0:1][0:3];               //reads a GPR (not x0)
    logic              u_src1[0:1][0:3];
    logic              u_move[0:1][0:3];               //register copy, no execute
    logic              u_move_src[0:1][0:3];
    logic              u_mr[0:1][0:3];                 //renamed load, takes the store data register
    logic              u_jal[0:1][0:3];
    logic              u_part0[0:1][0:3];
    logic              u_part1[0:1][0:3];              //store data part
    logic              u_part0_fp[0:1][0:3];
    logic              u_part1_fp[0:1][0:3];
    logic [1:0]        u_cls[0:1][0:3];                //FP class: 0 FMA, 1 ADD/MISC/DIV, 2 store data
    int                u_scalar[0:1][0:3];
    int                u_vector[0:1][0:3];
    // source: older uop of this cycle, else R2, else RAT
    logic [7:0]        source_match[0:1][0:3][0:1];
    logic [7:0]        source_writer[0:1][0:3][0:1];
    logic              source_publish[0:1][0:3][0:1];
    logic              source_inflight[0:1][0:3][0:1];
    neo_phys_ref_t     source_prior[0:1][0:3][0:1];
    neo_phys_ref_t     src_ref[0:1][0:3][0:1];
    logic [1:0]        src_cl[0:1][0:3][0:1];
    // steering
    logic [1:0]        producer[0:1][0:3];
    logic [1:0]        pref[0:1][0:3];
    logic [1:0]        sib_hit[0:1][0:3];
    logic              sib[0:1][0:3];                  //sibling load, use the other load unit
    logic [1:0]        sib_cl[0:1][0:3];
    logic [5:0]        room_c[0:1][0:3][0:3];
    logic [3:0]        tag_ok[0:1][0:3];
    logic [3:0]        eligible[0:1][0:3];
    logic              share[0:1][0:3];
    logic              stay[0:1][0:3];
    logic              partner_first[0:1][0:3];
    logic [1:0]        order_base[0:1][0:3];
    logic [1:0]        order[0:1][0:3][0:3];
    logic [3:0]        order_ok[0:1][0:3];
    logic              steer_v[0:1][0:3];
    logic [1:0]        steer[0:1][0:3];
    logic [3:0]        fpr_ok[0:1][0:3];
    logic              dst_v[0:1][0:3];
    logic [1:0]        dst_cl[0:1][0:3];
    // FP load cluster
    int                fpl_idx[0:1][0:3];
    logic              fpl_near[0:1][0:3];
    logic [1:0]        fpl_first[0:1][0:3];
    logic [1:0]        fpl_try[0:1][0:3][0:3];
    logic [3:0]        fpl_ok[0:1][0:3];
    logic [1:0]        fpl_cl[0:1][0:3];
    // route
    logic [1:0]        part0_cl[0:1][0:3];
    logic [1:0]        part1_cl[0:1][0:3];
    logic [2:0]        part0_q[0:1][0:3];
    logic [2:0]        part1_q[0:1][0:3];
    logic              part0_iq_ok[0:1][0:3];
    logic              part1_iq_ok[0:1][0:3];
    logic [1:0]        part1_used[0:1][0:3][0:7];
    logic              fp_ok[0:1][0:3];
    logic              part0_ok[0:1][0:3];
    logic              part1_ok[0:1][0:3];
    logic [4:0]        part0_port[0:1][0:3];
    logic [4:0]        part1_port[0:1][0:3];
    logic              routed[0:1][0:3];
    // take
    logic              packet_ok[0:1][0:3];
    logic              fit_rob[0:1][0:3];
    logic              fit_credit[0:1][0:3];
    logic              fit_tag[0:1][0:3];
    logic              fit[0:1][0:3];
    logic              go[0:1][0:3];
    logic              take[0:1][0:3];
    logic              new_tag[0:1][0:3];
    logic [7:0]        tag_slot[0:1][0:3];             //pool window slot of the new tag
    int                rob_pick[0:1][0:3];
    int                vr_pick[0:1][0:3][0:7];
    neo_phys_ref_t     dst_ref[0:1][0:3][0:7];
    logic [1:0]        made_cluster[0:7];
    neo_phys_ref_t     made_ref[0:7];

    // ========== R1 Chain ==========
    // [i] = before uop i (lane*4+n), [i+1] = after it
    logic [1:0]        iq_used_at[0:8][0:7];
    logic [2:0]        fp_used_at[0:8];
    logic [2:0]        fpc_used_at[0:8][0:2];
    logic [3:0]        tag_used_at[0:8][0:1][0:3];
    logic [3:0]        slot_pref_at[0:8];              //queue tried first, per cluster
    logic [1:0]        branch_rr_at[0:8][0:NEO_HARTS-1];
    logic [3:0]        fpb_k_at[0:8][0:NEO_HARTS-1];   //FP loads placed
    // base register and cluster of the last two loads (0 newest)
    logic              sb_v_at[0:8][0:NEO_HARTS-1][0:1];
    neo_phys_ref_t     sb_ref_at[0:8][0:NEO_HARTS-1][0:1];
    logic [1:0]        sb_cl_at[0:8][0:NEO_HARTS-1][0:1];
    logic              sb_new[0:1][0:3];
    logic [3:0]        slot_pref_q;
    logic [1:0]        branch_rr_q[0:NEO_HARTS-1];
    logic              sb_v_q[0:NEO_HARTS-1][0:1];
    neo_phys_ref_t     sb_ref_q[0:NEO_HARTS-1][0:1];
    logic [1:0]        sb_cl_q[0:NEO_HARTS-1][0:1];
    // registers used as a load/store base; the hint makes the queue pick the pointer step first
    logic [31:0]       ptrb_q[0:NEO_HARTS-1];
    logic [31:0]       ptrb_at[0:8][0:NEO_HARTS-1];
    logic              ptr_v[0:1][0:3];
    logic              ptr_imm[0:1][0:3];
    logic              ptr_reg[0:1][0:3];
    logic              ptr_step[0:1][0:3];
    logic              ptr_mem[0:1][0:3];
    logic              ptr_keep[0:1][0:3];
    logic              ptr_clear[0:1][0:3];
    logic              ptr_r1[0:1][0:3];

    // ========== Store Set (MDP) ==========
    // SSIT: pc -> {ctr, set id}, ctr 0 = no set. LFST: last store number (ssn) of a set, per hart.
    // A load of a set waits for the youngest older store of the set. A store carries the one before it,
    // so waiting for the last store also waits for the older ones.
    // Flush does not repair LFST: a stale ssn is checked by the load unit.
    logic [1:0]    ssit_ctr_q[0:SSIT_N-1];
    logic [4:0]    ssit_id_q[0:SSIT_N-1];
    logic          ssit_fw_q[0:SSIT_N-1];              //joined by a forward wait, weak member
    logic [1:0]    ssit_mr_q[0:SSIT_N-1];              //memory renaming state, 3 = rename
    logic          ssit_mrx_q[0:SSIT_N-1];             //wrong value before, no more rename
    logic          lfst_v_q[0:NEO_HARTS-1][0:31];
    logic [5:0]    lfst_ssn_q[0:NEO_HARTS-1][0:31];
    logic          lfst_dv_q[0:NEO_HARTS-1][0:31];     //store data register can be used
    neo_phys_ref_t lfst_dref_q[0:NEO_HARTS-1][0:31];
    logic [1:0]    lfst_dsz_q[0:NEO_HARTS-1][0:31];
    logic [15:0]   lfst_seq_q[0:NEO_HARTS-1][0:31];
    logic [5:0]    ssn_q[0:NEO_HARTS-1];
    logic [5:0]    ssn_taken[0:NEO_HARTS-1];
    logic [5:0]    mdp_dec_q;                          //useless wait counts down only every 64th
    logic [3:0]    mr_div_q;                           //start shadow only every 16th
    logic [15:0]   retired_q[0:NEO_HARTS-1];
    logic          retired_v_q[0:NEO_HARTS-1];
    logic [4:0]    mr_sweep_q[0:NEO_HARTS-1];
    // R1 lookup
    logic [7:0]    mdp_ix_r1[0:1][0:3];
    logic [4:0]    mdp_id_r1[0:1][0:3];
    logic          mdp_set_r1[0:1][0:3];
    logic          mdp_st_r1[0:1][0:3];
    logic          mdp_member[0:1][0:3];               //store in a set
    logic [5:0]    mdp_own_r1[0:1][0:3];               //store number of this uop
    logic          mdp_need[0:1][0:3];
    logic [5:0]    lfst_ssn[0:1][0:3];
    logic          lfst_reuse[0:1][0:3];
    logic          lfst_hit[0:1][0:3];
    logic          near_hit[0:1][0:3];                 //older store of the set in this cycle
    logic [5:0]    near_ssn[0:1][0:3];
    logic [5:0]    dep_ssn[0:1][0:3];
    logic          mdp_wait_r1[0:1][0:3];
    logic [5:0]    mdp_ssn_r1[0:1][0:3];
    logic [5:0]    mdp_prev_r1[0:1][0:3];
    // memory renaming: two LFST data read ports per lane
    logic          mr_int_load[0:1][0:3];
    logic          mr_el_r1[0:1][0:3];
    logic          mr_port_v[0:1][0:1];
    logic [1:0]    mr_port_lane[0:1][0:1];
    logic [4:0]    mr_port_id[0:1][0:1];
    logic          mr_rd_dv[0:1][0:1];
    neo_phys_ref_t mr_rd_dref[0:1][0:1];
    logic [1:0]    mr_rd_dsz[0:1][0:1];
    logic [15:0]   mr_rd_seq[0:1][0:1];
    logic          mr_mine[0:1][0:3];
    logic          mr_k[0:1][0:3];
    logic          mr_size_ok[0:1][0:3];
    logic          mr_alive[0:1][0:3];
    logic          mr_hit[0:1][0:3];
    logic [1:0]    mdp_mr_r1[0:1][0:3];
    neo_phys_ref_t mdp_dref_r1[0:1][0:3];
    // LFST write
    logic          st_take[0:1][0:3];
    logic          st_write[0:1][0:3];
    neo_phys_ref_t st_data[0:1][0:3];
    logic          st_data_ok[0:1][0:3];
    // training
    logic          tr_violation;
    logic          tr_useless;
    logic          tr_forward;
    logic          tr_mr_good;
    logic          tr_mr_stop;
    logic          tr_mr_wrong;
    logic          tr_join;
    logic [7:0]    tr_li;                              //SSIT index of the load
    logic [7:0]    tr_si;                              //SSIT index of the store
    logic          tr_lv;
    logic          tr_sv;
    logic [4:0]    tr_hash;
    logic [4:0]    tr_id;
    logic          tr_up;
    logic          tr_down;
    logic          tr_shadow;

    // ========== Functions ==========
    function automatic logic [7:0] ssit_index(input logic [63:0] pc); //pc hash
        return pc[8:1] ^ pc[16:9];
    endfunction

    // 16-bit seq compare (distance is always small)
    function automatic logic younger16(input logic [15:0] a, b);
        logic [15:0] d;
        d = a - b;
        return d != 0 && !d[15];
    endfunction

    function automatic logic killed16(input logic [15:0] seq, input neo_flush_t f);
        return (younger16(seq, f.cut_seq[15:0]) || (f.kill_equal && seq == f.cut_seq[15:0])) &&
            !(f.fence_valid && younger16(seq, f.fence_seq[15:0]));
    endfunction

    function automatic logic same_ref(input neo_phys_ref_t a, input neo_phys_ref_t b);
        return a.valid && b.valid && a.file == b.file && a.index == b.index && a.version == b.version;
    endfunction

    // index of the n-th (from 0) set bit, -1 if no
    function automatic int ranked_index(input logic [31:0] mask, input int rank_);
        logic [31:0] onehot_;
        logic [4:0]  index_;
        onehot_ = rank32(mask, rank_);
        index_  = '0;
        for (int i = 0; i < 32; i++) index_ |= 5'(i) & {5{onehot_[i]}};
        return (|onehot_)? int'(index_) : -1;
    endfunction

    // keep only the highest set bit (= the youngest)
    function automatic logic [7:0] last8(input logic [7:0] hit);
        logic [7:0] prefix_;
        prefix_ = hit;
        prefix_ |= prefix_ >> 1;
        prefix_ |= prefix_ >> 2;
        prefix_ |= prefix_ >> 4;
        return hit & ~(prefix_ >> 1);
    endfunction

    // mapping before this cycle: R2 first, else RAT
    function automatic neo_phys_ref_t prior_ref(input logic [1:0] h, input logic [4:0] l,
                                                output logic publishing);
        neo_phys_ref_t r;
        logic [7:0]    hit;
        logic [7:0]    winner;
        for (int a = 0; a < 2; a++)
            for (int n = 0; n < 4; n++)
                hit[a*4+n] = publish[a] && stage_q[a].hart == h &&
                    definition_q[a].file[n] == NEO_REGFILE_GPR && definition_q[a].count[n] != 0 &&
                    definition_q[a].logical[n] == l;
        winner     = last8(hit);
        publishing = |hit;
        r          = image_i[h].refs[l] & {$bits(neo_phys_ref_t){!publishing}};
        for (int a = 0; a < 2; a++)
            for (int n = 0; n < 4; n++)
                r |= definition_q[a].refs[n*8] & {$bits(neo_phys_ref_t){winner[a*4+n]}};
        return r;
    endfunction

    // store pair seen by R2 uop number upto_ (8 = after all)
    function automatic store_pair_t pairing_prefix(input int h, upto_);
        store_pair_t candidate_[0:8], result_;
        logic [8:0] hit_;
        logic [8:0] prefix_;
        logic [8:0] selected_;
        hit_          = '0;
        hit_[0]       = 1;
        candidate_[0] = (ctrl_flush_valid_i[h])? store_pair_t'('0) : spair_q[h];
        for (int c = 1; c <= 8; c++) begin
            neo_uop_t u;
            int p, n;
            p       = (c-1)/4;
            n       = (c-1)%4;
            u       = publication_q[p].uops[n];
            hit_[c] = c <= upto_ && publish[p] && n < int'(publication_q[p].count) &&
                !publication_q[p].fault[n].valid && u.id.arch.hart == 2'(h) && u.fu == NEO_FU_STA;
            candidate_[c].valid = u.src[1].valid && u.src[1].file == NEO_REGFILE_GPR;
            candidate_[c].base  = u.src[0];
            candidate_[c].data  = u.src[1];
            candidate_[c].imm   = u.imm;
            candidate_[c].size  = u.mem_size[1:0];
        end
        // a younger uop writes base or data again (or is AMO / vector): the store is not usable
        for (int c = 0; c <= 8; c++) begin
            logic [7:0] invalidate_;
            for (int k = 0; k < 8; k++) begin
                neo_uop_t      u;
                neo_phys_ref_t old_;
                int p, n;
                p              = k/4;
                n              = k%4;
                u              = publication_q[p].uops[n];
                old_           = publication_q[p].old_dst[n*8];
                invalidate_[k] = k < upto_ && (c == 0 || k >= c-1) &&
                    publish[p] && n < int'(publication_q[p].count) && u.id.arch.hart == 2'(h) &&
                    ((!publication_q[p].fault[n].valid && (u.fu inside {NEO_FU_AMO,NEO_FU_VEC})) ||
                     (old_.valid && (same_ref(old_,candidate_[c].base) || same_ref(old_,candidate_[c].data))));
            end
            candidate_[c].valid &= !(|invalidate_);
        end
        prefix_ = hit_;
        for (int level_ = 0; level_ < 4; level_++) prefix_ |= prefix_ >> (1 << level_);
        selected_ = hit_ & ~(prefix_ >> 1);
        result_   = '0;
        for (int c = 0; c <= 8; c++) result_ |= candidate_[c] & {$bits(store_pair_t){selected_[c]}};
        return result_;
    endfunction

    // vector instruction: legal and register count, both from the vector plan
    function automatic neo_vector_plan_pkg::plan_t vector_plan(input neo_decoded_t d, input neo_context_t ctx);
        neo_vec_descriptor_t vd;
        vd              = '0;
        vd.op.insn      = d.insn;
        vd.ctx          = ctx;
        vd.op.dst.valid = d.dst_count != 0;
        vd.op.dst.file  = d.dst_file;
        return neo_vector_plan_pkg::plan(vd);
    endfunction

    // turn an instruction that is not legal here into a fault
    function automatic neo_decoded_t sanitize(input neo_decoded_t original, input neo_context_t ctx);
        neo_decoded_t d;
        neo_vector_plan_pkg::plan_t pl;
        logic fs_off, vs_off, vec, vec_fp, hlsv, hlsv_virtual, bad;
        d            = original;
        pl           = vector_plan(d, ctx);
        fs_off       = ctx.status[14:13] == 2'b00 || (ctx.virtualized && ctx.vsstatus[14:13] == 2'b00);
        vs_off       = ctx.status[10:9] == 2'b00 || (ctx.virtualized && ctx.vsstatus[10:9] == 2'b00);
        vec          = d.fu == NEO_FU_VEC && !d.fault.valid;
        vec_fp       = d.insn[6:0] == 7'h57 && d.insn[14:12] inside {3'd1, 3'd5};
        hlsv         = is_hlsv(d.insn) && !d.fault.valid;
        hlsv_virtual = hlsv && ctx.virtualized && ctx.priv != 2'd3; //HLV / HSV with V=1
        bad          = vec && (vs_off || !pl.legal || (vec_fp && fs_off));
        if(vec && !bad && d.dst_file == NEO_REGFILE_VR && d.dst_count != 0) d.dst_count = 4'(pl.words);
        if(d.dst_count > 8) bad = 1;
        if(d.dst_count != 0 && d.dst_file == NEO_REGFILE_SPECIAL) bad = 1;
        if(d.dst_count > 1 && d.dst_file != NEO_REGFILE_VR) bad = 1;
        if(d.dst_count != 0 && int'(d.arch_dst) + int'(d.dst_count) > 32) bad = 1;
        for (int s = 0; s < 4; s++) if(d.src_used[s] && d.src_file[s] == NEO_REGFILE_SPECIAL) bad = 1;
        if(is_fp_insn(d.insn) && fs_off) bad = 1;
        if(hlsv && !hlsv_virtual && ctx.priv == 2'd0 && !ctx.hstatus[8]) bad = 1;
        if(!d.fault.valid && (hlsv_virtual || bad)) begin
            d.fault       = '0;
            d.fault.valid = 1;
            d.fault.cause = (hlsv_virtual)? 64'd22 : 64'd2;
            d.fault.tval  = {32'b0, d.insn};
        end
        if(d.fault.valid) d.src_used = 0;
        if(d.fault.valid || (d.dst_file == NEO_REGFILE_GPR && d.arch_dst == 0)) d.dst_count = 0;
        return d;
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
        .blocked_i     (blocked),
        .ack_o         (ctrl_flush_ack_o)
    );

    // the hart still has something in rename
    always_comb begin
        busy = '0;
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(barrier_q[h] || ib_cnt_q[h] != 0) busy[h] = 1;
            for (int p = 0; p < 2; p++) if(stage_q[p].valid && stage_q[p].hart == 2'(h)) busy[h] = 1;
            for (int p = 0; p < 2; p++) if(decoded_valid_i[p] && decoded_bits_i[p].hart == 2'(h)) busy[h] = 1;
            for (int e = 0; e < VQ; e++) if(ring_live_q[e] && ring_q[e].op.id.arch.hart == 2'(h)) busy[h] = 1;
            for (int p = 0; p < 4; p++) if(vector_valid_q[p] && vector_output_q[p].op.id.arch.hart == 2'(h)) busy[h] = 1;
        end
    end

    always_comb ctrl_quiescent_o = ctrl_quiesce_req_i & ~busy;

    // =====================================================================
    // R2 : publish from registers
    // =====================================================================
    // a flush of the hart cancels the whole group
    always_comb
        for (int p = 0; p < 2; p++)
            publish[p] = stage_q[p].valid && !killed(publication_q[p].uops[0].id.arch, ctrl_flush_i[stage_q[p].hart],
                ctrl_flush_valid_i[stage_q[p].hart]);

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                publish_uop[p][n] = publish[p] && n < int'(publication_q[p].count) && !publication_q[p].fault[n].valid;

    always_comb for (int p = 0; p < 2; p++) publish_valid_o[p] = publish[p];
    always_comb for (int p = 0; p < 2; p++) publish_bits_o[p] = (publish[p])? publication_q[p] : '0;
    always_comb for (int p = 0; p < 2; p++) map_commit_valid_o[p] = publish[p];
    always_comb for (int p = 0; p < 2; p++) map_commit_bits_o[p] = (publish[p])? delta_q[p] : '0;
    always_comb for (int k = 0; k < 144; k++) pool_take_valid_o[k] = pool_took_q[k] && publish[pool_lane_q[k]];
    always_comb for (int k = 0; k < 144; k++) pool_take_bits_o[k] = (pool_take_valid_o[k])? pool_ref_q[k] : '0;

    // ========== Store Pair ==========
    // load with same base, offset and size as the last store: give it the store data register as src[1],
    // then it issues with the store data and forwards at once. Only a wakeup hint.
    always_comb for (int h = 0; h < NEO_HARTS; h++) spair_d[h] = pairing_prefix(h, 8);

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                pair_use[p][n] = pairing_prefix(int'(publication_q[p].uops[n].id.arch.hart), p*4+n);

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                neo_uop_t u;
                u              = publication_q[p].uops[n];
                pair_hit[p][n] = publish_uop[p][n] && u.fu == NEO_FU_LOAD && pair_use[p][n].valid &&
                    u.dst.valid && u.dst.file == NEO_REGFILE_GPR && same_ref(u.src[0], pair_use[p][n].base) &&
                    u.imm == pair_use[p][n].imm && u.mem_size[1:0] == pair_use[p][n].size && is_zero(u.src[1]);
            end

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                r2_uop[p][n] = publication_q[p].uops[n];
                if(pair_hit[p][n]) r2_uop[p][n].src[1] = pair_use[p][n].data;
            end

    // ========== Issue Port ==========
    always_comb for (int q = 0; q < NP; q++) port_v[q] = route_v_q[q] && publish[route_lane_q[q]];
    always_comb for (int q = 0; q < NP; q++) port_raw[q] = (port_v[q])? r2_uop[route_lane_q[q]][route_pos_q[q]] : '0;

    // a store issues two parts: address (src0) and data (src1)
    always_comb
        for (int q = 0; q < NP; q++) begin
            port_op[q] = port_raw[q];
            if(port_v[q] && port_raw[q].fu == NEO_FU_STA) begin
                port_op[q].id.part      = 16'(route_part_q[q]);
                port_op[q].memory_role  = (route_part_q[q])? 2'd2 : 2'd1;
                port_op[q].memory_chunk = 0;
                port_op[q].last_part    = route_part_q[q];
                port_op[q].dst          = '0;
                if(route_part_q[q]) port_op[q].fu = NEO_FU_STD;
                if(route_part_q[q]) port_op[q].src[0] = '0;
                else port_op[q].src[1] = '0;
            end
        end

    always_comb for (int q = 0; q < NI; q++) issue_valid_o[q] = port_v[q];
    always_comb for (int q = 0; q < NI; q++) issue_bits_o[q] = port_op[q];
    always_comb for (int q = 0; q < 4; q++) fp_issue_valid_o[q] = port_v[NI+q];
    always_comb for (int q = 0; q < 4; q++) fp_issue_bits_o[q] = port_op[NI+q];

    // ========== Memory Token ==========
    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int t = 0; t < MEM_TOKENS; t++)
                token_killed[h][t] = killed(memory_q[h][t].id, ctrl_flush_i[h], ctrl_flush_valid_i[h]);

    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int t = 0; t < MEM_TOKENS; t++) begin
                logic [7:0] match_;
                for (int r = 0; r < 8; r++)
                    match_[r] = retire_valid_i[h] && r < int'(retire_bits_i[h].count) &&
                        retire_bits_i[h].id[r] == memory_q[h][t].id;
                token_retired[h][t] = |match_;
            end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int t = 0; t < MEM_TOKENS; t++)
                token_free[h][t] = !memory_q[h][t].valid || token_killed[h][t] || token_retired[h][t];

    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int t = 0; t < MEM_TOKENS; t++)
                killed_load[h][t] = token_killed[h][t] && memory_q[h][t].valid && !memory_q[h][t].store;

    always_comb for (int h = 0; h < NEO_HARTS; h++) load_killed[h] = 7'($countones(killed_load[h]));

    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++)
                    token_request[h][p*4+n] = publish_uop[p][n] && publication_q[p].uops[n].id.arch.hart == 2'(h) &&
                        (publication_q[p].uops[n].fu inside {NEO_FU_LOAD, NEO_FU_STA});

    // the k-th request takes the k-th free token
    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int k = 0; k < 8; k++)
                request_rank[h][k] = int'(popcount32({24'b0, token_request[h] & (8'hff >> (8-k))}));

    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int t = 0; t < MEM_TOKENS; t++)
                token_rank[h][t] = $countones(token_free[h] & ({MEM_TOKENS{1'b1}} >> (MEM_TOKENS-t)));

    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int t = 0; t < MEM_TOKENS; t++) begin
                memory_d[h][t]       = memory_q[h][t];
                memory_d[h][t].valid = !token_free[h][t];
                for (int k = 0; k < 8; k++)
                    if(token_free[h][t] && token_request[h][k] && token_rank[h][t] == request_rank[h][k]) begin
                        memory_d[h][t].valid = 1;
                        memory_d[h][t].store = publication_q[k/4].uops[k%4].fu == NEO_FU_STA;
                        memory_d[h][t].id    = publication_q[k/4].uops[k%4].id.arch;
                    end
            end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            loads_d[h] = 0;
            for (int t = 0; t < MEM_TOKENS; t++)
                if(memory_d[h][t].valid && !memory_d[h][t].store) loads_d[h] = loads_d[h] + 7'd1;
        end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            stores_d[h] = 0;
            for (int t = 0; t < MEM_TOKENS; t++)
                if(memory_d[h][t].valid && memory_d[h][t].store) stores_d[h] = stores_d[h] + 7'd1;
        end

    // ========== Barrier ==========
    // after a serializing instruction the hart stops until it retires
    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            barrier_end[h] = killed(barrier_id_q[h], ctrl_flush_i[h], ctrl_flush_valid_i[h]);
            for (int n = 0; n < 8; n++)
                if(retire_valid_i[h] && n < int'(retire_bits_i[h].count) &&
                   retire_bits_i[h].id[n] == barrier_id_q[h]) barrier_end[h] = 1;
        end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            barrier_set[h] = 0;
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++)
                    if(take[p][n] && insn[p][n].serializing && lane_hart[p] == 2'(h)) barrier_set[h] = 1;
        end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            if(barrier_set[h]) barrier_d[h] = 1;
            else if(barrier_end[h]) barrier_d[h] = 0;
            else barrier_d[h] = barrier_q[h];
        end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            barrier_id_d[h] = barrier_id_q[h];
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++)
                    if(take[p][n] && insn[p][n].serializing && lane_hart[p] == 2'(h)) barrier_id_d[h] = lane_ids[p][n];
        end

    // =====================================================================
    // R1 : resources (registered credits - what R2 took)
    // =====================================================================
    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            scalar_start[h] = int'(history_credit_i[h].scalar);
            for (int p = 0; p < 2; p++)
                if(stage_q[p].valid && stage_q[p].hart == 2'(h)) scalar_start[h] -= int'(stage_q[p].scalar);
        end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            vector_start[h] = int'(history_credit_i[h].vector);
            for (int p = 0; p < 2; p++)
                if(stage_q[p].valid && stage_q[p].hart == 2'(h)) vector_start[h] -= int'(stage_q[p].vector);
        end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 2; p++) begin
                packets_start[h][p] = history_credit_i[h].packets[p];
                if(stage_q[p].valid && stage_q[p].hart == 2'(h) && stage_q[p].scalar + stage_q[p].vector != 0 &&
                   history_credit_i[h].packets[p] != 0) packets_start[h][p] = history_credit_i[h].packets[p] - 3'd1;
            end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            loads_start[h] = int'(loads_q[h]) + int'(load_stale_i[h]) + int'(load_killed1_q[h]) + int'(load_killed2_q[h]);
            for (int p = 0; p < 2; p++)
                if(stage_q[p].valid && stage_q[p].hart == 2'(h)) loads_start[h] += int'(stage_q[p].loads);
        end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            stores_start[h] = int'(stores_q[h]) + int'(store_senior_i[h]);
            for (int p = 0; p < 2; p++)
                if(stage_q[p].valid && stage_q[p].hart == 2'(h)) stores_start[h] += int'(stage_q[p].stores);
        end

    always_comb begin
        ring_start = VQ - int'(ring_count_q);
        for (int p = 0; p < 2; p++) if(stage_q[p].valid) ring_start -= int'(stage_q[p].vectors);
    end

    // ========== Free Windows ==========
    // the owner removes what R2 took only in the next window, so mask it here
    always_comb
        for (int i = 0; i < 32; i++) begin
            int b;
            b           = i & 15;
            rob_free[i] = rob_window_i[i].valid &&
                !(rob_took_q[b] && rob_slot_q[b] == rob_window_i[i].slot) &&
                !(rob_took_q[16+b] && rob_slot_q[16+b] == rob_window_i[i].slot);
        end

    // pool window: file*64 + half*32 + cluster*8 + bank, then VR from 128
    always_comb
        for (int f = 0; f < 2; f++)
            for (int c = 0; c < 4; c++)
                for (int i = 0; i < 16; i++) begin
                    int w, w0, w1;
                    w0                = f * 64 + c * 8 + (i & 7);
                    w1                = w0 + 32;
                    w                 = (i < 8)? w0 : w1;
                    tag_free[f][c][i] = pool_window_i[w].valid &&
                        !(pool_took_q[w0] && pool_ref_q[w0].index == pool_window_i[w].index) &&
                        !(pool_took_q[w1] && pool_ref_q[w1].index == pool_window_i[w].index);
                end

    always_comb
        for (int i = 0; i < 16; i++) begin
            int b;
            b          = i & 7;
            vr_free[i] = pool_window_i[128+i].valid &&
                !(pool_took_q[128+b] && pool_ref_q[128+b].index == pool_window_i[128+i].index) &&
                !(pool_took_q[136+b] && pool_ref_q[136+b].index == pool_window_i[128+i].index);
        end

    always_comb rob_count = $countones(rob_free);
    always_comb vr_count = $countones(vr_free);
    always_comb for (int f = 0; f < 2; f++) for (int c = 0; c < 4; c++) tag_count[f][c] = 5'($countones(tag_free[f][c]));

    // n-th free table, so the uop chain only picks a small index
    always_comb for (int n = 0; n < 8; n++) rob_rank[n] = ranked_index(rob_free, n);
    always_comb for (int n = 0; n < 16; n++) vr_rank[n] = ranked_index({16'b0, vr_free}, n);
    always_comb
        for (int f = 0; f < 2; f++)
            for (int c = 0; c < 4; c++)
                for (int n = 0; n < 8; n++) tag_rank[f][c][n] = ranked_index({16'b0, tag_free[f][c]}, n);

    // ========== Issue Queue Room ==========
    always_comb
        for (int q = 0; q < 8; q++)
            iq_reserved[q] = 3'($countones({route_v_q[q*ENQ], route_v_q[q*ENQ+1], issued_q[q*ENQ], issued_q[q*ENQ+1]}));

    always_comb for (int q = 0; q < 8; q++) iq_left[q] = $signed({1'b0, issue_free_i[q]}) - $signed({3'b0, iq_reserved[q]});

    always_comb
        for (int q = 0; q < 8; q++)
            for (int u = 0; u < 4; u++) iq_room[q][u] = (u < ENQ && iq_left[q] > 6'(u))? 5'(iq_left[q] - 6'(u)) : 5'd0;

    always_comb for (int q = 0; q < 4; q++) fp_reserved[q*2+:2] = {route_v_q[NI+q], issued_q[NI+q]};
    always_comb fp_left = $signed({2'b0, fp_issue_free_i}) - $signed(8'($countones(fp_reserved)));

    always_comb
        for (int c = 0; c < 3; c++) begin
            fpc_left[c] = $signed({2'b0, fp_class_free_i[c*6+:6]});
            for (int q = 0; q < 4; q++)
                fpc_left[c] -= $signed(8'(route_v_q[NI+q] && route_cls_q[q] == 2'(c))) +
                               $signed(8'(issued_q[NI+q] && issued_cls_q[q] == 2'(c)));
        end

    // ========== Cluster Balance ==========
    always_comb for (int c = 0; c < 4; c++) cfree[c] = 7'(iq_left[c*2]) + 7'(iq_left[c*2+1]);
    always_comb for (int c = 0; c < 4; c++) cready[c] = {1'b0, issue_ready_i[c*2]} + {1'b0, issue_ready_i[c*2+1]};

    // e has less ready uops than c, or same ready but more free entries
    always_comb
        for (int c = 0; c < 4; c++)
            for (int e = 0; e < 4; e++)
                lighter[c][e] = cready[e] < cready[c] || (cready[e] == cready[c] && cfree[e] > cfree[c]);

    always_comb
        for (int c = 0; c < 4; c++)
            for (int e = 0; e < 4; e++) cl_equal[c][e] = cready[e] == cready[c] && cfree[e] == cfree[c];

    always_comb
        for (int c = 0; c < 4; c++) begin
            overloaded[c] = 0;
            for (int e = 0; e < 4; e++)
                if(int'(cready[c]) >= QB && int'(cready[c]) >= int'(cready[e]) + BAL) overloaded[c] = 1;
        end

    // least loaded cluster, same load: count from the home cluster
    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            balanced[h] = '0;
            for (int c = 0; c < 4; c++) begin
                logic [3:0] before_;
                for (int e = 0; e < 4; e++)
                    before_[e] = lighter[c][e] || (cl_equal[c][e] &&
                        $unsigned(2'(e-int'(neo_home_cluster(h)))) < $unsigned(2'(c-int'(neo_home_cluster(h)))));
                balanced[h] |= 2'(c) & {2{!(|before_)}};
            end
        end

    always_comb for (int h = 0; h < NEO_HARTS; h++) lone_hart[h] = (hart_active_i & ~((NEO_HARTS)'(1) << h)) == '0;

    // ========== FP Load Balance ==========
    // An FP load goes to the cluster with the least load pressure that the hart may use.
    // Its FPR tag cluster does not change.
    always_comb for (int c = 0; c < 4; c++) lsc[c] = 8'(load_press_i[c]) + 8'(lpub_q[c]);

    always_comb begin
        lsc_min = lsc[0];
        for (int c = 1; c < 4; c++) if(lsc[c] < lsc_min) lsc_min = lsc[c];
    end

    always_comb for (int c = 0; c < 4; c++) lnear[c] = lsc[c] <= lsc_min + 8'd1;

    always_comb begin
        for (int k = 0; k < 4; k++) lord[k] = '0;
        for (int c = 0; c < 4; c++) begin
            logic [3:0] before_;
            for (int e = 0; e < 4; e++)
                before_[e] = e != c && (lsc[e] < lsc[c] ||
                    (lsc[e] == lsc[c] && $unsigned(2'(e - int'(lrot_q))) < $unsigned(2'(c - int'(lrot_q)))));
            lord[$unsigned(2'($countones(before_)))] = 2'(c);
        end
    end

    // the partner cluster is free when its hart does not run, or it is mine
    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            partner_free[h] = neo_cluster_owner(int'(neo_home_cluster(h)) ^ 1) == h ||
                !hart_active_i[neo_cluster_owner(int'(neo_home_cluster(h)) ^ 1)];

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            amask[h] = 4'b1 << neo_home_cluster(h);
            if(partner_free[h]) amask[h][neo_home_cluster(h) ^ 2'd1] = 1;
            if(lone_hart[h]) amask[h] = 4'hf;
        end

    always_comb for (int h = 0; h < NEO_HARTS; h++) nal[h] = 3'($countones(amask[h]));

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            int j;
            j = 0;
            for (int o = 0; o < 4; o++) alw[h][o] = neo_home_cluster(h);
            for (int o = 0; o < 4; o++)
                if(amask[h][lord[o]]) begin
                    alw[h][j] = lord[o];
                    j++;
                end
        end

    // =====================================================================
    // R1 : instruction buffer and lanes
    // =====================================================================
    // a group enters when the registered free space can hold it, R1 is not in this path
    always_comb decode_same = decoded_valid_i[0] && decoded_bits_i[0].hart == decoded_bits_i[1].hart;

    always_comb decode_need[0] = int'(decoded_bits_i[0].count);
    always_comb decode_need[1] = int'(decoded_bits_i[1].count) + ((decode_same && accept[0])? int'(decoded_bits_i[0].count) : 0);

    always_comb
        accept[0] = decoded_valid_i[0] && init_done_o && !decoded_old_i[0] &&
            admission_open_i[decoded_bits_i[0].hart] && decode_need[0] <= IB - int'(ib_cnt_q[decoded_bits_i[0].hart]);

    always_comb
        accept[1] = decoded_valid_i[1] && init_done_o && !decoded_old_i[1] &&
            admission_open_i[decoded_bits_i[1].hart] && decode_need[1] <= IB - int'(ib_cnt_q[decoded_bits_i[1].hart]) &&
            !(decode_same && !decoded_ready_o[0]);

    //old path group直接丟掉
    always_comb decoded_ready_o[0] = init_done_o && (decoded_old_i[0] || accept[0]);
    always_comb decoded_ready_o[1] = init_done_o && (decoded_old_i[1] || accept[1]);

    // groups entering now can be renamed in the same cycle
    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            int k;
            k = 0;
            for (int i = 0; i < 8; i++) inc[h][i] = '0;
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++)
                    if(accept[p] && decoded_bits_i[p].hart == 2'(h) && n < int'(decoded_bits_i[p].count)) begin
                        inc[h][k] = decoded_bits_i[p].insn[n];
                        k++;
                    end
            vcnt[h] = int'(ib_cnt_q[h]) + k;
        end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++)
            for (int n = 0; n < 8; n++)
                head_window[h][n] = (n < int'(ib_cnt_q[h]))? ib_q[h][$unsigned(IBW'(int'(ib_head_q[h])+n))] :
                    inc[h][$unsigned(3'(n-int'(ib_cnt_q[h])))];

    always_comb begin
        has = '0;
        for (int h = 0; h < NEO_HARTS; h++) has[h] = vcnt[h] != 0;
    end

    //lane0主hart,lane1找另一個有東西的hart
    always_comb begin
        first_h = -1;
        for (int o = 3; o >= 0; o--) if(has[(int'(ib_rr_q) + o) & 3]) first_h = (int'(ib_rr_q) + o) & 3;
    end

    always_comb begin
        second_h = -1;
        for (int o = 3; o >= 1; o--) if(first_h >= 0 && has[(first_h + o) & 3]) second_h = (first_h + o) & 3;
    end

    // no other hart: lane 1 takes the next four of the same hart
    always_comb one_hart8 = first_h >= 0 && second_h < 0 && vcnt[first_h] > 4;

    always_comb lane_valid[0] = first_h >= 0;
    always_comb lane_valid[1] = second_h >= 0 || one_hart8;
    always_comb lane_hart[0] = (first_h >= 0)? 2'(first_h) : 2'd0;
    always_comb lane_hart[1] = (second_h >= 0)? 2'(second_h) : (one_hart8)? 2'(first_h) : 2'd0;
    always_comb lane_first[0] = 4'd0;
    always_comb lane_first[1] = (one_hart8)? 4'd4 : 4'd0;

    always_comb begin
        if(first_h < 0) lane_count[0] = 0;
        else if(vcnt[first_h] > 4) lane_count[0] = 3'd4;
        else lane_count[0] = 3'(vcnt[first_h]);
    end

    always_comb begin
        if(second_h >= 0) lane_count[1] = (vcnt[second_h] > 4)? 3'd4 : 3'(vcnt[second_h]);
        else if(one_hart8) lane_count[1] = (vcnt[first_h] >= 8)? 3'd4 : 3'(vcnt[first_h] - 4);
        else lane_count[1] = 0;
    end

    always_comb lane_same = lane_valid[0] && lane_valid[1] && lane_hart[0] == lane_hart[1];

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                lane_raw[p][n] = '0;
                for (int h = 0; h < NEO_HARTS; h++)
                    for (int half_ = 0; half_ < 2; half_++)
                        lane_raw[p][n] |= head_window[h][half_*4+n] &
                            {$bits(neo_decoded_t){lane_hart[p] == 2'(h) && lane_first[p] == 4'(half_*4)}};
            end

    always_comb
        for (int p = 0; p < 2; p++) begin
            lane_group[p]       = '0;
            lane_group[p].hart  = lane_hart[p];
            lane_group[p].count = lane_count[p];
            for (int n = 0; n < 4; n++)
                lane_group[p].insn[n] = (n < int'(lane_count[p]))? sanitize(lane_raw[p][n], context_i[lane_hart[p]]) : lane_raw[p][n];
        end

    // =====================================================================
    // R1 : one lane (longest prefix that fits, lane 0 first)
    // =====================================================================
    for (genvar p = 0; p < 2; p++) begin : g_lane
        // ========== Prefix Sum ==========
        always_comb
            for (int n = 0; n < 4; n++) scalar_term[p][n] = (insn[p][n].dst_file != NEO_REGFILE_VR)? insn[p][n].dst_count : 4'b0;
        always_comb
            for (int n = 0; n < 4; n++) vector_term[p][n] = (insn[p][n].dst_file == NEO_REGFILE_VR)? insn[p][n].dst_count : 4'b0;
        always_comb for (int n = 0; n < 4; n++) load_mask[p][n] = u_load[p][n];
        always_comb for (int n = 0; n < 4; n++) store_mask[p][n] = u_store[p][n];
        always_comb for (int n = 0; n < 4; n++) vec_mask[p][n] = u_vec[p][n];

        always_comb
            for (int n = 0; n <= 4; n++)
                scalar_prefix[p][n] = ((n>0 ? 6'(scalar_term[p][0]) : 6'b0) + (n>1 ? 6'(scalar_term[p][1]) : 6'b0)) +
                                      ((n>2 ? 6'(scalar_term[p][2]) : 6'b0) + (n>3 ? 6'(scalar_term[p][3]) : 6'b0));
        always_comb
            for (int n = 0; n <= 4; n++)
                vector_prefix[p][n] = ((n>0 ? 6'(vector_term[p][0]) : 6'b0) + (n>1 ? 6'(vector_term[p][1]) : 6'b0)) +
                                      ((n>2 ? 6'(vector_term[p][2]) : 6'b0) + (n>3 ? 6'(vector_term[p][3]) : 6'b0));
        always_comb for (int n = 0; n <= 4; n++) load_prefix[p][n] = 3'($countones(load_mask[p] & (4'hf >> (4-n))));
        always_comb for (int n = 0; n <= 4; n++) store_prefix[p][n] = 3'($countones(store_mask[p] & (4'hf >> (4-n))));
        always_comb for (int n = 0; n <= 4; n++) vec_prefix[p][n] = 3'($countones(vec_mask[p] & (4'hf >> (4-n))));

        // ========== Lane Start ==========
        // lane 1 starts after what lane 0 took
        if(p == 0) begin : g_base
            always_comb base_scalar[0] = scalar_start[lane_hart[0]];
            always_comb base_vector[0] = vector_start[lane_hart[0]];
            always_comb base_loads[0] = loads_start[lane_hart[0]];
            always_comb base_stores[0] = stores_start[lane_hart[0]];
            always_comb base_ring[0] = ring_start;
            always_comb base_rob[0] = 0;
            always_comb base_vr[0] = 0;
            always_comb base_seq[0] = 0;
            always_comb lane_wait[0] = 0;
        end
        else begin : g_base
            always_comb base_scalar[1] = scalar_start[lane_hart[1]] - ((lane_same)? int'(stage_d[0].scalar) : 0);
            always_comb base_vector[1] = vector_start[lane_hart[1]] - ((lane_same)? int'(stage_d[0].vector) : 0);
            always_comb base_loads[1] = loads_start[lane_hart[1]] + ((lane_same)? int'(stage_d[0].loads) : 0);
            always_comb base_stores[1] = stores_start[lane_hart[1]] + ((lane_same)? int'(stage_d[0].stores) : 0);
            always_comb base_ring[1] = ring_start - int'(stage_d[0].vectors);
            always_comb base_rob[1] = int'(take_count[0]);
            always_comb base_vr[1] = int'(stage_d[0].vector);
            always_comb base_seq[1] = (lane_same)? int'(take_count[0]) : 0;

            // same hart: wait until lane 0 took all, and no serializing in it
            always_comb begin
                lane_wait[1] = lane_same && take_count[0] != lane_count[0];
                for (int n = 0; n < 4; n++) if(lane_same && take[0][n] && insn[0][n].serializing) lane_wait[1] = 1;
            end
        end

        always_comb
            live[p] = lane_valid[p] && init_done_o && admission_open_i[lane_hart[p]] && !barrier_q[lane_hart[p]] && !lane_wait[p];

        // ========== Lane Result ==========
        always_comb begin
            take_count[p] = 0;
            for (int n = 0; n < 4; n++) if(take[p][n]) take_count[p] = 3'(n+1);
        end

        always_comb take_valid[p] = take_count[p] != 0;

        always_comb begin
            stage_d[p]         = '0;
            stage_d[p].valid   = take_valid[p];
            stage_d[p].hart    = lane_hart[p];
            stage_d[p].scalar  = scalar_prefix[p][take_count[p]];
            stage_d[p].vector  = vector_prefix[p][take_count[p]];
            stage_d[p].loads   = 6'(load_prefix[p][take_count[p]]);
            stage_d[p].stores  = 6'(store_prefix[p][take_count[p]]);
            stage_d[p].vectors = 6'(vec_prefix[p][take_count[p]]);
        end

        always_comb begin
            stop_why[p] = 0;
            for (int n = 0; n < 4; n++)
                if(go[p][n] && !fit[p][n]) stop_why[p] = {!fit_tag[p][n], !fit_credit[p][n], !fit_rob[p][n], !routed[p][n]};
        end

        always_comb for (int d = 0; d < 32; d++) lane_dst[p][d] = dst_ref[p][d/8][d%8];
    end

    // =====================================================================
    // R1 : one uop
    // =====================================================================
    for (genvar p = 0; p < 2; p++) begin : g_uop_lane
        for (genvar n = 0; n < 4; n++) begin : g_uop
            localparam int I = p * 4 + n;
            logic [1:0] h;
            assign h = lane_hart[p];

            // ========== Decode ==========
            always_comb insn[p][n] = lane_group[p].insn[n];
            always_comb u_load[p][n] = !insn[p][n].fault.valid && insn[p][n].fu == NEO_FU_LOAD;
            always_comb u_store[p][n] = !insn[p][n].fault.valid && insn[p][n].fu == NEO_FU_STA;
            always_comb u_vec[p][n] = !insn[p][n].fault.valid && insn[p][n].fu == NEO_FU_VEC;
            always_comb u_mem[p][n] = insn[p][n].fu inside {NEO_FU_LOAD, NEO_FU_STA, NEO_FU_AMO};
            always_comb u_fpr[p][n] = insn[p][n].dst_file == NEO_REGFILE_FPR;
            always_comb u_fp_load[p][n] = u_load[p][n] && u_fpr[p][n];
            always_comb u_src0[p][n] = insn[p][n].src_used[0] && insn[p][n].src_file[0] == NEO_REGFILE_GPR && insn[p][n].arch_src[0] != 0;
            always_comb u_src1[p][n] = insn[p][n].src_used[1] && insn[p][n].src_file[1] == NEO_REGFILE_GPR && insn[p][n].arch_src[1] != 0;
            always_comb u_move[p][n] = integer_move_source(insn[p][n]) >= 0;
            always_comb u_move_src[p][n] = integer_move_source(insn[p][n]) == 1;
            always_comb u_mr[p][n] = mdp_mr_r1[p][n] == 2'd2;
            always_comb u_scalar[p][n] = (insn[p][n].dst_file != NEO_REGFILE_VR)? int'(insn[p][n].dst_count) : 0;
            always_comb u_vector[p][n] = (insn[p][n].dst_file == NEO_REGFILE_VR)? int'(insn[p][n].dst_count) : 0;
            always_comb
                u_jal[p][n] = !insn[p][n].fault.valid && insn[p][n].fu == NEO_FU_BR && insn[p][n].insn[6:0] == 7'h6f &&
                    !u_src0[p][n] && !u_src1[p][n];
            // fault, vector and register copy issue nothing here
            always_comb u_part0[p][n] = !(insn[p][n].fault.valid || insn[p][n].fu == NEO_FU_VEC || u_move[p][n]);
            always_comb u_part1[p][n] = u_part0[p][n] && insn[p][n].fu == NEO_FU_STA;
            always_comb u_part0_fp[p][n] = insn[p][n].fu == NEO_FU_FP && !u_src0[p][n];
            always_comb u_part1_fp[p][n] = insn[p][n].src_used[1] && insn[p][n].src_file[1] == NEO_REGFILE_FPR;
            always_comb begin
                if(u_part1[p][n]) u_cls[p][n] = 2'd2;
                else if(insn[p][n].insn[6:0] inside {7'h43, 7'h47, 7'h4b, 7'h4f}) u_cls[p][n] = 2'd0;
                else if(insn[p][n].insn[6:0] == 7'h53 && insn[p][n].insn[31:27] == 5'd2) u_cls[p][n] = 2'd0;
                else u_cls[p][n] = 2'd1;
            end

            // ========== Source ==========
            // all older uops of the hart are taken if this one is, so the match does not need the take result
            for (genvar s = 0; s < 2; s++) begin : g_src
                always_comb
                    for (int m = 0; m < 8; m++)
                        source_match[p][n][s][m] = m < I && lane_hart[m/4] == h &&
                            lane_group[m/4].insn[m%4].dst_file == NEO_REGFILE_GPR && lane_group[m/4].insn[m%4].dst_count != 0 &&
                            lane_group[m/4].insn[m%4].arch_dst == insn[p][n].arch_src[s];
                always_comb source_writer[p][n][s] = last8(source_match[p][n][s]);
                always_comb source_prior[p][n][s] = prior_ref(h, insn[p][n].arch_src[s], source_publish[p][n][s]);
                always_comb
                    source_inflight[p][n][s] = (|source_match[p][n][s]) || source_publish[p][n][s] ||
                        !gpr_ready_i[image_i[h].refs[insn[p][n].arch_src[s]].index];
                always_comb begin
                    src_ref[p][n][s] = source_prior[p][n][s] & {$bits(neo_phys_ref_t){!(|source_writer[p][n][s])}};
                    for (int m = 0; m < I; m++) src_ref[p][n][s] |= made_ref[m] & {$bits(neo_phys_ref_t){source_writer[p][n][s][m]}};
                end
                always_comb begin
                    src_cl[p][n][s] = source_prior[p][n][s].index[8:7] & {2{!(|source_writer[p][n][s])}};
                    for (int m = 0; m < I; m++) src_cl[p][n][s] |= made_cluster[m] & {2{source_writer[p][n][s][m]}};
                end
            end

            // ========== Steering ==========
            // follow the cluster of the first GPR source, no source = home cluster
            always_comb begin
                if(u_src0[p][n]) producer[p][n] = src_cl[p][n][0];
                else if(u_src1[p][n]) producer[p][n] = src_cl[p][n][1];
                else producer[p][n] = neo_home_cluster(int'(h));
            end

            // cluster has too many ready uops: go to the least loaded one (memory uops stay)
            always_comb begin
                if(u_jal[p][n]) pref[p][n] = branch_rr_at[I][h];
                else if(!u_mem[p][n] && overloaded[producer[p][n]]) pref[p][n] = balanced[h];
                else pref[p][n] = producer[p][n];
            end

            // same base as one of the last two loads: use the other load unit of the pair
            always_comb
                for (int e = 0; e < 2; e++)
                    sib_hit[p][n][e] = u_load[p][n] && !u_fpr[p][n] && u_src0[p][n] && sb_v_at[I][h][e] &&
                        sb_ref_at[I][h][e] == src_ref[p][n][0] && sb_cl_at[I][h][e][1] == pref[p][n][1];
            always_comb sib[p][n] = |sib_hit[p][n];
            always_comb begin
                if(sib_hit[p][n][0]) sib_cl[p][n] = sb_cl_at[I][h][0] ^ 2'd1;
                else if(sib_hit[p][n][1]) sib_cl[p][n] = sb_cl_at[I][h][1] ^ 2'd1;
                else sib_cl[p][n] = 0;
            end

            always_comb
                for (int c = 0; c < 4; c++)
                    room_c[p][n][c] = {1'b0, iq_room[c*2][iq_used_at[I][c*2]]} + {1'b0, iq_room[c*2+1][iq_used_at[I][c*2+1]]};
            always_comb
                for (int c = 0; c < 4; c++) tag_ok[p][n][c] = u_scalar[p][n] == 0 || tag_used_at[I][0][c] < tag_count[0][c];
            always_comb for (int c = 0; c < 4; c++) eligible[p][n][c] = room_c[p][n][c] != 0 && tag_ok[p][n][c];

            // the partner cluster can be used when its hart does not run, or it is mine
            always_comb
                share[p][n] = !hart_active_i[neo_cluster_owner(int'(pref[p][n]) ^ 1)] ||
                    neo_cluster_owner(int'(pref[p][n]) ^ 1) == int'(h);

            // stay with the producer: wait there and do not move away (a move costs one cycle each time)
            always_comb
                stay[p][n] = (u_src0[p][n] || u_src1[p][n]) && pref[p][n] == producer[p][n] &&
                    (share[p][n] || tag_ok[p][n][pref[p][n]]);

            // the partner has more room, then it goes first
            always_comb begin
                logic [5:0] mine_;
                logic [5:0] other_;
                mine_               = room_c[p][n][pref[p][n]];
                other_              = room_c[p][n][pref[p][n] ^ 2'd1];
                partner_first[p][n] = int'(other_) > int'(mine_) + PAIR_MARGIN || (mine_ == 0 && other_ != 0);
            end

            // cluster order: share = pair first then the other pair, else rotate from pref
            always_comb order_base[p][n] = (share[p][n] && sib[p][n])? sib_cl[p][n] : pref[p][n];
            always_comb begin
                order[p][n][0] = order_base[p][n];
                order[p][n][1] = order_base[p][n] + 2'd1;
                order[p][n][2] = order_base[p][n] + 2'd2;
                order[p][n][3] = order_base[p][n] + 2'd3;
                if(share[p][n]) begin
                    order[p][n][1] = order_base[p][n] ^ 2'd1;
                    order[p][n][2] = order_base[p][n] ^ 2'd2;
                    order[p][n][3] = order_base[p][n] ^ 2'd3;
                end
                if(share[p][n] && !sib[p][n] && partner_first[p][n]) begin
                    order[p][n][0] = order_base[p][n] ^ 2'd1;
                    order[p][n][1] = order_base[p][n];
                end
            end

            always_comb
                for (int o = 0; o < 4; o++)
                    order_ok[p][n][o] = eligible[p][n][order[p][n][o]] && (!stay[p][n] || o == 0 || (share[p][n] && o == 1));

            always_comb steer_v[p][n] = !u_fpr[p][n] && (|order_ok[p][n]);
            always_comb begin
                steer[p][n] = 0;
                for (int o = 3; o >= 0; o--) if(order_ok[p][n][o]) steer[p][n] = order[p][n][o];
            end

            // ========== Destination Cluster ==========
            // FPR tag: home cluster first, then the next one with a tag
            always_comb
                for (int o = 0; o < 4; o++) begin
                    logic [1:0] c_;
                    c_              = neo_home_cluster(int'(h)) + 2'(o);
                    fpr_ok[p][n][o] = tag_used_at[I][1][c_] < tag_count[1][c_];
                end

            always_comb begin
                if(u_scalar[p][n] == 0) dst_v[p][n] = 0;
                else if(u_fpr[p][n]) dst_v[p][n] = |fpr_ok[p][n];
                else dst_v[p][n] = u_move[p][n] || u_mr[p][n] || steer_v[p][n];
            end

            always_comb begin
                dst_cl[p][n] = 0;
                if(u_fpr[p][n]) begin
                    for (int o = 3; o >= 0; o--) if(fpr_ok[p][n][o]) dst_cl[p][n] = neo_home_cluster(int'(h)) + 2'(o);
                end
                else if(u_move[p][n]) dst_cl[p][n] = src_cl[p][n][u_move_src[p][n]];
                else if(u_mr[p][n]) dst_cl[p][n] = mdp_dref_r1[p][n].index[8:7];
                else dst_cl[p][n] = steer[p][n];
            end

            // ========== FP Load Cluster ==========
            // k-th FP load of the hart takes the k-th cluster of the ranking.
            // The first one goes to its base producer if that cluster is near the least loaded.
            always_comb fpl_idx[p][n] = int'(fpb_k_at[I][h]) & (int'(nal[h]) - 1);
            always_comb
                fpl_near[p][n] = fpb_k_at[I][h] == 0 && u_src0[p][n] && source_inflight[p][n][0] &&
                    amask[h][src_cl[p][n][0]] && lnear[src_cl[p][n][0]];
            always_comb fpl_first[p][n] = (fpl_near[p][n])? src_cl[p][n][0] : alw[h][fpl_idx[p][n]];
            always_comb for (int o = 0; o < 4; o++) fpl_try[p][n][o] = alw[h][(fpl_idx[p][n] + o) & (int'(nal[h]) - 1)];
            always_comb for (int o = 0; o < 4; o++) fpl_ok[p][n][o] = o < int'(nal[h]) && room_c[p][n][fpl_try[p][n][o]] != 0;
            always_comb begin
                fpl_cl[p][n] = fpl_first[p][n];
                if(room_c[p][n][fpl_first[p][n]] == 0)
                    for (int o = 3; o >= 0; o--) if(fpl_ok[p][n][o]) fpl_cl[p][n] = fpl_try[p][n][o];
            end

            // ========== Issue Route ==========
            always_comb begin
                if(u_fp_load[p][n]) part0_cl[p][n] = fpl_cl[p][n];
                else if(u_scalar[p][n] != 0 && insn[p][n].fu != NEO_FU_STA && (!u_fpr[p][n] || insn[p][n].fu == NEO_FU_AMO))
                    part0_cl[p][n] = dst_cl[p][n];
                else if(steer_v[p][n]) part0_cl[p][n] = steer[p][n];
                else if(u_src0[p][n]) part0_cl[p][n] = src_cl[p][n][0];
                else part0_cl[p][n] = neo_home_cluster(int'(h));
            end
            always_comb part1_cl[p][n] = (steer_v[p][n])? steer[p][n] : neo_home_cluster(int'(h));

            // queue: slot_pref first, full then the other one of the cluster
            always_comb begin
                logic [2:0] q_;
                q_                = {part0_cl[p][n], slot_pref_at[I][part0_cl[p][n]]};
                part0_q[p][n]     = (iq_room[q_][iq_used_at[I][q_]] != 0)? q_ : q_ ^ 3'd1;
                part0_iq_ok[p][n] = iq_room[q_][iq_used_at[I][q_]] != 0 || iq_room[q_ ^ 3'd1][iq_used_at[I][q_ ^ 3'd1]] != 0;
            end
            // the data part sees the entry its address part took
            always_comb
                for (int q = 0; q < 8; q++) part1_used[p][n][q] = iq_used_at[I][q] + ((part0_q[p][n] == 3'(q))? 2'd1 : 2'd0);
            always_comb begin
                logic [2:0] q_;
                q_                = {part1_cl[p][n], slot_pref_at[I][part1_cl[p][n]]};
                part1_q[p][n]     = (iq_room[q_][part1_used[p][n][q_]] != 0)? q_ : q_ ^ 3'd1;
                part1_iq_ok[p][n] = iq_room[q_][part1_used[p][n][q_]] != 0 || iq_room[q_ ^ 3'd1][part1_used[p][n][q_ ^ 3'd1]] != 0;
            end

            always_comb
                fp_ok[p][n] = fp_left > $signed({5'b0, fp_used_at[I]}) && fp_used_at[I] < 3'd4 &&
                    fpc_left[u_cls[p][n]] > $signed({5'b0, fpc_used_at[I][u_cls[p][n]]});

            always_comb part0_ok[p][n] = (u_part0_fp[p][n])? fp_ok[p][n] : part0_iq_ok[p][n];
            always_comb part1_ok[p][n] = (u_part1_fp[p][n])? fp_ok[p][n] : part1_iq_ok[p][n];
            always_comb routed[p][n] = (!u_part0[p][n] || part0_ok[p][n]) && (!u_part1[p][n] || part1_ok[p][n]);

            // port = queue*2 + number already used
            always_comb begin
                if(u_part0_fp[p][n]) part0_port[p][n] = 5'(NI + int'(fp_used_at[I]));
                else part0_port[p][n] = 5'(int'(part0_q[p][n]) * ENQ + int'(iq_used_at[I][part0_q[p][n]]));
            end
            always_comb begin
                if(u_part1_fp[p][n]) part1_port[p][n] = 5'(NI + int'(fp_used_at[I]));
                else part1_port[p][n] = 5'(int'(part1_q[p][n]) * ENQ + int'(part1_used[p][n][part1_q[p][n]]));
            end

            // ========== Take ==========
            // history packet: only the first uop with a destination needs a new one
            always_comb
                packet_ok[p][n] = u_scalar[p][n] + u_vector[p][n] == 0 || scalar_prefix[p][n] != 0 || vector_prefix[p][n] != 0 ||
                    packets_start[h][p] != 0;
            always_comb fit_rob[p][n] = base_rob[p] + n < rob_count;
            always_comb
                fit_credit[p][n] = u_scalar[p][n] <= base_scalar[p] - int'(scalar_prefix[p][n]) &&
                    u_vector[p][n] <= base_vector[p] - int'(vector_prefix[p][n]) && packet_ok[p][n] &&
                    (!u_load[p][n] || base_loads[p] + int'(load_prefix[p][n]) < LOAD_CREDITS) &&
                    (!u_store[p][n] || base_stores[p] + int'(store_prefix[p][n]) < STORE_CREDITS) &&
                    (!u_vec[p][n] || base_ring[p] - int'(vec_prefix[p][n]) > 0);
            always_comb
                fit_tag[p][n] = (u_scalar[p][n] == 0 || dst_v[p][n]) &&
                    base_vr[p] + int'(vector_prefix[p][n]) + u_vector[p][n] <= vr_count;
            always_comb fit[p][n] = routed[p][n] && fit_rob[p][n] && fit_credit[p][n] && fit_tag[p][n];

            // go : all older uops of the lane are taken, no serializing before
            if(n == 0) begin : g_go
                always_comb go[p][n] = live[p] && lane_count[p] != 0;
            end
            else begin : g_go
                always_comb go[p][n] = take[p][n-1] && !insn[p][n-1].serializing && n < int'(lane_count[p]);
            end
            always_comb take[p][n] = go[p][n] && fit[p][n];

            // ========== ID / Destination ==========
            always_comb rob_pick[p][n] = rob_rank[$unsigned(3'(base_rob[p] + n))];
            always_comb begin
                lane_ids[p][n] = '0;
                if(take[p][n]) begin
                    lane_ids[p][n].hart     = h;
                    lane_ids[p][n].seq      = seq_q[h] + 32'(base_seq[p] + n);
                    lane_ids[p][n].rob_slot = rob_window_i[rob_pick[p][n]].slot;
                    lane_ids[p][n].rob_gen  = rob_window_i[rob_pick[p][n]].generation;
                end
            end

            always_comb new_tag[p][n] = take[p][n] && u_scalar[p][n] != 0 && !u_move[p][n] && !u_mr[p][n];
            always_comb begin
                int pick_;
                pick_          = tag_rank[u_fpr[p][n]][dst_cl[p][n]][3'(tag_used_at[I][u_fpr[p][n]][dst_cl[p][n]])];
                tag_slot[p][n] = {1'b0, u_fpr[p][n], pick_[3], dst_cl[p][n], pick_[2:0]};
            end
            always_comb for (int k = 0; k < 8; k++) vr_pick[p][n][k] = vr_rank[$unsigned(4'(base_vr[p] + int'(vector_prefix[p][n]) + k))];

            // copy takes the source register, renamed load takes the store data register, others a new tag
            always_comb begin
                for (int k = 0; k < 8; k++) dst_ref[p][n][k] = '0;
                if(take[p][n] && u_scalar[p][n] != 0) begin
                    if(u_move[p][n]) dst_ref[p][n][0] = src_ref[p][n][u_move_src[p][n]];
                    else if(u_mr[p][n]) dst_ref[p][n][0] = mdp_dref_r1[p][n];
                    else dst_ref[p][n][0] = pool_window_i[tag_slot[p][n]];
                end
                for (int k = 0; k < 8; k++)
                    if(take[p][n] && k < u_vector[p][n]) dst_ref[p][n][k] = pool_window_i[128 + vr_pick[p][n][k]];
            end

            always_comb made_cluster[I] = (take[p][n] && u_scalar[p][n] != 0 && !u_fpr[p][n])? dst_cl[p][n] : 2'd0;
            always_comb made_ref[I] = (take[p][n] && u_scalar[p][n] != 0 && !u_fpr[p][n])? dst_ref[p][n][0] : '0;

            // ========== Chain ==========
            always_comb
                for (int q = 0; q < 8; q++) begin
                    iq_used_at[I+1][q] = iq_used_at[I][q];
                    if(take[p][n] && u_part0[p][n] && !u_part0_fp[p][n] && part0_q[p][n] == 3'(q))
                        iq_used_at[I+1][q] = iq_used_at[I+1][q] + 2'd1;
                    if(take[p][n] && u_part1[p][n] && !u_part1_fp[p][n] && part1_q[p][n] == 3'(q))
                        iq_used_at[I+1][q] = iq_used_at[I+1][q] + 2'd1;
                end

            // one uop uses at most one FP port
            logic use_fp;
            always_comb use_fp = take[p][n] && ((u_part0[p][n] && u_part0_fp[p][n]) || (u_part1[p][n] && u_part1_fp[p][n]));
            always_comb fp_used_at[I+1] = (use_fp)? fp_used_at[I] + 3'd1 : fp_used_at[I];
            always_comb
                for (int c = 0; c < 3; c++)
                    fpc_used_at[I+1][c] = (use_fp && u_cls[p][n] == 2'(c))? fpc_used_at[I][c] + 3'd1 : fpc_used_at[I][c];

            always_comb
                for (int f = 0; f < 2; f++)
                    for (int c = 0; c < 4; c++) begin
                        tag_used_at[I+1][f][c] = tag_used_at[I][f][c];
                        if(new_tag[p][n] && u_fpr[p][n] == 1'(f) && dst_cl[p][n] == 2'(c))
                            tag_used_at[I+1][f][c] = tag_used_at[I][f][c] + 4'd1;
                    end

            // toggle for every integer part
            always_comb begin
                slot_pref_at[I+1] = slot_pref_at[I];
                if(take[p][n] && u_part0[p][n] && !u_part0_fp[p][n])
                    slot_pref_at[I+1][part0_cl[p][n]] = !slot_pref_at[I+1][part0_cl[p][n]];
                if(take[p][n] && u_part1[p][n] && !u_part1_fp[p][n])
                    slot_pref_at[I+1][part1_cl[p][n]] = !slot_pref_at[I+1][part1_cl[p][n]];
            end

            always_comb
                for (int i = 0; i < NEO_HARTS; i++) begin
                    branch_rr_at[I+1][i] = branch_rr_at[I][i];
                    if(take[p][n] && u_jal[p][n] && steer_v[p][n] && h == 2'(i)) branch_rr_at[I+1][i] = steer[p][n] + 2'd1;
                end

            always_comb
                for (int i = 0; i < NEO_HARTS; i++) begin
                    fpb_k_at[I+1][i] = fpb_k_at[I][i];
                    if(take[p][n] && u_fp_load[p][n] && h == 2'(i)) fpb_k_at[I+1][i] = fpb_k_at[I][i] + 4'd1;
                end

            // last two loads: 1 <- 0 <- this load
            always_comb
                sb_new[p][n] = take[p][n] && u_load[p][n] && !u_fpr[p][n] && u_scalar[p][n] != 0 && u_src0[p][n];
            always_comb
                for (int i = 0; i < NEO_HARTS; i++) begin
                    sb_v_at[I+1][i][0] = sb_v_at[I][i][0];
                    sb_v_at[I+1][i][1] = sb_v_at[I][i][1];
                    if(sb_new[p][n] && h == 2'(i)) begin
                        sb_v_at[I+1][i][0] = 1;
                        sb_v_at[I+1][i][1] = sb_v_at[I][i][0];
                    end
                end
            always_comb
                for (int i = 0; i < NEO_HARTS; i++) begin
                    sb_ref_at[I+1][i][0] = sb_ref_at[I][i][0];
                    sb_ref_at[I+1][i][1] = sb_ref_at[I][i][1];
                    if(sb_new[p][n] && h == 2'(i)) begin
                        sb_ref_at[I+1][i][0] = src_ref[p][n][0];
                        sb_ref_at[I+1][i][1] = sb_ref_at[I][i][0];
                    end
                end
            always_comb
                for (int i = 0; i < NEO_HARTS; i++) begin
                    sb_cl_at[I+1][i][0] = sb_cl_at[I][i][0];
                    sb_cl_at[I+1][i][1] = sb_cl_at[I][i][1];
                    if(sb_new[p][n] && h == 2'(i)) begin
                        sb_cl_at[I+1][i][0] = dst_cl[p][n];
                        sb_cl_at[I+1][i][1] = sb_cl_at[I][i][0];
                    end
                end

            // ========== Pointer Step Hint ==========
            // rd = rd + x on a register that was a load/store base. Only a select hint, wrong is ok.
            always_comb ptr_v[p][n] = lane_valid[p] && n < int'(lane_count[p]) && !insn[p][n].fault.valid;
            always_comb
                ptr_imm[p][n] = insn[p][n].insn[6:0] inside {7'b0010011, 7'b0011011} &&
                    insn[p][n].insn[11:7] == insn[p][n].insn[19:15];
            always_comb
                ptr_reg[p][n] = insn[p][n].insn[6:0] inside {7'b0110011, 7'b0111011} && insn[p][n].insn[31:25] != 7'b0000001 &&
                    (insn[p][n].insn[11:7] == insn[p][n].insn[19:15] || insn[p][n].insn[11:7] == insn[p][n].insn[24:20]);
            always_comb
                ptr_step[p][n] = insn[p][n].fu == NEO_FU_INT && insn[p][n].dst_file == NEO_REGFILE_GPR &&
                    insn[p][n].arch_dst != 0 && (ptr_imm[p][n] || ptr_reg[p][n]);
            always_comb ptr_mem[p][n] = u_mem[p][n] && u_src0[p][n];
            // store / AMO that writes its own base: keep
            always_comb
                ptr_keep[p][n] = ptr_mem[p][n] && insn[p][n].arch_dst == insn[p][n].arch_src[0] && insn[p][n].fu != NEO_FU_LOAD;
            always_comb
                ptr_clear[p][n] = !ptr_step[p][n] && insn[p][n].dst_file == NEO_REGFILE_GPR && insn[p][n].arch_dst != 0 &&
                    !ptr_keep[p][n];
            always_comb ptr_r1[p][n] = ptr_v[p][n] && ptr_step[p][n] && ptrb_at[I][h][insn[p][n].arch_dst];
            always_comb
                for (int i = 0; i < NEO_HARTS; i++) begin
                    ptrb_at[I+1][i] = ptrb_at[I][i];
                    if(ptr_v[p][n] && ptr_mem[p][n] && h == 2'(i)) ptrb_at[I+1][i][insn[p][n].arch_src[0]] = 1;
                    if(ptr_v[p][n] && ptr_clear[p][n] && h == 2'(i)) ptrb_at[I+1][i][insn[p][n].arch_dst] = 0;
                end
        end
    end

    // ========== Chain Start ==========
    always_comb for (int q = 0; q < 8; q++) iq_used_at[0][q] = 0;
    always_comb fp_used_at[0] = 0;
    always_comb for (int c = 0; c < 3; c++) fpc_used_at[0][c] = 0;
    always_comb for (int f = 0; f < 2; f++) for (int c = 0; c < 4; c++) tag_used_at[0][f][c] = 0;
    always_comb slot_pref_at[0] = slot_pref_q;
    always_comb for (int h = 0; h < NEO_HARTS; h++) branch_rr_at[0][h] = branch_rr_q[h];
    always_comb for (int h = 0; h < NEO_HARTS; h++) fpb_k_at[0][h] = 0;
    always_comb for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < 2; e++) sb_v_at[0][h][e] = sb_v_q[h][e];
    always_comb for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < 2; e++) sb_ref_at[0][h][e] = sb_ref_q[h][e];
    always_comb for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < 2; e++) sb_cl_at[0][h][e] = sb_cl_q[h][e];
    always_comb for (int h = 0; h < NEO_HARTS; h++) ptrb_at[0][h] = ptrb_q[h];

    // =====================================================================
    // R1 : what all lanes took
    // =====================================================================
    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            int used_;
            used_ = 0;
            for (int p = 0; p < 2; p++) if(lane_hart[p] == 2'(h)) used_ += int'(take_count[p]);
            seq_d[h] = seq_q[h] + 32'(used_);
        end

    always_comb for (int h = 0; h < NEO_HARTS; h++) next_seq_o[h] = seq_d[h];

    always_comb
        for (int c = 0; c < 4; c++) begin
            lpub_d[c] = 0;
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++)
                    if(take[p][n] && u_load[p][n] && part0_cl[p][n] == 2'(c)) lpub_d[c] = lpub_d[c] + 4'd1;
        end

    always_comb begin
        for (int k = 0; k < 32; k++) rob_took_d[k] = 0;
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) if(take[p][n]) rob_took_d[rob_pick[p][n]] = 1;
    end

    always_comb for (int k = 0; k < 32; k++) rob_slot_d[k] = (rob_took_d[k])? rob_window_i[k].slot : '0;

    always_comb begin
        for (int k = 0; k < 144; k++) pool_took_d[k] = 0;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                if(new_tag[p][n]) pool_took_d[tag_slot[p][n]] = 1;
                for (int k = 0; k < 8; k++) if(take[p][n] && k < u_vector[p][n]) pool_took_d[128 + vr_pick[p][n][k]] = 1;
            end
    end

    always_comb begin
        for (int k = 0; k < 144; k++) pool_lane_d[k] = 0;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                if(new_tag[p][n]) pool_lane_d[tag_slot[p][n]] = 1'(p);
                for (int k = 0; k < 8; k++) if(take[p][n] && k < u_vector[p][n]) pool_lane_d[128 + vr_pick[p][n][k]] = 1'(p);
            end
    end

    always_comb for (int k = 0; k < 144; k++) pool_ref_d[k] = (pool_took_d[k])? pool_window_i[k] : '0;

    // ========== Route Table ==========
    always_comb begin
        for (int q = 0; q < NP; q++) route_v_d[q] = 0;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                if(take[p][n] && u_part0[p][n]) route_v_d[part0_port[p][n]] = 1;
                if(take[p][n] && u_part1[p][n]) route_v_d[part1_port[p][n]] = 1;
            end
    end

    always_comb begin
        for (int q = 0; q < NP; q++) route_lane_d[q] = 0;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                if(take[p][n] && u_part0[p][n]) route_lane_d[part0_port[p][n]] = 1'(p);
                if(take[p][n] && u_part1[p][n]) route_lane_d[part1_port[p][n]] = 1'(p);
            end
    end

    always_comb begin
        for (int q = 0; q < NP; q++) route_pos_d[q] = 0;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                if(take[p][n] && u_part0[p][n]) route_pos_d[part0_port[p][n]] = 2'(n);
                if(take[p][n] && u_part1[p][n]) route_pos_d[part1_port[p][n]] = 2'(n);
            end
    end

    always_comb begin
        for (int q = 0; q < NP; q++) route_part_d[q] = 0;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) if(take[p][n] && u_part1[p][n]) route_part_d[part1_port[p][n]] = 1;
    end

    always_comb begin
        for (int q = 0; q < 4; q++) route_cls_d[q] = 0;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                if(take[p][n] && u_part0[p][n] && u_part0_fp[p][n]) route_cls_d[part0_port[p][n][1:0]] = u_cls[p][n];
                if(take[p][n] && u_part1[p][n] && u_part1_fp[p][n]) route_cls_d[part1_port[p][n][1:0]] = u_cls[p][n];
            end
    end

    // ========== Publication ==========
    //R2還沒寫進RAT,這邊先bypass
    always_comb
        for (int p = 0; p < 2; p++) begin
            definition_d[p] = '0;
            if(take_valid[p]) begin
                definition_d[p].valid    = 1;
                definition_d[p].complete = 1;
                definition_d[p].ordinal  = lane_ids[p][0].seq;
                for (int n = 0; n < 4; n++) if(take[p][n]) definition_d[p].logical[n] = insn[p][n].arch_dst;
                for (int n = 0; n < 4; n++) if(take[p][n]) definition_d[p].file[n] = insn[p][n].dst_file;
                for (int n = 0; n < 4; n++) if(take[p][n]) definition_d[p].count[n] = insn[p][n].dst_count;
                for (int k = 0; k < 32; k++) definition_d[p].refs[k] = lane_dst[p][k];
            end
        end

    // 0,1: the two R2 lanes of the hart, 2: lane 0 of this cycle (only for lane 1)
    always_comb
        for (int p = 0; p < 2; p++) begin
            for (int a = 0; a < 8; a++) lane_definitions[p][a] = '0;
            for (int a = 0; a < 2; a++) if(publish[a] && stage_q[a].hart == lane_hart[p]) lane_definitions[p][a] = definition_q[a];
            if(p == 1 && take_valid[0] && lane_hart[0] == lane_hart[1]) lane_definitions[p][2] = definition_d[0];
        end

    for (genvar p = 0; p < 2; p++) begin : g_prepare
        neo_rename_prepare u_prepare (
            .valid_i        (take_valid[p]),
            .first_i        (2'b0),
            .count_i        (take_count[p]),
            .decoded_i      (lane_group[p]),
            .context_i      (context_i[lane_hart[p]]),
            .ids_i          (lane_ids[p]),
            .image_i        (image_i[lane_hart[p]]),
            .destinations_i (lane_dst[p]),
            .definitions_i  (lane_definitions[p]),
            .publication_o  (prepared_publication[p]),
            .delta_o        (prepared_delta[p]),
            .vector_o       (prepared_vector[p])
        );
    end

    // a renamed load only checks the value (src[1] = store data), it writes no register
    always_comb
        for (int p = 0; p < 2; p++) begin
            publication_d[p] = prepared_publication[p];
            for (int n = 0; n < 4; n++) begin
                publication_d[p].uops[n].mdp_wait = mdp_wait_r1[p][n] || ptr_r1[p][n];
                publication_d[p].uops[n].mdp_ssn  = mdp_ssn_r1[p][n];
                publication_d[p].uops[n].mdp_prev = mdp_prev_r1[p][n];
                publication_d[p].uops[n].mdp_mr   = mdp_mr_r1[p][n];
                if(u_mr[p][n]) publication_d[p].uops[n].src[1] = mdp_dref_r1[p][n];
                if(u_mr[p][n]) publication_d[p].uops[n].dst = '0;
            end
        end

    // =====================================================================
    // Vector descriptor ring
    // =====================================================================
    // R2 pushes, oldest first to a free output register. Killed ones are dropped.
    always_comb
        for (int e = 0; e < VQ; e++)
            ring_keep[e] = ring_live_q[e] && !killed(ring_q[e].op.id.arch, ctrl_flush_i[ring_q[e].op.id.arch.hart],
                ctrl_flush_valid_i[ring_q[e].op.id.arch.hart]);

    always_comb for (int p = 0; p < 4; p++) out_hold[p] = vector_valid_q[p] && !vector_descriptor_ready_i[p];

    // pop in order, stop at the first live one without a free output
    always_comb begin
        logic go_;
        go_       = 1;
        ring_pops = 0;
        for (int e = 0; e < VQ; e++) ring_pop[e] = 0;
        for (int p = 0; p < 4; p++) out_load[p] = 0;
        for (int p = 0; p < 4; p++) out_sel[p] = 0;
        for (int i = 0; i < VQ; i++) begin
            logic [2:0] e_;
            int         out_;
            e_   = ring_head_q + 3'(i);
            out_ = -1;
            for (int p = 3; p >= 0; p--) if(!out_hold[p] && !out_load[p]) out_ = p;
            if(i >= int'(ring_count_q) || (ring_keep[e_] && out_ < 0)) go_ = 0;
            if(go_) begin
                ring_pop[e_] = 1;
                ring_pops    = ring_pops + 4'd1;
            end
            if(go_ && ring_keep[e_]) begin
                out_load[out_] = 1;
                out_sel[out_]  = e_;
            end
        end
    end

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) ring_push[p][n] = publish_uop[p][n] && publication_q[p].uops[n].fu == NEO_FU_VEC;

    always_comb begin
        ring_pushes = 0;
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                ring_slot[p][n] = ring_tail_q + 3'(ring_pushes);
                if(ring_push[p][n]) ring_pushes = ring_pushes + 4'd1;
            end
    end

    always_comb begin
        for (int e = 0; e < VQ; e++) ring_live_d[e] = ring_keep[e] && !ring_pop[e];
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) if(ring_push[p][n]) ring_live_d[ring_slot[p][n]] = 1;
    end

    always_comb begin
        for (int e = 0; e < VQ; e++) ring_d[e] = ring_q[e];
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) if(ring_push[p][n]) ring_d[ring_slot[p][n]] = vector_q[p][n];
    end

    always_comb for (int p = 0; p < 4; p++) vector_valid_d[p] = out_hold[p] || out_load[p];
    always_comb for (int p = 0; p < 4; p++) vector_output_d[p] = (out_load[p])? ring_q[out_sel[p]] : vector_output_q[p];
    always_comb for (int p = 0; p < 4; p++) vector_descriptor_valid_o[p] = vector_valid_q[p];
    always_comb for (int p = 0; p < 4; p++) vector_descriptor_bits_o[p] = (vector_valid_q[p])? vector_output_q[p] : '0;

    // killed descriptor still offered: the flush ack waits for it
    always_comb begin
        blocked = '0;
        for (int h = 0; h < NEO_HARTS; h++)
            for (int p = 0; p < 4; p++)
                if(vector_valid_q[p] && vector_output_q[p].op.id.arch.hart == 2'(h) &&
                   killed(vector_output_q[p].op.id.arch, ctrl_flush_i[h], ctrl_flush_valid_i[h])) blocked[h] = 1;
    end

    // =====================================================================
    // Store set lookup (R1)
    // =====================================================================
    always_comb for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) mdp_ix_r1[p][n] = ssit_index(insn[p][n].pc);
    always_comb for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) mdp_id_r1[p][n] = ssit_id_q[mdp_ix_r1[p][n]];
    always_comb for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) mdp_set_r1[p][n] = ssit_ctr_q[mdp_ix_r1[p][n]] != 0;
    always_comb for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) mdp_st_r1[p][n] = n < int'(lane_count[p]) && u_store[p][n];
    always_comb for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) mdp_member[p][n] = mdp_st_r1[p][n] && mdp_set_r1[p][n];
    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) mdp_need[p][n] = mdp_member[p][n] || (mdp_set_r1[p][n] && u_load[p][n]);

    // store number: in order over both lanes
    always_comb
        for (int p = 0; p < 2; p++) begin
            logic [5:0] next_;
            next_ = ssn_q[lane_hart[p]];
            for (int m = 0; m < 4; m++) if(p == 1 && lane_same && mdp_st_r1[0][m]) next_ = next_ + 6'd1;
            for (int n = 0; n < 4; n++) begin
                mdp_own_r1[p][n] = next_;
                if(mdp_st_r1[p][n]) next_ = next_ + 6'd1;
            end
        end

    always_comb
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) lfst_ssn[p][n] = lfst_ssn_q[lane_hart[p]][mdp_id_r1[p][n]];

    // a store of this cycle gets the same number again: the LFST entry is too old
    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                lfst_reuse[p][n] = 0;
                for (int q = 0; q < 2; q++)
                    for (int m = 0; m < 4; m++)
                        if((q == p || lane_same) && mdp_st_r1[q][m] && mdp_own_r1[q][m] == lfst_ssn[p][n]) lfst_reuse[p][n] = 1;
            end

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) lfst_hit[p][n] = lfst_v_q[lane_hart[p]][mdp_id_r1[p][n]] && !lfst_reuse[p][n];

    // youngest older store of the set in this cycle: lane 0 first, then this lane
    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                near_hit[p][n] = 0;
                near_ssn[p][n] = '0;
                for (int m = 0; m < 4; m++)
                    if(p == 1 && lane_same && mdp_member[0][m] && mdp_id_r1[0][m] == mdp_id_r1[p][n]) begin
                        near_hit[p][n] = 1;
                        near_ssn[p][n] = mdp_own_r1[0][m];
                    end
                for (int m = 0; m < n; m++)
                    if(mdp_member[p][m] && mdp_id_r1[p][m] == mdp_id_r1[p][n]) begin
                        near_hit[p][n] = 1;
                        near_ssn[p][n] = mdp_own_r1[p][m];
                    end
            end

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                if(!mdp_need[p][n]) dep_ssn[p][n] = '0;
                else if(near_hit[p][n]) dep_ssn[p][n] = near_ssn[p][n];
                else dep_ssn[p][n] = lfst_ssn[p][n];
            end

    // store: ssn = its own number, prev = the store before it. load: ssn = the store to wait for
    always_comb
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) mdp_wait_r1[p][n] = mdp_need[p][n] && (near_hit[p][n] || lfst_hit[p][n]);
    always_comb
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) mdp_ssn_r1[p][n] = (mdp_st_r1[p][n])? mdp_own_r1[p][n] : dep_ssn[p][n];
    always_comb
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) mdp_prev_r1[p][n] = (mdp_st_r1[p][n])? dep_ssn[p][n] : 6'd0;

    // ========== Memory Renaming (MR) ==========
    // The last store of the set is in flight with the same size and a GPR data source: the load takes that
    // register as its destination (state 3). It still issues and checks the value, wrong = replay.
    // State 1,2 : shadow load, normal rename, only reports if it could forward.
    // lw / ld with a GPR destination
    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                mr_int_load[p][n] = u_load[p][n] && insn[p][n].insn[6:0] == 7'h03 &&
                    (insn[p][n].insn[14:12] == 3'd3 || insn[p][n].insn[14:12] == 3'd2) &&
                    insn[p][n].dst_file == NEO_REGFILE_GPR && insn[p][n].dst_count == 1 && insn[p][n].arch_dst != 0;

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                mr_el_r1[p][n] = mdp_set_r1[p][n] && ssit_mr_q[mdp_ix_r1[p][n]] != 0 && n < int'(lane_count[p]) && mr_int_load[p][n];

    // only two read ports per lane: first two loads get them, the third is renamed as normal
    always_comb
        for (int p = 0; p < 2; p++) begin
            for (int k = 0; k < 2; k++) mr_port_v[p][k] = 0;
            for (int k = 0; k < 2; k++) mr_port_lane[p][k] = 0;
            for (int n = 0; n < 4; n++) begin
                if(mr_el_r1[p][n] && !mr_port_v[p][0]) begin
                    mr_port_v[p][0]    = 1;
                    mr_port_lane[p][0] = 2'(n);
                end
                else if(mr_el_r1[p][n] && !mr_port_v[p][1]) begin
                    mr_port_v[p][1]    = 1;
                    mr_port_lane[p][1] = 2'(n);
                end
            end
        end

    always_comb for (int p = 0; p < 2; p++) for (int k = 0; k < 2; k++) mr_port_id[p][k] = mdp_id_r1[p][mr_port_lane[p][k]];
    always_comb for (int p = 0; p < 2; p++) for (int k = 0; k < 2; k++) mr_rd_dv[p][k] = lfst_dv_q[lane_hart[p]][mr_port_id[p][k]];
    always_comb for (int p = 0; p < 2; p++) for (int k = 0; k < 2; k++) mr_rd_dref[p][k] = lfst_dref_q[lane_hart[p]][mr_port_id[p][k]];
    always_comb for (int p = 0; p < 2; p++) for (int k = 0; k < 2; k++) mr_rd_dsz[p][k] = lfst_dsz_q[lane_hart[p]][mr_port_id[p][k]];
    always_comb for (int p = 0; p < 2; p++) for (int k = 0; k < 2; k++) mr_rd_seq[p][k] = lfst_seq_q[lane_hart[p]][mr_port_id[p][k]];

    // which port is mine
    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) mr_k[p][n] = !(mr_port_v[p][0] && mr_port_lane[p][0] == 2'(n));
    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) mr_mine[p][n] = mr_port_v[p][mr_k[p][n]] && mr_port_lane[p][mr_k[p][n]] == 2'(n);

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                mr_size_ok[p][n] = (insn[p][n].insn[14:12] == 3'd3 && mr_rd_dsz[p][mr_k[p][n]] == 2'd3) ||
                    (insn[p][n].insn[14:12] == 3'd2 && mr_rd_dsz[p][mr_k[p][n]] == 2'd2);

    // +24: the store must stay in flight until this load publishes (at most 2 cycles of retire)
    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                mr_alive[p][n] = !retired_v_q[lane_hart[p]] ||
                    younger16(mr_rd_seq[p][mr_k[p][n]], retired_q[lane_hart[p]] + 16'd24);

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                mr_hit[p][n] = mr_mine[p][n] && mdp_need[p][n] && !mdp_st_r1[p][n] && lfst_hit[p][n] && !near_hit[p][n] &&
                    mr_size_ok[p][n] && mr_rd_dv[p][mr_k[p][n]] && mr_alive[p][n];

    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                if(!mr_hit[p][n]) mdp_mr_r1[p][n] = 2'd0;
                else if(ssit_mr_q[mdp_ix_r1[p][n]] == 2'd3) mdp_mr_r1[p][n] = 2'd2;
                else mdp_mr_r1[p][n] = 2'd1;
            end

    always_comb
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) mdp_dref_r1[p][n] = (mr_hit[p][n])? mr_rd_dref[p][mr_k[p][n]] : '0;

    // =====================================================================
    // LFST
    // =====================================================================
    always_comb for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) st_take[p][n] = take[p][n] && mdp_st_r1[p][n];
    always_comb for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) st_write[p][n] = st_take[p][n] && mdp_set_r1[p][n];
    always_comb for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) st_data[p][n] = prepared_publication[p].uops[n].src[1];
    // integer store with a real GPR data source
    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++)
                st_data_ok[p][n] = insn[p][n].insn[6:0] == 7'h23 && st_data[p][n].valid &&
                    st_data[p][n].file == NEO_REGFILE_GPR && !is_zero(st_data[p][n]);

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            ssn_taken[h] = 0;
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++) if(st_take[p][n] && lane_hart[p] == 2'(h)) ssn_taken[h] = ssn_taken[h] + 6'd1;
        end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) ssn_q[h] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) ssn_q[h] <= ssn_q[h] + ssn_taken[h];
    end

    // number used again: old entries with it end, then the new store is written (write wins)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int k = 0; k < 32; k++) lfst_v_q[h][k] <= 0;
        else begin
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++)
                    for (int k = 0; k < 32; k++)
                        if(st_take[p][n] && lfst_ssn_q[lane_hart[p]][k] == mdp_ssn_r1[p][n]) lfst_v_q[lane_hart[p]][k] <= 0;
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++) if(st_write[p][n]) lfst_v_q[lane_hart[p]][mdp_id_r1[p][n]] <= 1;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int k = 0; k < 32; k++) lfst_ssn_q[h][k] <= 0;
        else
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++) if(st_write[p][n]) lfst_ssn_q[lane_hart[p]][mdp_id_r1[p][n]] <= mdp_ssn_r1[p][n];
    end

    // data register is alive only while its store is in flight. Order: sweep, write, flush (last wins)
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int k = 0; k < 32; k++) lfst_dv_q[h][k] <= 0;
        else begin
            for (int h = 0; h < NEO_HARTS; h++)
                if(retired_v_q[h] && !younger16(lfst_seq_q[h][mr_sweep_q[h]], retired_q[h])) lfst_dv_q[h][mr_sweep_q[h]] <= 0;
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++) if(st_write[p][n]) lfst_dv_q[lane_hart[p]][mdp_id_r1[p][n]] <= st_data_ok[p][n];
            for (int h = 0; h < NEO_HARTS; h++)
                for (int k = 0; k < 32; k++)
                    if(ctrl_flush_valid_i[h] && killed16(lfst_seq_q[h][k], ctrl_flush_i[h])) lfst_dv_q[h][k] <= 0;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int k = 0; k < 32; k++) lfst_dref_q[h][k] <= '0;
        else
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++) if(st_write[p][n]) lfst_dref_q[lane_hart[p]][mdp_id_r1[p][n]] <= st_data[p][n];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int k = 0; k < 32; k++) lfst_dsz_q[h][k] <= 0;
        else
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++) if(st_write[p][n]) lfst_dsz_q[lane_hart[p]][mdp_id_r1[p][n]] <= insn[p][n].insn[13:12];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int k = 0; k < 32; k++) lfst_seq_q[h][k] <= 0;
        else
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++) if(st_write[p][n]) lfst_seq_q[lane_hart[p]][mdp_id_r1[p][n]] <= lane_ids[p][n].seq[15:0];
    end

    //每cycle清一個已經retire的entry
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) mr_sweep_q[h] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) mr_sweep_q[h] <= mr_sweep_q[h] + 5'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) retired_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(retire_valid_i[h] && retire_bits_i[h].count != 0)
                    retired_q[h] <= retire_bits_i[h].id[3'(retire_bits_i[h].count - 4'd1)].seq[15:0];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) retired_v_q[h] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) if(retire_valid_i[h] && retire_bits_i[h].count != 0) retired_v_q[h] <= 1;
    end

    // =====================================================================
    // SSIT training (one event per cycle from LSU)
    // =====================================================================
    always_comb tr_violation = mdp_train_valid_i && mdp_train_kind_i == 3'd0;
    always_comb tr_useless = mdp_train_valid_i && mdp_train_kind_i == 3'd1;
    always_comb tr_forward = mdp_train_valid_i && mdp_train_kind_i == 3'd2;
    always_comb tr_mr_good = mdp_train_valid_i && mdp_train_kind_i == 3'd3;
    always_comb tr_mr_stop = mdp_train_valid_i && mdp_train_kind_i == 3'd4;
    always_comb tr_mr_wrong = mdp_train_valid_i && mdp_train_kind_i == 3'd5;
    always_comb tr_li = ssit_index(mdp_train_load_pc_i);
    always_comb tr_si = ssit_index(mdp_train_store_pc_i);
    always_comb tr_lv = ssit_ctr_q[tr_li] != 0;
    always_comb tr_sv = ssit_ctr_q[tr_si] != 0;
    // forward wait: only a load without a set joins, sets never merge here
    always_comb tr_join = mdp_train_valid_i && mdp_train_kind_i == 3'd6 && !tr_lv;

    // no set: new id from the store pc, one set: join it, two sets: the smaller id
    always_comb tr_hash = mdp_train_store_pc_i[5:1] ^ mdp_train_store_pc_i[10:6];
    always_comb begin
        if(!tr_lv && !tr_sv) tr_id = tr_hash;
        else if(!tr_lv) tr_id = ssit_id_q[tr_si];
        else if(!tr_sv) tr_id = ssit_id_q[tr_li];
        else tr_id = (ssit_id_q[tr_li] < ssit_id_q[tr_si])? ssit_id_q[tr_li] : ssit_id_q[tr_si];
    end

    always_comb tr_up = (tr_forward || tr_mr_good) && tr_lv && ssit_ctr_q[tr_li] != 2'd3;
    always_comb tr_down = tr_useless && tr_lv && (ssit_fw_q[tr_li] || mdp_dec_q == '1);
    // strong member that forwards, may start shadow
    always_comb tr_shadow = tr_forward && ssit_ctr_q[tr_li] == 2'd3 && ssit_mr_q[tr_li] == 0 && !ssit_mrx_q[tr_li];

    // load and store can be the same entry, the store write is last
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < SSIT_N; e++) ssit_ctr_q[e] <= 0;
        else begin
            if(tr_violation) ssit_ctr_q[tr_li] <= 2'd3;
            else if(tr_join) ssit_ctr_q[tr_li] <= 2'd2;
            else if(tr_up) ssit_ctr_q[tr_li] <= ssit_ctr_q[tr_li] + 2'd1;
            else if(tr_down) ssit_ctr_q[tr_li] <= ssit_ctr_q[tr_li] - 2'd1;
            if(tr_violation || (tr_join && !tr_sv)) ssit_ctr_q[tr_si] <= 2'd3;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < SSIT_N; e++) ssit_id_q[e] <= 0;
        else begin
            if(tr_violation || tr_join) ssit_id_q[tr_li] <= tr_id;
            if(tr_violation || (tr_join && !tr_sv)) ssit_id_q[tr_si] <= tr_id;
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < SSIT_N; e++) ssit_fw_q[e] <= 0;
        else if(tr_violation) ssit_fw_q[tr_li] <= 0;
        else if(tr_join) ssit_fw_q[tr_li] <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < SSIT_N; e++) ssit_mr_q[e] <= 0;
        else if(tr_mr_stop || tr_mr_wrong) ssit_mr_q[tr_li] <= 0;
        else if(tr_shadow && mr_div_q == '1) ssit_mr_q[tr_li] <= 2'd1;
        else if(tr_mr_good && ssit_mr_q[tr_li] != 0 && ssit_mr_q[tr_li] != 2'd3) ssit_mr_q[tr_li] <= ssit_mr_q[tr_li] + 2'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < SSIT_N; e++) ssit_mrx_q[e] <= 0;
        else if(tr_violation) ssit_mrx_q[tr_li] <= 0;
        else if(tr_mr_wrong) ssit_mrx_q[tr_li] <= 1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) mdp_dec_q <= 0;
        else if(tr_useless && !(tr_lv && ssit_fw_q[tr_li])) mdp_dec_q <= mdp_dec_q + 6'd1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) mr_div_q <= 0;
        else if(tr_shadow) mr_div_q <= mr_div_q + 4'd1;
    end

    // =====================================================================
    // Registers
    // =====================================================================
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int t = 0; t < MEM_TOKENS; t++) memory_q[h][t] <= '0;
        else for (int h = 0; h < NEO_HARTS; h++) for (int t = 0; t < MEM_TOKENS; t++) memory_q[h][t] <= memory_d[h][t];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) loads_q[h] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) loads_q[h] <= loads_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) stores_q[h] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) stores_q[h] <= stores_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) load_killed1_q[h] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) load_killed1_q[h] <= load_killed[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) load_killed2_q[h] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) load_killed2_q[h] <= load_killed1_q[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) seq_q[h] <= 1;
        else for (int h = 0; h < NEO_HARTS; h++) seq_q[h] <= seq_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) barrier_q[h] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) barrier_q[h] <= barrier_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) barrier_id_q[h] <= '0;
        else for (int h = 0; h < NEO_HARTS; h++) barrier_id_q[h] <= barrier_id_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) spair_q[h] <= '0;
        else for (int h = 0; h < NEO_HARTS; h++) spair_q[h] <= spair_d[h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) branch_rr_q[h] <= neo_home_cluster(h);
        else for (int h = 0; h < NEO_HARTS; h++) branch_rr_q[h] <= branch_rr_at[8][h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < 2; e++) sb_v_q[h][e] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < 2; e++) sb_v_q[h][e] <= sb_v_at[8][h][e];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < 2; e++) sb_ref_q[h][e] <= '0;
        else for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < 2; e++) sb_ref_q[h][e] <= sb_ref_at[8][h][e];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < 2; e++) sb_cl_q[h][e] <= 0;
        else for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < 2; e++) sb_cl_q[h][e] <= sb_cl_at[8][h][e];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) ptrb_q[h] <= '0;
        else for (int h = 0; h < NEO_HARTS; h++) ptrb_q[h] <= ptrb_at[8][h];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) slot_pref_q <= 0;
        else slot_pref_q <= slot_pref_at[8];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int c = 0; c < 4; c++) lpub_q[c] <= 0;
        else for (int c = 0; c < 4; c++) lpub_q[c] <= lpub_d[c];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) lrot_q <= 0;
        else lrot_q <= lrot_q + 2'd1;
    end

    // ========== Instruction Buffer ==========
    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            ib_taken[h] = 0;
            for (int p = 0; p < 2; p++) if(lane_hart[p] == 2'(h)) ib_taken[h] += int'(take_count[p]);
        end

    always_comb
        for (int h = 0; h < NEO_HARTS; h++) begin
            ib_put[h] = 0;
            for (int p = 0; p < 2; p++) if(accept[p] && decoded_bits_i[p].hart == 2'(h)) ib_put[h] += int'(decoded_bits_i[p].count);
        end

    // new instructions go behind the tail, lane 1 behind lane 0
    always_comb
        for (int p = 0; p < 2; p++)
            for (int n = 0; n < 4; n++) begin
                int first_;
                first_        = (p == 1 && decode_same && accept[0])? int'(decoded_bits_i[0].count) : 0;
                ib_slot[p][n] = IBW'(int'(ib_head_q[decoded_bits_i[p].hart]) + int'(ib_cnt_q[decoded_bits_i[p].hart]) + first_ + n);
            end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) for (int e = 0; e < IB; e++) ib_q[h][e] <= '0;
        else
            for (int p = 0; p < 2; p++)
                for (int n = 0; n < 4; n++)
                    if(accept[p] && n < int'(decoded_bits_i[p].count))
                        ib_q[decoded_bits_i[p].hart][ib_slot[p][n]] <= decoded_bits_i[p].insn[n];
    end

    // admission closed = flush, buffer is empty again
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) ib_head_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                if(admission_open_i[h]) ib_head_q[h] <= $unsigned(IBW'(int'(ib_head_q[h]) + ib_taken[h]));
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int h = 0; h < NEO_HARTS; h++) ib_cnt_q[h] <= 0;
        else
            for (int h = 0; h < NEO_HARTS; h++)
                ib_cnt_q[h] <= (admission_open_i[h])? (IBW+1)'(int'(ib_cnt_q[h]) - ib_taken[h] + ib_put[h]) : '0;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ib_rr_q <= 0;
        else if(take_valid[0] || take_valid[1]) ib_rr_q <= neo_hart_next(lane_hart[0]);
    end

    // ========== R2 ==========
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int p = 0; p < 2; p++) stage_q[p] <= '0;
        else for (int p = 0; p < 2; p++) stage_q[p] <= stage_d[p];
    end

    always_ff @(posedge clk_i) if(rst_ni) for (int p = 0; p < 2; p++) if(take_valid[p]) publication_q[p] <= publication_d[p];

    always_ff @(posedge clk_i) if(rst_ni) for (int p = 0; p < 2; p++) if(take_valid[p]) delta_q[p] <= prepared_delta[p];

    always_ff @(posedge clk_i) if(rst_ni) for (int p = 0; p < 2; p++) if(take_valid[p]) definition_q[p] <= definition_d[p];

    always_ff @(posedge clk_i) if(rst_ni)
        for (int p = 0; p < 2; p++) for (int n = 0; n < 4; n++) if(take_valid[p]) vector_q[p][n] <= prepared_vector[p][n];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int k = 0; k < 32; k++) rob_took_q[k] <= 0;
        else for (int k = 0; k < 32; k++) rob_took_q[k] <= rob_took_d[k];
    end

    always_ff @(posedge clk_i) if(rst_ni) for (int k = 0; k < 32; k++) rob_slot_q[k] <= rob_slot_d[k];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int k = 0; k < 144; k++) pool_took_q[k] <= 0;
        else for (int k = 0; k < 144; k++) pool_took_q[k] <= pool_took_d[k];
    end

    always_ff @(posedge clk_i) if(rst_ni) for (int k = 0; k < 144; k++) pool_lane_q[k] <= pool_lane_d[k];

    always_ff @(posedge clk_i) if(rst_ni) for (int k = 0; k < 144; k++) pool_ref_q[k] <= pool_ref_d[k];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int q = 0; q < NP; q++) route_v_q[q] <= 0;
        else for (int q = 0; q < NP; q++) route_v_q[q] <= route_v_d[q];
    end

    always_ff @(posedge clk_i) if(rst_ni) for (int q = 0; q < NP; q++) route_lane_q[q] <= route_lane_d[q];

    always_ff @(posedge clk_i) if(rst_ni) for (int q = 0; q < NP; q++) route_pos_q[q] <= route_pos_d[q];

    always_ff @(posedge clk_i) if(rst_ni) for (int q = 0; q < NP; q++) route_part_q[q] <= route_part_d[q];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int q = 0; q < 4; q++) route_cls_q[q] <= 0;
        else for (int q = 0; q < 4; q++) route_cls_q[q] <= route_cls_d[q];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int q = 0; q < NP; q++) issued_q[q] <= 0;
        else for (int q = 0; q < NP; q++) issued_q[q] <= port_v[q];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int q = 0; q < 4; q++) issued_cls_q[q] <= 0;
        else for (int q = 0; q < 4; q++) issued_cls_q[q] <= route_cls_q[q];
    end

    // ========== Vector Ring ==========
    always_ff @(posedge clk_i) if(rst_ni) for (int e = 0; e < VQ; e++) ring_q[e] <= ring_d[e];

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int e = 0; e < VQ; e++) ring_live_q[e] <= 0;
        else for (int e = 0; e < VQ; e++) ring_live_q[e] <= ring_live_d[e];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ring_head_q <= 0;
        else ring_head_q <= ring_head_q + 3'(ring_pops);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ring_tail_q <= 0;
        else ring_tail_q <= ring_tail_q + 3'(ring_pushes);
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) ring_count_q <= 0;
        else ring_count_q <= ring_count_q - ring_pops + ring_pushes;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int p = 0; p < 4; p++) vector_valid_q[p] <= 0;
        else for (int p = 0; p < 4; p++) vector_valid_q[p] <= vector_valid_d[p];
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni) for (int p = 0; p < 4; p++) vector_output_q[p] <= '0;
        else for (int p = 0; p < 4; p++) vector_output_q[p] <= vector_output_d[p];
    end

`ifndef SYNTHESIS
    // ========== Checks ==========
    // A recovery cut belongs to an instruction already published. The entire
    // younger R2 group must therefore lie on the same side of cut/fence.
    always @(posedge clk_i) if(rst_ni)
        for (int p = 0; p < 2; p++) if(stage_q[p].valid)
            for (int n = 0; n < 4; n++) if(n<int'(publication_q[p].count))
                assert(killed(publication_q[p].uops[n].id.arch,ctrl_flush_i[stage_q[p].hart],ctrl_flush_valid_i[stage_q[p].hart]) ==
                       killed(publication_q[p].uops[0].id.arch,ctrl_flush_i[stage_q[p].hart],ctrl_flush_valid_i[stage_q[p].hart]))
                    else $fatal(1,"R2 group crosses recovery cut/fence lane=%0d uop=%0d",p,n);

    always @(posedge clk_i)
        if(rst_ni && init_done_o) begin
            for (int p = 0; p < 2; p++) begin
                if(decoded_valid_i[p] && decoded_ready_o[p]) begin
                    assert (decoded_bits_i[p].count >= 1 && decoded_bits_i[p].count <= 4)
                    else $fatal(1, "invalid decode group");
                    for (int n = 0; n < 4; n++)
                        if(n < int'(decoded_bits_i[p].count) && decoded_bits_i[p].insn[n].serializing)
                            assert (n == int'(decoded_bits_i[p].count) - 1)
                            else $fatal(1, "serializing instruction must terminate group");
                end
            end
            assert (int'(ring_count_q) <= VQ) else $fatal(1, "rename: vector descriptor ring overflow");
            for (int h = 0; h < NEO_HARTS; h++) assert (int'(ib_cnt_q[h]) <= IB) else $fatal(1, "rename: instruction buffer overflow");
            for (int h = 0; h < NEO_HARTS; h++) begin
                assert (int'(loads_q[h]) <= LOAD_CREDITS && int'(stores_q[h]) <= STORE_CREDITS)
                else $fatal(1, "rename: memory tokens over credit");
            end
        end
`ifdef NEO_RTL_ASSERTIONS
    `include "neo_rename_checks.svh"
`endif
`endif

endmodule
