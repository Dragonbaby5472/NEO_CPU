// =====================================================================
// File        : neo_walk_cache_pkg.sv
// Author      : Neo Tsai
// Description : Private PTW cache packets; public MMU/SoC contracts remain unchanged.
// Interface   : package only (walk cache packets and helpers).
// Note        : page_mask only knows 4K / 2M / 1G / 512G; any other shift
//               returns 0.
// =====================================================================
package neo_walk_cache_pkg;
    import neo_contract_types_pkg::*;

    // ========== Packets ==========
    typedef struct packed {
        logic [1:0]  hart;
        logic        guest;
        logic [1:0]  stage;
        logic [2:0]  level;
        logic [63:0] root;
        logic [63:0] root2;
        logic [3:0]  policy;
        logic [55:0] address;
    } walk_key_t; //stage 0 S, 1 VS, 2 G
    typedef struct packed {
        walk_key_t key;
        logic [15:0] generation;
        logic [7:0]  tag;
    } walk_query_t;
    typedef struct packed {
        logic [63:0] pte;
        logic [55:0] pa;
        logic [5:0]  shift;
        logic [7:0]  perm;
        logic [1:0]  pbmt;
    } walk_value_t;
    typedef struct packed {
        walk_query_t query;
        walk_value_t value;
    } walk_fill_t;
    typedef struct packed {
        logic [7:0] tag;
        logic       hit;
        walk_value_t value;
    } walk_answer_t;

    // ========== Helpers ==========
    function automatic logic [55:0] page_mask(input logic [5:0] shift);
        case (shift)
            12: return 56'hfff;
            21: return 56'h1fffff;
            30: return 56'h3fffffff;
            39: return 56'h7fffffffff;
            default: return 0;
        endcase
    endfunction

    function automatic logic pointer_pte(input logic [63:0] p, input logic [2:0] level);
        // D/A/U are reserved for a pointer. G is legal and inherited by S/VS leaves.
        return level != 0 && p[0] && p[3:1] == 0 && p[7:6] == 0 && !p[4] && p[63:54] == 0;
    endfunction

    function automatic neo_context_t ptw_snapshot(input neo_context_t c); //只留PTW要的欄位
        neo_context_t n;
        n                 = '0;
        n.priv            = c.priv;
        n.virtualized     = c.virtualized;
        n.ctx_version     = c.ctx_version;
        n.satp            = c.satp;
        n.vsatp           = c.vsatp;
        n.hgatp           = c.hgatp;
        n.status[12:11]   = c.status[12:11];
        n.status[19:17]   = c.status[19:17];
        n.status[39]      = c.status[39];
        n.vsstatus[19:18] = c.vsstatus[19:18];
        n.hstatus[7]      = c.hstatus[7];
        n.menvcfg[62:61]  = c.menvcfg[62:61];
        n.henvcfg[62:61]  = c.henvcfg[62:61];
        return n;
    endfunction

endpackage
