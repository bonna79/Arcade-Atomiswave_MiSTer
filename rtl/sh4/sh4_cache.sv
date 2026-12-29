`default_nettype wire

/*
    SH-4 port: the SH7091's caches, store queues and the MMU registers the games touch, behind
    HS3's L bus (atomiswave-mister; derived from HS3's cache.sv, BSD-2-Clause, see LICENSE.HS3).
    cpu_core picks this module or HS3's SH7709S cache.sv (parameter SH4).

    GEOMETRY (SH7750 hardware manual, chapter 4): a 16 KB operand cache (512 lines), direct-mapped
    with 32-byte lines, index = address bits 13:5, tag = physical bits 28:10 (19 bits, as the
    address array shows it), as on the chip. THE INSTRUCTION CACHE IS 32 KB here, four times the
    chip's 8 KB (1024 lines, index bits 14:5, the same 19-bit tag): the chip's misses on the
    game traces are mostly conflicts (Samurai Shodown VI 36,217 in 2 million instructions,
    1,808 at 32 KB; Metal Slug 6's heaviest frame 9,320 -> 1,158), and a bigger direct-mapped
    array keeps the fetch path as it is. To keep a bigger cache from holding stale code longer
    than the chip's, it follows the CPU's own stores: a store to a cached line invalidates it
    (a duplicate of the tag and V arrays, read with the data port's address). Flycast, which runs
    every game, fetches from memory, so code is never stale there at all. Not followed: DMA writes.
    The arrays at 0xF0 / 0xF1 keep the chip's view of 256 entries: entry e is the four lines
    {0..3, e}; an address-array write goes to all four (only the one whose index the tag implies
    can ever hit), an associative one to that one, reads and the data array to line {0, e}.
    The games never touch these arrays at run time (system.md).
    Everything the ten games set: CCR = 0x0105 in all of them (both caches on, copy-back for
    P1 by CB and for P0/U0/P3 by !WT); no OC-RAM, no index-mode change (ORA, OIX and IIX
    are kept and read back but do nothing - a simulation note says so if one is set).

    TWO PORTS, EACH WITH HS3's L-BUS PROTOCOL (cache.sv): data on PIPE_L_BUS, instruction
    fetches on PIPE_I_BUS, one access a cycle on each and both in the same cycle; accepted at
    one edge, resolved against the RAM q the next cycle - a hit answers live in that cycle, a
    miss or anything slow dispatches into the FSM, which owns the bus. Each port reads its own
    arrays with its own live address (the operand cache the data port's, the instruction cache
    the fetch port's). When both resolve into the FSM in the same cycle the data access goes
    first and the fetch waits in i_pend; while anything dispatches, neither port accepts.
    (HS3's cache has one port for both; cpu_core merges the pipe's two for it.)

    WHAT DIFFERS FROM HS3's CACHE, apart from the geometry:
      - A dirty line is written back BEFORE its replacement is filled (copy to the write-back
        buffer, drain its 8 longwords, then fill), never in the background. So no buffered
        line can be overtaken by a later uncached access - a DMA started by a register store
        sees every line written back before it. Costs a dirty miss its 8 writes up front.
      - Only an ACCEPTED store commits (acc_d_q): HS3 commits a resolving store hit whether
        or not it was accepted, which is idempotent only if the request is re-presented, and
        a request the trace bench holds for an interrupt is withdrawn instead.
      - The cache instructions on o_D_PREF/o_D_CBOP/o_D_MOVCA (int_pipe.sv):
          PREF   cacheable miss: fill the line (dirty victim written back first);
          OCBI   hit: invalidate, no write-back;
          OCBP   hit: write back if dirty, then invalidate;
          OCBWB  hit and dirty: write back, mark clean;
          MOVCA.L copy-back miss: allocate the line without reading it (dirty victim written
                 back first) - the line's other words keep whatever the array held, as on
                 the chip; a write-through miss is a plain store.
        Each answers the pipe when done (live if nothing had to be written back).
      - TAS.B (the locked pair): a hit in the operand cache is purged first (written back if
        dirty, invalidated), then both accesses go to the bus.
      - CCR at 0xFF00001C; OCI / ICI invalidate the whole cache by walking its lines (S_FLUSH:
        512 clocks, as the games write CCR only at boot) - no write-back, as on the chip.
      - The memory-mapped arrays: 0xF0 / 0xF1 the instruction cache's address and data
        arrays, 0xF4 / 0xF5 the operand cache's. Address-array writes as Flycast's
        sh4_cache.h does them: non-associative ones write back a dirty line first;
        associative ones change V and U on a tag match, writing back a dirty line if the
        new U or V is set. The games write the arrays only at boot.
      - The store queues, QACR0/1, MMUCR and the UTLB arrays (below), unchanged from the
        version first written into cache.sv.
      - No transaction-port package (o_MON_* tie off): that is HS3's chip-level EREQ launch.
      - LINES MOVE AS BURSTS on I_BUS (req_burst): a fill is ONE read request at the missed
        longword, answered by 8 beats in wrapping order (the first answers the pipe); a
        write-back or a store-queue transfer is 8 write beats, one accepted request each (each
        with its own address), answered once after the eighth. HS3 sends every longword as a
        request and waits for its answer.
*/

import cache_pkg::*;

module sh4_cache #(
    parameter        BIG_ENDIAN = 1'b1
) (
    input   wire            i_RST_n,
    input   wire            i_CLK,
    input   wire            i_CEN,

    LBus.slave              PIPE_L_BUS,     //data accesses
    LBus.slave              PIPE_I_BUS,     //instruction fetches
    input   wire            i_I_SQUASH,     //sideband: outstanding fetch is wrong-path; abort its fill
    input   wire            i_PIPE_D_PREF,  //sideband: the data request is a cache-block op (PREF, OCB*)
    input   wire    [1:0]   i_PIPE_D_CBOP,  //with it: 0 PREF, 1 OCBI, 2 OCBP, 3 OCBWB
    input   wire            i_PIPE_D_MOVCA, //sideband: the store is MOVCA.L

    IBus_1.master           I_BUS,
    output  wire            o_MON_VLD,
    output  wire            o_MON_CGEN,
    output  wire            o_MON_CSDR,
    output  wire            o_MON_WR,
    output  wire            o_MON_BST,
    input   wire            i_MON_A2SDR,
    input   wire            i_MON_A3SDR,

    input   wire            i_LMMIO_EXC_HIT,
    input   wire            i_LMMIO_EXC_HIT_LIVE,
    input   wire    [31:0]  i_LMMIO_EXC_RDATA,
    output  wire            o_LMMIO_EXC_WE
);

wire cen = i_CEN;   // (no direct_enable: i_CEN is 1 in the core and every bench, and as a kept enable net it made every
                    // conditional load a feedback LUT, 2026-12-19, room)

//The monitor outputs (HS3's bus monitor; unused by the SH-4 port) carry pulses for a debug build's counters
assign  o_MON_VLD  = 1'b0;
assign  o_MON_CGEN = I_BUS.req_valid && I_BUS.req_ready && !dr_req && (disp_fi || state == S_IFILL_REQ);   //an instruction fill asked for
assign  o_MON_CSDR = I_BUS.req_valid && I_BUS.req_ready && !dr_req && (disp_fd || state == S_DFILL_REQ);   //an operand fill
assign  o_MON_WR   = I_BUS.req_valid && I_BUS.req_ready && dr_req && wb_drain_word == 3'd0;              //a line written out
assign  o_MON_BST  = 1'b0;

//The operand cache: 2**OCB lines of 32 bytes, direct-mapped: 9, the SH-4's 16 KB. It was 32 KB (10) in builds j and k
//for the fights' 14,000 misses a frame, and Animal Basket's title and Metal Slug 6's demo came out with scrambled
//textures on the board: a game that counts on a line having left the cache by the time 16 KB of other data went
//through it (so that a DMA finds it in memory, or a read finds what a DMA wrote) is wrong with a larger one.
localparam int OCB = 9;
localparam logic [1:0] CB_PREF  = 2'd0;
localparam logic [1:0] CB_OCBI  = 2'd1;
localparam logic [1:0] CB_OCBP  = 2'd2;
localparam logic [1:0] CB_OCBWB = 2'd3;

///////////////////////////////////////////////////////////
//////  Local registers: CCR, QACR0/1, MMUCR, the store queues and the UTLB
////

localparam logic [31:0] ADDR_CCR   = 32'hFF00_001C;
localparam logic [31:0] ADDR_MMUCR = 32'hFF00_0010;
localparam logic [31:0] ADDR_QACR0 = 32'hFF00_0038;
localparam logic [31:0] ADDR_QACR1 = 32'hFF00_003C;

logic           ccr_oce, ccr_wt, ccr_cb, ccr_ora, ccr_oix, ccr_ice, ccr_iix;
logic           flush_oc_req;   //CCR.OCI written: walk the operand cache invalid
logic           flush_ic_req;   //CCR.ICI written: walk the instruction cache invalid
wire            flush_req = flush_oc_req || flush_ic_req;
logic   [9:0]   flush_idx;      //1024 instruction-cache lines, the operand cache's lines with them
logic   [1:0]   mm_alias;       //an instruction-cache address-array write: which of entry e's four lines
wire    [31:0]  ccr_rdata = {16'd0, ccr_iix, 6'd0, ccr_ice, ccr_oix, 1'b0, ccr_ora, 2'b00, ccr_cb, ccr_wt, ccr_oce};

/*
    The store queues (SH7750 hardware manual 4.7). SQ0 and SQ1 are 8 longwords each,
    written by stores to 0xE000_0000-0xE3FF_FFFF (address bit 5 picks the queue, bits 4:2
    the longword) and read back by loads there. PREF @Rn with Rn in that area copies the
    queue Rn[5] names out: a burst of eight longword writes on I_BUS from S_SQ_REQ/S_SQ_WAIT, to
    {QACRn[4:2], Rn[25:5]}, or with MMUCR.AT to the UTLB's page (sq_remap below) | Rn[19:5].
    The FSM serialises them like any external run, so the queue cannot change under a
    transfer and later accesses follow it in order.

    With MMUCR.AT: five of the games turn translation on only for the store queues. They
    write their entries through the memory-mapped UTLB arrays (0xF6 address, 0xF7 data) at
    boot, map the SQ area in 1 MB pages, and never touch P0/U0 under translation. So the
    lookup is a table by megabyte of the SQ area, sq_remap, kept the way Flycast keeps it
    (fastmmu.cpp UTLB_Sync): every array write re-reads its entry (S_UTLB_RD/S_UTLB_SYNC)
    and, if the VPN lies in 0xE0-0xE3, files the PPN (masked to the page size) under
    VPN[25:20], whatever V says. The arrays read back as written (V and D shared between
    them); associative address-array writes and data array 2 are not kept. MMUCR.TI clears
    every V. Not modelled: SQMD (user-mode SQ access), and translation of anything else.
*/
//The queues are two RAM copies (MLABs), both written by every store: sq read at the access's address (loads, the
//store's merge), sqb at the drain's word. A PREF copies nothing: the line buffer's drain reads the queue from sqb, and a
//word a store changes before the line is sent is first saved into the line buffer (sq_saved), so the line goes out as
//the queue was at the PREF (2026-12-19, room: were 512 registers, and the PREF copied the 8 words in one clock).
//Registers again, not MLABs (2026-12-20): the timing check has no path from an MLAB's write side, so a word read in the
//clock after its write (a store's merge or a load right after a store to the same longword; sq_save's copy into the
//line buffer) was never checked, and builds with them froze at 115.7 MHz where the same logic ran at 73.6.
(* ramstyle = "logic" *) logic [31:0] sq  [0:15] /*verilator public_flat_rd*/;  //{queue, longword}
(* ramstyle = "logic" *) logic [31:0] sqb [0:15];
logic           dr_sq;              //the line buffer's line is store queue dr_qn's: words not in sq_saved are in sqb
logic           dr_qn;
logic   [7:0]   sq_saved;
logic   [2:0]   qacr0, qacr1;       //QACRn[4:2]
logic   [2:0]   sq_word;            //transfer progress
logic   [31:0]  mmucr;              //as written & FCFC_FF01 (TI reads 0); AT = bit 0
logic   [63:0]  utlb_v, utlb_d;     //per entry V and D (both arrays show them)
logic   [31:0]  utlb_a_mem [0:63];  //address array as written & FFFF_FCFF: VPN, ASID
logic   [31:0]  utlb_d_mem [0:63];  //data array 1 as written: PPN, SZ, PR, C, SH, WT
logic   [18:0]  sq_remap   [0:63];  //PPN[28:10] by megabyte of the SQ area
logic   [31:0]  utlb_a_q, utlb_d_q; //registered reads: the live access's entry in S_IDLE, cur_* else
logic   [18:0]  remap_q;

///////////////////////////////////////////////////////////
//////  Controller state
////

typedef enum logic [4:0] {
    S_IDLE,         //RUNNING: accept live, resolve bram_* one cycle later
    S_STORE_WR,     //write-through store hit: write the word into the line, then memory
    S_ALLOC_WR,     //write-allocate: merge the store into the filled line (U=1)
    S_WBUF_RD,      //write-back: present the first word of the line being written back
    S_WBUF_CAP,     //write-back: capture a word into the buffer and present the next (8 clocks)
    S_DRAIN_REQ,    //write-back: the line out to memory, a burst of 8 write beats
    S_DRAIN_WAIT,
    S_IFILL_REQ,    //instruction line fill: one burst read, 8 longwords from the missed one, wrapping
    S_IFILL_WAIT,
    S_DFILL_REQ,    //operand line fill, the same
    S_DFILL_WAIT,
    S_STORE_REQ,    //write-through of a store
    S_STORE_WAIT,
    S_IBYP_REQ,     //non-cacheable fetch
    S_IBYP_WAIT,
    S_DBYP_REQ,     //non-cacheable data access (also write-through misses, TAS.B)
    S_DBYP_WAIT,
    S_MMRD,         //a cache array access: the RAMs read its entry (dispatched in the resolve cycle)
    S_MMTAG,        //address array (0xF0 / 0xF4): read, or decide a write
    S_MMTAG_WR,     //address array write
    S_MMDATA,       //data array (0xF1 / 0xF5): read or write
    S_SQ_ADDR,      //store-queue transfer: the target (sq_remap read) settles
    S_SQ_REQ,       //store-queue transfer, a burst of 8 write beats
    S_SQ_WAIT,
    S_UTLB_RD,      //a UTLB array write's entry being read back
    S_UTLB_SYNC,    //... and filed into sq_remap
    S_FLUSH,        //CCR.OCI / ICI: invalidate every line
    S_CB_DONE,      //OCBP / OCBWB after their write-back: mark the line, answer the pipe
    S_MOVCA_WR,     //MOVCA.L miss: claim the line (tag, V, U) and write its word
    S_LOCK_INV,     //TAS.B after its write-back: invalidate, then the locked access
    S_REDO          //an access taken during an instruction fill that the fill could not answer: the RAMs read its
                    //entry again (cur_*), and it resolves in S_IDLE like one just accepted
} state_t;

state_t         state;
//The resolve cycle's dispatch is registered (disp_q, disp_st) and taken the clock after: the hit compare off the
//RAMs then feeds these few flops instead of the whole next-state logic (the clock rate). That clock accepts nothing.
logic           disp_q;
state_t         disp_st;

//Where a write-back goes on once its 8 longwords are out.
typedef enum logic [2:0] { AW_DFILL, AW_MMTAG, AW_CB, AW_MOVCA, AW_LOCK } after_wb_t;
after_wb_t      after_wb;

//The access the FSM is serving (captured at its accept edge, held through the excursion).
logic           cur_is_data;
logic   [31:0]  cur_addr;
logic   [31:0]  cur_iaddr;      //the fetch port's, likewise
logic           i_pend;         //a fetch that resolved into the FSM with a data access: it goes next
state_t         i_pend_st;
logic           cur_write;
logic           cur_pref;
logic   [1:0]   cur_cbop;
logic           cur_movca;
logic   [1:0]   cur_size;
logic   [31:0]  cur_wdata;
logic   [3:0]   cur_wstrb;
logic           cur_lock;
logic   [2:0]   fill_word;      //line fill progress: wraps from the missed longword
logic           fill_bad;       //a beat of this fill faulted: the line is left invalid
logic   [2:0]   fill_cnt;       //beats of this fill taken
//An instruction fill runs behind the pipe: once its first longword (the missed one) is answered, both ports accept
//again while the other seven arrive. The line's tag and V are written before the burst (S_IFILL_REQ, a clock in
//which nothing resolves), so the arrays say hit for it; arr keeps its longwords that are not in the array yet shut.
//An access the fill cannot answer (a miss, a longword not here yet, anything that needs the FSM) is kept in cur_*
//and resolved again after the fill (redo_*, S_REDO).
logic           fill_h;         //the missed instruction is its longword's second
logic   [7:0]   arr;            //the fill's longwords in the array
logic   [9:0]   ifl_idx;        //its line
logic           ic_poison;      //a beat of it faulted: the line stays shut until the flush that this asks for is done
logic           redo_d, redo_i;
logic           redo_res;       //this resolve is a second one
logic           blk_d_q;        //the access accepted last edge is to the line an operand fill behind the pipe writes
logic           fl_write, fl_pref;  //an operand fill's own access: a store's (S_ALLOC_WR), a prefetch's
logic   [2:0]   fl_word;
logic   [31:0]  fl_wdata;
logic   [3:0]   fl_wstrb;
logic   [31:0]  fill_base;
logic   [18:0]  victim_tag;     //tag of the line being written back

//write-back buffer: one line, its even and odd longwords (a pair a clock from the fill's copy), written by one of the
//copies at a time (2026-12-19, room: were 256 registers in one array)
(* ramstyle = "logic" *) logic [31:0] wb_e [0:3];      //(registers: see sq above)
(* ramstyle = "logic" *) logic [31:0] wb_o [0:3];
logic   [31:5]  wb_pa;
logic   [2:0]   wb_load_word;
logic   [2:0]   wb_drain_word;
//The line buffer goes out to memory behind the pipe (a write-back's line, a store queue's): dr_pend while it holds a
//line not yet written, dr_act through the burst of 8 beats and its one answer (dr_wait). The FSM's own requests wait
//for it, so memory sees everything in order - but for the fill a write-back made room for, which goes first
//(wb_then_fill: it is another line, and the pipe is waiting for it).
logic           dr_pend, dr_act, dr_wait;
//A write-back before a fill is copied out of the array while the fill is already asked for: the copy reads the
//line's longwords in the fill's order, a clock each from the fill's first clock, and the fill's first beat is at
//least a clock after its request, so every longword is read before it is written.
logic           cap_act, cap_v;
logic   [3:0]   cap_n;
logic   [2:0]   cap_qw;
logic           wb_then_fill;
logic           mem_pending;

//Registered responses (miss / bypass / FSM completions, and live hits the pipe could not
//take in their resolve cycle), held until consumed.
logic           rsp_valid_i;
logic   [15:0]  rsp_inst;
logic           rsp_fault_i;
logic   [15:0]  rsp_sib;
logic           rsp_pair_q;
logic           rsp_valid_d;
logic   [31:0]  rsp_rdata;
logic           rsp_fault_d;

//Bypass-fetch reuse buffer (HS3's): a non-cacheable fetch keeps its longword for the sibling.
logic           ibyp_buf_valid;
logic   [31:2]  ibyp_buf_addr;
logic   [31:0]  ibyp_buf_data;

///////////////////////////////////////////////////////////
//////  Request-edge captures (the access resolving this cycle)
////

logic           bram_is_data;
logic   [31:0]  bram_addr;
logic           bram_write;
logic   [1:0]   bram_size;
logic   [3:0]   bram_wstrb;
logic           bram_pref;
logic   [1:0]   bram_cbop;
logic           bram_movca;
logic           bram_lock;
//The store's word is taken as it leaves the forward (2026-12-28), and repeated over the lanes by its size here
logic   [31:0]  bram_wraw_q;
function automatic logic [31:0] lanes(input logic [31:0] w, input logic [1:0] sz);
    lanes = sz == 2'd0 ? {4{w[7:0]}} : sz == 2'd1 ? {2{w[15:0]}} : w;
endfunction
wire    [31:0]  bram_wdata_q = lanes(bram_wraw_q, bram_size);
logic           cur_wd_ld;      //the access taken into cur_* a clock ago: its word follows from bram_wraw_q
logic           bram_wb_mode_p1;    //P1: copy-back by CCR.CB
logic           bram_region_c;      //cacheable region (not P2/P4)
logic           bram_is_ccr, bram_is_sq, bram_is_qacr0, bram_is_qacr1;
logic           bram_is_mmucr, bram_is_utlba, bram_is_utlbd;
logic           bram_p4;            //P4 (bits 31:29 = 111): handled in the resolve cycle, never off the live address
logic           bram_in_sq;         //the SQ area, PREF included
logic           bram_is_arr;        //a cache array (0xF0, 0xF1, 0xF4, 0xF5)
logic           acc_d_q;
logic           acc_i_q;
logic   [31:0]  ibram_addr;         //the fetch port's access resolving this cycle
wire            ibram_region_c = cacheable(ibram_addr);   //(it was a register, behind the fetch address's selects)

always_comb begin
    case(bram_size)
        2'd0:    bram_wstrb = BIG_ENDIAN ? (4'b1000 >> bram_addr[1:0]) : (4'b0001 << bram_addr[1:0]);
        2'd1:    bram_wstrb = BIG_ENDIAN ? (bram_addr[1] ? 4'b0011 : 4'b1100)
                                         : (bram_addr[1] ? 4'b1100 : 4'b0011);
        default: bram_wstrb = 4'b1111;
    endcase
end

wire            bram_wb_mode      = bram_wb_mode_p1 ? ccr_cb : ~ccr_wt;
wire            bram_cacheable_d  = ccr_oce && bram_region_c && !bram_lock;
wire            bram_lock_c       = ccr_oce && bram_region_c &&  bram_lock;   //TAS.B: purge first
wire            bram_cacheable_i  = ccr_ice && ibram_region_c;
wire    [OCB-1:0] bram_oc_idx     = bram_addr[OCB+4:5];
wire    [5:0]   bram_ent          = bram_addr[13:8];        //UTLB entry

wire            exc_hit       = i_LMMIO_EXC_HIT && !redo_res;      //(latched off the live address: not a second resolve's)
wire            bram_is_lmmio = bram_is_ccr || exc_hit || bram_is_sq || bram_is_qacr0 || bram_is_qacr1 ||
                                bram_is_mmucr || bram_is_utlba || bram_is_utlbd;
wire    [3:0]   sq_wa         = {bram_addr[5], bram_addr[4:2]};   //the store queues' word: one read port for loads and
wire    [31:0]  sq_old        = sq[sq_wa];                       //a store's merge
wire    [31:0]  lmmio_rdata   = bram_is_ccr   ? ccr_rdata :
                                bram_is_sq    ? sq_old :
                                bram_is_qacr0 ? {27'd0, qacr0, 2'b00} :
                                bram_is_qacr1 ? {27'd0, qacr1, 2'b00} :
                                bram_is_mmucr ? mmucr :
                                bram_is_utlba ? {utlb_a_q[31:10], utlb_d[bram_ent], utlb_v[bram_ent], utlb_a_q[7:0]} :
                                bram_is_utlbd ? {utlb_d_q[31:9], utlb_v[bram_ent], utlb_d_q[7:3], utlb_d[bram_ent],
                                                 utlb_d_q[1:0]} :
                                                i_LMMIO_EXC_RDATA;

///////////////////////////////////////////////////////////
//////  Live (accept-edge) classification
////

wire            grant_d      = !PIPE_L_BUS.req_fetch;      //the pipe has a data access up (its l_is_data)
wire            d_req_valid  = PIPE_L_BUS.req_valid;           //(a data access's always)
//synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && d_req_valid && !grant_d) $fatal(1, "sh4_cache: a fetch on the data port");
//synthesis translate_on
wire            i_req_valid  = PIPE_I_BUS.req_valid;
wire    [31:0]  live_addr    = PIPE_L_BUS.req_addr;
wire    [31:0]  ilive_addr   = PIPE_I_BUS.req_addr;
wire            live_pref    = grant_d && i_PIPE_D_PREF;
wire            live_region_c = cacheable(live_addr);
wire            live_cacheable_d = ccr_oce && live_region_c && !PIPE_L_BUS.req_lock;
wire            live_lock_c  = ccr_oce && live_region_c &&  PIPE_L_BUS.req_lock;
wire            live_is_arr  = live_addr[31:24] == 8'hF0 || live_addr[31:24] == 8'hF1 ||
                               live_addr[31:24] == 8'hF4 || live_addr[31:24] == 8'hF5;
wire            live_in_sq   = live_addr[31:26] == 6'b111000;
wire            live_p4      = live_addr[31:29] == 3'b111;
wire            live_is_sq   = live_in_sq && !live_pref;
wire            live_is_ccr  = live_addr == ADDR_CCR;
wire            live_is_qacr0 = live_addr == ADDR_QACR0;
wire            live_is_qacr1 = live_addr == ADDR_QACR1;
wire            live_is_mmucr = live_addr == ADDR_MMUCR;
wire            live_is_utlba = live_addr[31:24] == 8'hF6;
wire            live_is_utlbd = live_addr[31:24] == 8'hF7;
wire            live_is_lmmio = live_is_ccr || i_LMMIO_EXC_HIT_LIVE || live_is_sq || live_is_qacr0 ||
                                live_is_qacr1 || live_is_mmucr || live_is_utlba || live_is_utlbd;
wire    [5:0]   live_ent     = live_addr[13:8];
wire            ibyp_buf_hit = ibyp_buf_valid && (ibram_addr[31:2] == ibyp_buf_addr);  //resolve cycle (the clock rate)
logic   [3:0]   live_wstrb;
always_comb begin
    case(PIPE_L_BUS.req_size)
        2'd0:    live_wstrb = BIG_ENDIAN ? (4'b1000 >> live_addr[1:0]) : (4'b0001 << live_addr[1:0]);
        2'd1:    live_wstrb = BIG_ENDIAN ? (live_addr[1] ? 4'b0011 : 4'b1100)
                                         : (live_addr[1] ? 4'b1100 : 4'b0011);
        default: live_wstrb = 4'b1111;
    endcase
end

//A store-queue transfer's target: with MMUCR.AT the UTLB's page (sq_remap) and Rn[19:5],
//else {QACRn[4:2], Rn[25:5]}; then the longword.
wire    [2:0]   cur_sq_area = cur_addr[5] ? qacr1 : qacr0;
wire    [31:0]  sq_base     = mmucr[0] ? ({3'b000, remap_q, 10'd0} | {12'd0, cur_addr[19:5], 5'd0})
                                       : {3'b000, cur_sq_area, cur_addr[25:5], 5'd0};
wire    [31:0]  sq_addr     = {sq_base[31:5], sq_word, 2'b00};
//A synced UTLB entry's PPN masked to its page size {SZ1, SZ0}: 1K, 4K, 64K, 1M.
wire    [1:0]   utlb_sz     = {utlb_d_q[7], utlb_d_q[4]};
wire    [18:0]  utlb_ppn_pg = utlb_d_q[28:10] & (utlb_sz == 2'd0 ? 19'h7FFFF : utlb_sz == 2'd1 ? 19'h7FFFC :
                                                 utlb_sz == 2'd2 ? 19'h7FFC0 : 19'h7FC00);

///////////////////////////////////////////////////////////
//////  The arrays
////

wire    [OCB-1:0] cur_oc_idx = cur_addr[OCB+4:5];
//The instruction cache's arrays (0xF0 / 0xF1): entry e is lines {0..3, e} (header). An address-array write walks the
//four (mm_alias), an associative one reads and writes the line its tag implies, the rest use line {0, e}.
wire            mm_ic_aw   = !cur_addr[24] && cur_write;
wire    [1:0]   mm_ic_al   = !mm_ic_aw ? 2'b00 : cur_addr[3] ? cur_wdata[14:13] : mm_alias;
wire    [9:0]   cur_ic_idx = {mm_ic_al, cur_addr[12:5]};
wire    [9:0]   cur_if_idx = cur_iaddr[14:5];      //a fetch's line fill
wire            st_ifill   = state == S_IFILL_REQ || state == S_IFILL_WAIT;
wire            st_ifsm    = state == S_IFILL_REQ || state == S_IFILL_WAIT || state == S_IBYP_REQ || state == S_IBYP_WAIT;
//The FSM's word within the line: the write-back copy, a fill beat, or the access's own.
wire    [2:0]   fsm_word   = (state == S_WBUF_RD)  ? wb_load_word :
                             (state == S_WBUF_CAP) ? wb_load_word + 3'd1 :     //the next word, as this one is captured
                             (cap_act && !cap_n[2]) ? {cur_addr[4:3] + cap_n[1:0], 1'b0} :
                             (state == S_IFILL_WAIT || state == S_DFILL_WAIT ||
                              state == S_IFILL_REQ  || state == S_DFILL_REQ) ? fill_word : cur_addr[4:2];

//Read ports: each port's live address while RUNNING (the resolve reads what the accept captured),
//the FSM's line otherwise.
wire            run        = state == S_IDLE;
wire            ibg        = state == S_IFILL_WAIT;        //an instruction fill, behind the pipe
wire            runx       = run || ibg;
//An operand fill behind the pipe (2026-12-14), as the instruction fill above: once its first beat is in (the missed
//word answered) and no write-back copy reads the array beside it, accesses are accepted and resolved again. The fill
//keeps its own line (fill_base) and store (fl_*), so cur_* may take them. Only what touches no operand-array write
//port is clean then: load hits to other lines, local registers, fetch hits; the rest resolves again afterwards
//(redo), store hits included (the fill's beats have the data port). A resolve may fall in S_ALLOC_WR, the clock
//after a store's fill, so that counts too. An access to the fill's own line found by the old tag is blocked (blk_d).
wire            dbg        = state == S_DFILL_WAIT && fill_cnt != 3'd0 && !cap_act;
wire            runa       = runx || dbg;                   //accepts
wire            ures       = dbg || state == S_ALLOC_WR;    //resolves under an operand fill
wire            resr       = runa || state == S_ALLOC_WR;   //resolves
wire    [OCB-1:0] fl_oc_idx = fill_base[OCB+4:5];
wire            st_redo    = state == S_REDO;
wire    [OCB-1:0] oc_ridx  = runa ? live_addr[OCB+4:5] : cur_oc_idx;
wire    [9:0]   ic_ridx    = runa ? ilive_addr[14:5] : st_redo ? cur_iaddr[14:5] : cur_ic_idx;
wire    [2:0]   rword      = runa ? live_addr[4:2]   : fsm_word;
wire    [2:0]   ic_rword   = runa ? ilive_addr[4:2]  : st_redo ? cur_iaddr[4:2] : fsm_word;

logic   [18:0]  oc_tag_q, ic_tag_q;
logic   [1:0]   oc_vu_q;            //{V, U}
logic           ic_v_q;
logic   [31:0]  oc_data_q, ic_data_q;

//Write ports, driven below.
logic           oc_tag_we;  logic [OCB-1:0] oc_tag_waddr;  logic [18:0] oc_tag_wdata;
logic           oc_vu_we;   logic [OCB-1:0] oc_vu_waddr;   logic [1:0]  oc_vu_wdata;
logic           oc_dat_we;  logic [OCB+2:0] oc_dat_waddr; logic [31:0] oc_dat_wdata; logic [3:0] oc_dat_bwe;
logic           oc_dat_two; logic [31:0] oc_dat_wdata2;   //a fill's pair: the even longword and the odd one in one clock
logic   [31:0]  oc_de_q, oc_do_q;                         //the pair read (a write-back's copy takes both)
logic           oc_rsel;
logic           ic_tag_we;  logic [9:0] ic_tag_waddr;  logic [18:0] ic_tag_wdata;
logic           ic_v_we;    logic [9:0] ic_v_waddr;    logic        ic_v_wdata;
logic           ic_dat_we;  logic [12:0] ic_dat_waddr; logic [31:0] ic_dat_wdata;

//The operand arrays' collisions (2026-12-26): the live address, late off the AGU, is compared by itself and runa picks
//after, instead of going through the read index's mux first.
wire            oc_tag_eq = runa ? live_addr[OCB+4:5] == oc_tag_waddr : cur_oc_idx == oc_tag_waddr;
wire            oc_vu_eq  = runa ? live_addr[OCB+4:5] == oc_vu_waddr  : cur_oc_idx == oc_vu_waddr;
wire            oc_dat_eq = runa ? live_addr[OCB+4:3] == oc_dat_waddr[OCB+2:1] :
                                   {cur_oc_idx, fsm_word[2:1]} == oc_dat_waddr[OCB+2:1];
sh4_ram_wt #(.AW(OCB), .DW(19), .BL(1), .EXT_EQ(1)) u_oc_tag  (.i_CLK(i_CLK), .i_EN(cen), .i_RADDR(oc_ridx), .i_EQ(oc_tag_eq),
    .i_WE(oc_tag_we), .i_BWE(1'b1), .i_WADDR(oc_tag_waddr), .i_DI(oc_tag_wdata), .o_DO(oc_tag_q));
sh4_ram_wt #(.AW(OCB), .DW(2),  .BL(1), .EXT_EQ(1)) u_oc_vu   (.i_CLK(i_CLK), .i_EN(cen), .i_RADDR(oc_ridx), .i_EQ(oc_vu_eq),
    .i_WE(oc_vu_we),  .i_BWE(1'b1), .i_WADDR(oc_vu_waddr),  .i_DI(oc_vu_wdata),  .o_DO(oc_vu_q));
//The data in two memories, a line's even longwords and its odd ones: a pair is one read, one write
sh4_ram_wt #(.AW(OCB+2), .DW(32), .BL(4), .EXT_EQ(1)) u_oc_de (.i_CLK(i_CLK), .i_EN(cen), .i_RADDR({oc_ridx, rword[2:1]}), .i_EQ(oc_dat_eq),
    .i_WE(oc_dat_we && (oc_dat_two || !oc_dat_waddr[0])), .i_BWE(oc_dat_bwe), .i_WADDR(oc_dat_waddr[OCB+2:1]),
    .i_DI(oc_dat_wdata), .o_DO(oc_de_q));
sh4_ram_wt #(.AW(OCB+2), .DW(32), .BL(4), .EXT_EQ(1)) u_oc_do (.i_CLK(i_CLK), .i_EN(cen), .i_RADDR({oc_ridx, rword[2:1]}), .i_EQ(oc_dat_eq),
    .i_WE(oc_dat_we && (oc_dat_two || oc_dat_waddr[0])), .i_BWE(oc_dat_bwe), .i_WADDR(oc_dat_waddr[OCB+2:1]),
    .i_DI(oc_dat_two ? oc_dat_wdata2 : oc_dat_wdata), .o_DO(oc_do_q));
always_ff @(posedge i_CLK) if(cen) oc_rsel <= rword[0];
assign  oc_data_q = oc_rsel ? oc_do_q : oc_de_q;
//The read index is the next fetch's address, late (the branch predictor's): the collision is checked after the edge
sh4_ram_wt #(.AW(10), .DW(19), .BL(1), .LATE_BYP(1)) u_ic_tag  (.i_CLK(i_CLK), .i_EN(cen), .i_RADDR(ic_ridx),
    .i_WE(ic_tag_we), .i_BWE(1'b1), .i_WADDR(ic_tag_waddr), .i_DI(ic_tag_wdata), .o_DO(ic_tag_q));
sh4_ram_wt #(.AW(10), .DW(1),  .BL(1), .LATE_BYP(1)) u_ic_v    (.i_CLK(i_CLK), .i_EN(cen), .i_RADDR(ic_ridx),
    .i_WE(ic_v_we),   .i_BWE(1'b1), .i_WADDR(ic_v_waddr),   .i_DI(ic_v_wdata),   .o_DO(ic_v_q));
sh4_ram_wt #(.AW(13), .DW(32), .BL(1), .LATE_BYP(1), .WR_LATE(1)) u_ic_data (.i_CLK(i_CLK), .i_EN(cen), .i_RADDR({ic_ridx, ic_rword}),
    .i_WE(ic_dat_we), .i_BWE(1'b1), .i_WADDR(ic_dat_waddr), .i_DI(ic_dat_wdata), .o_DO(ic_data_q));
//The store snoop: copies of the tag and V arrays, written with them, read with the data port's live address.
logic   [18:0]  ics_tag_q;
logic           ics_v_q;
sh4_ram_wt #(.AW(10), .DW(19), .BL(1)) u_ics_tag (.i_CLK(i_CLK), .i_EN(cen), .i_RADDR(live_addr[14:5]),
    .i_WE(ic_tag_we), .i_BWE(1'b1), .i_WADDR(ic_tag_waddr), .i_DI(ic_tag_wdata), .o_DO(ics_tag_q));
sh4_ram_wt #(.AW(10), .DW(1),  .BL(1)) u_ics_v   (.i_CLK(i_CLK), .i_EN(cen), .i_RADDR(live_addr[14:5]),
    .i_WE(ic_v_we),   .i_BWE(1'b1), .i_WADDR(ic_v_waddr),   .i_DI(ic_v_wdata),   .o_DO(ics_v_q));

///////////////////////////////////////////////////////////
//////  Resolve of the access accepted last edge
////

wire    [18:0]  bram_tag  = tag_of(bram_addr);
wire            oc_hit    = oc_vu_q[1] && (oc_tag_q == bram_tag);
wire            oc_dirty  = oc_vu_q[1] && oc_vu_q[0];      //the indexed line (hit or victim)
//a longword of the line being filled that is not in the array yet
wire            blk_i     = (ibg || ic_poison) && (ibram_addr[14:5] == ifl_idx) && !arr[ibram_addr[4:2]];
wire            ic_hit    = ic_v_q && (ic_tag_q == tag_of(ibram_addr)) && !blk_i;

//A cache-block op that needs no FSM: PREF hits, OCBI always, OCBP/OCBWB unless a dirty hit.
wire            cb_clean  = (bram_cbop == CB_PREF) ? oc_hit :
                            (bram_cbop == CB_OCBI) ? 1'b1 : !(oc_hit && oc_dirty);
wire            blk_d     = ures && blk_d_q;            //the operand fill's own line, under that fill
wire            res_d     = resr && acc_d_q && bram_is_data;    //a data access resolves now

wire            run_d_hit_load  = bram_is_data && !bram_write && !bram_pref && bram_cacheable_d && oc_hit && !blk_d;
wire            run_d_cb_ack    = bram_is_data && bram_pref && bram_cacheable_d && cb_clean && !ures;
wire            run_d_lmmio_read = bram_is_data && !bram_write && bram_is_lmmio;
wire            res_d_valid = run_d_hit_load || run_d_cb_ack || run_d_lmmio_read;
//The data is the one line's word whatever the hit says (direct-mapped): the hit rides rsp_hit_d to the pipe's aligner,
//so the tag compare stays off the load-data path (the clock rate). PREF and OCB* acks carry no data.
wire    [31:0]  res_d_rdata = run_d_lmmio_read ? lmmio_rdata : oc_data_q;
wire            res_i_valid = bram_cacheable_i && ic_hit;
wire    [15:0]  res_i_inst  = pick_inst(ic_data_q, ibram_addr[1], BIG_ENDIAN);
wire    [15:0]  res_i_sib   = pick_inst(ic_data_q, !ibram_addr[1], BIG_ENDIAN);

//A store resolving now (any: cached or not, hit or miss) to a line the instruction cache holds drops that line.
//(Not at a second resolve: the first did it, and the copies were not read for this one.)
wire            snp_inv = res_d && !redo_res && bram_write && !bram_p4 && ics_v_q && (ics_tag_q == bram_tag);

//A copy-back store hit commits its bytes at this resolve edge.
wire            st_hit_wb = res_d && !ures && bram_write && !bram_pref && bram_cacheable_d && bram_wb_mode && oc_hit;

//Resolve-site dispatch: the access leaves S_IDLE (or posts a registered response) here, so the
//next one may not be accepted this edge. Classify-only cases dispatched at their own accept.
//P4 accesses dispatch here (not off the live address, for the clock rate): the arrays, the peripherals (to the bus),
//the SQ PREF's transfer; local-register writes that change what the next access sees (CCR, MMUCR, the UTLB arrays)
//hold it off a clock. Local reads, SQ and QACR writes are clean.
wire            lm_hold = bram_write && (bram_is_ccr || bram_is_mmucr || bram_is_utlba || bram_is_utlbd);
`ifdef XQ
wire            sq_free = runx && !dr_pend && !cap_act;     //(registers)
wire    [31:0]  sq_base_r = mmucr[0] ? ({3'b000, remap_q, 10'd0} | {12'd0, bram_addr[19:5], 5'd0})
                                     : {3'b000, bram_addr[5] ? qacr1 : qacr0, bram_addr[25:5], 5'd0};
`else
wire            sq_free = 1'b0;
`endif
wire            sq_now  = acc_d_q && bram_pref && bram_in_sq && sq_free;
wire            d_clean = bram_pref        ? ((bram_in_sq && sq_free) || !bram_in_sq && (!bram_cacheable_d || (cb_clean && !ures))) :
                          bram_p4          ? (bram_is_lmmio && !bram_is_arr && !lm_hold) :
                          bram_lock_c      ? 1'b0 :
                          bram_cacheable_d ? (oc_hit && !blk_d && !(bram_write && (!bram_wb_mode || ures))) :
                                             1'b0;      //uncached: out on the bus (dispatched here, not at the accept)
wire            i_clean = bram_cacheable_i && ic_hit;      //an uncached fetch is served in its resolve cycle
wire            z_ok    = (!acc_d_q || d_clean) && (!acc_i_q || i_clean);

///////////////////////////////////////////////////////////
//////  L-bus handshakes (HS3's)
////

wire            hit_rsp_d = resr && acc_d_q && res_d_valid;
wire            hit_rsp_i = resr && acc_i_q && res_i_valid;
wire            rsp_d_act = hit_rsp_d || rsp_valid_d;
wire            rsp_i_act = hit_rsp_i || rsp_valid_i;

assign  PIPE_L_BUS.rsp_valid      = rsp_d_act;
assign  PIPE_L_BUS.rsp_fetch      = 1'b0;
//Which word is the answer: the registered one while its valid bit is up, else the array's (2026-12-20). The two are
//never up together (an access is accepted only with no registered answer waiting; checked below), so this is
//hit_rsp_d's choice wherever there is an answer, without the tag compare in it: at 115.7 MHz the compare's late hit let
//a bit of the last missed word into the load right after a store.
assign  PIPE_L_BUS.rsp_rdata      = rsp_valid_d ? rsp_rdata : res_d_rdata;
assign  PIPE_L_BUS.rsp_rdata_hit  = res_d_rdata;
assign  PIPE_L_BUS.rsp_rdata_miss = rsp_rdata;
assign  PIPE_L_BUS.rsp_hit_d      = !rsp_valid_d;
assign  PIPE_L_BUS.rsp_inst       = 16'd0;
assign  PIPE_L_BUS.rsp_inst_sib   = 16'd0;
assign  PIPE_L_BUS.rsp_pair       = 1'b0;
assign  PIPE_L_BUS.rsp_dfault     = rsp_valid_d && rsp_fault_d;
assign  PIPE_L_BUS.rsp_ifault     = 1'b0;

assign  PIPE_I_BUS.rsp_valid      = rsp_i_act;
assign  PIPE_I_BUS.rsp_fetch      = 1'b1;
assign  PIPE_I_BUS.rsp_rdata      = 32'd0;
//Fetch split feed (like the D side's): the live line halfwords and the held ones, with the hit select, so the pipe's
//GPR read-address arms decode both in parallel and the select only picks at the end.
assign  PIPE_I_BUS.rsp_rdata_hit  = {res_i_inst, res_i_sib};
assign  PIPE_I_BUS.rsp_rdata_miss = {rsp_inst, rsp_sib};
//The select is a register, the held answer's valid bit (2026-12-25): a held answer and a live hit exclude each other, and
//with neither the words are not read. The tag compare is left to rsp_valid alone.
assign  PIPE_I_BUS.rsp_hit_d      = !rsp_valid_i;
assign  PIPE_I_BUS.rsp_inst       = rsp_valid_i ? rsp_inst : res_i_inst;
assign  PIPE_I_BUS.rsp_inst_sib   = rsp_valid_i ? rsp_sib : res_i_sib;
assign  PIPE_I_BUS.rsp_pair       = rsp_valid_i ? rsp_pair_q : !ibram_addr[1];
//synthesis translate_off
always @(posedge i_CLK) if(i_RST_n && hit_rsp_i && rsp_valid_i) $fatal(1, "a held fetch answer and a live hit at once");
//synthesis translate_on
assign  PIPE_I_BUS.rsp_dfault     = 1'b0;
assign  PIPE_I_BUS.rsp_ifault     = rsp_valid_i && rsp_fault_i;

wire            cons_d = rsp_d_act && PIPE_L_BUS.rsp_ready;
wire            cons_i = rsp_i_act && PIPE_I_BUS.rsp_ready;

wire            redo        = redo_d || redo_i;
wire            fill_got    = fill_cnt != 3'd0;        //the missed longword is answered: no fetch before that
wire            d_req_ready = runa && !cap_act && !disp_q && !i_pend && !redo && !flush_req && !rsp_valid_d && z_ok;
//No held-response term (was !rsp_valid_i): the pipeline asks for a fetch only with no response outstanding or as it
//consumes it (int_pipe early_i_req_raw_valid: !fetch_pending || if_accept), so a held response leaving this edge frees
//the port for the next fetch in the same clock (dual issue: the ahead fetch held behind the pair slot no longer costs
//its successor/predicted target a clock), without the pipeline's consume cone (rsp_ready) on this ready. Sim-checked.
//Nor the fetch's own hit (i_clean): with a fetch resolving, the next one is asked for only as its response is taken,
//which a hit alone gives. Sim-checked too.
wire            i_req_ready = runa && !cap_act && (!ibg || fill_got) && !disp_q && !i_pend && !redo && !flush_req &&
                              (!acc_d_q || d_clean);
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_req_valid && i_req_ready && !z_ok)
    $fatal(1, "sh4_cache: a fetch taken while the one before it misses");
always @(posedge i_CLK) if(cen && i_req_valid && rsp_valid_i && !PIPE_I_BUS.rsp_ready)
    $fatal(1, "sh4_cache: a fetch asked for while a held fetch response stays");
// synthesis translate_on
assign  PIPE_L_BUS.req_ready = d_req_ready;
assign  PIPE_I_BUS.req_ready = i_req_ready;

wire            acc_d_nx = d_req_valid && d_req_ready;
wire            acc_i_nx = i_req_valid && i_req_ready;

assign  o_LMMIO_EXC_WE = acc_d_nx && PIPE_L_BUS.req_write && i_LMMIO_EXC_HIT_LIVE;

///////////////////////////////////////////////////////////
//////  External bus (one master: the FSM)
////

wire            st_fill = (state == S_IFILL_REQ) || (state == S_DFILL_REQ);
wire            dr_busy = dr_pend;                  //the line buffer holds a line not yet sent
wire            dr_req  = dr_act && !dr_wait;
`ifdef XF
logic           ovt_ne;                     //the fill about to be asked for is not the buffer's line (a clock ago, registers)
wire    [23:5]  ovt_a   = (run && (disp_fi || i_pend)) ? cur_iaddr[23:5] : fill_base[23:5];
always_ff @(posedge i_CLK) ovt_ne <= ovt_a != wb_pa[23:5];
`ifdef XFA
wire            ovt     = st_fill && ovt_ne;                //always
`else
wire            ovt     = st_fill && ovt_ne && I_BUS.wr_hold;    //only while the second-level cache takes no write
`endif
wire            dr_hold = I_BUS.wr_hold || ovt || disp_fi || disp_fd;
`else
wire            ovt     = 1'b0;
wire            dr_hold = 1'b0;
`endif
wire            fsm_req = !mem_pending && !dr_act && (!dr_pend || ovt || (state == S_DFILL_REQ && wb_then_fill)) &&
                          (st_fill || (state == S_IBYP_REQ) || (state == S_STORE_REQ) || (state == S_DBYP_REQ));
wire            fsm_take = fsm_req && I_BUS.req_ready;
//A fill's request goes out in the dispatch clock already (nothing resolves in it, as in the fill's own request
//state, which it then skips): its address is in the captures
//(disp_q is up in S_IDLE only: taken there the clock after it is set. The state is left out, 2026-12-28)
wire            disp_fi  = disp_q && (disp_st == S_IFILL_REQ);
`ifdef XD
wire            disp_dv  = disp_q && (disp_st == S_WBUF_RD) && (after_wb == AW_DFILL);
`else
wire            disp_dv  = 1'b0;
`endif
wire            disp_fd  = (disp_q && (disp_st == S_DFILL_REQ)) || disp_dv;
`ifdef XU
wire            disp_fu  = disp_q && (disp_st == S_DBYP_REQ) && !cur_write && !cur_lock;
`else
wire            disp_fu  = 1'b0;
`endif
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && disp_q && !run) $fatal(1, "sh4_cache: a dispatch outside S_IDLE, state=%0d", state);
// synthesis translate_on
wire            disp_req = (disp_fi || disp_fd || disp_fu) && !dr_act && !dr_pend;
wire            disp_take = disp_req && I_BUS.req_ready;
assign  I_BUS.req_valid = fsm_req || dr_req || disp_req;
assign  I_BUS.req_write = dr_req || (state == S_STORE_REQ) || (state == S_DBYP_REQ && cur_write);
assign  I_BUS.req_size  = (!dr_req && (state == S_DBYP_REQ || state == S_STORE_REQ || disp_fu)) ? cur_size : 2'd2;
assign  I_BUS.req_burst = dr_req || st_fill || (disp_req && !disp_fu);    //a line: 1 read / 8 write beats
assign  I_BUS.req_addr  = dr_req                ? {wb_pa, wb_drain_word, 2'b00} :
                          disp_fi               ? {cur_iaddr[31:2], 2'b00} :
                          (st_fill || disp_fd)   ? (fill_base + {27'd0, fill_word, 2'b00}) :
                          (state == S_IBYP_REQ)  ? {cur_iaddr[31:2], 2'b00} : cur_addr;
wire    [31:0]  wb_word = (dr_sq && !sq_saved[wb_drain_word]) ? sqb[{dr_qn, wb_drain_word}] :
                          wb_drain_word[0] ? wb_o[wb_drain_word[2:1]] : wb_e[wb_drain_word[2:1]];
assign  I_BUS.req_wdata = dr_req ? wb_word : cur_wdata;
assign  I_BUS.req_wstrb = dr_req ? 4'b1111 : (st_fill || (disp_req && !disp_fu)) ? 4'b0000 : cur_wstrb;
assign  I_BUS.req_lock  = !dr_req && (state == S_DBYP_REQ) && cur_lock;
assign  I_BUS.req_dack    = 1'b0;
assign  I_BUS.req_dack_ch = 1'b0;
assign  I_BUS.req_saddr   = 1'b0;
//An operand fill takes two longwords a beat (the second-level cache gives a line it has that way: four beats)
assign  I_BUS.req_pairs   = !dr_req && ((state == S_DFILL_REQ) || (disp_fd && disp_req));
wire            fsm_wait = (state == S_IFILL_WAIT) || (state == S_IBYP_WAIT) || (state == S_DFILL_WAIT) ||
                           (state == S_STORE_WAIT) || (state == S_DBYP_WAIT);
wire            fsm_rsp_ready = mem_pending && fsm_wait;
assign  I_BUS.rsp_ready = fsm_rsp_ready || dr_wait;
wire            bus_rsp = I_BUS.rsp_valid && fsm_rsp_ready;

wire            fill_first = fill_cnt == 3'd0;
wire            fill_last  = fill_cnt == 3'd7;
wire            fill_end   = I_BUS.rsp_two ? (fill_cnt == 3'd3) : fill_last;   //an operand fill's last beat (pairs: four)

//The memory-mapped arrays, by the FSM's access (cur_addr): bit 26 picks the operand cache's
//(0xF4/0xF5) over the instruction cache's (0xF0/0xF1), bit 3 an associative write.
wire            mm_oc    = cur_addr[26];
wire            mm_assoc = cur_addr[3];
wire            mm_oc_match = oc_vu_q[1] && (oc_tag_q == cur_wdata[28:10]);
//The operand cache's address array has the SH-4's 512 entries; with 1024 lines (OCB 10) entry e is lines {0, e} and
//{1, e}. A write to it does what it says on line {0, e}, then line {1, e} is written back if dirty and made invalid
//(a second pass, as a plain write of 0): whatever a program purges or invalidates through the array is gone from both.
wire            oc_alias_go = (OCB == 10) && mm_oc && cur_write && !cur_addr[24] && !cur_addr[14];
wire            mm_ic_match = ic_v_q     && (ic_tag_q == cur_wdata[28:10]);

///////////////////////////////////////////////////////////
//////  Array write ports
////

always_comb begin
    oc_tag_we = 1'b0; oc_tag_waddr = cur_oc_idx; oc_tag_wdata = tag_of(cur_addr);
    oc_vu_we  = 1'b0; oc_vu_waddr  = runx ? bram_oc_idx : cur_oc_idx; oc_vu_wdata = 2'b00;
    oc_dat_we = 1'b0; oc_dat_waddr = {cur_oc_idx, cur_addr[4:2]}; oc_dat_wdata = cur_wdata; oc_dat_bwe = cur_wstrb;
    oc_dat_two = 1'b0; oc_dat_wdata2 = I_BUS.rsp_rdata2;
    ic_tag_we = 1'b0; ic_tag_waddr = st_ifill ? ifl_idx : cur_ic_idx;
    ic_tag_wdata = st_ifill ? tag_of(fill_base) : tag_of(cur_addr);
    ic_v_we   = 1'b0; ic_v_waddr   = st_ifill ? ifl_idx : cur_ic_idx; ic_v_wdata  = 1'b0;
    ic_dat_we = 1'b0; ic_dat_waddr = {ifl_idx, fill_word}; ic_dat_wdata = I_BUS.rsp_rdata;
    unique case(state)
        S_STORE_WR: oc_dat_we = 1'b1;
        S_ALLOC_WR: begin                   //the store's bytes into its line, from the fill's own copy
            oc_dat_waddr = {fl_oc_idx, fl_word};
            oc_dat_wdata = fl_wdata;
            oc_dat_bwe   = fl_wstrb;
            oc_dat_we    = 1'b1;
        end
        S_MOVCA_WR: begin
            oc_dat_we = 1'b1;
            oc_tag_we = 1'b1;
            oc_vu_we  = 1'b1; oc_vu_wdata = 2'b11;
        end
        S_DFILL_WAIT: begin
            oc_tag_waddr = fl_oc_idx; oc_tag_wdata = tag_of(fill_base);
            oc_vu_waddr  = fl_oc_idx;
            oc_dat_waddr = {fl_oc_idx, fill_word};
            oc_dat_wdata = I_BUS.rsp_rdata;
            oc_dat_bwe   = 4'b1111;
            oc_dat_we    = bus_rsp && !I_BUS.rsp_fault;
            oc_dat_two   = I_BUS.rsp_two;
            if(bus_rsp && I_BUS.rsp_fault) begin oc_vu_we = 1'b1; oc_vu_wdata = 2'b00; end
            else if(bus_rsp && fill_end && !fill_bad) begin
                oc_tag_we = 1'b1;
                oc_vu_we  = 1'b1; oc_vu_wdata = {1'b1, fl_write};
            end
        end
        S_IFILL_REQ: begin                  //the line is claimed before its burst (nothing resolves in this state)
            ic_tag_we = 1'b1;
            ic_v_we   = 1'b1; ic_v_wdata = 1'b1;
        end
        S_IFILL_WAIT: ic_dat_we = bus_rsp && !I_BUS.rsp_fault;
        S_CB_DONE: begin
            oc_vu_we = 1'b1;
            oc_vu_wdata = (cur_cbop == CB_OCBWB) ? 2'b10 : 2'b00;
        end
        S_LOCK_INV: begin oc_vu_we = 1'b1; oc_vu_wdata = 2'b00; end
        S_MMTAG_WR: begin
            if(mm_oc) begin
                oc_tag_wdata = cur_wdata[28:10];
                oc_tag_we    = !mm_assoc;
                oc_vu_we     = 1'b1; oc_vu_wdata = {cur_wdata[0], cur_wdata[1]};
            end
            else begin
                ic_tag_wdata = cur_wdata[28:10];
                ic_tag_we    = !mm_assoc;
                ic_v_we      = 1'b1; ic_v_wdata = cur_wdata[0];
            end
        end
        S_MMDATA: begin
            oc_dat_bwe   = 4'b1111;
            oc_dat_we    = cur_write && mm_oc;
            ic_dat_waddr = {cur_ic_idx, cur_addr[4:2]};
            ic_dat_wdata = cur_wdata;
            ic_dat_we    = cur_write && !mm_oc;
        end
        S_FLUSH: begin
            oc_vu_waddr = flush_idx[OCB-1:0];
            oc_vu_we    = flush_oc_req && (OCB == 10 || !flush_idx[9]); oc_vu_wdata = 2'b00;
            ic_v_waddr  = flush_idx;
            ic_v_we     = flush_ic_req; ic_v_wdata = 1'b0;
        end
        default: ;
    endcase
    if(disp_fi) begin                       //an instruction fill's line claimed in the dispatch clock
        ic_tag_we = 1'b1; ic_tag_waddr = cur_iaddr[14:5]; ic_tag_wdata = tag_of(cur_iaddr);
        ic_v_we   = 1'b1; ic_v_waddr   = cur_iaddr[14:5]; ic_v_wdata = 1'b1;
    end
    //what a resolving access writes (RUNNING, and behind an instruction fill, whose own writes are the data above)
    if(runx) begin
        //copy-back store hit: the bytes, and U if not already set
        oc_dat_waddr = {bram_oc_idx, bram_addr[4:2]};
        oc_dat_wdata = bram_wdata_q;
        oc_dat_bwe   = bram_wstrb;
        oc_dat_we    = st_hit_wb;
        if(st_hit_wb && !oc_vu_q[0]) begin oc_vu_we = 1'b1; oc_vu_wdata = 2'b11; end
        //a cache-block op or TAS.B on a hit that needs no write-back
        if(res_d && oc_hit && bram_pref && bram_cacheable_d &&
           (bram_cbop == CB_OCBI || (bram_cbop == CB_OCBP && !oc_dirty))) begin
            oc_vu_we = 1'b1; oc_vu_wdata = 2'b00;
        end
        if(res_d && oc_hit && bram_lock_c && !oc_dirty) begin oc_vu_we = 1'b1; oc_vu_wdata = 2'b00; end
    end
    //(a store resolving under an operand fill drops the instruction line too: the redo that follows does not)
    if(snp_inv) begin ic_v_we = 1'b1; ic_v_waddr = bram_addr[14:5]; ic_v_wdata = 1'b0; end
end

///////////////////////////////////////////////////////////
//////  Sequencer
////

logic           d_go;       //sequencer temporary: the data access resolving now dispatches into the FSM
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        d_go = 1'b0;
        ccr_oce <= 1'b0; ccr_wt <= 1'b0; ccr_cb <= 1'b0; ccr_ora <= 1'b0; ccr_oix <= 1'b0;
        ccr_ice <= 1'b0; ccr_iix <= 1'b0;
        flush_oc_req  <= 1'b0;
        flush_ic_req  <= 1'b0;
        flush_idx     <= 10'd0;
        mm_alias      <= 2'd0;
        qacr0         <= 3'd0;
        qacr1         <= 3'd0;
        sq_word       <= 3'd0;
        mmucr         <= 32'd0;
        utlb_v        <= 64'd0;
        utlb_d        <= 64'd0;
        state         <= S_IDLE;
        disp_q        <= 1'b0;
        disp_st       <= S_IDLE;
        after_wb      <= AW_DFILL;
        cur_is_data   <= 1'b0;
        cur_addr      <= 32'd0;
        cur_iaddr     <= 32'd0;
        i_pend        <= 1'b0;
        i_pend_st     <= S_IDLE;
        ibram_addr    <= 32'd0;
        cur_write     <= 1'b0;
        cur_pref      <= 1'b0;
        cur_cbop      <= 2'd0;
        cur_movca     <= 1'b0;
        cur_size      <= 2'd0;
        cur_wdata     <= 32'd0;
        cur_wstrb     <= 4'd0;
        cur_lock      <= 1'b0;
        fill_word     <= 3'd0;
        fill_bad      <= 1'b0;
        fill_cnt      <= 3'd0;
        fill_h        <= 1'b0;
        arr           <= 8'd0;
        ifl_idx       <= 10'd0;
        ic_poison     <= 1'b0;
        redo_d        <= 1'b0;
        redo_i        <= 1'b0;
        redo_res      <= 1'b0;
        blk_d_q       <= 1'b0;
        fl_write      <= 1'b0;
        fl_pref       <= 1'b0;
        fl_word       <= 3'd0;
        fl_wdata      <= 32'd0;
        fl_wstrb      <= 4'd0;
        fill_base     <= 32'd0;
        victim_tag    <= 19'd0;
        dr_sq         <= 1'b0;
        dr_qn         <= 1'b0;
        wb_pa         <= 27'd0;
        wb_load_word  <= 3'd0;
        wb_drain_word <= 3'd0;
        dr_pend       <= 1'b0;
        dr_act        <= 1'b0;
        dr_wait       <= 1'b0;
        wb_then_fill  <= 1'b0;
        cap_act       <= 1'b0;
        cap_v         <= 1'b0;
        cap_n         <= 4'd0;
        cap_qw        <= 3'd0;
        mem_pending   <= 1'b0;
        rsp_valid_i   <= 1'b0;
        rsp_inst      <= 16'd0;
        rsp_fault_i   <= 1'b0;
        rsp_sib       <= 16'd0;
        rsp_pair_q    <= 1'b0;
        rsp_valid_d   <= 1'b0;
        rsp_rdata     <= 32'd0;
        rsp_fault_d   <= 1'b0;
        ibyp_buf_valid <= 1'b0;
        ibyp_buf_addr  <= 30'd0;
        ibyp_buf_data  <= 32'd0;
        bram_is_data  <= 1'b0;
        bram_addr     <= 32'd0;
        bram_write    <= 1'b0;
        bram_size     <= 2'd0;
        bram_pref     <= 1'b0;
        bram_cbop     <= 2'd0;
        bram_movca    <= 1'b0;
        bram_lock     <= 1'b0;
        bram_wraw_q   <= 32'd0;
        cur_wd_ld     <= 1'b0;
        bram_wb_mode_p1 <= 1'b0;
        bram_region_c <= 1'b0;
        bram_is_ccr   <= 1'b0;
        bram_is_sq    <= 1'b0;
        bram_is_qacr0 <= 1'b0;
        bram_is_qacr1 <= 1'b0;
        bram_is_mmucr <= 1'b0;
        bram_is_utlba <= 1'b0;
        bram_is_utlbd <= 1'b0;
        bram_p4       <= 1'b0;
        bram_in_sq    <= 1'b0;
        bram_is_arr   <= 1'b0;
        acc_d_q       <= 1'b0;
        acc_i_q       <= 1'b0;
    end
    else begin if(cen) begin
        ////////  Registered-response retirement and live-response holding (HS3's)
        if(cons_i && rsp_valid_i) rsp_valid_i <= 1'b0;
        if(cons_d && rsp_valid_d) rsp_valid_d <= 1'b0;
        if(hit_rsp_i) begin                     //data: no consume term on its enable (rsp_valid_i qualifies it)
            rsp_inst    <= res_i_inst;
            rsp_sib     <= res_i_sib;
            rsp_pair_q  <= !ibram_addr[1];
        end
        if(hit_rsp_i && !cons_i) begin
            rsp_fault_i <= 1'b0;
            rsp_valid_i <= 1'b1;
        end
        if(hit_rsp_d && !cons_d) begin
            rsp_rdata   <= res_d_rdata;
            rsp_fault_d <= 1'b0;
            rsp_valid_d <= 1'b1;
        end
        if(I_BUS.req_valid && I_BUS.req_ready && I_BUS.req_write)
            ibyp_buf_valid <= 1'b0;

        unique case(state)
            //RUNNING: the resolve site (the access accepted last edge) and the live site (the one
            //accepted this edge, classify-only targets) - z_ok keeps them from both moving state.
            S_IDLE: begin
                d_go = 1'b0;
                if(disp_q) begin                            //the resolve cycle's dispatch, a clock later
                    state  <= disp_st;
                    disp_q <= 1'b0;
                    if(disp_st == S_IFILL_REQ) begin        //a fetch's fill: from its own address
                        fill_base <= {cur_iaddr[31:5], 5'b00000};
                        fill_word <= cur_iaddr[4:2];
                        fill_h    <= cur_iaddr[1];
                        ifl_idx   <= cur_iaddr[14:5];
                    end
                    if(disp_take) begin                     //the fill's request is taken already
                        mem_pending <= 1'b1;
                        fill_cnt    <= 3'd0;
                        arr         <= 8'd0;
                        state       <= disp_fi ? S_IFILL_WAIT : disp_fu ? S_DBYP_WAIT : S_DFILL_WAIT;
                        if(disp_dv) begin                   //(the victim's copy beside it, from the next clock)
                            cap_act <= 1'b1; cap_v <= 1'b0; cap_n <= 4'd0;
                        end
                    end
                end
                else if(i_pend) begin                       //the fetch held behind a data access's excursion
                    i_pend <= 1'b0;
                    if(i_pend_st == S_IFILL_REQ && i_I_SQUASH) begin   //wrong-path by now: no fill
                        rsp_inst    <= 16'd0;
                        rsp_pair_q  <= 1'b0;
                        rsp_fault_i <= 1'b0;
                        rsp_valid_i <= 1'b1;
                    end
                    else begin
                        state     <= i_pend_st;
                        fill_base <= {cur_iaddr[31:5], 5'b00000};
                        fill_word <= cur_iaddr[4:2];
                        if(i_pend_st == S_IFILL_REQ) begin
                            fill_h  <= cur_iaddr[1];
                            ifl_idx <= cur_iaddr[14:5];
                        end
                    end
                end
                else if(flush_req) begin
                    state     <= S_FLUSH;
                    flush_idx <= 10'd0;
                end
                else if(redo) state <= S_REDO;
                else begin
                if(acc_d_q) begin
                    if(bram_pref) begin
                        if(bram_in_sq && sq_free) ;         //(taken below)
                        else if(bram_in_sq) begin                //PREF in the SQ area (acked at its accept): the transfer
                            sq_word <= 3'd0;
                            begin disp_st   <= S_SQ_ADDR; disp_q <= 1'b1; d_go = 1'b1; end
                        end
                        else if(bram_cacheable_d) begin
                            if(bram_cbop == CB_PREF) begin
                                if(!oc_hit) begin           //allocate: fill, a dirty victim first
                                    after_wb     <= AW_DFILL;
                                    wb_load_word <= 3'd0;
                                    begin disp_st        <= oc_dirty ? S_WBUF_RD : S_DFILL_REQ; disp_q <= 1'b1; d_go = 1'b1; end
                                end
                            end
                            else if(bram_cbop != CB_OCBI && oc_hit && oc_dirty) begin
                                after_wb     <= AW_CB;      //OCBP / OCBWB of a dirty line
                                wb_load_word <= 3'd0;
                                begin disp_st        <= S_WBUF_RD; disp_q <= 1'b1; d_go = 1'b1; end
                            end
                        end
                    end
                    else if(bram_p4) begin
                        if(bram_is_arr) begin disp_st <= S_MMRD; disp_q <= 1'b1; d_go = 1'b1; end
                        else if(bram_is_lmmio) begin
                            //local register: a read answered live this cycle; a write lands now (the SQ's and the
                            //arrays' RAM words in the block below the FSM; exc_handler's at its accept)
                            if(bram_write && bram_is_ccr) begin
                                ccr_oce <= bram_wdata_q[0];
                                ccr_wt  <= bram_wdata_q[1];
                                ccr_cb  <= bram_wdata_q[2];
                                if(bram_wdata_q[3]) flush_oc_req <= 1'b1;
                                ccr_ora <= bram_wdata_q[5];
                                ccr_oix <= bram_wdata_q[7];
                                ccr_ice <= bram_wdata_q[8];
                                if(bram_wdata_q[11]) flush_ic_req <= 1'b1;
                                ccr_iix <= bram_wdata_q[15];
                            end
                            else if(bram_write && bram_is_qacr0) qacr0 <= bram_wdata_q[4:2];
                            else if(bram_write && bram_is_qacr1) qacr1 <= bram_wdata_q[4:2];
                            else if(bram_write && bram_is_mmucr) begin
                                mmucr <= bram_wdata_q & 32'hFCFC_FF01;
                                if(bram_wdata_q[2]) utlb_v <= 64'd0;   //TI
                            end
                            else if(bram_write && bram_is_utlba) begin
                                if(!bram_addr[7]) begin         //associative writes: not kept
                                    utlb_v[bram_ent] <= bram_wdata_q[8];
                                    utlb_d[bram_ent] <= bram_wdata_q[9];
                                end
                                begin disp_st <= S_UTLB_RD; disp_q <= 1'b1; d_go = 1'b1; end
                            end
                            else if(bram_write && bram_is_utlbd) begin
                                if(!bram_addr[23]) begin        //data array 2: not kept
                                    utlb_v[bram_ent] <= bram_wdata_q[8];
                                    utlb_d[bram_ent] <= bram_wdata_q[2];
                                end
                                begin disp_st <= S_UTLB_RD; disp_q <= 1'b1; d_go = 1'b1; end
                            end
                        end
                        else begin disp_st <= S_DBYP_REQ; disp_q <= 1'b1; d_go = 1'b1; end           //a peripheral register: out on the bus
                    end
                    else if(bram_lock_c) begin
                        //TAS.B: purge a hit (write-back if dirty), then the locked access
                        if(oc_hit && oc_dirty) begin
                            after_wb     <= AW_LOCK;
                            wb_load_word <= 3'd0;
                            begin disp_st        <= S_WBUF_RD; disp_q <= 1'b1; d_go = 1'b1; end
                        end
                        else begin disp_st <= S_DBYP_REQ; disp_q <= 1'b1; d_go = 1'b1; end
                    end
                    else if(bram_cacheable_d) begin
                        if(oc_hit) begin
                            if(bram_write && !bram_wb_mode) begin disp_st <= S_STORE_WR; disp_q <= 1'b1; d_go = 1'b1; end   //write-through hit
                        end
                        else if(bram_write && !bram_wb_mode) begin disp_st <= S_DBYP_REQ; disp_q <= 1'b1; d_go = 1'b1; end   //write-through miss
                        else if(bram_write && bram_movca) begin
                            after_wb     <= AW_MOVCA;
                            wb_load_word <= 3'd0;
                            begin disp_st        <= oc_dirty ? S_WBUF_RD : S_MOVCA_WR; disp_q <= 1'b1; d_go = 1'b1; end
                        end
                        else begin                          //load / copy-back store miss: fill
                            after_wb     <= AW_DFILL;
                            wb_load_word <= 3'd0;
                            begin disp_st        <= oc_dirty ? S_WBUF_RD : S_DFILL_REQ; disp_q <= 1'b1; d_go = 1'b1; end
                        end
                    end
                    else begin disp_st <= S_DBYP_REQ; disp_q <= 1'b1; d_go = 1'b1; end    //uncached: out on the bus
                end
                //the fetch port's access, resolving in the same cycle: into the FSM after a data access's
                //excursion when both need it (d_go)
                if(acc_i_q) begin
                    if(!bram_cacheable_i) begin             //uncached: the buffered longword, else the bus
                        if(ibyp_buf_hit) begin
                            rsp_inst    <= pick_inst(ibyp_buf_data, ibram_addr[1], BIG_ENDIAN);
                            rsp_sib     <= pick_inst(ibyp_buf_data, !ibram_addr[1], BIG_ENDIAN);
                            rsp_pair_q  <= !ibram_addr[1];
                            rsp_fault_i <= 1'b0;
                            rsp_valid_i <= 1'b1;
                        end
                        else if(d_go) begin i_pend <= 1'b1; i_pend_st <= S_IBYP_REQ; end
                        else begin disp_st <= S_IBYP_REQ; disp_q <= 1'b1; end
                    end
                    else if(!ic_hit) begin
                        if(i_I_SQUASH) begin                //wrong-path miss: no fill, a dummy answer
                            rsp_inst    <= 16'd0;
                            rsp_pair_q  <= 1'b0;
                            rsp_fault_i <= 1'b0;
                            rsp_valid_i <= 1'b1;
                        end
                        else if(d_go) begin i_pend <= 1'b1; i_pend_st <= S_IFILL_REQ; end
                        else begin disp_st <= S_IFILL_REQ; disp_q <= 1'b1; end
                    end
                end
                end

                //LIVE site
                if(acc_d_nx) begin
                    if(live_pref) begin
                        if(!live_cacheable_d) begin         //non-cacheable cache-block op: nothing to do
                            //(no data either: a zero here put the live address on every bit of rsp_rdata, 2026-12-22)
                            rsp_fault_d <= 1'b0;
                            rsp_valid_d <= 1'b1;
                        end
                    end
                end
            end

            S_STORE_WR: begin
                mem_pending <= 1'b0;
                state       <= S_STORE_REQ;
            end

            S_ALLOC_WR, S_MOVCA_WR: state <= S_IDLE;

            ////////  Write-back: copy the line out of the array, then drain it
            S_WBUF_RD: if(!dr_busy) begin                       //(the buffer may still hold the line before)
                if(after_wb == AW_DFILL) begin                  //the fill at once, the copy beside it
                    state   <= S_DFILL_REQ;
                    cap_act <= 1'b1;
                    cap_v   <= 1'b0;
                    cap_n   <= 4'd0;
                end
                else state <= S_WBUF_CAP;
            end

            S_WBUF_CAP: begin                               //(the word into the buffer: the RAM block below)
                if(wb_load_word == 3'd7) begin              //the line is the write engine's; the FSM goes on
                    wb_pa         <= {3'b000, victim_tag, cur_oc_idx[4:0]};
                    mem_pending   <= 1'b0;
                    dr_pend       <= 1'b1;
                    dr_sq         <= 1'b0;
                    unique case(after_wb)
                        AW_DFILL: begin state <= S_DFILL_REQ; wb_then_fill <= 1'b1; end
                        AW_MMTAG: state <= S_MMTAG_WR;
                        AW_CB:    state <= S_CB_DONE;
                        AW_MOVCA: state <= S_MOVCA_WR;
                        AW_LOCK:  state <= S_LOCK_INV;
                        default:  state <= S_IDLE;
                    endcase
                end
                else wb_load_word <= wb_load_word + 3'd1;      //a word a clock: the next is being read
            end

            S_DRAIN_REQ, S_DRAIN_WAIT, S_SQ_WAIT: state <= S_IDLE;     //(not entered: the write engine below)

            S_CB_DONE: begin
                rsp_rdata   <= 32'd0;
                rsp_fault_d <= 1'b0;
                rsp_valid_d <= 1'b1;
                state       <= S_IDLE;
            end

            S_LOCK_INV: begin
                mem_pending <= 1'b0;
                state       <= S_DBYP_REQ;
            end

            ////////  Line fills: one burst read; the first beat is the missed word (answered at once), the
            //rest fill behind it. A faulting beat leaves the line invalid (fill_bad), the burst still runs out;
            //a fault on the first beat answers with the fault
            S_IFILL_REQ: begin
                fill_cnt <= 3'd0;
                arr      <= 8'd0;
                if(fsm_take) begin
                    mem_pending <= 1'b1;
                    state       <= S_IFILL_WAIT;
                end
            end

            //The pipe runs on behind the fill: what resolves here and is not clean is resolved again afterwards.
            S_IFILL_WAIT: begin
                if(acc_d_q && !d_clean) redo_d <= 1'b1;
                if(acc_i_q && !i_clean) redo_i <= 1'b1;
                //the clean accesses' effects that S_IDLE's resolve makes (the rest of them are outside the FSM)
                if(acc_d_q && !bram_pref && bram_p4 && !bram_is_arr && bram_write && bram_is_qacr0) qacr0 <= bram_wdata_q[4:2];
                if(acc_d_q && !bram_pref && bram_p4 && !bram_is_arr && bram_write && bram_is_qacr1) qacr1 <= bram_wdata_q[4:2];
                if(acc_d_nx && live_pref && !live_cacheable_d) begin     //(S_IDLE's live site)
                    rsp_fault_d <= 1'b0;
                    rsp_valid_d <= 1'b1;
                end
                if(bus_rsp) begin
                    if(I_BUS.rsp_fault) begin               //the line cannot be trusted: every line goes
                        ic_poison    <= 1'b1;
                        flush_ic_req <= 1'b1;
                    end
                    else arr[fill_word] <= 1'b1;
                    if(fill_first) begin
                        rsp_inst    <= I_BUS.rsp_fault ? 16'd0 : pick_inst(I_BUS.rsp_rdata, fill_h, BIG_ENDIAN);
                        rsp_sib     <= pick_inst(I_BUS.rsp_rdata, !fill_h, BIG_ENDIAN);
                        rsp_pair_q  <= !I_BUS.rsp_fault && !fill_h;
                        rsp_fault_i <= I_BUS.rsp_fault;
                        rsp_valid_i <= 1'b1;
                    end
                    if(fill_last) begin
                        mem_pending <= 1'b0;
                        state       <= S_IDLE;
                    end
                    fill_word <= fill_word + 3'd1;
                    fill_cnt  <= fill_cnt + 3'd1;
                end
            end

            S_REDO: state <= S_IDLE;

            S_DFILL_REQ: begin
                fill_cnt <= 3'd0;
                if(fsm_take) begin
                    mem_pending  <= 1'b1;
                    wb_then_fill <= 1'b0;
                    state        <= S_DFILL_WAIT;
                end
            end

            S_DFILL_WAIT: if(bus_rsp) begin
                if(I_BUS.rsp_fault) fill_bad <= 1'b1;
                if(fill_first && I_BUS.rsp_fault) begin
                    rsp_rdata   <= 32'd0;
                    rsp_fault_d <= !fl_pref;            //a prefetch abandons silently
                    rsp_valid_d <= 1'b1;
                end
                else if(fill_first && !fl_write) begin
                    rsp_rdata   <= (I_BUS.rsp_two && fill_word[0]) ? I_BUS.rsp_rdata2 : I_BUS.rsp_rdata;
                    rsp_fault_d <= 1'b0;
                    rsp_valid_d <= 1'b1;
                end
                if(fill_end) begin
                    mem_pending <= 1'b0;
                    fill_bad    <= 1'b0;
                    state       <= (fl_write && !fill_bad && !I_BUS.rsp_fault) ? S_ALLOC_WR : S_IDLE;
                end
                else fill_word <= I_BUS.rsp_two ? fill_word + 3'd2 : fill_word + 3'd1;
                fill_cnt <= fill_cnt + 3'd1;
            end

            ////////  Stores and bypass accesses (HS3's)
            S_STORE_REQ: if(fsm_take) begin
                mem_pending <= 1'b1;
                state       <= S_STORE_WAIT;
            end

            S_STORE_WAIT: if(bus_rsp) begin
                mem_pending <= 1'b0;
                rsp_valid_d <= cur_lock;
                state       <= S_IDLE;
            end

            S_IBYP_REQ: if(fsm_take) begin
                mem_pending <= 1'b1;
                state       <= S_IBYP_WAIT;
            end

            S_IBYP_WAIT: if(bus_rsp) begin
                mem_pending    <= 1'b0;
                rsp_inst       <= pick_inst(I_BUS.rsp_rdata, cur_iaddr[1], BIG_ENDIAN);
                rsp_sib        <= pick_inst(I_BUS.rsp_rdata, !cur_iaddr[1], BIG_ENDIAN);
                rsp_pair_q     <= !I_BUS.rsp_fault && !cur_iaddr[1];
                rsp_fault_i    <= I_BUS.rsp_fault;
                rsp_valid_i    <= 1'b1;
                state          <= S_IDLE;
                ibyp_buf_valid <= !I_BUS.rsp_fault;
                ibyp_buf_addr  <= cur_iaddr[31:2];
                ibyp_buf_data  <= I_BUS.rsp_rdata;
            end

            S_DBYP_REQ: if(fsm_take) begin
                mem_pending <= 1'b1;
                state       <= S_DBYP_WAIT;
            end

            S_DBYP_WAIT: if(bus_rsp) begin
                mem_pending <= 1'b0;
                rsp_rdata   <= I_BUS.rsp_rdata;
                rsp_fault_d <= I_BUS.rsp_fault;
                rsp_valid_d <= !cur_write || cur_lock;
                state       <= S_IDLE;
            end

            ////////  Memory-mapped arrays (q is the entry: the live site captured its index)
            S_MMTAG: begin
                if(!cur_write) begin
                    rsp_rdata   <= mm_oc ? {3'b000, oc_tag_q, 8'd0, oc_vu_q[0], oc_vu_q[1]}
                                         : {3'b000, ic_tag_q, 9'd0, ic_v_q};
                    rsp_fault_d <= 1'b0;
                    rsp_valid_d <= 1'b1;
                    state       <= S_IDLE;
                end
                else if(!mm_oc) state <= (!mm_assoc || mm_ic_match) ? S_MMTAG_WR : S_IDLE;
                else if(mm_assoc && !mm_oc_match) begin
                    if(oc_alias_go) begin cur_addr[14] <= 1'b1; cur_addr[3] <= 1'b0; cur_wdata <= 32'd0; state <= S_MMRD; end
                    else state <= S_IDLE;
                end
                else if(oc_dirty && (!mm_assoc || cur_wdata[1:0] != 2'b00)) begin
                    victim_tag   <= oc_tag_q;           //a dirty line goes out first
                    after_wb     <= AW_MMTAG;
                    wb_load_word <= 3'd0;
                    state        <= S_WBUF_RD;
                end
                else state <= S_MMTAG_WR;
            end

            S_MMTAG_WR: begin
                if(!mm_oc && !mm_assoc && mm_alias != 2'd3) mm_alias <= mm_alias + 2'd1;   //the next of e's lines
                else begin
                    mm_alias <= 2'd0;
                    //the entry's second line (the operand cache has two lines an entry): purged, as a write of 0
                    if(oc_alias_go) begin cur_addr[14] <= 1'b1; cur_addr[3] <= 1'b0; cur_wdata <= 32'd0; state <= S_MMRD; end
                    else state <= S_IDLE;
                end
            end

            S_MMRD: state <= cur_addr[24] ? S_MMDATA : S_MMTAG;     //the RAMs read cur_*'s entry this clock

            S_MMDATA: begin
                rsp_rdata   <= mm_oc ? oc_data_q : ic_data_q;
                rsp_fault_d <= 1'b0;
                rsp_valid_d <= !cur_write;
                state       <= S_IDLE;
            end

            ////////  Store-queue transfer: the queue's 8 longwords into the line buffer, which the write engine sends
            S_SQ_ADDR: begin                        //(the target's page settles: sq_remap is read this clock)
                mem_pending <= 1'b0;
                state       <= S_SQ_REQ;
            end

            S_SQ_REQ: if(!dr_busy) begin                    //(sq_saved cleared in the RAM block below)
                wb_pa   <= sq_base[31:5];
                dr_pend <= 1'b1;
                dr_sq   <= 1'b1;
                dr_qn   <= cur_addr[5];
                state   <= S_IDLE;
            end

            ////////  UTLB array write: read the entry back, then file it (in the RAM block below)
            S_UTLB_RD:   state <= S_UTLB_SYNC;
            S_UTLB_SYNC: state <= S_IDLE;

            ////////  CCR.OCI / ICI: every line invalid (the write ports above)
            S_FLUSH: begin
                if(flush_idx == 10'd1023) begin
                    flush_oc_req <= 1'b0;
                    flush_ic_req <= 1'b0;
                    ic_poison    <= 1'b0;
                    state        <= S_IDLE;
                end
                flush_idx <= flush_idx + 10'd1;
            end

            default: state <= S_IDLE;
        endcase

        ////////  Accesses resolving under an operand fill (dbg, S_ALLOC_WR): what is not clean resolves again
        //afterwards, the clean ones' effects as S_IFILL_WAIT makes them
        if(ures) begin
            if(acc_d_q && !d_clean) redo_d <= 1'b1;
            if(acc_i_q && !i_clean) redo_i <= 1'b1;
            if(acc_d_q && !bram_pref && bram_p4 && !bram_is_arr && bram_write && bram_is_qacr0) qacr0 <= bram_wdata_q[4:2];
            if(acc_d_q && !bram_pref && bram_p4 && !bram_is_arr && bram_write && bram_is_qacr1) qacr1 <= bram_wdata_q[4:2];
        end
        if(dbg && acc_d_nx && live_pref && !live_cacheable_d) begin     //(S_IDLE's live site)
            rsp_fault_d <= 1'b0;
            rsp_valid_d <= 1'b1;
        end
        //The operand fill's own copy of its access (cur_* moves on under it, dbg)
        if(state != S_DFILL_WAIT && state != S_ALLOC_WR) begin
            fl_write <= cur_write;
            fl_pref  <= cur_pref;
            fl_word  <= cur_addr[4:2];
            fl_wdata <= cur_wdata;
            fl_wstrb <= cur_wstrb;
        end

`ifdef XQ
        if(sq_now) begin
            wb_pa   <= sq_base_r[31:5];
            dr_pend <= 1'b1;
            dr_sq   <= 1'b1;
            dr_qn   <= bram_addr[5];
        end
`endif
        ////////  A write-back's copy beside its fill
        if(cap_act) begin
            cap_v  <= !cap_n[2];
            cap_qw <= {cur_addr[4:3] + cap_n[1:0], 1'b0};
            if(!cap_n[2]) cap_n <= cap_n + 4'd1;
            //(a pair a clock into the buffer when cap_v: the RAM block below)
            if(cap_n[2]) begin                          //the last longword is in: the line is the write engine's
                cap_act      <= 1'b0;
                wb_pa        <= {3'b000, victim_tag, cur_oc_idx[4:0]};
                dr_pend      <= 1'b1;
                dr_sq        <= 1'b0;
                wb_then_fill <= (state == S_DFILL_REQ) && !fsm_take;
            end
        end

        ////////  The write engine: the line buffer out to memory, a burst of 8 beats and its one answer. It starts
        //when the FSM is not in a transaction of its own (and holds its requests off then)
        if(dr_act) begin
            if(!dr_wait) begin
                if(I_BUS.req_ready) begin
                    if(wb_drain_word == 3'd7) begin dr_wait <= 1'b1; dr_pend <= 1'b0; end
                    else wb_drain_word <= wb_drain_word + 3'd1;
                end
            end
            else if(I_BUS.rsp_valid) begin
                dr_act  <= 1'b0;
                dr_wait <= 1'b0;
            end
        end
        else if(dr_pend && !dr_hold && !fsm_wait && !(state == S_DFILL_REQ && wb_then_fill)) begin
            dr_act        <= 1'b1;
            wb_drain_word <= 3'd0;
        end

        ////////  Speculative dispatch captures: loaded every RUNNING edge, held through an
        //excursion (read only outside S_IDLE). At a resolve edge they hold the resolving
        //access's line; S_MMTAG sets victim_tag itself.
        if(run && !disp_q && !i_pend) begin         //held through the dispatch clock
            victim_tag  <= oc_tag_q;
            fill_base   <= {bram_addr[31:5], 5'b00000};
            fill_word   <= bram_addr[4:2];
            mem_pending <= 1'b0;
        end
        //cur_wdata follows a clock later, from bram_wraw_q: nothing reads it in the clock between (checked below)
        cur_wd_ld <= runa && z_ok && !disp_q && !i_pend && !redo;
        if(cur_wd_ld) cur_wdata <= bram_wdata_q;
        if(runa && z_ok && !disp_q && !i_pend && !redo) begin
            cur_is_data <= grant_d;
            cur_addr    <= live_addr;
            cur_iaddr   <= ilive_addr;
            cur_write   <= grant_d && PIPE_L_BUS.req_write;
            cur_pref    <= live_pref;
            cur_cbop    <= i_PIPE_D_CBOP;
            cur_movca   <= grant_d && i_PIPE_D_MOVCA;
            cur_lock    <= grant_d && PIPE_L_BUS.req_lock;
            cur_size    <= PIPE_L_BUS.req_size;
            cur_wstrb   <= live_wstrb;
        end

        ////////  Request-edge captures (every edge: the RAMs capture the same live index); in S_REDO the kept access
        if(st_redo) begin
            bram_is_data  <= cur_is_data;
            bram_addr     <= cur_addr;
            bram_write    <= cur_write;
            bram_size     <= cur_size;
            bram_pref     <= cur_pref;
            bram_cbop     <= cur_cbop;
            bram_movca    <= cur_movca;
            bram_lock     <= cur_lock;
            bram_wraw_q   <= cur_wdata;             //(repeated already: once more changes nothing)
            bram_wb_mode_p1 <= cur_addr[31:29] == 3'b100;
            bram_region_c <= cacheable(cur_addr);
            bram_is_ccr   <= cur_addr == ADDR_CCR;
            bram_is_sq    <= cur_is_data && cur_addr[31:26] == 6'b111000 && !cur_pref;
            bram_is_qacr0 <= cur_addr == ADDR_QACR0;
            bram_is_qacr1 <= cur_addr == ADDR_QACR1;
            bram_is_mmucr <= cur_addr == ADDR_MMUCR;
            bram_is_utlba <= cur_is_data && cur_addr[31:24] == 8'hF6;
            bram_is_utlbd <= cur_is_data && cur_addr[31:24] == 8'hF7;
            bram_p4       <= cur_addr[31:29] == 3'b111;
            bram_in_sq    <= cur_addr[31:26] == 6'b111000;
            bram_is_arr   <= cur_addr[31:24] == 8'hF0 || cur_addr[31:24] == 8'hF1 ||
                             cur_addr[31:24] == 8'hF4 || cur_addr[31:24] == 8'hF5;
            acc_d_q       <= redo_d;
            acc_i_q       <= redo_i;
            ibram_addr    <= cur_iaddr;
            redo_d        <= 1'b0;
            redo_i        <= 1'b0;
            redo_res      <= 1'b1;
            blk_d_q       <= 1'b0;
        end
        else begin
            redo_res      <= 1'b0;
            blk_d_q       <= dbg && (live_addr[OCB+4:5] == fl_oc_idx);
            bram_is_data  <= grant_d;
            bram_addr     <= live_addr;
            bram_write    <= grant_d && PIPE_L_BUS.req_write;
            bram_size     <= PIPE_L_BUS.req_size;
            bram_pref     <= live_pref;
            bram_cbop     <= i_PIPE_D_CBOP;
            bram_movca    <= grant_d && i_PIPE_D_MOVCA;
            bram_lock     <= grant_d && PIPE_L_BUS.req_lock;
            bram_wraw_q   <= PIPE_L_BUS.req_wraw;
            bram_wb_mode_p1 <= live_addr[31:29] == 3'b100;
            bram_region_c <= live_region_c;
            bram_is_ccr   <= live_is_ccr;
            bram_is_sq    <= grant_d && live_is_sq;
            bram_is_qacr0 <= live_is_qacr0;
            bram_is_qacr1 <= live_is_qacr1;
            bram_is_mmucr <= live_is_mmucr;
            bram_is_utlba <= grant_d && live_is_utlba;
            bram_is_utlbd <= grant_d && live_is_utlbd;
            bram_p4       <= live_p4;
            bram_in_sq    <= live_in_sq;
            bram_is_arr   <= live_is_arr;
            acc_d_q       <= acc_d_nx;
            acc_i_q       <= acc_i_nx;
            ibram_addr    <= ilive_addr;
        end
    end end
end

// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n) begin
    if(cur_wd_ld && ((!resr && state != S_FLUSH) || (I_BUS.req_valid && I_BUS.req_write && !dr_req)))
        $fatal(1, "sh4_cache: cur_wdata read before it is loaded, state=%0d", state);
    if(PIPE_L_BUS.req_valid && !PIPE_L_BUS.req_fetch && PIPE_L_BUS.req_write &&
       PIPE_L_BUS.req_wdata !== lanes(PIPE_L_BUS.req_wraw, PIPE_L_BUS.req_size))
        $fatal(1, "sh4_cache: the store's word over its lanes is not the one asked for");
end
// synthesis translate_on

//Store-queue and UTLB-array writes, at the accept edge like CCR's; sq_remap at S_UTLB_SYNC.
//No reset: they hold whatever was last written, as on the chip.
wire    [5:0]   utlb_raddr  = runa ? live_ent : cur_addr[13:8];
wire    [5:0]   remap_raddr = runa ? live_addr[25:20] : cur_addr[25:20];
wire            res_wr_lm   = res_d && bram_write;          //a local-register write lands at its resolve edge
//The line buffer's writers: a write-back's word (S_WBUF_CAP), the fill's copy (a pair, cap_v), a store queue's word
//saved before a store changes it. One at a time: the first two wait for the buffer to be sent (!dr_busy at S_WBUF_RD)
//and never overlap, the last is only while it is not sent (dr_pend)
wire            sq_we    = res_wr_lm && bram_is_sq;
wire            sq_save  = sq_we && dr_sq && dr_pend && bram_addr[5] == dr_qn && !sq_saved[bram_addr[4:2]];
wire            sq_take  = (state == S_SQ_REQ && !dr_busy) || sq_now;
wire            wbc_we   = state == S_WBUF_CAP;
wire            cap_we   = cap_act && cap_v;
always_ff @(posedge i_CLK) begin if(cen) begin
    if(sq_we) begin
        sq[sq_wa]  <= merge_word(sq_old, bram_wdata_q, bram_wstrb);
        sqb[sq_wa] <= merge_word(sq_old, bram_wdata_q, bram_wstrb);
    end
    if(sq_take) sq_saved <= 8'd0;
    else if(sq_save) sq_saved[bram_addr[4:2]] <= 1'b1;
    if(cap_we) begin
        wb_e[cap_qw[2:1]] <= oc_de_q;
        wb_o[cap_qw[2:1]] <= oc_do_q;
    end
    else if(wbc_we) begin
        if(wb_load_word[0]) wb_o[wb_load_word[2:1]] <= oc_data_q;
        else                wb_e[wb_load_word[2:1]] <= oc_data_q;
    end
    else if(sq_save) begin
        if(bram_addr[2]) wb_o[bram_addr[4:3]] <= sq_old;
        else             wb_e[bram_addr[4:3]] <= sq_old;
    end
    if(res_wr_lm && bram_is_utlba && !bram_addr[7])
        utlb_a_mem[bram_ent] <= bram_wdata_q & 32'hFFFF_FCFF;
    if(res_wr_lm && bram_is_utlbd && !bram_addr[23])
        utlb_d_mem[bram_ent] <= bram_wdata_q;
    if(state == S_UTLB_SYNC && utlb_a_q[31:26] == 6'b111000)
        sq_remap[utlb_a_q[25:20]] <= utlb_ppn_pg;
    utlb_a_q <= utlb_a_mem[utlb_raddr];
    utlb_d_q <= utlb_d_mem[utlb_raddr];
    remap_q  <= sq_remap[remap_raddr];
end end

// synthesis translate_off
always @(posedge i_CLK) if(i_RST_n && cen) begin
    if(cap_we + wbc_we + sq_save > 1)
        $fatal(1, "sh4_cache: two writers of the line buffer in one clock (cap %b, wbuf %b, sq save %b)", cap_we, wbc_we, sq_save);
    if(sq_we && sq_take) $fatal(1, "sh4_cache: a store queue write at a PREF's copy");
    //the answers' choice above: a registered one and the array's never in the same clock
    if(hit_rsp_d && rsp_valid_d) $fatal(1, "sh4_cache: a data answer registered and one resolving in the same clock");
    if(hit_rsp_i && rsp_valid_i) $fatal(1, "sh4_cache: a fetch's answer registered and one resolving in the same clock");
    if(cap_act && state != S_DFILL_REQ && state != S_DFILL_WAIT && state != S_ALLOC_WR && !(state == S_IDLE && cap_n[2]))
        $display("sh4_cache: a write-back's copy outlived its fill (state %0d)", state);
    if(res_wr_lm && bram_is_utlba && bram_addr[7])
        $display("sh4_cache: associative UTLB address-array write %08h <- %08h ignored (not modelled)",
                 bram_addr, bram_wdata_q);
    if(res_wr_lm && bram_is_ccr && (bram_wdata_q[5] || bram_wdata_q[7] || bram_wdata_q[15]))
        $display("sh4_cache: CCR <- %08h sets ORA, OIX or IIX, which are not modelled", bram_wdata_q);
end
// synthesis translate_on

endmodule

`default_nettype none
