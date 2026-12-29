`default_nettype wire

/*
    SH7709S five-stage integer instruction pipeline.

    The module contains execution pipeline, GPR, PR, and MAC state. Control
    registers are read from ctrl_reg and updated through retired writeback.
    Instruction and data ports are logical ready/valid memory interfaces.

    Abbreviations:
    IF: instruction fetch. ID: instruction decode. EX: execute.
    MA: memory access. WB: writeback. GPR: general-purpose register.
    SR: status register. GBR: global base register. PR: procedure register.
    SSR/SPC: saved status/program counter. RTE: return from exception.
    LDTLB: load translation lookaside buffer. CEN: clock enable.
    REQ/RSP: request/response. WE: write enable. DST: destination.
    WDATA/WSTRB: write data/write-byte strobe. IMM: immediate operand.
*/

import int_pipe_pkg::*;

module int_pipe #(
    parameter [31:0] RESET_PC   = 32'hA000_0000, //reset PC; manual table 2.1, p.22
    parameter        BIG_ENDIAN = 1'b1,         //byte order selection; manual section 2.2.2, p.25
    parameter        EARLY_TGT  = 1'b0,        //(0 only since 2026-12-25) SH-4 port: a taken branch in EX fetches its target off the AGU in that clock
                                               //(EARLY TARGET FETCH). Off (2026-12-17): the AGU's sum and fetch_pc's lag
                                               //adder were the instruction cache's read address paths at 115.7 MHz
                                               //(~1,000 failing endpoints a seed, the RAM's address); the branch then
                                               //takes the late path, a clock later: +0.06..0.74% clocks on the traces
                                               //(the branch predictor fetches most taken branches' targets anyway)
    parameter        BPRED      = 1'b1          //SH-4 port: branch target prediction (needs the fetch bus of its own: off with HS3's one bus)
) (
    /* CLOCK AND RESET */
    input   wire            i_RST_n,
    input   wire            i_CLK,      //single architectural clock
    input   wire            i_CEN,      //architectural clock enable

    /* EXTERNAL PIPELINE REDIRECT */
    input   wire            i_REDIRECT_VALID,
    input   wire    [31:0]  i_REDIRECT_PC,

    /* CONTROL REGISTER READS */
    input   wire    [31:0]  i_SR,
    input   wire    [31:0]  i_GBR,
    input   wire    [31:0]  i_SSR,
    input   wire    [31:0]  i_SPC,
    input   wire    [31:0]  i_VBR,
    input   wire    [31:0]  i_SGR,                  //SH-4 port: R15 as saved by the last exception or interrupt
    input   wire    [31:0]  i_DBR,
    output  logic   [31:0]  o_R15,                  //SH-4 port: the committed R15, for SGR

    /* MEMORY ACCESS - SH-4 port: two L buses, data on L_BUS (the time-shared AGU's address;
       req_fetch = !data-present) and instruction fetches on L_IBUS (fetch_pc, or the AGU's
       early branch target), each its own access a cycle. cpu_core merges them into HS3's one
       bus for HS3's cache, with HS3's data priority (lbus_merge). */
    LBus.master             L_BUS,
    LBus.master             L_IBUS,
    output  wire            o_D_PREF,       //sideband: current data access is a PREF allocate
    output  wire    [1:0]   o_D_CBOP,       //SH-4 port: with o_D_PREF: 0 PREF, 1 OCBI, 2 OCBP, 3 OCBWB
    output  wire            o_D_MOVCA,      //SH-4 port: the store is MOVCA.L
    output  wire            o_I_SQUASH,     //sideband: outstanding fetch is wrong-path (abort its fill)

    /* PRECISE EXCEPTION AND STATE EVENTS */
    output  logic           o_EXC_VALID,
    output  logic   [2:0]   o_EXC_CAUSE,
    output  logic   [31:0]  o_EXC_PC,
    output  logic           o_EXC_IN_DELAY_SLOT,
    // Bare-metal handler maps these to read/write address-error codes.
    output  logic           o_EXC_ACCESS_WRITE,
    output  logic   [31:0]  o_EXC_ACCESS_ADDR,
    output  logic           o_TRAPA_VALID,
    output  logic   [7:0]   o_TRAPA_IMM,
    output  logic           o_RTE_VALID,
    output  logic           o_SLEEP_VALID,
    output  logic           o_LDTLB_VALID,

    /* RETIRE TRACE */
    output  logic           o_RETIRE_VALID,
    output  logic   [31:0]  o_RETIRE_PC,
    output  logic   [15:0]  o_RETIRE_INST,
    //Interrupt sidebands (exc_handler): the retiree is a DELAYED BRANCH whose slot has
    //not retired (defer acceptance, 4.5.3), and the restart PC = the OLDEST instruction
    //the redirect will discard (mawb..fetch_pc priority; retire+2 on a plain stream,
    //the branch-target stream head after a taken branch).
    output  wire            o_INT_BOUNDARY,     //this edge is a LEGAL interrupt-acceptance
                                                //boundary: an instruction just retired, no
                                                //delayed pair is open, no accepted D access /
                                                //RMW-MAC sequence is in flight (4.5.3)
    output  logic   [31:0]  o_INT_NEXT_PC,
    output  logic           o_RETIRE_GPR_WE,
    output  logic   [4:0]   o_RETIRE_GPR,
    output  logic   [31:0]  o_RETIRE_GPR_DATA,
    output  logic           o_RETIRE_GPR1_WE,       //SH-4 port: write lane one (address update), for the trace bench
    output  logic   [4:0]   o_RETIRE_GPR1,
    output  logic   [31:0]  o_RETIRE_GPR1_DATA,
    output  logic           o_RETIRE_PART,          //SH-4 port: the retire is a pair FMOV's first half
    output  logic           o_RETIRE_FOLD,          //dual issue: the retire holds two instructions (the second at PC+2, its write on lane 1)
    output  logic   [15:0]  o_RETIRE_INST2,         //  and the second's opcode
    input   wire            i_DBG_HOLD_D,           //SH-4 port, sim only (0 in the core): hold data requests
    output  logic           o_DBG_DREQ,             //SH-4 port, sim only: a data request is up on the L bus
    output  logic   [31:0]  o_DBG_DADDR,            //  and its address
    output  logic           o_DBG_DACC,             //SH-4 port, sim only: the cache accepts a data request this cycle
    output  logic   [31:0]  o_DBG_DACC_ADDR,        //  at this address
    output  logic   [31:0]  o_FPUL,                 //SH-4 port: FPU state, for the trace bench
    output  logic   [31:0]  o_FPSCR,
    output  logic   [1023:0] o_FPR,                 //physical FR {bank, n}, 32 bits each

    /* CONTROL REGISTER WRITEBACK */
    output  logic           o_CTRL_WE,
    output  logic   [2:0]   o_CTRL_DST,
    output  logic   [31:0]  o_CTRL_DATA,
    output  logic           o_SR_T_WE,
    output  logic           o_SR_T,
    output  logic           o_SR_S_WE,
    output  logic           o_SR_S,
    output  logic   [1:0]   o_SR_MQ_WE,
    output  logic   [1:0]   o_SR_MQ,

    /* ARCHITECTURAL STATE OBSERVATION */
    output  logic   [31:0]  o_FETCH_PC,
    output  logic   [31:0]  o_MACH,
    output  logic   [31:0]  o_MACL,
    output  logic   [31:0]  o_PR
);

// Internal exception classifications; exc_handler maps them to vector events.
localparam logic [2:0] EXC_NONE       = 3'd0; //no exception
localparam logic [2:0] EXC_ILLEGAL    = 3'd1; //unknown instruction encoding
localparam logic [2:0] EXC_PRIVILEGE  = 3'd2; //privileged instruction in user mode
localparam logic [2:0] EXC_IFETCH     = 3'd3; //instruction-port fault
localparam logic [2:0] EXC_DATA       = 3'd4; //data-port fault
localparam logic [2:0] EXC_ADDRESS    = 3'd5; //misaligned word or longword

wire cen = i_CEN;   // (no direct_enable: i_CEN is 1 in the core and every bench, and as a kept enable net it made every
                    // conditional load a feedback LUT, 2026-12-19, room; the architectural edge enable)

///////////////////////////////////////////////////////////
//////  Architectural State
////

/*
    R0-R7 have BANK0 and BANK1 copies; R8-R15 are shared.
    User mode always selects BANK0. Privileged mode uses SR.RB.
    See manual sections 2.1.1-2.1.2, pp.19-22.

    One 32-bit true-dual-port BRAM stores the complete register file.
    CEN_p writes up to two WB results. CEN_n reads Rn and Rm synchronously.
    Banked R0 mirrors provide the third source required by indexed stores.
*/

logic   [31:0]  gpr_r0_bank0, gpr_r0_bank1; //third-read mirrors; BRAM remains authoritative

logic   [31:0]  mach; //multiply-and-accumulate high register; driven by u_mac_dsp
logic   [31:0]  macl; //multiply-and-accumulate low register; driven by u_mac_dsp
logic   [31:0]  pr;   //procedure register stores subroutine return address

assign  o_MACH = mach;
assign  o_MACL = macl;
assign  o_PR   = pr;

///////////////////////////////////////////////////////////
//////  GPR File (single-clock 2R2W)
////

/*
    One edge carries up to two WB writes AND both ID read-address captures, so
    the file is a 2R2W LVT bank pair (gpr_2r2w in int_pipe_mem.sv). The read
    addresses are captured at the SAME edge IF/ID loads, so their D-cone is the
    NEXT-ifid function (nx_* below): the arriving fetch response when ifid loads
    this edge, the held ifid otherwise. A same-edge write is invisible to that
    read (old data); the one-cycle WB shadow lanes (wb0z/wb1z) forward it.
*/

logic           gpr_active_bank1;
logic           reads_inactive_bank;             //LDC/STC Rm_BANK selects the inactive R0-R7 half
logic   [4:0]   gpr_read_address_a, gpr_read_address_b;
logic   [31:0]  gpr_read_data_a, gpr_read_data_b;
logic           gpr_wb0_we, gpr_wb1_we;          //WB writes consumed by this GPR edge
logic   [4:0]   gpr_wb0_dst, gpr_wb1_dst;
logic   [31:0]  gpr_wb0_data, gpr_wb1_data;
logic   [4:0]   gpr_read0_address, gpr_read1_address;

//One-cycle WB shadow lanes: the lanes that wrote the file at the LAST edge. A read
//address captured at that edge returned old data (same-edge write, and mawb has
//already advanced), so the operand early legs forward from these instead.
logic           wb0z_we, wb1z_we;
logic   [4:0]   wb0z_dst, wb1z_dst;
logic   [31:0]  wb0z_data, wb1z_data;

assign  gpr_active_bank1  = i_SR[30] & i_SR[29]; //privileged mode and SR.RB select BANK1

//Registered LOCAL mirror of gpr_active_bank1 (r = running, like r_t): the ctrl_reg o_SR
//FF sat cross-module on every dec_*_id leg (fit4 o_SR[29] -> idex.src_b class, -2.36).
//Captures bank1_nx, so it equals i_SR[30]&[29] EXACTLY at every edge a LDC ...,SR commit
//can produce (the sr_wr_wb arm); RTE/exception-entry SR writes redirect + flush IF/ID,
//and r_bank1 re-converges off the live SR before any refetched packet reaches ID.
//Sim-asserted == gpr_active_bank1 on every live packet. Sequential block rides below
//the bank1_nx assign.
logic           r_bank1;

//NEXT-cycle read-address cone (nx_read0/1): what IF/ID will hold during the read-data
//cycle, addressed with the NEXT-cycle bank bits. DECLARED here, ASSIGNED below the
//handshake tail (its inputs - ifid/mawb/ifid_ld - are declared later in the file, and
//Quartus requires declaration before use for struct member selects).
logic   [4:0]   nx_read0, nx_read1;

gpr_2r2w u_gpr_bram (
    .i_CLK                  (i_CLK                      ),
    .i_EN                   (cen                        ),
    .i_WE0                  (gpr_wb0_we                 ),
    .i_WADDR0               (gpr_wb0_dst                ),
    .i_WDATA0               (gpr_wb0_data               ),
    .i_WE1                  (gpr_wb1_we                 ),
    .i_WADDR1               (gpr_wb1_dst                ),
    .i_WDATA1               (gpr_wb1_data               ),
    .i_RADDR0               (nx_read0                   ),
    .i_RADDR1               (nx_read1                   ),
    .o_RDATA0               (gpr_read_data_a            ),
    .o_RDATA1               (gpr_read_data_b            )
);

//SH-4 port: a copy of the committed R15 (physical 23) for SGR, which exception entry loads.
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) o_R15 <= 32'd0;
    else if(cen) begin
        if(gpr_wb1_we && gpr_wb1_dst == 5'd23) o_R15 <= gpr_wb1_data;
        else if(gpr_wb0_we && gpr_wb0_dst == 5'd23) o_R15 <= gpr_wb0_data;
    end
end

//WB shadow lane capture (mirrors the write lanes exactly, one cycle behind).
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        wb0z_we   <= 1'b0;
        wb1z_we   <= 1'b0;
        wb0z_dst  <= 5'd0;
        wb1z_dst  <= 5'd0;
        //wb0z_data/wb1z_data: R7 strip - shadow words, consumed only under wb*z_we
    end
    else begin if(cen) begin
        wb0z_we   <= gpr_wb0_we;
        wb1z_we   <= gpr_wb1_we;
        wb0z_dst  <= gpr_wb0_dst;
        wb1z_dst  <= gpr_wb1_dst;
        wb0z_data <= gpr_wb0_data;
        wb1z_data <= gpr_wb1_data;
    end end
end


///////////////////////////////////////////////////////////
//////  Pipeline Registers
////

/*
    Stage packets advance only when the downstream stage can accept them.
    A valid bit represents occupancy; an invalid packet is a pipeline bubble.
    IF, ID, EX, MA, and WB follow the five-stage model in inst_pipe.md.
*/

ifid_t  ifid;
idex_t  idex, id_decode;
//2026-12-16 (115.7 MHz): the adder's T (ADDC, SUBC, NEGC, ADDV, SUBV, DT) goes into the running T a clock after it
//leaves EX (arq_*, below), like an FCMP's; a T reader waits in ID while one is in EX. ar_late: EX holds one.
localparam bit  AR_LATE_DT = 1'b0;   //DT stays on the fast T (its DT-BF loops: Demolish Fist +2.3% clocks if late)
wire            ar_late = idex.alu_op == ALU_ADDC || idex.alu_op == ALU_SUBC || idex.alu_op == ALU_NEGC ||
                          idex.alu_op == ALU_ADDV || idex.alu_op == ALU_SUBV || (AR_LATE_DT && idex.alu_op == ALU_DT);
exma_t  exma, ex_result;
mawb_t  mawb;             //registered WB packet; commits after one full WB cycle
mawb_t  ma_result;        //combinational MA-completion packet for MA/WB and forwarding

logic           fetch_pending;    //one instruction request awaits completion
logic           fetch_drop;       //discard stale response after redirect
logic           fault_hold;       //wait for external exception redirect
logic           pt_fire;          //a wrong predicted target redirects now (a clock after its branch left EX)
//Late enables as late selects (timing, 2026-11-29): a register whose load enable comes at the end of the CPU's
//longest paths (the fetch firing, the pair capture) instead loads a candidate (_c) and a hold copy (_h) every clock,
//and a one-bit select (_s) remembers the enable: X = X_s ? X_c : X_h is X(t+1) = E(t) ? D(t) : X(t) as before, with
//the late enable reaching one flip-flop instead of dozens.
logic   [31:0]  fpp_c, fpp_h;
logic           fpp_s;
logic           fpp_1;             //fetch_pending_pc[1], for ahead_ok
wire    [31:0]  fetch_pending_pc = fpp_s ? fpp_c : fpp_h;   //PC paired with the outstanding response
//fetch_pc, the address of the next fetch, the same way (2026-12-25): four values loaded every clock and which one it is
//in two flip-flops. All that comes late in a clock (the operand cache's hit through the advance, the fetch firing,
//the branch's redirect) reaches those two alone, not 32 registers with their enable and selects.
logic   [31:0]  fpc_t;             //3: the target of the branch in EX
logic   [31:0]  fpc_f;             //2: past the fetch that fired; or an exception's redirect, a corrected target's (pt_fire)
logic   [31:0]  fpc_a;             //1: past the sibling a pair brought, no fetch fired
logic   [31:0]  fpc_h;             //0: as it was
logic   [31:0]  fpc_f2;            //fpc_f + 2 behind a fetch that fired: the longword a fetch ahead asks for (bp_key)
logic   [1:0]   fpc_s;
wire    [31:0]  fetch_pc = fpc_s[1] ? (fpc_s[0] ? fpc_t : fpc_f) : (fpc_s[0] ? fpc_a : fpc_h);
//Early branch target (see the "Early Target Fetch" note in the IF section): the taken
//target rides the AGU in the branch's own EX cycle, one cycle before the redirect.
logic           tgt_pend;         //the outstanding fetch IS the EX branch's target (never dropped by its redirect)
logic           tgt_open;         //that branch has redirected: the tagged response may now enter IF/ID
logic           agu_base_own;     //sim reference only: agu_base_q still holds idex's own ID-loaded base
logic           tgt_fired_q;      //sim reference only: the EX branch already fired its early target
//Early-target class of the branch in EX, valid-folded AND armed: cleared when an EA2
//hold-load clobbers agu_base_q or once the target has fired (tgt_fire), so the AGU
//select needs neither an own-base nor a tgt_pend input. Three copies, one per cluster.
logic   [1:0]   br_mode_q;

//FETCH-PAIR slot: every fetch response carries the full longword (LBus rsp_inst_sib);
//an even fetch's sibling (PC+2) is held here as ONE extra in-order fetch-queue entry
//and inserted into IF/ID without a bus request - the freed port slot goes to MA or
//idles (drain). Next-sequential ONLY, killed on every redirect: architecturally the
//same class as IF/ID itself, so it needs no store/eviction coherency (SH prefetch law).
logic           pair_ready;       //slot holds the next-in-order opcode
logic           pair_s;           //pair_pc, _inst, _pd, _ptgt, _pstrong, _pred: their last clock had a capture (above)
logic   [31:0]  pair_pc_h;        //(pair_pc's, _ptgt's and _pstrong's candidates are fpc_h, bq_tgt_h and bq_strong_h: the same words)
logic   [15:0]  pair_inst_c, pair_inst_h;
pd_route_t      pair_pd_c, pair_pd_h;
wire    [31:0]  pair_pc   = pair_s ? fpc_h : pair_pc_h;
wire    [15:0]  pair_inst = pair_s ? pair_inst_c : pair_inst_h;
pd_route_t      pair_pd;          //sibling predecode, computed once at capture
assign          pair_pd   = pair_s ? pair_pd_c : pair_pd_h;
/*
    BRANCH TARGET PREDICTION (SH-4 port). A table of 256 entries, one per fetched longword, remembers the last
    instruction before a taken branch's target (F: a taken BT/BF itself, or a taken delayed branch's slot) and the
    target. When a fetch fires, its address is looked up (bq_*); when the response delivers F, the next fetch goes to
    the target instead of on, so the target follows F through the pipe with no empty clock, and F carries a flag
    (pred) and the target (ptgt). EX checks: a taken BT/BF with pred and its own target, or a taken delayed branch
    whose slot in IF/ID has pred and the branch's target, does not redirect. Any other instruction that reaches EX
    with pred redirects to its own pc+2 (the prediction was wrong: not taken, or not a branch any more). A delayed
    branch never gets pred (is_dbr), so its slot is always the instruction after it. The invariant everything rests
    on: pred on an instruction in the pipe means the next instruction in the fetch stream is at ptgt.
*/
logic           bq_first, bq_second;   //the outstanding fetch's entry: F is the first / the second instruction it delivers
logic           bq_s, bq_strong_c, bq_strong_h;
logic   [31:1]  bq_tgt_c, bq_tgt_h;
wire            bq_strong = bq_s ? bq_strong_c : bq_strong_h;
wire    [31:1]  bq_tgt    = bq_s ? bq_tgt_c : bq_tgt_h;
logic           arm_v;            //the next fetch goes to arm_tgt (F is delivered, its target not yet asked for)
logic           arm_s;
logic   [31:1]  arm_tgt_h;
wire    [31:1]  arm_tgt   = arm_s ? bq_tgt_h : arm_tgt_h;     //(bq_tgt_h: bq_tgt of the clock before)
logic           pair_pred_c, pair_pred_h;
wire            pair_pred = pair_s ? pair_pred_c : pair_pred_h;
logic           pair_pstrong_h;
logic   [31:1]  pair_ptgt_h;
wire            pair_pstrong = pair_s ? bq_strong_h : pair_pstrong_h;
wire    [31:1]  pair_ptgt    = pair_s ? bq_tgt_h : pair_ptgt_h;
logic   [31:1]  ifid_ptgt;
logic           ifid_frd;         //dual issue: a fold source read rides IF/ID's ports (fold_rd_spec at capture; also when it did not fold)
logic           ifid_fold;        //dual issue: IF/ID's packet holds a folded second instruction (ifid_finst, at pc+2)
logic   [15:0]  ifid_finst;
logic           fold_last_dbr;    //the last instruction into IF/ID was a delayed branch (the next one is its slot)
logic           ifid_pstrong;
logic           idex_pred;        //in EX: pred, to be checked here
logic   [31:0]  idex_pr;          //in EX: PR as ID read it (pr_id), an RTS's target
logic   [3:0]   idex_pm;          //and it is a BT/BF whose target is ptgt (compared in four parts)
wire            idex_pred_m = &idex_pm;
logic           idex_pstrong;
logic   [10:0]  bt_meta_q;        //the table (bp_mlab): valid, strong, F's bit 1, F's bits 17:10
logic   [31:1]  bt_tgt_q;         //and the target
logic           tr_v, tr_tk, tr_ok, tr_str, tr_fold;
logic   [17:1]  tr_pc_f, tr_pc_x;
wire            tr_meta_only;
wire    [7:0]   tr_idx;
wire    [10:0]  tr_meta;
logic   [31:1]  tr_tgt;
logic           data_req_sent;    //MA request accepted; response still pending
logic           ma_second_access; //MEM_MAC second read or MEM_RMW write phase
logic   [31:0]  ma_first_value;   //first MAC operand or original RMW byte
logic           mac_armed;        //operands captured in dsp_a/dsp_b; multiply launches next cycle
logic   [31:0]  dsp_a, dsp_b;     //pipelined DSP operands; clean register read into the multiplier
logic           dsp_acc, dsp_full, dsp_word, dsp_signed, dsp_sat; //the captured command (exma has moved on)
logic           mac_dsp_done;     //(benches) u_mac_dsp finished a result this cycle
logic           mac_dsp_busy;     //u_mac_dsp still owes MACH/MACL a multiply's result
logic           mac_dsp_fwd;      //...but this clock writes it, and mach_id/macl_id already carry it
logic   [31:0]  mach_id, macl_id; //MACH/MACL as an STS in ID reads them (u_mac_dsp's bypass)
//AGU base shadow register: feeds the AGU base as a SINGLE registered net (no input mux on the
//5 ns path). Normally tracks idex.src_a_value; while a MAC/RMW second access is being DISPATCHED
//it holds that op's second-access address (EA2 / RMW write addr) so the AGU - not a ma_seq mux -
//sources it. idex.src_a_value is left intact for the post-inc writeback.
logic   [31:0]  agu_base_q;
//Pre-decoded address-UPDATE addend (ID): address_update = ex_a + au_addend_q, one bare
//adder in EX - the addr_op case decode and the AGU (PREDEC) leg leave the gpr1-forward
//cone. Values: PREDEC -step, POSTINC +step, MAC +step (+2step same-pointer);
//with no address update it is a step too, not read.
logic   [31:0]  au_addend_q;
//The AGU's addend gate, one flip-flop (2026-12-26; it was made in EX from idex.is_data's copy, the sequencer's phase and
//idex.agu_en_mode). Written wherever idex is written (reset / redirect / idex_allow load / WB-fault flush), without
//id_issue (see id_agu_en). preserve keeps the AGU's copy and the index slice's apart.
(* preserve *) logic            idex_en_agu;
(* preserve *) logic            idex_pair4_agu;   //EX holds the second half of an @(R0,Rm) pair (id_pair4)
//Early-target select duplicates (same pattern): the AGU i_USE_BASE / i_EN_MODE / i_PC_INC
//legs read ONLY these copies, so the whole select is ONE LUT of AGU-local flops (the
//shared r_t / ifid.valid sit at the ALU / issue clusters, a die-crossing away).
//D-cones identical to the originals (sim-checked equal).
(* preserve *) logic    [1:0]   br_mode_agu;       //br_mode_q copy
(* preserve *) logic            idex_br_dslot_agu; //idex.branch_delayed copy (slot-secured gate)
(* preserve *) logic            r_t_agu;           //running SR.T copy
(* preserve *) logic            ifid_valid_agu;    //ifid.valid copy

//EX-head forward state (one set per operand port a/b/st). The lane pick is latched
//at issue from REGISTERED compares (fwd_lane_pick). The WB view: a producer's word
//is readable from the registered mawb packet for exactly ONE cycle (mawb zeroes on
//non-completing cycles), so that cycle also DEPOSITS it reg->reg into the shadow
//and flips fwd_dep_*; a longer-held consumer keeps reading the shadow. No live
//cache/completion term enters any of these CEs, D-legs, or selects.
fwd_lane_t      fwd_lane_a, fwd_lane_b, fwd_lane_st;    //EX-head patch source per port
//2026-12-26: a lane of these three turns to FWD_WB itself, set at issue for a load release or at the producer's drain
//edge (exma_allow) under a held consumer; self-holding. So the operand's select is the two flip-flops of its lane (it was three, a gate
//more). fwd_g1_*: the producer's word is the packet's gpr1_data.
wire            fwd_wbsel_a  = fwd_lane_a  == FWD_WB;    //reads the WB view
wire            fwd_wbsel_b  = fwd_lane_b  == FWD_WB;
wire            fwd_wbsel_st = fwd_lane_st == FWD_WB;
logic           fwd_g1_a, fwd_g1_b, fwd_g1_st;
logic           fwd_dep_a, fwd_dep_b, fwd_dep_st;       //WB word deposited in the shadow
                                                        //(= wbsel one held-cycle later)
logic   [31:0]  fwd_shadow_a, fwd_shadow_b, fwd_shadow_st; //deposited operand words
//AGU-cluster duplicates of the port-a/b forward state (the
//idex_en_agu pattern): the AGU address mux selects read ONLY these copies so
//the fitter can place them at the adder; D-cones mirror the originals exactly.
//(2026-12-26: the lane here is {not FWD_NONE, FWD_EXMA_G1}, so that every select of the six-way address mux is a
//flip-flop, none decoded: two LUTs a bit.)
(* preserve *) logic [1:0] fwd_lane_a_agu, fwd_lane_b_agu;
(* preserve *) logic      fwd_wbsel_a_agu, fwd_wbsel_b_agu;
(* preserve *) logic      fwd_dep_a_agu,  fwd_dep_b_agu;
//Cache-index-slice duplicates (third copy set): sole loads are the 12-bit l_addr_idx
//twin's muxes/adder, so the fitter can place that WHOLE slice at the cache RAM block.
(* preserve *) fwd_lane_t fwd_lane_a_idx, fwd_lane_b_idx;
(* preserve *) logic      fwd_wbsel_a_idx, fwd_wbsel_b_idx;
(* preserve *) logic      fwd_dep_a_idx,  fwd_dep_b_idx;
(* preserve *) logic      idex_en_idx;
(* preserve *) logic      idex_pair4_idx;
(* preserve *) logic [1:0] br_mode_idx;
(* preserve *) logic      idex_br_dslot_idx, r_t_idx, ifid_valid_idx;

assign  o_FETCH_PC = fetch_pc;

//gpr_read_address_a/b are the BRAM read addresses for the n- and m-field operands.
//active_gpr_id() and gpr_bram_address() yield identical encodings (see pp.19-22), so
//read_address_a is just dec_n_id; reusing it drops a redundant n-field decode. The
//bank-swap form (LDC/STC Rm_BANK) and the port-0 assignment are PREDECODED at fetch
//(ifid.pd.rib / ifid.pd.need_a, bank-free - see pd_need_n): the old ID-time 3-source
//hz-vs-dec compare cone fed the cen_n read-address captures (gpr_read_ctx / RAM
//address input regs) - the decode->ctx half-cycle limiter. Now those captures see a
//registered 2-bit select over the 1-LUT bank-qualified ids.
assign  reads_inactive_bank = ifid.pd.rib;
assign  gpr_read_address_a = dec_n_id;
//Dual issue: a fold's source rides port 0 when the first needs no n-field line, else port 1 (see "DUAL ISSUE, FOLD").
wire            fold_rd_id    = ifid_frd;   //(registered: the read follows the capture-time speculative select)
wire    [4:0]   fold_src_id   = active_gpr_id(ifid_finst[15:12] == 4'h7 ? ifid_finst[11:8] : ifid_finst[7:4], r_bank1);
assign  gpr_read_address_b = (fold_rd_id && ifid.pd.need_a) ? fold_src_id :
                             reads_inactive_bank ? dec_bank_id : dec_m_id;
assign  gpr_read0_address  = ifid.pd.need_a ? gpr_read_address_a : fold_rd_id ? fold_src_id : gpr_read_address_b;
assign  gpr_read1_address  = gpr_read_address_b;

logic           fcq_we, fcq_t;       //an FCMP's T: due in the running T; the comparator's, taken every clock
wire            wb_fcq = mawb.inst[15:12] == 4'hF && mawb.inst[3:1] == 3'b010;    //an FCMP in WB
always_comb begin
    //ctrl_reg samples the registered WB packet on its own enabled edge.
    o_CTRL_WE  = wb_valid && !i_REDIRECT_VALID && !mawb.fault &&
                 mawb.ctrl_dst != CTRL_NONE;
    o_CTRL_DST = mawb.ctrl_dst;
    o_CTRL_DATA= mawb.gpr0_data;    //a control write's word (2026-12-17, room: the packets' ctrl_data was the same word)

    o_SR_T_WE  = wb_valid && !i_REDIRECT_VALID && !mawb.fault &&
                 mawb.ctrl_dst == CTRL_NONE && mawb.t_we;
    //a double FCMP's T is u_dpu's (dpu_t, held until the clock after its next start), not the packet's (2026-12-14); a
    //single one's is fcq_t, taken from the comparator at the edge the FCMP leaves MA (2026-12-26)
    o_SR_T     = !wb_fcq ? mawb.t_data :
                 wb_pr ? dpu_t : fcq_t;
    o_SR_S_WE  = wb_valid && !i_REDIRECT_VALID && !mawb.fault &&
                 mawb.ctrl_dst == CTRL_NONE && mawb.s_we;
    o_SR_S     = mawb.s_data;
    o_SR_MQ_WE = (wb_valid && !i_REDIRECT_VALID && !mawb.fault &&
                  mawb.ctrl_dst == CTRL_NONE) ? mawb.mq_we : 2'b00;
    o_SR_MQ    = mawb.mq_data;
end

`ifdef HS3_TEST
// synthesis translate_off
initial begin
    for(int i = 0; i < 65536; i++) begin
        pd_route_t p;
        logic ref_na;
        p = pd_route(i[15:0]);
        ref_na = (p.a_used  && pd_need_n(p.a_sel,  i[15:0])) ||
                 (p.b_used  && pd_need_n(p.b_sel,  i[15:0])) ||
                 (p.st_used && pd_need_n(p.st_sel, i[15:0]));
        if(p.need_a !== ref_na)
            $fatal(1, "pd need_a flat/selector mismatch: inst=%04x flat=%b sel=%b",
                   i[15:0], p.need_a, ref_na);
    end
end


//Reference-model check: the fetch-time bank-free predecode must equal the old ID-time
//bank-qualified port classification for every live packet, in every bank state.
always_comb begin
    logic ref_need_a;
    ref_need_a = 1'b0;
    if(ifid.pd.a_used  && hz_a_id  != 5'd0 && hz_a_id  != 5'd8 && hz_a_id  == dec_n_id) ref_need_a = 1'b1;
    if(ifid.pd.b_used  && hz_b_id  != 5'd0 && hz_b_id  != 5'd8 && hz_b_id  == dec_n_id) ref_need_a = 1'b1;
    if(ifid.pd.st_used && !ifid_fold && hz_st_id != 5'd0 && hz_st_id != 5'd8 && hz_st_id == dec_n_id) ref_need_a = 1'b1;
    if(ifid.valid && ifid.pd.need_a !== ref_need_a)
        $fatal(1, "pd.need_a mismatch: inst=%04x pd=%b ref=%b", ifid.inst, ifid.pd.need_a, ref_need_a);
end


//Reference-model checks for the fetch-time HAZARD classification bits: each must equal
//the old ID-time expression for every live packet (the 64-test suite covers the classes).
always_comb begin
    logic ref_sr, ref_mac, ref_cm;
    ref_sr  = (ifid.inst[15:12] == 4'h0 && ifid.inst[7:0] == 8'h02) ||
              (ifid.inst[15:12] == 4'h4 && ifid.inst[7:0] == 8'h03);
    ref_mac = id_decode.mac_cmd != MAC_NONE ||
              (ifid.inst[15:12] == 4'h0 && ifid.inst[3:0] == 4'hA &&
               (ifid.inst[7:4] == 4'h0 || ifid.inst[7:4] == 4'h1)) ||
              (ifid.inst[15:12] == 4'h4 && ifid.inst[3:0] == 4'h2 &&
               (ifid.inst[7:4] == 4'h0 || ifid.inst[7:4] == 4'h1));
    ref_cm  = id_decode.addr_op == ADDR_GBR_DISP || id_decode.addr_op == ADDR_GBR_INDEX ||
              (ifid.inst[15:12] == 4'h0 && ifid.inst[3:0] == 4'h2)  ||
              (ifid.inst[15:12] == 4'h4 && ifid.inst[3:0] == 4'h3)  ||
              (ifid.inst[15:12] == 4'h0 && ifid.inst[7:0] == 8'h2A) ||
              (ifid.inst[15:12] == 4'h4 && ifid.inst[7:0] == 8'h22) ||
              (ifid.inst[15:12] == 4'h0 && (ifid.inst[7:0] == 8'h3A || ifid.inst[7:0] == 8'hFA)) ||
              (ifid.inst[15:12] == 4'h4 && (ifid.inst[7:0] == 8'h32 || ifid.inst[7:0] == 8'hF2)) ||
              (ifid.inst == 16'h00_0B) ||
              (ifid.inst == 16'h00_2B);   //RTE reads SPC (EX target) and SSR
    if(ifid.valid && ifid.pd.reads_sr !== ref_sr)
        $fatal(1, "pd.reads_sr mismatch: inst=%04x pd=%b ref=%b", ifid.inst, ifid.pd.reads_sr, ref_sr);
    if(ifid.valid && ifid.pd.uses_mac !== ref_mac)
        $fatal(1, "pd.uses_mac mismatch: inst=%04x pd=%b ref=%b", ifid.inst, ifid.pd.uses_mac, ref_mac);
    if(ifid.valid && ifid.pd.reads_cmisc !== ref_cm)
        $fatal(1, "pd.reads_cmisc mismatch: inst=%04x pd=%b ref=%b", ifid.inst, ifid.pd.reads_cmisc, ref_cm);
end

//Reference-model checks for the fetch-time ADDR-OP class bits: each must equal the
//old id_decode.addr_op expression for every live packet.
always_comb begin
    if(ifid.valid && ifid.pd.agbr !== (id_decode.addr_op == ADDR_GBR_DISP ||
                                       id_decode.addr_op == ADDR_GBR_INDEX))
        $fatal(1, "pd.agbr mismatch: inst=%04x pd=%b", ifid.inst, ifid.pd.agbr);
    if(ifid.valid && ifid.pd.apc  !== (id_decode.addr_op == ADDR_PC_WORD ||
                                       id_decode.addr_op == ADDR_PC_LONG))
        $fatal(1, "pd.apc mismatch: inst=%04x pd=%b", ifid.inst, ifid.pd.apc);
    if(ifid.valid && ifid.pd.pdec !== (id_decode.addr_op == ADDR_PREDEC))
        $fatal(1, "pd.pdec mismatch: inst=%04x pd=%b", ifid.inst, ifid.pd.pdec);
    if(ifid.valid && ifid.pd.gbrx !== (id_decode.addr_op == ADDR_GBR_INDEX))
        $fatal(1, "pd.gbrx mismatch: inst=%04x pd=%b", ifid.inst, ifid.pd.gbrx);
    if(ifid.valid && ifid.pd.bpc  !== (id_decode.branch_op == BR_BT  || id_decode.branch_op == BR_BF ||
                                       id_decode.branch_op == BR_BRA || id_decode.branch_op == BR_BSR))
        $fatal(1, "pd.bpc mismatch: inst=%04x pd=%b", ifid.inst, ifid.pd.bpc);
    if(ifid.valid && ifid.pd.bctl !== (id_decode.branch_op == BR_RTS || id_decode.branch_op == BR_RTE))
        $fatal(1, "pd.bctl mismatch: inst=%04x pd=%b", ifid.inst, ifid.pd.bctl);
end

//The registered bank mirror must equal the live SR-derived select on every live packet
//(staleness may exist only inside redirect shadows, where IF/ID holds no instruction).
//Exception: while an RTE is in flight the mirror legally LEADS the committed SR
//(rte_pre_wb slot arm + rte_wr_wb lookahead + the o_RTE_VALID commit cycle) - the
//slot and the held target must already use the restored bank (sw manual p.241).
always_comb begin
    if(ifid.valid && r_bank1 !== gpr_active_bank1 &&
       !o_RTE_VALID && !(wb_valid && mawb.event_rte) &&
       !(idex.valid && idex.event_rte) && !(exma.valid && exma.event_rte))
        $fatal(1, "r_bank1 stale under live packet: r=%b sr=%b", r_bank1, gpr_active_bank1);
end
// synthesis translate_on
`endif



///////////////////////////////////////////////////////////
//////  Instruction Fetch
////

/*
    IF permits one outstanding request. Request PC advances after acceptance.
    A taken branch in EX fires its target in that same cycle (EARLY TARGET FETCH,
    see the br_spec note in the EX section): the request is tagged (tgt_pend), held
    in the cache until the redirect edge (tgt_open), never dropped by that redirect,
    and fetch_pc then lagged the fetched target by one halfword. (EARLY_TGT; not kept up since
    2026-12-25: 0 only.)
    External redirect has priority over an EX branch redirect.
    Redirected outstanding responses are accepted and discarded with fetch_drop.
*/

logic           branch_event;
logic           branch_taken;  //resolved condition from EX
logic           branch_delayed; //branch architecture preserves one delay slot
logic   [31:0]  branch_target;
logic           branch_redirect;
logic           redirect_active;
logic           early_i_req_raw_valid; //pre-IF request before D-priority suppression

///////////////////////////////////////////////////////////
//////  Unified L bus Adapter (IF+MA share one bus)
////

//The pipeline drives ONE address per cycle (the time-shared AGU output ea_addr_sum), and
//L_BUS.req_fetch (= !l_is_data, D-priority) selects IF vs MA. These wires reconstruct the
//pipeline's former separate I-bus / D-bus VIEWS so the fetch and MA logic below stay intact.
//l_is_data and the L_BUS request drive are assigned lower down (after u_ma_seq, where
//ma_second_access is declared). All plain scalars: the dual-CEN 4-rail machinery is gone.
wire            i_rsp_valid = L_IBUS.rsp_valid;                    //fetch response present (SH-4 port: own bus)
wire    [15:0]  i_rsp_inst  = L_IBUS.rsp_inst;                     //fetched opcode (I-only field)
wire            i_rsp_fault = L_IBUS.rsp_ifault;                   //registered-flag product
wire            d_rsp_valid = L_BUS.rsp_valid && !L_BUS.rsp_fetch; //data response present
wire    [31:0]  d_rsp_rdata = L_BUS.rsp_rdata;
wire            d_rsp_fault = L_BUS.rsp_dfault;                    //registered-flag product
logic           i_rsp_ready;                                       //fetch consume (was I_BUS.rsp_ready)
logic           d_rsp_ready;                                       //MA    consume (was D_BUS.rsp_ready)
logic           if_accept;                                         //fetch response consumed this cycle
logic           i_req_fire;                                        //fetch issued this cycle (0 on a data cycle)

assign  redirect_active = i_REDIRECT_VALID || branch_redirect;

//Predecode source routing in the fetch (response) cycle: pure carry-chain-free
//classification of the arriving opcode, latched into ifid.pd so ID skips the ~3-level
//decode on the hazard/issue cone. See int_pipe.md.
pd_route_t      pd_fetch;
assign  pd_fetch = pd_route(i_rsp_inst);

//Sibling opcode + its predecode (second pd_route instance): both are captured into the
//pair slot registers, so a pair-served IF/ID load is a pure register read - the serve
//path adds NO depth to the rsp_inst -> predecode cone.
wire    [15:0]  i_rsp_sib = L_IBUS.rsp_inst_sib;
pd_route_t      pd_fetch_sib;
assign  pd_fetch_sib = pd_route(i_rsp_sib);

/*
    DUAL ISSUE, FOLD (2026-12-19). A paired fetch response whose sibling (PC+2) is a simple "register + constant"
    op - MOV #imm,Rn / ADD #imm,Rn / MOV Rm,Rn / NOP - folds the sibling INTO the first instruction's packet instead
    of the pair slot: one packet, one issue slot, two instructions. The second rides WRITE LANE 1 (the @Rm+/@-Rn
    address-update lane: hazards, forwarding and the GPR file's second write port already serve it) and reads its
    one source through the STORE-DATA slot (pd.st_used / hz_st_id / ex_store), free because the first is never a
    store. The first: a whitelist of single-result ALU ops, compares and loads without an address update (fold_first),
    never a branch or the slot of one (fold_last_dbr), never writing the second's source or destination. Its source
    register is read on a GPR RAM port the first leaves free: port 0 when the first needs no n-field line, else
    port 1 when it needs no m-field line (otherwise no fold). A fault of the first kills the whole packet (lane 1
    included) and the restart refetches both. See /docs: mnt project-files dual/design.md.
*/
function automatic logic fold_is_side(input logic [15:0] i);
    fold_is_side = i[15:12] == 4'hE || i[15:12] == 4'h7 || (i[15:12] == 4'h6 && i[3:0] == 4'h3) || i == 16'h0009;
endfunction
function automatic logic fold_side_rd(input logic [15:0] i);     //the second reads a GPR (ADD #imm,Rn: Rn; MOV Rm,Rn: Rm)
    fold_side_rd = i[15:12] == 4'h7 || (i[15:12] == 4'h6 && i[3:0] == 4'h3);
endfunction
function automatic logic [3:0] fold_side_src(input logic [15:0] i);
    fold_side_src = i[15:12] == 4'h7 ? i[11:8] : i[7:4];
endfunction
function automatic logic fold_side_we(input logic [15:0] i);
    fold_side_we = i != 16'h0009;
endfunction
//The first: whitelist (single GPR result on lane 0 or none; no store, no lane 1, no branch, no SR/bank/FPU state).
function automatic logic fold_first(input logic [15:0] i);
    case(i[15:12])
        4'h6:                       fold_first = !(i[3:0] == 4'h4 || i[3:0] == 4'h5 || i[3:0] == 4'h6);  //no @Rm+ loads
        4'h7, 4'hE, 4'h5, 4'h9, 4'hD: fold_first = 1'b1;
        4'h3:                       fold_first = i[3:0] == 4'h0 || i[3:0] == 4'h2 || i[3:0] == 4'h3 || i[3:0] == 4'h6 ||
                                                 i[3:0] == 4'h7 || i[3:0] == 4'h8 || i[3:0] == 4'hC;
        4'h2:                       fold_first = i[3:0] == 4'h8 || i[3:0] == 4'h9 || i[3:0] == 4'hA || i[3:0] == 4'hB;
        4'h8:                       fold_first = i[11:8] == 4'h4 || i[11:8] == 4'h5 || i[11:8] == 4'h8 ||
                                                 i[11:8] == 4'hD || i[11:8] == 4'hF;   //BT/S, BF/S: the second is the slot
        4'hC:                       fold_first = i[11:8] == 4'h4 || i[11:8] == 4'h5 || i[11:8] == 4'h6 || i[11:8] == 4'h8 ||
                                                 i[11:8] == 4'h9 || i[11:8] == 4'hA || i[11:8] == 4'hB;
        4'h4:                       fold_first = i[7:0] == 8'h08 || i[7:0] == 8'h18 || i[7:0] == 8'h28 || i[7:0] == 8'h09 ||
                                                 i[7:0] == 8'h19 || i[7:0] == 8'h29 || i[7:0] == 8'h00 || i[7:0] == 8'h01 ||
                                                 i[7:0] == 8'h11 || i[7:0] == 8'h15;
        default:                    fold_first = 1'b0;
    endcase
endfunction
//The first's GPR write (lane 0): to Rn, to R0, or none (compares and tests).
function automatic logic fold_first_wn(input logic [15:0] i);
    fold_first_wn = i[15:12] == 4'h6 || i[15:12] == 4'h7 || i[15:12] == 4'hE || i[15:12] == 4'h5 || i[15:12] == 4'h9 ||
                    i[15:12] == 4'hD || (i[15:12] == 4'h3 && (i[3:0] == 4'h8 || i[3:0] == 4'hC)) ||
                    (i[15:12] == 4'h2 && i[3:0] != 4'h8) ||
                    (i[15:12] == 4'h4 && i[7:0] != 8'h11 && i[7:0] != 8'h15);
endfunction
function automatic logic fold_first_w0(input logic [15:0] i);
    fold_first_w0 = (i[15:12] == 4'h8 && (i[11:8] == 4'h4 || i[11:8] == 4'h5)) || (i[15:12] == 4'hC && i[11:8] != 4'h8);
endfunction
//A folded BT/S or BF/S: the slot rides inside, so the packet is a non-delayed branch whose fall-through is PC+4.
function automatic logic fold_dbr(input logic [15:0] i);
    fold_dbr = i[15:8] == 8'h8D || i[15:8] == 8'h8F;
endfunction
//The pair can fold (opcodes and register fields only; the pipeline terms are in fold_rsp below).
function automatic logic fold_pair(input logic [15:0] f, input logic [15:0] s, input pd_route_t p);
    logic [3:0] wf;
    logic       we, m_used, port_ok;
    we      = fold_first_wn(f) || fold_first_w0(f);
    wf      = fold_first_w0(f) ? 4'd0 : f[11:8];
    m_used  = (p.a_used && p.a_sel == PD_SRC_M) || (p.b_used && p.b_sel == PD_SRC_M) ||
              (p.st_used && p.st_sel == PD_SRC_M) || p.rib;
    port_ok = !fold_side_rd(s) || !p.need_a || !m_used;
    fold_pair = fold_first(f) && fold_is_side(s) && !p.st_used && !p.fpu_rd && !p.gbrx && port_ok &&
                !(we && (wf == s[11:8] || (fold_side_rd(s) && wf == fold_side_src(s))));
endfunction



///////////////////////////////////////////////////////////
//////  Instruction Decode
////

/*
    Decode follows the 16-bit code map in manual table 2.12,
    pp.50-52. "n" and "m" are the manual's Rn/Rm fields.
    dec means decoded; id is the bank-qualified physical register identity.
    Every unknown pattern remains illegal by default.
*/

logic   [3:0]   dec_n, dec_m;                  //encoded Rn and Rm fields
logic   [4:0]   dec_n_id, dec_m_id, dec_r0_id; //physical GPR identities
logic   [4:0]   dec_bank_id;                   //inactive R0_BANK-R7_BANK identity

//Hazard-path source identities rebuilt from the PREDECODED selectors (ifid.pd) and the
//current-bank dec_*_id. This 4:1 qualify (one LUT level) replaces the ~3-level decode on
//the hazard/gpr-need cone that fed the decode->issue->cache victim_tag limiter. A sim
//assertion (see below) proves hz_*_id === id_decode.src_*_id every issue.
//REGISTERED at the IF/ID edge from the nx cone (see the capture block below the GPR
//next-read addresses); the old live recompute survives only as the sim reference.
logic   [4:0]   hz_a_id, hz_b_id, hz_st_id;

`ifdef HS3_TEST
// synthesis translate_off
//The registered ids must equal the live bank-qualified recompute on every LIVE packet.
//(Not every cycle: a mid-run reset clears these flops while the R7-unreset IF/ID data
//lanes keep pre-reset garbage - harmless, every consumer is valid/we-gated.)
always_comb begin
    if(ifid.valid && hz_a_id  !== pd_qualify(ifid.pd.a_sel,  dec_n_id, dec_m_id, dec_r0_id, dec_bank_id))
        $fatal(1, "hz_a_id stale: inst=%04x", ifid.inst);
    if(ifid.valid && hz_b_id  !== pd_qualify(ifid.pd.b_sel,  dec_n_id, dec_m_id, dec_r0_id, dec_bank_id))
        $fatal(1, "hz_b_id stale: inst=%04x", ifid.inst);
    if(ifid.valid && !ifid_fold && hz_st_id !== pd_qualify(ifid.pd.st_sel, dec_n_id, dec_m_id, dec_r0_id, dec_bank_id))
        $fatal(1, "hz_st_id stale: inst=%04x", ifid.inst);
end
// synthesis translate_on
`endif

assign  dec_n        = ifid.inst[11:8];
assign  dec_m        = ifid.inst[7:4];

//Bank select = the REGISTERED local mirror (see r_bank1), not the live cross-module o_SR.
assign  dec_n_id     = active_gpr_id(dec_n, r_bank1);
assign  dec_m_id     = active_gpr_id(dec_m, r_bank1);
assign  dec_r0_id    = active_gpr_id(4'd0, r_bank1);

//RTE-slot SR view for the ID-time STC read (sw manual 8.2.53 p.241: the slot uses
//the RESTORED SR). Live while the RTE sits in EX (its slot is the decodee - the
//slot cannot serialize on its own branch) and through the restore-commit pulse
//(a late-issued slot, or a plain-slot target, captures there). The restored image
//is exactly SSR & SR_MASK; a slot that modifies SR bits holds any later reader
//via the id_reads_sr / sr_write_pending hazards, so this view is always exact.
wire    [31:0]  sr_id_view = ((idex.valid && idex.event_rte) || o_RTE_VALID)
                             ? (i_SSR & 32'h7000_13F3) : i_SR;

//RTE-slot MD view for the EX privilege check (same law): the tight slot executes
//in EX exactly while its RTE is in MA - in-order issue puts nothing else there -
//and must be judged against the restored MD. A late slot runs after the commit.
wire            ex_md_view = (exma.valid && exma.event_rte) ? i_SSR[30] : i_SR[30];
assign  dec_bank_id  = inactive_bank_id(ifid.inst[6:4], r_bank1);

///////////////////////////////////////////////////////////
//////  FPU registers (SH-4 port)
////
//FR0-15 of both banks (physical {bank, n}: FPSCR.FR picks the bank FRn names, XFn is the other),
//FPUL and FPSCR. Written only at WB, from the packet (FOP_DATA) or by an internal move decoded
//from the opcode (FOP_INT); ID reads them only behind the value and mode interlocks (fpu_val_hz,
//fpu_mode), so no forwarding.
//The registers themselves are in small RAMs (sh4_fpr.sv, 2026-12-05; 1,024 flip-flops with their read multiplexers were
//about 2,100 ALMs): two halves by FRn's bit 0, one write into each a clock, a copy per reader (fr_*). WB's words and
//moves are written first; a result from the background in a clock its half is free (bgf_wr), FTRV's four in two.
wire    [31:0]  fr_st, fr_a, fr_b, fr_c, fr_mv_e, fr_mv_o;
wire    [127:0] fr_fvn, fr_fvm, fr_xrow;
wire    [1023:0] fr_dbg;                //(every register, for the trace bench only)
logic           fr_e_we, fr_o_we;
logic   [3:0]   fr_e_wa, fr_o_wa;
logic   [31:0]  fr_e_wd, fr_o_wd;
logic   [127:0] fpu_res4;               //SH-4 port: FTRV's four results (sh4_fpu.sv), held until the next FTRV
logic   [31:0]  fpul_r;
logic   [31:0]  fpscr_r;        //RM [1:0], flags, enables, cause, DN 18, PR 19, SZ 20, FR 21
//SZ as the instruction in ID will have it (2026-12-22): an FSCHG on its way to WB turns it, and changes nothing else, so
//the FMOVs behind one do not wait for it (they waited for its commit; Dolphin Blue's vertex loop has two FSCHGs in 30
//instructions). Whatever drops the FSCHG drops them too. LDS ...,FPSCR and FRCHG are waited for as before.
//(the packet carries fschg from ID)
//In a register (2026-12-28; it was fpscr_r[20] and the three stages' XOR, on the longest path left at 130 MHz: which half
//of a pair, its hazards, the issue). An FSCHG on its way from EX to FPSCR leaves it alone: it turns as one issues.
logic           id_sz;
wire            id_fop   = ifid.pd.fop;            //(not STS FPSCR, which reads SZ itself)

//FPU arithmetic in the background (see "FPU arithmetic" below): one operation whose packet has left MA
//and whose result is not yet in its register. bgf_dst is its register: FRn, or FR(n+3) for FIPR, with
//bit 4 the physical bank it had at the start (FRCHG and FPSCR loads behind it need not wait); bit 5 for
//FTRV's four, FR(n)..FR(n+3) (bits 3:2 n).
logic           bgf_busy /*verilator public_flat_rd*/;
logic           bgf_armed;      //its packet is in WB (an interrupt there drops it)
logic           bgf_ready /*verilator public_flat_rd*/;  //the unit is done; the result waits for the register write port
logic   [5:0]   bgf_dst /*verilator public_flat_rd*/;
wire            bgf_wr;         //the result is written this clock
logic   [31:0]  fpu_res;
logic           fpu_done;
//The divider's operation in the background (FDIV, FSQRT, FSRRA: "the divider" below), as bgf_* (no FTRV in it)
logic           bgd_busy /*verilator public_flat_rd*/;
logic           bgd_armed;
logic           bgd_ready /*verilator public_flat_rd*/;
logic   [4:0]   bgd_dst /*verilator public_flat_rd*/;  //{bank, n}
wire            bgd_wr;
logic   [31:0]  div_res;
logic           div_done;

//Register-pair FMOV micro-ops (FPSCR.SZ = 1, F.6-F.B): the first issue leaves the instruction in
//IF/ID and sets split_q; the second consumes it. Every IF/ID-free test uses id_consume. The first
//half carries fpu_first: no interrupt is accepted after it (the delayed-branch defer).
logic           split_q;
//(from the predecode, 2026-12-29: fpu_mode is F.6 to F.B; of what reads the FPU in ID, only FSCA has a constant's address, apc)
wire            id_fsca        = ifid.pd.apc && ifid.pd.fpu_rd;
wire            id_split_first = ifid.valid && !split_q && ((id_sz && ifid.pd.fpu_mode) || id_fsca);
//The second half of an @(R0,Rm) / @(R0,Rn) pair: R0 + Rm + 4. A pair's address is 8-aligned (an
//address error otherwise), so the sum's bit 2 is set after the AGU's adder rather than adding 4
//(idex_pair4_agu / _idx below, on bit 2 of the address only: low in the carry chain).
wire            id_pair4       = id_sz && split_q && ifid.pd.fpu_mode && ifid.pd.b_used;
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && ifid.valid && !ifid.fetch_fault) begin
    if(id_fop !== (ifid.inst[15:12] == 4'hF) || ifid.pd.wbmv !== fpu_wbmv(ifid.inst) ||
       id_fsca !== (ifid.inst[15:12] == 4'hF && !ifid.inst[8] && ifid.inst[7:0] == 8'hFD) ||
       id_split_first !== (ifid.inst[15:12] == 4'hF && !split_q &&
                           ((id_sz && (ifid.inst[3:2] == 2'b10 || ifid.inst[3:1] == 3'b011)) || id_fsca)) ||
       id_pair4 !== (id_sz && split_q && ifid.inst[15:12] == 4'hF && ifid.inst[3:1] == 3'b011))
        $fatal(1, "the FPU predecode is not the instruction's: %04x", ifid.inst);
end
// synthesis translate_on

//FSCA's table (tools/sh4_fsca/mkfsca.py: 0x10000 little-endian floats, sin(i * 2pi / 65536)), read
//uncached through the data bus at physical 0x18000000 (area 6, unused on the Atomiswave), where
//the system maps it to DDR3.
localparam logic [31:0] FSCA_BASE = 32'hB800_0000;
wire            id_consume     = id_issue && !id_split_first;
//A first half issuing as a delay slot: its branch redirects at this same edge (branch_event is the
//branch leaving EX), and IF/ID must survive that clear for the second half. An early-fetched target
//is not inserted then; it stays held (tgt_open) until the second half frees IF/ID. split_slot and
//split_taken carry the slot marking to the second half.
wire            split_keep     = id_issue && id_split_first;
logic           split_slot, split_taken;
logic           split_q_nx;
//Whatever issues behind a delayed branch in EX issues as the branch leaves: branch_event && branch_delayed at an issue.
wire            iss_dbr        = idex.valid && idex.branch_op != BR_NONE && idex.branch_delayed;

//An FPU store's data word, on the store-data mux (early_st_final): FRm, or the pair half this
//micro-op writes (@-Rn writes FR(2m+1) first), or FPUL / FPSCR for STS.L.
wire    [3:0]   st_fidx  = id_sz ? {ifid.inst[7:5], ifid.inst[3:0] == 4'hB ? !split_q : split_q}
                                       : ifid.inst[7:4];
wire            st_fbank = fpscr_r[21] ^ (id_sz & ifid.inst[4]);
//An FPU store reading the register a background result goes to takes that result from its unit's result register as
//soon as it is ready (2026-12-05), done or waiting for its half: it was held in ID until a clock after the write.
//(fbg_m without fbg_n: the stores, F.7/A/B; FTRV's four are left to wait.) The ready flags are registered state, so
//the hazard below stays off the write's own late terms.
wire            st_store   = ifid.pd.fbg_m && !ifid.pd.fbg_n;
wire            bgf_rdy_r  = bgf_ready || (fpu_done && bgf_busy && !bgf_armed);
wire            bgd_rdy_r  = bgd_ready || (div_done && bgd_busy && !bgd_armed);
wire            st_fwd_f   = st_store && bgf_rdy_r && !bgf_dst[5] && {st_fbank, st_fidx} == bgf_dst[4:0];
wire            st_fwd_d   = st_store && bgd_rdy_r && {st_fbank, st_fidx} == bgd_dst;
//The store leaves ID a clock sooner still (2026-12-22), as its result is being rounded (the unit's soon): EX takes it from the result
//register in its first clock there.
logic           fpu_soon, div_soon;
wire            st_soon_f  = st_store && fpu_soon && bgf_busy && !bgf_armed && !bgf_dst[5] && {st_fbank, st_fidx} == bgf_dst[4:0];
wire            st_soon_d  = st_store && div_soon && bgd_busy && !bgd_armed && {st_fbank, st_fidx} == bgd_dst;
//synthesis translate_off
always @(posedge i_CLK) if(i_RST_n && cen && ifid.valid && (sts_ma || sts_wb) && (st_soon_f || st_soon_d))
    $fatal(1, "an FPU store takes a loaded word and an older result of the same register");
//synthesis translate_on
//(ex_st: 0 idex.store_value, 1 fpu_res, 2 div_res, 3 the copy taken in that first clock, st_sh, while EX holds it)
logic   [1:0]   ex_st;
logic   [31:0]  st_sh;
//A loaded word (an FR written at WB: FOP_DATA) goes to a store of the same register (F.7/A/B, not STS.L) without waiting for the register file
//(2026-12-25: copies, FMOV.S @Rm+,FRn / FMOV.S FRn,@Rm). The load in MA: the store leaves ID as the load completes (sts_ma
//is a term of hz_ld_exma_hit, as an integer load's) and takes the word from WB in EX, on the integer store's lane (id_lane_st
//= FWD_WB). In WB: it takes the word here. Banks: both sides name FR relative to FPSCR.FR, which cannot change between
//them (its writers hold every reader).
wire    [4:0]   st_rel     = {id_sz & ifid.inst[4], st_fidx};
wire            stx_ex     = st_store && idex.fpu_op == FOP_DATA && !idex.fpu_dst[5] && idex.fpu_dst[4:0] != st_rel;
wire            stx_ma     = st_store && exma.fpu_op == FOP_DATA && !exma.fpu_dst[5];
wire            stx_wb     = st_store && mawb.fpu_op == FOP_DATA && !mawb.fpu_dst[5];
wire            sts_ma     = exma.valid && stx_ma && exma.fpu_dst[4:0] == st_rel;
wire            sts_wb     = mawb.valid && stx_wb && mawb.fpu_dst[4:0] == st_rel;
wire    [31:0]  id_fpu_sdata = sts_wb ? mawb.gpr0_data : st_fwd_f ? fpu_res : st_fwd_d ? div_res : fr_st;   //(the st port: {st_fbank, st_fidx})

always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        split_q     <= 1'b0;
        split_slot  <= 1'b0;
        split_taken <= 1'b0;
    end
    else if(cen) begin
        split_q <= split_q_nx;                          //(see "The fetch side's advance picks")
        if(!split_q) begin                              //read only with split_q: no term of the issue's
            split_slot  <= iss_dbr;
            split_taken <= branch_taken;
        end
    end
end

wire            fpu_commit = cen && wb_valid && !i_REDIRECT_VALID && !mawb.fault &&
                             mawb.fpu_op != FOP_NONE;
wire    [3:0]   wb_fn = mawb.inst[11:8];
wire    [3:0]   wb_fm = mawb.inst[7:4];
wire            wb_fr = fpscr_r[21];
wire            wb_sz = fpscr_r[20];
wire            wb_pr = fpscr_r[19];

//The register file's writes (sh4_fpr.sv: one into each half a clock). WB's first: a packet's word (FOP_DATA, one
//register), or a move done from the opcode (FOP_INT: FMOV FRm,FRn, a pair of halves with SZ = 1, FSTS, FNEG, FABS,
//FLDI); then a result from the background into a half WB leaves free (bgf_wr; FTRV's four two a clock, fr4_ph: FR n+0
//and n+1 first, then n+2 and n+3). Whether WB may write a half is from its packet's registered fields (wb_he, wb_ho),
//written or not: the commit's late terms (the interrupt redirect) stay off the background write and the halves' write
//selects (a path that missed 115.7 MHz when it reached every FPU register's write multiplexer).
wire            wb_int  = mawb.fpu_op == FOP_INT;
wire            wb_fmov = mawb.inst[3:0] == 4'hC;           //FOP_INT: FMOV FRm,FRn; else the F.D group by wb_fm
//FOP_INT from a double's FADD, FSUB, FMUL or FLOAT (2026-12-14, sh4_dpu.sv): the pair DRn from dpu_res
wire            wb_dbl  = mawb.fw_dbl;      //decoded in MA (fw_dbl_of): WB's word selects head the FCMP's T path
wire            fw_hold = wb_valid && !mawb.fault && mawb.fpu_op == FOP_DATA && !mawb.fpu_dst[5];
wire            fw_wb   = fpu_commit && mawb.fpu_op == FOP_DATA && !mawb.fpu_dst[5];
//A FOP_INT move's halves (odd: the odd half), from its opcode and FPSCR's SZ and PR
function automatic logic fwi_half(input logic [15:0] inst, input logic sz, input logic pr, input logic odd);
    logic [3:0] fn, fm;
    fn = inst[11:8]; fm = inst[7:4];
    if(inst[3:0] == 4'hC) fwi_half = sz || (fn[0] == odd);                     //FMOV FRm,FRn: a pair with SZ = 1
    else if(inst[3:0] != 4'hD || fm == 4'h2) fwi_half = 1'b1;                  //a double's result (wb_dbl): DRn
    else if(fm == 4'h5)   fwi_half = odd ? (!pr && fn[0]) : (pr || !fn[0]);    //FABS: DRn's first with PR = 1
    else if(fm == 4'hA)   fwi_half = 1'b1;                                     //FCNVSD: the pair DRn
    else fwi_half = (fm == 4'h0 || fm == 4'h4 || ((fm == 4'h8 || fm == 4'h9) && !pr)) && fn[0] == odd;
endfunction
//FCNVSD FPUL,DRn (2026-12-14): the single in FPUL as a double, DRn's first (high) word and its second. Exact: the exponent
//re-biased (+896), the fraction extended. A denormal is zero (FPSCR.DN = 1 in the one game that converts), an infinity or
//NaN stays one (a NaN made quiet, as Flycast's host converts it).
function automatic logic [31:0] cnv_sd_hi(input logic [31:0] f);
    if(f[30:23] == 8'h00)      cnv_sd_hi = {f[31], 31'd0};
    else if(f[30:23] == 8'hFF) cnv_sd_hi = {f[31], 11'h7FF, f[22] || f[21:0] != 22'd0, f[21:3]};
    else                       cnv_sd_hi = {f[31], f[30], {3{!f[30]}}, f[29:23], f[22:3]};
endfunction
function automatic logic [31:0] cnv_sd_lo(input logic [31:0] f);
    cnv_sd_lo = f[30:23] == 8'h00 ? 32'd0 : {f[2:0], 29'd0};
endfunction
//WB's writes into the halves come decoded with the packet (2026-12-05: mawb.fw_*, set as it leaves MA): the decode of
//WB's opcode and FPU fields sat between mawb and the background write (op_bgwr, bgf_wr), and so before the operands of
//an FCMP in MA, its T, the running T (73.6 MHz worst paths), and since 86f7325 before MA's completion. The decode
//takes SZ and PR as they will be in WB (fw_sz, fw_pr): an FSCHG or LDS ...,FPSCR committing in WB as the packet leaves
//MA changes them, and an FPU register move does not wait for it in ID (FMOV FR1,FR0 right after an FSCHG). A commit
//the redirect drops takes the packet with it, so its own late terms stay out.
wire            wb_fpscr_ld = wb_valid && !mawb.fault && mawb.fpu_op == FOP_DATA && mawb.fpu_dst[5] && mawb.fpu_dst[0];
wire            wb_fschg    = wb_valid && !mawb.fault && wb_int && !mawb.fw_dbl && !wb_fmov && wb_fm == 4'hF && wb_fn == 4'h3;
wire            wb_frchg    = wb_valid && !mawb.fault && wb_int && !mawb.fw_dbl && !wb_fmov && wb_fm == 4'hF && wb_fn != 4'h3;
wire            fw_sz   = wb_fpscr_ld ? mawb.gpr0_data[20] : wb_fschg ? !wb_sz : wb_sz;
wire            fw_pr   = wb_fpscr_ld ? mawb.gpr0_data[19] : wb_pr;
//ID's PR (2026-12-14): an FPU arithmetic reader waits in ID while an FPSCR writer is in EX or MA, and leaves in the clock
//that writer is in WB, before FPSCR has it: its PR is the one WB's commit leaves (it decoded the old one, and so a single
//operation right after a switch from PR = 1 to 0 was illegal)
wire            id_pr   = fw_pr;
wire            fw_fr   = wb_fpscr_ld ? mawb.gpr0_data[21] : wb_frchg ? !wb_fr : wb_fr;
//WB's moves read their source through the file's move port, an entry of each half (a pair's two, or one register).
//The entry comes with the packet too (mawb.fw_mva, FR as WB will have it: fw_fr): from FPSCR.FR and WB's opcode it was
//before the port's address, and so before an FMOV's word forwarded to an FCMP in MA, its T and the running T (r seed
//4's worst paths, 2026-12-05)
function automatic logic [3:0] mv_entry(input logic [15:0] inst, input logic fr, input logic sz);
    if(inst[3:0] == 4'hC) mv_entry = {fr ^ (sz && inst[4]), inst[7:5]};    //FMOV FRm,FRn: FRm (with SZ = 1 a pair, XD the other bank)
    else                  mv_entry = {fr, inst[11:9]};                     //the F.D group: FRn
endfunction
wire            wi_e    = mawb.fw_ie;
wire            wi_o    = mawb.fw_io;
wire            wb_he   = mawb.fw_he;        //(2026-12-26: clear in an empty packet, so WB's valid is not on the way)
wire            wb_ho   = mawb.fw_ho;
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && !mawb.valid && (mawb.fw_he || mawb.fw_ho))
    $fatal(1, "an empty packet in WB writes the FPU registers");
// synthesis translate_on
wire            wb_pair = mawb.fw_pair;     //FMOV FRm,FRn with SZ = 1: a pair of halves
// synthesis translate_off
always_ff @(posedge i_CLK) begin
    if(i_RST_n && wb_valid && !mawb.fault &&
       ((wb_int && (mawb.fw_ie !== fwi_half(mawb.inst, wb_sz, wb_pr, 1'b0) ||
                    mawb.fw_io !== fwi_half(mawb.inst, wb_sz, wb_pr, 1'b1) ||
                    mawb.fw_pair !== (wb_fmov && wb_sz) ||
                    mawb.fw_mva !== mv_entry(mawb.inst, wb_fr, wb_sz) ||
                    mawb.fw_dbl !== fw_dbl_of(mawb.inst) || mawb.fw_mvw !== fw_mvw_of(mawb.inst))) ||
        mawb.fw_he !== ((mawb.fpu_op == FOP_DATA && !mawb.fpu_dst[5] && !mawb.fpu_dst[0]) ||
                        (wb_int && fwi_half(mawb.inst, wb_sz, wb_pr, 1'b0))) ||
        mawb.fw_ho !== ((mawb.fpu_op == FOP_DATA && !mawb.fpu_dst[5] && mawb.fpu_dst[0]) ||
                        (wb_int && fwi_half(mawb.inst, wb_sz, wb_pr, 1'b1)))))
        $fatal(1, "WB's FPU write decode taken in MA differs from WB's own: inst=%04x", mawb.inst);
end
// synthesis translate_on
wire            bg_rdy  = bgf_ready || (fpu_done && bgf_busy && !bgf_armed);
logic           fr4_ph;                 //FTRV's first two results written, the other two next
wire            bg_free = bgf_dst[5] ? !wb_he && !wb_ho : bgf_dst[0] ? !wb_ho : !wb_he;
assign          bgf_wr  = bg_rdy && bg_free && (!bgf_dst[5] || fr4_ph);
wire            fr4_go  = bg_rdy && bg_free && bgf_dst[5] && !fr4_ph;
//the divider's result: in a clock its half is free of WB and the main unit has none to write
wire            bgd_rdy = bgd_ready || (div_done && bgd_busy && !bgd_armed);
assign          bgd_wr  = bgd_rdy && (bgd_dst[0] ? !wb_ho : !wb_he) && !bg_rdy;
wire    [3:0]   mv_en   = mawb.fw_mva;      //WB's move port entry (mv_entry, above)
wire    [31:0]  mv_src  = (wb_fmov ? wb_fm[0] : wb_fn[0] && !(wb_fm == 4'h5 && wb_pr)) ? fr_mv_o : fr_mv_e;
//WB's one-register word (FMOV FRm,FRn, the F.D group as Flycast's interpreter does them; FCNVSD FPUL,DRn and a double's
//result DRn, 2026-12-14, a pair: wb_v_e for DRn's first, wb_v_o for its second): the words from registers first (FPUL,
//FLDI1's, FCNVSD's halves, dpu_res), the move port's word last (mv_src, the file's read: it is forwarded to an FCMP in
//MA, the 73.6 MHz worst paths, and 20261214c seed 13 had the double's muxes after it)
//WB's word selects come with the packet (mawb.fw_dbl, fw_mvw, 2026-12-14): decoded from mawb.inst in WB they headed
//20261214d seed 22's worst path (mawb.inst into WB's word, forwarded to an FCMP in MA, its T, the running T)
function automatic logic fw_dbl_of(input logic [15:0] inst);
    fw_dbl_of = inst[3:0] <= 4'h2 || (inst[3:0] == 4'hD && inst[7:4] == 4'h2);
endfunction
function automatic logic fw_mvw_of(input logic [15:0] inst);
    fw_mvw_of = !fw_dbl_of(inst) && (inst[3:0] == 4'hC || inst[7:4] == 4'h4 || inst[7:4] == 4'h5);
endfunction
wire            wb_mvw  = mawb.fw_mvw;      //FMOV, FNEG, FABS: mv_src's
logic   [31:0]  wb_r_e, wb_r_o, wb_v_e, wb_v_o;
always_comb begin
    if(wb_dbl) wb_r_e = dpu_res[63:32];                         //a double's result (sh4_dpu.sv)
    else case(wb_fm)
        4'h0:    wb_r_e = fpul_r;                               //FSTS FPUL,FRn
        4'h9:    wb_r_e = 32'h3F80_0000;                        //FLDI1 (FLDI0: 0)
        4'hA:    wb_r_e = cnv_sd_hi(fpul_r);                    //FCNVSD FPUL,DRn
        default: wb_r_e = 32'd0;
    endcase
    wb_r_o = wb_dbl ? dpu_res[31:0] : wb_fm == 4'hA ? cnv_sd_lo(fpul_r) : wb_r_e;
    //FMOV keeps the sign, FNEG turns it, FABS clears it
    wb_v_e = wb_mvw ? {wb_fmov ? mv_src[31] : wb_fm == 4'h4 && !mv_src[31], mv_src[30:0]} : wb_r_e;
    wb_v_o = wb_mvw ? {wb_fmov ? mv_src[31] : wb_fm == 4'h4 && !mv_src[31], mv_src[30:0]} : wb_r_o;
end
//WB's one-register word as its readers take it (wb_f), the file's write word without what only PR = 1 writes (2026-12-15):
//its readers (wbf_ed, wbf_od: the single unit's, the divider's and a single FCMP's operands) run with PR = 0 only, and
//FPSCR.PR now is the PR of WB's instruction (only an FPSCR writer changes it, and an FPU reader waits in ID until that
//writer is in WB): so while WB writes FCNVSD's pair, a double's (dpu_res) or FABS's DRn with PR = 1, no reader is in MA
//(checked in simulation below). Neither FPUL's conversion nor the double's result nor PR is on the forwarded word's way
//to an FCMP's T (20261215a seed 13 missed the CPU clock from fpul_r, seed 6 from fpscr_r[19], into r_t).
wire    [31:0]  mv_srf  = (wb_fmov ? wb_fm[0] : wb_fn[0]) ? fr_mv_o : fr_mv_e;
wire    [31:0]  wb_f    = wb_mvw ? {wb_fmov ? mv_srf[31] : wb_fm == 4'h4 && !mv_srf[31], mv_srf[30:0]} :
                          wb_fm == 4'h0 ? fpul_r : wb_fm == 4'h9 ? 32'h3F80_0000 : 32'd0;
//WB's words into the halves this clock, as the write below takes them, from the packet's registered fields (wb_he,
//wb_ho say whether; no commit in it: a WB the redirect drops takes its readers with it): for the units' operands
//(2026-12-29: the entry and the word's kind come with the packet, fw_wa and fw_dat; they were FPSCR.FR and fpu_op in front
//of the operands' compares)
wire    [3:0]   wbf_ea = mawb.fw_wa, wbf_oa = mawb.fw_wa;
logic   [31:0]  wbf_ed, wbf_od;
always_comb begin
    if(mawb.fw_dat)  begin wbf_ed = mawb.gpr0_data; wbf_od = mawb.gpr0_data; end
    else if(wb_pair) begin wbf_ed = fr_mv_e; wbf_od = fr_mv_o; end
    else             begin wbf_ed = wb_f; wbf_od = wb_f; end       //(wb_f: as wb_v_e, wb_v_o have it with PR = 0)
end
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && (mawb.fw_he || mawb.fw_ho) &&
    (mawb.fw_dat !== (mawb.fpu_op == FOP_DATA) ||
     mawb.fw_wa !== (mawb.fpu_op == FOP_DATA ? {wb_fr ^ mawb.fpu_dst[4], mawb.fpu_dst[3:1]} :
                     {wb_fr ^ (wb_pair && wb_fn[0]), wb_fn[3:1]})))
    $fatal(1, "WB's FPU register entry is not its packet's: inst %04x", mawb.inst);
// synthesis translate_on
//The halves' write ports: WB's word where its packet holds the half (wb_he, wb_ho: registered), else the background's
//(they never meet in a half: bg_free). Address and data are chosen by those registered fields alone; the commit's late
//terms (the interrupt redirect, cen) reach only the two write enables, not every MLAB copy's 36 address and data inputs
//(the 115.7 MHz FPR paths: o_EXC_VALID -> redirect -> fpu_commit -> fr_*_wd). A WB holding a half but not committing
//writes nothing there: the background stayed off that half all the same (bg_free, bgd_wr).
//The write's words: as wbf_ed, wbf_od, but a one-register FOP_INT write takes the whole word (wb_v_e, wb_v_o: FCNVSD's
//pair, a double's result, FABS with PR = 1), not the PR = 0 word its readers are forwarded (wb_f)
wire            wbw_one = mawb.fpu_op != FOP_DATA && !wb_pair;
wire    [31:0]  wbw_ed  = wbw_one ? wb_v_e : wbf_ed;
wire    [31:0]  wbw_od  = wbw_one ? wb_v_o : wbf_od;
wire            fwb_e   = fpu_commit && mawb.fw_he;     //= fw_wb on an even FPU word, or a FOP_INT move's even half
wire            fwb_o   = fpu_commit && mawb.fw_ho;
always_comb begin
    logic       bge_we, bgo_we;
    logic [3:0] bge_wa, bgo_wa;
    logic [31:0] bge_wd, bgo_wd;
    bge_we = 1'b0; bge_wa = 4'd0; bge_wd = 32'd0;
    bgo_we = 1'b0; bgo_wa = 4'd0; bgo_wd = 32'd0;
    if(bgd_wr) begin
        if(bgd_dst[0]) begin bgo_we = 1'b1; bgo_wa = bgd_dst[4:1]; bgo_wd = div_res; end
        else           begin bge_we = 1'b1; bge_wa = bgd_dst[4:1]; bge_wd = div_res; end
    end
    if(bgf_wr && !bgf_dst[5]) begin
        if(bgf_dst[0]) begin bgo_we = 1'b1; bgo_wa = {bgf_dst[4], bgf_dst[3:1]}; bgo_wd = fpu_res; end
        else           begin bge_we = 1'b1; bge_wa = {bgf_dst[4], bgf_dst[3:1]}; bge_wd = fpu_res; end
    end
    if((bgf_wr && bgf_dst[5]) || fr4_go) begin
        bge_we = 1'b1; bge_wa = {bgf_dst[4], bgf_dst[3:2], fr4_ph}; bge_wd = fpu_res4[64 * fr4_ph +: 32];
        bgo_we = 1'b1; bgo_wa = {bgf_dst[4], bgf_dst[3:2], fr4_ph}; bgo_wd = fpu_res4[64 * fr4_ph + 32 +: 32];
    end
    fr_e_we = wb_he ? fwb_e : bge_we;
    fr_e_wa = wb_he ? wbf_ea : bge_wa;
    fr_e_wd = wb_he ? wbw_ed : bge_wd;
    fr_o_we = wb_ho ? fwb_o : bgo_we;
    fr_o_wa = wb_ho ? wbf_oa : bgo_wa;
    fr_o_wd = wb_ho ? wbw_od : bgo_wd;
end
// synthesis translate_off
//the old form (commit-ordered), checked against the new every clock
always_ff @(posedge i_CLK) begin
    logic       ce, co; logic [3:0] ae, ao; logic [31:0] de, dO, wv;
    ce = 1'b0; co = 1'b0; ae = 4'd0; ao = 4'd0; de = 32'd0; dO = 32'd0;
    if(bgd_wr) begin
        if(bgd_dst[0]) begin co = 1'b1; ao = bgd_dst[4:1]; dO = div_res; end
        else           begin ce = 1'b1; ae = bgd_dst[4:1]; de = div_res; end
    end
    if(bgf_wr && !bgf_dst[5]) begin
        if(bgf_dst[0]) begin co = 1'b1; ao = {bgf_dst[4], bgf_dst[3:1]}; dO = fpu_res; end
        else           begin ce = 1'b1; ae = {bgf_dst[4], bgf_dst[3:1]}; de = fpu_res; end
    end
    if((bgf_wr && bgf_dst[5]) || fr4_go) begin
        ce = 1'b1; ae = {bgf_dst[4], bgf_dst[3:2], fr4_ph}; de = fpu_res4[64 * fr4_ph +: 32];
        co = 1'b1; ao = {bgf_dst[4], bgf_dst[3:2], fr4_ph}; dO = fpu_res4[64 * fr4_ph + 32 +: 32];
    end
    if(fw_wb) begin
        if(mawb.fpu_dst[0]) begin co = 1'b1; ao = {wb_fr ^ mawb.fpu_dst[4], mawb.fpu_dst[3:1]}; dO = mawb.gpr0_data; end
        else                begin ce = 1'b1; ae = {wb_fr ^ mawb.fpu_dst[4], mawb.fpu_dst[3:1]}; de = mawb.gpr0_data; end
    end
    if(fpu_commit && wb_int) begin
        if(wb_pair) begin
            ce = 1'b1; ae = {wb_fr ^ wb_fn[0], wb_fn[3:1]}; de = fr_mv_e;
            co = 1'b1; ao = {wb_fr ^ wb_fn[0], wb_fn[3:1]}; dO = fr_mv_o;
        end
        else begin
            //one register: FRn, or DRn's first for FABS with PR = 1; FCNVSD's and a double's pair (wb_v_e, wb_v_o)
            if(wi_e) begin ce = 1'b1; ae = {wb_fr, wb_fn[3:1]}; de = wb_v_e; end
            if(wi_o) begin co = 1'b1; ao = {wb_fr, wb_fn[3:1]}; dO = wb_v_o; end
        end
    end
    if(i_RST_n && (ce !== fr_e_we || co !== fr_o_we || (ce && (ae !== fr_e_wa || de !== fr_e_wd)) ||
                   (co && (ao !== fr_o_wa || dO !== fr_o_wd))))
        $fatal(1, "FPR write port differs from the commit-ordered form: inst=%04x", mawb.inst);
end
// synthesis translate_on

wire            sz_base  = wb_fpscr_ld ? mawb.gpr0_data[20] ^ (idex.valid && idex.fschg) ^ (exma.valid && exma.fschg) : id_sz;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) id_sz <= 1'b0;
    else if(cen) begin
        if(i_REDIRECT_VALID || (mawb.valid && mawb.fault)) id_sz <= fpscr_r[20];    //(all of them dropped)
        else id_sz <= sz_base ^ (id_issue && id_decode.fschg) ^ (ex_advance && idex.fschg && ex_fault_dec);
    end
end
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n &&
    id_sz !== (fpscr_r[20] ^ (idex.valid && idex.fschg) ^ (exma.valid && exma.fschg) ^ (mawb.valid && mawb.fschg)))
    $fatal(1, "int_pipe: SZ as ID has it is not FPSCR's and the FSCHGs' in EX, MA and WB, inst=%04x", ifid.inst);
// synthesis translate_on

always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        fpul_r  <= 32'd0;
        fpscr_r <= 32'h0004_0001;   //SH-4 reset value
        fr4_ph  <= 1'b0;
    end
    else begin
        if(bgf_kill || bgf_wr) fr4_ph <= 1'b0;
        else if(fr4_go)        fr4_ph <= 1'b1;
        if(!fpu_commit) begin end
        else if(mawb.fpu_op == FOP_DATA) begin
            if(mawb.fpu_dst[5]) begin
                if(mawb.fpu_dst[0]) fpscr_r <= mawb.gpr0_data & 32'h003F_FFFF;
                else                fpul_r  <= mawb.gpr0_data;
            end
        end
        else if(wb_int && !wb_fmov && !wb_dbl) begin
            case(wb_fm)
                4'h1: fpul_r <= mv_src;                                         //FLDS FRm,FPUL
                4'hF: if(wb_fn == 4'h3) fpscr_r[20] <= !wb_sz;                  //FSCHG
                      else              fpscr_r[21] <= !wb_fr;                  //FRCHG
                default: ;
            endcase
        end
    end
end


//FPU state for the trace bench (no hardware use)
assign  o_FPUL  = fpul_r;
assign  o_FPSCR = fpscr_r;
`ifdef VERILATOR
genvar g_fo;
generate for(g_fo = 0; g_fo < 32; g_fo = g_fo + 1) begin : g_fpr_out
    assign o_FPR[32*g_fo +: 32] = fr_dbg[32*g_fo +: 32];
end endgenerate
`else
assign  o_FPR = '0;
`endif

always_comb begin
    //Defaults describe an illegal, side-effect-free instruction packet.
    id_decode               = '0;
    id_decode.valid         = ifid.valid;
    id_decode.pc            = ifid.pc;
    id_decode.inst          = ifid.inst;
    id_decode.fpu_fra       = fpu_fra_of(ifid.inst);
    id_decode.fpu_opc       = fpu_opc_of(ifid.inst);
    id_decode.delay_slot    = ifid.delay_slot;
    id_decode.alu_op        = ALU_PASS_A;
    id_decode.mem_op        = MEM_NONE;
    id_decode.mem_size      = SIZE_LONG;
    id_decode.addr_op       = ADDR_NONE;
    id_decode.load_signed   = 1'b1;
    id_decode.branch_op     = BR_NONE;
    id_decode.illegal       = ifid.valid;
    id_decode.fetch_fault   = ifid.fetch_fault;

    //The high nibble selects the major family in table 2.12.
    case(ifid.inst[15:12])
        4'h0: begin
            //System, indexed-memory, multiply, and register-branch encodings.
            case(ifid.inst[3:0])
                4'h3: begin
                    if(ifid.inst[7:4] == 4'h0) begin
                        id_decode.illegal        = 1'b0;
                        id_decode.branch_op      = BR_BSRF;
                        id_decode.branch_delayed = 1'b1;
                        id_decode.pr_link        = 1'b1;
                        id_decode.src_a_used     = 1'b1;
                        id_decode.src_a_id       = dec_n_id;
                        id_decode.immediate      = ifid.pc + 32'd4;  //pc+4 base; EX adds Rn (2-input)
                    end
                    else if(ifid.inst[7:4] == 4'h2) begin
                        id_decode.illegal        = 1'b0;
                        id_decode.branch_op      = BR_BRAF;
                        id_decode.branch_delayed = 1'b1;
                        id_decode.src_a_used     = 1'b1;
                        id_decode.src_a_id       = dec_n_id;
                        id_decode.immediate      = ifid.pc + 32'd4;  //pc+4 base; EX adds Rn (2-input)
                    end
                    else if(ifid.inst[7:4] == 4'h8 || ifid.inst[7:4] == 4'h9 ||
                            ifid.inst[7:4] == 4'hA || ifid.inst[7:4] == 4'hB) begin
                        //PREF @Rn: allocate the cache line containing Rn. No data is
                        //returned, no register is written, and it never faults; the
                        //cache is told via the o_D_PREF sideband. See sw manual 8.2.48.
                        //SH-4 port: OCBI / OCBP / OCBWB @Rn ride the same request, with
                        //inst[5:4] (1, 2, 3) on the o_D_CBOP sideband: the cache invalidates,
                        //purges or writes back the line (rtl/sh4/sh4_cache.sv).
                        id_decode.illegal    = 1'b0;
                        id_decode.mem_op     = MEM_PREF;
                        id_decode.mem_size   = SIZE_LONG;
                        id_decode.addr_op    = ADDR_REG;
                        id_decode.src_a_used = 1'b1;
                        id_decode.src_a_id   = dec_n_id;
                    end
                    else if(ifid.inst[7:4] == 4'hC) begin
                        //SH-4 port: MOVCA.L R0,@Rn: a longword store marked on the o_D_MOVCA
                        //sideband, so the cache allocates its line without reading it.
                        id_decode.illegal    = 1'b0;
                        id_decode.mem_op     = MEM_STORE;
                        id_decode.mem_size   = SIZE_LONG;
                        id_decode.addr_op    = ADDR_REG;
                        id_decode.src_a_used = 1'b1;
                        id_decode.src_a_id   = dec_n_id;
                        id_decode.store_used = 1'b1;
                        id_decode.store_id   = dec_r0_id;
                    end
                end
                4'h2: begin
                    //STC selectors follow software manual section 8.2.67, pp.261-263.
                    if(ifid.inst[7:4] <= 4'h4) begin
                        id_decode.illegal    = 1'b0;
                        id_decode.privileged = ifid.inst[7:4] != 4'h1;
                        id_decode.alu_op     = ALU_PASS_B;
                        id_decode.immediate  = control_read_value(ifid.inst[6:4],
                                                                  sr_id_view, i_GBR, i_VBR, i_SSR, i_SPC);
                        id_decode.gpr0_we    = 1'b1;
                        id_decode.gpr0_dst   = dec_n_id;
                    end
                    else if(ifid.inst[7]) begin
                        id_decode.illegal    = 1'b0;
                        id_decode.privileged = 1'b1;
                        id_decode.src_a_used = 1'b1;
                        id_decode.src_a_id   = dec_bank_id;
                        id_decode.alu_op     = ALU_PASS_A;
                        id_decode.gpr0_we    = 1'b1;
                        id_decode.gpr0_dst   = dec_n_id;
                    end
                end
                4'h4, 4'h5, 4'h6: begin
                    id_decode.illegal     = 1'b0;
                    id_decode.mem_op      = MEM_STORE;
                    id_decode.mem_size    = mem_size_t'(ifid.inst[1:0]);
                    id_decode.addr_op     = ADDR_INDEX;
                    id_decode.src_a_used  = 1'b1;
                    id_decode.src_a_id    = dec_n_id;
                    id_decode.src_b_used  = 1'b1;
                    id_decode.src_b_id    = dec_r0_id;
                    id_decode.store_used  = 1'b1;
                    id_decode.store_id    = dec_m_id;
                end
                4'h7: begin
                    id_decode.illegal     = 1'b0;
                    id_decode.mac_cmd     = MAC_MULL;
                    id_decode.src_a_used  = 1'b1;
                    id_decode.src_a_id    = dec_n_id;
                    id_decode.src_b_used  = 1'b1;
                    id_decode.src_b_id    = dec_m_id;
                end
                4'h8: begin
                    case(ifid.inst)
                        16'h0008: begin id_decode.illegal = 1'b0; id_decode.t_write_decode = 1'b1; id_decode.t_decode_value = 1'b0; end
                        16'h0018: begin id_decode.illegal = 1'b0; id_decode.t_write_decode = 1'b1; id_decode.t_decode_value = 1'b1; end
                        16'h0028: begin id_decode.illegal = 1'b0; id_decode.mac_cmd = MAC_CLEAR; end
                        16'h0038: begin id_decode.illegal = 1'b0; id_decode.event_ldtlb = 1'b1; id_decode.privileged = 1'b1; end
                        16'h0048: begin id_decode.illegal = 1'b0; id_decode.s_write_decode = 1'b1; id_decode.s_decode_value = 1'b0; end
                        16'h0058: begin id_decode.illegal = 1'b0; id_decode.s_write_decode = 1'b1; id_decode.s_decode_value = 1'b1; end
                        default: begin end
                    endcase
                end
                4'h9: begin
                    if(ifid.inst == 16'h0019) begin
                        //DIV0U clears M/Q/T; software manual section 8.2.18, p.172.
                        id_decode.illegal = 1'b0;
                        id_decode.div_op  = DIV_INIT_UNSIGNED;
                    end
                    else if(ifid.inst == 16'h0009) begin
                        id_decode.illegal = 1'b0;
                    end
                    else if(ifid.inst[7:0] == 8'h29) begin
                        id_decode.illegal  = 1'b0;
                        id_decode.alu_op   = ALU_MOVT;
                        id_decode.gpr0_we  = 1'b1;
                        id_decode.gpr0_dst = dec_n_id;
                    end
                end
                4'hA: begin
                    if(ifid.inst[7:0] == 8'h0A || ifid.inst[7:0] == 8'h1A || ifid.inst[7:0] == 8'h2A) begin
                        id_decode.illegal  = 1'b0;
                        id_decode.alu_op   = ALU_PASS_B;
                        id_decode.gpr0_we  = 1'b1;
                        id_decode.gpr0_dst = dec_n_id;
                        case(ifid.inst[7:4])
                            4'h0: id_decode.immediate = mach_id;
                            4'h1: id_decode.immediate = macl_id;
                            default: id_decode.immediate = pr_id;
                        endcase
                    end
                    else if(ifid.inst[7:0] == 8'h3A || ifid.inst[7:0] == 8'hFA) begin
                        //SH-4 port: STC SGR,Rn (0n3A) / STC DBR,Rn (0nFA), privileged.
                        id_decode.illegal    = 1'b0;
                        id_decode.privileged = 1'b1;
                        id_decode.alu_op     = ALU_PASS_B;
                        id_decode.gpr0_we    = 1'b1;
                        id_decode.gpr0_dst   = dec_n_id;
                        id_decode.immediate  = ifid.inst[7] ? i_DBR : i_SGR;
                    end
                    else if(ifid.inst[7:0] == 8'h5A || ifid.inst[7:0] == 8'h6A) begin
                        //SH-4 port: STS FPUL,Rn / STS FPSCR,Rn (fpu_rd interlock).
                        id_decode.illegal   = 1'b0;
                        id_decode.alu_op    = ALU_PASS_B;
                        id_decode.gpr0_we   = 1'b1;
                        id_decode.gpr0_dst  = dec_n_id;
                        id_decode.immediate = ifid.inst[4] ? fpul_r : fpscr_r;
                    end
                end
                4'hB: begin
                    case(ifid.inst)
                        16'h000B: begin id_decode.illegal = 1'b0; id_decode.branch_op = BR_RTS; id_decode.branch_delayed = 1'b1; end
                        16'h001B: begin id_decode.illegal = 1'b0; id_decode.event_sleep = 1'b1; id_decode.privileged = 1'b1; end
                        16'h002B: begin id_decode.illegal = 1'b0; id_decode.branch_op = BR_RTE; id_decode.branch_delayed = 1'b1; id_decode.event_rte = 1'b1; id_decode.privileged = 1'b1; end
                        default: begin end
                    endcase
                end
                4'hC, 4'hD, 4'hE: begin
                    id_decode.illegal     = 1'b0;
                    id_decode.mem_op      = MEM_LOAD;
                    id_decode.mem_size    = mem_size_t'(ifid.inst[1:0]);
                    id_decode.addr_op     = ADDR_INDEX;
                    id_decode.src_a_used  = 1'b1;
                    id_decode.src_a_id    = dec_m_id;
                    id_decode.src_b_used  = 1'b1;
                    id_decode.src_b_id    = dec_r0_id;
                    id_decode.gpr0_we     = 1'b1;
                    id_decode.gpr0_dst    = dec_n_id;
                end
                4'hF: begin
                    //Source: hardware manual table 2.7, pp.40-42.
                    //MAC.L reads @Rn then @Rm, increments both by four, and accumulates.
                    id_decode.illegal     = 1'b0;
                    id_decode.mem_op      = MEM_MAC;
                    id_decode.mem_size    = SIZE_LONG;
                    id_decode.addr_op     = ADDR_MAC;
                    id_decode.mac_cmd     = MAC_ACCUM_L;
                    id_decode.src_a_used  = 1'b1;
                    id_decode.src_a_id    = dec_n_id;
                    id_decode.src_b_used  = 1'b1;
                    id_decode.src_b_id    = dec_m_id;
                    id_decode.gpr0_we     = 1'b1;
                    id_decode.gpr0_dst    = dec_n_id;
                    id_decode.gpr1_we     = dec_n_id != dec_m_id;
                    id_decode.gpr1_dst    = dec_m_id;
                end
                default: begin end
            endcase
        end
        4'h1: begin
            //MOV.L Rm,@(disp,Rn); displacement is scaled by four.
            id_decode.illegal     = 1'b0;
            id_decode.mem_op      = MEM_STORE;
            id_decode.mem_size    = SIZE_LONG;
            id_decode.addr_op     = ADDR_DISP;
            id_decode.immediate   = {26'd0, ifid.inst[3:0], 2'b00};
            id_decode.src_a_used  = 1'b1;
            id_decode.src_a_id    = dec_n_id;
            id_decode.store_used  = 1'b1;
            id_decode.store_id    = dec_m_id;
        end
        4'h2: begin
            //Register stores, logical operations, XTRCT, and word multiplies.
            case(ifid.inst[3:0])
                4'h0, 4'h1, 4'h2: begin
                    id_decode.illegal     = 1'b0;
                    id_decode.mem_op      = MEM_STORE;
                    id_decode.mem_size    = mem_size_t'(ifid.inst[1:0]);
                    id_decode.addr_op     = ADDR_REG;
                    id_decode.src_a_used  = 1'b1;
                    id_decode.src_a_id    = dec_n_id;
                    id_decode.store_used  = 1'b1;
                    id_decode.store_id    = dec_m_id;
                end
                4'h4, 4'h5, 4'h6: begin
                    id_decode.illegal     = 1'b0;
                    id_decode.mem_op      = MEM_STORE;
                    id_decode.mem_size    = mem_size_t'(ifid.inst[1:0]);
                    id_decode.addr_op     = ADDR_PREDEC;
                    id_decode.src_a_used  = 1'b1;
                    id_decode.src_a_id    = dec_n_id;
                    id_decode.store_used  = 1'b1;
                    id_decode.store_id    = dec_m_id;
                    id_decode.gpr1_we     = 1'b1;
                    id_decode.gpr1_dst    = dec_n_id;
                end
                4'h8, 4'h9, 4'hA, 4'hB: begin
                    id_decode.illegal     = 1'b0;
                    id_decode.src_a_used  = 1'b1;
                    id_decode.src_a_id    = dec_n_id;
                    id_decode.src_b_used  = 1'b1;
                    id_decode.src_b_id    = dec_m_id;
                    id_decode.gpr0_we     = ifid.inst[3:0] != 4'h8;
                    id_decode.gpr0_dst    = dec_n_id;
                    case(ifid.inst[3:0])
                        4'h8: id_decode.alu_op = ALU_TST;
                        4'h9: id_decode.alu_op = ALU_AND;
                        4'hA: id_decode.alu_op = ALU_XOR;
                        default: id_decode.alu_op = ALU_OR;
                    endcase
                end
                4'hC: begin
                    id_decode.illegal = 1'b0; id_decode.alu_op = ALU_CMP_STR;
                    id_decode.src_a_used = 1'b1; id_decode.src_a_id = dec_n_id;
                    id_decode.src_b_used = 1'b1; id_decode.src_b_id = dec_m_id;
                end
                4'hD: begin
                    id_decode.illegal = 1'b0; id_decode.alu_op = ALU_XTRCT; id_decode.gpr0_we = 1'b1; id_decode.gpr0_dst = dec_n_id;
                    id_decode.src_a_used = 1'b1; id_decode.src_a_id = dec_n_id;
                    id_decode.src_b_used = 1'b1; id_decode.src_b_id = dec_m_id;
                end
                4'h7: begin
                    //DIV0S initializes M/Q/T; software manual section 8.2.17, p.171.
                    id_decode.illegal    = 1'b0;
                    id_decode.div_op     = DIV_INIT_SIGNED;
                    id_decode.src_a_used = 1'b1;
                    id_decode.src_a_id   = dec_n_id;
                    id_decode.src_b_used = 1'b1;
                    id_decode.src_b_id   = dec_m_id;
                end
                4'hE, 4'hF: begin
                    id_decode.illegal = 1'b0; id_decode.mac_cmd = ifid.inst[0] ? MAC_MULS_W : MAC_MULU_W;
                    id_decode.src_a_used = 1'b1; id_decode.src_a_id = dec_n_id;
                    id_decode.src_b_used = 1'b1; id_decode.src_b_id = dec_m_id;
                end
                default: begin end
            endcase
        end
        4'h3: begin
            //Two-register arithmetic and comparisons; see manual table 2.7.
            id_decode.src_a_used  = 1'b1;
            id_decode.src_a_id    = dec_n_id;
            id_decode.src_b_used  = 1'b1;
            id_decode.src_b_id    = dec_m_id;
            id_decode.gpr0_dst    = dec_n_id;
            case(ifid.inst[3:0])
                4'h0: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_CMP_EQ; end
                4'h2: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_CMP_HS; end
                4'h3: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_CMP_GE; end
                4'h4: begin
                    //DIV1 follows software manual section 8.2.19, pp.173-175.
                    id_decode.illegal = 1'b0;
                    id_decode.alu_op  = ALU_DIV1;
                    id_decode.div_op  = DIV_STEP;
                    id_decode.gpr0_we = 1'b1;
                end
                4'h5: begin
                    //DMULU.L encoding and result follow hardware manual p.41.
                    id_decode.illegal = 1'b0;
                    id_decode.mac_cmd = MAC_DMULU_L;
                end
                4'h6: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_CMP_HI; end
                4'h7: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_CMP_GT; end
                4'h8: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SUB;  id_decode.gpr0_we = 1'b1; end
                4'hA: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SUBC; id_decode.gpr0_we = 1'b1; end
                4'hB: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SUBV; id_decode.gpr0_we = 1'b1; end
                4'hC: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_ADD;  id_decode.gpr0_we = 1'b1; end
                4'hD: begin
                    //DMULS.L encoding and result follow hardware manual p.41.
                    id_decode.illegal = 1'b0;
                    id_decode.mac_cmd = MAC_DMULS_L;
                end
                4'hE: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_ADDC; id_decode.gpr0_we = 1'b1; end
                4'hF: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_ADDV; id_decode.gpr0_we = 1'b1; end
                default: begin end
            endcase
        end
        4'h4: begin
            //Shifts, register jumps, and system-register transfers.
            id_decode.src_a_used  = 1'b1;
            id_decode.src_a_id    = dec_n_id;
            id_decode.gpr0_dst    = dec_n_id;
            case(ifid.inst[7:0])
                8'h00: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHLL;   id_decode.gpr0_we = 1'b1; end
                8'h01: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHLR;   id_decode.gpr0_we = 1'b1; end
                8'h04: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_ROTL;   id_decode.gpr0_we = 1'b1; end
                8'h05: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_ROTR;   id_decode.gpr0_we = 1'b1; end
                8'h08: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHLL2;  id_decode.gpr0_we = 1'b1; end
                8'h09: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHLR2;  id_decode.gpr0_we = 1'b1; end
                8'h0A, 8'h1A, 8'h2A: begin
                    id_decode.illegal = 1'b0; id_decode.alu_op = ALU_PASS_A;
                    case(ifid.inst[7:4])
                        4'h0: id_decode.mac_cmd = MAC_LOAD_MACH;
                        4'h1: id_decode.mac_cmd = MAC_LOAD_MACL;
                        default: id_decode.pr_we = 1'b1;
                    endcase
                end
                8'h5A, 8'h6A: begin
                    //SH-4 port: LDS Rm,FPUL / LDS Rm,FPSCR - Rm passes through EX, commits at WB.
                    id_decode.illegal = 1'b0; id_decode.alu_op = ALU_PASS_A;
                    id_decode.fpu_op  = FOP_DATA;
                    id_decode.fpu_dst = ifid.inst[4] ? FPU_DST_FPUL : FPU_DST_FPSCR;
                end
                8'h56, 8'h66: begin
                    //SH-4 port: LDS.L @Rm+,FPUL / FPSCR.
                    id_decode.illegal  = 1'b0;
                    id_decode.mem_op   = MEM_LOAD;
                    id_decode.mem_size = SIZE_LONG;
                    id_decode.addr_op  = ADDR_POSTINC;
                    id_decode.gpr1_we  = 1'b1;
                    id_decode.gpr1_dst = dec_n_id;
                    id_decode.fpu_op   = FOP_DATA;
                    id_decode.fpu_dst  = ifid.inst[4] ? FPU_DST_FPUL : FPU_DST_FPSCR;
                end
                8'h32, 8'hF2: begin
                    //SH-4 port: STC.L SGR,@-Rn (4n32) / STC.L DBR,@-Rn (4nF2), privileged.
                    id_decode.illegal    = 1'b0;
                    id_decode.privileged = 1'b1;
                    id_decode.mem_op     = MEM_STORE;
                    id_decode.mem_size   = SIZE_LONG;
                    id_decode.addr_op    = ADDR_PREDEC;
                    id_decode.gpr1_we    = 1'b1;
                    id_decode.gpr1_dst   = dec_n_id;
                    id_decode.immediate  = ifid.inst[7] ? i_DBR : i_SGR;
                end
                8'h3A, 8'hFA: begin
                    //SH-4 port: LDC Rm,SGR (4m3A) / LDC Rm,DBR (4mFA), privileged.
                    id_decode.illegal    = 1'b0;
                    id_decode.privileged = 1'b1;
                    id_decode.ctrl_dst   = ifid.inst[7] ? CTRL_DBR : CTRL_SGR;
                end
                8'h36, 8'hF6: begin
                    //SH-4 port: LDC.L @Rm+,SGR (4m36) / LDC.L @Rm+,DBR (4mF6), privileged.
                    id_decode.illegal    = 1'b0;
                    id_decode.privileged = 1'b1;
                    id_decode.mem_op     = MEM_LOAD;
                    id_decode.mem_size   = SIZE_LONG;
                    id_decode.addr_op    = ADDR_POSTINC;
                    id_decode.gpr1_we    = 1'b1;
                    id_decode.gpr1_dst   = dec_n_id;
                    id_decode.ctrl_dst   = ifid.inst[7] ? CTRL_DBR : CTRL_SGR;
                end
                8'h52, 8'h62: begin
                    //SH-4 port: STS.L FPUL / FPSCR,@-Rn - the value rides the immediate (fpu_rd interlock).
                    id_decode.illegal   = 1'b0;
                    id_decode.mem_op    = MEM_STORE;
                    id_decode.mem_size  = SIZE_LONG;
                    id_decode.addr_op   = ADDR_PREDEC;
                    id_decode.gpr1_we   = 1'b1;
                    id_decode.gpr1_dst  = dec_n_id;
                    id_decode.immediate = ifid.inst[4] ? fpul_r : fpscr_r;
                end
                8'h0B: begin id_decode.illegal = 1'b0; id_decode.branch_op = BR_JSR; id_decode.branch_delayed = 1'b1; id_decode.pr_link = 1'b1; end
                8'h06, 8'h16, 8'h26: begin
                    //LDS.L follows software manual section 8.2.30, pp.199-202.
                    id_decode.illegal  = 1'b0;
                    id_decode.mem_op   = MEM_LOAD;
                    id_decode.mem_size = SIZE_LONG;
                    id_decode.addr_op  = ADDR_POSTINC;
                    id_decode.gpr1_we  = 1'b1;
                    id_decode.gpr1_dst = dec_n_id;
                    case(ifid.inst[7:4])
                        4'h0: id_decode.mac_cmd = MAC_LOAD_MACH;
                        4'h1: id_decode.mac_cmd = MAC_LOAD_MACL;
                        default: id_decode.pr_we = 1'b1;
                    endcase
                end
                8'h02, 8'h12, 8'h22: begin
                    //STS.L follows software manual section 8.2.68, pp.267-269.
                    id_decode.illegal  = 1'b0;
                    id_decode.mem_op   = MEM_STORE;
                    id_decode.mem_size = SIZE_LONG;
                    id_decode.addr_op  = ADDR_PREDEC;
                    id_decode.gpr1_we  = 1'b1;
                    id_decode.gpr1_dst = dec_n_id;
                    case(ifid.inst[7:4])
                        4'h0: id_decode.immediate = mach_id;
                        4'h1: id_decode.immediate = macl_id;
                        default: id_decode.immediate = pr_id;
                    endcase
                end
                8'h10: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_DT;     id_decode.gpr0_we = 1'b1; end
                8'h11: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_CMP_PZ; end
                8'h15: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_CMP_PL; end
                8'h18: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHLL8;  id_decode.gpr0_we = 1'b1; end
                8'h19: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHLR8;  id_decode.gpr0_we = 1'b1; end
                8'h20: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHLL;   id_decode.gpr0_we = 1'b1; end
                8'h21: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHAR;   id_decode.gpr0_we = 1'b1; end
                8'h24: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_ROTCL;  id_decode.gpr0_we = 1'b1; end
                8'h25: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_ROTCR;  id_decode.gpr0_we = 1'b1; end
                8'h28: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHLL16; id_decode.gpr0_we = 1'b1; end
                8'h29: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SHLR16; id_decode.gpr0_we = 1'b1; end
                8'h2B: begin id_decode.illegal = 1'b0; id_decode.branch_op = BR_JMP; id_decode.branch_delayed = 1'b1; end
                8'h1B: begin
                    //TAS.B holds lock across both phases; section 8.2.73, p.278.
                    id_decode.illegal    = 1'b0;
                    id_decode.mem_op     = MEM_RMW;
                    id_decode.mem_size   = SIZE_BYTE;
                    id_decode.addr_op    = ADDR_REG;
                    id_decode.byte_op    = BYTE_TAS;
                end
                8'h0E, 8'h1E, 8'h2E, 8'h3E, 8'h4E: begin
                    //Direct LDC follows section 8.2.27, pp.189-190.
                    id_decode.illegal    = 1'b0;
                    id_decode.privileged = ifid.inst[7:4] != 4'h1;
                    id_decode.ctrl_dst   = control_destination(ifid.inst[6:4]);
                end
                default: begin
                    if(ifid.inst[3:0] == 4'hE && ifid.inst[7]) begin
                        //Bank LDC follows section 8.2.27, pp.189-190.
                        id_decode.illegal = 1'b0;
                        id_decode.privileged = 1'b1;
                        id_decode.gpr0_we  = 1'b1;
                        id_decode.gpr0_dst = dec_bank_id;
                    end
                    else if(ifid.inst[3:0] == 4'h7 &&
                            (ifid.inst[7] || ifid.inst[7:4] <= 4'h4)) begin
                        //LDC.L forms follow section 8.2.27, pp.191-194.
                        id_decode.illegal     = 1'b0;
                        id_decode.privileged  = ifid.inst[7:4] != 4'h1;
                        id_decode.mem_op      = MEM_LOAD;
                        id_decode.mem_size    = SIZE_LONG;
                        id_decode.addr_op     = ADDR_POSTINC;
                        id_decode.gpr1_we     = 1'b1;
                        id_decode.gpr1_dst    = dec_n_id;
                        if(ifid.inst[7]) begin
                            id_decode.gpr0_we  = 1'b1;
                            id_decode.gpr0_dst = dec_bank_id;
                        end
                        else begin
                            id_decode.ctrl_dst = control_destination(ifid.inst[6:4]);
                        end
                    end
                    else if(ifid.inst[3:0] == 4'h3 &&
                            (ifid.inst[7] || ifid.inst[7:4] <= 4'h4)) begin
                        //STC.L forms follow section 8.2.67, pp.263-266.
                        id_decode.illegal     = 1'b0;
                        id_decode.privileged  = ifid.inst[7:4] != 4'h1;
                        id_decode.mem_op      = MEM_STORE;
                        id_decode.mem_size    = SIZE_LONG;
                        id_decode.addr_op     = ADDR_PREDEC;
                        id_decode.gpr1_we     = 1'b1;
                        id_decode.gpr1_dst    = dec_n_id;
                        if(ifid.inst[7]) begin
                            id_decode.store_used = 1'b1;
                            id_decode.store_id   = dec_bank_id;
                        end
                        else begin
                            id_decode.immediate = control_read_value(ifid.inst[6:4],
                                                                     sr_id_view, i_GBR, i_VBR, i_SSR, i_SPC);
                        end
                    end
                    else if(ifid.inst[3:0] == 4'hF) begin
                        //Source: hardware manual table 2.7, pp.40-42.
                        //MAC.W uses signed words and advances both source pointers by two.
                        id_decode.illegal     = 1'b0;
                        id_decode.mem_op      = MEM_MAC;
                        id_decode.mem_size    = SIZE_WORD;
                        id_decode.addr_op     = ADDR_MAC;
                        id_decode.mac_cmd     = MAC_ACCUM_W;
                        id_decode.src_b_used  = 1'b1;
                        id_decode.src_b_id    = dec_m_id;
                        id_decode.gpr0_we     = 1'b1;
                        id_decode.gpr1_we     = dec_n_id != dec_m_id;
                        id_decode.gpr1_dst    = dec_m_id;
                    end
                    else if(ifid.inst[3:0] == 4'hC || ifid.inst[3:0] == 4'hD) begin
                        id_decode.illegal     = 1'b0;
                        id_decode.alu_op      = ifid.inst[0] ? ALU_SHLD : ALU_SHAD;
                        id_decode.gpr0_we     = 1'b1;
                        id_decode.src_b_used  = 1'b1;
                        id_decode.src_b_id    = dec_m_id;
                    end
                end
            endcase
        end
        4'h5: begin
            //MOV.L @(disp,Rm),Rn; displacement is scaled by four.
            id_decode.illegal     = 1'b0;
            id_decode.mem_op      = MEM_LOAD;
            id_decode.mem_size    = SIZE_LONG;
            id_decode.addr_op     = ADDR_DISP;
            id_decode.immediate   = {26'd0, ifid.inst[3:0], 2'b00};
            id_decode.src_a_used  = 1'b1;
            id_decode.src_a_id    = dec_m_id;
            id_decode.gpr0_we     = 1'b1;
            id_decode.gpr0_dst    = dec_n_id;
        end
        4'h6: begin
            //Register moves, loads, unary operations, swap, and extension.
            id_decode.src_a_used  = 1'b1;
            id_decode.src_a_id    = dec_m_id;
            id_decode.gpr0_we     = 1'b1;
            id_decode.gpr0_dst    = dec_n_id;
            case(ifid.inst[3:0])
                4'h0, 4'h1, 4'h2: begin id_decode.illegal = 1'b0; id_decode.mem_op = MEM_LOAD; id_decode.mem_size = mem_size_t'(ifid.inst[1:0]); id_decode.addr_op = ADDR_REG; end
                4'h3: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_PASS_A; end
                4'h4, 4'h5, 4'h6: begin
                    id_decode.illegal = 1'b0; id_decode.mem_op = MEM_LOAD; id_decode.mem_size = mem_size_t'(ifid.inst[1:0]); id_decode.addr_op = ADDR_POSTINC;
                    if(dec_m_id != dec_n_id) begin id_decode.gpr1_we = 1'b1; id_decode.gpr1_dst = dec_m_id; end
                end
                4'h7: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_NOT; end
                4'h8: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SWAP_B; end
                4'h9: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_SWAP_W; end
                4'hA: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_NEGC; end
                4'hB: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_NEG; end
                4'hC: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_EXTU_B; end
                4'hD: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_EXTU_W; end
                4'hE: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_EXTS_B; end
                4'hF: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_EXTS_W; end
            endcase
        end
        4'h7: begin
            //ADD #imm,Rn uses an eight-bit sign-extended immediate.
            id_decode.illegal     = 1'b0;
            id_decode.alu_op      = ALU_ADD;
            id_decode.src_a_used  = 1'b1;
            id_decode.src_a_id    = dec_n_id;
            id_decode.immediate   = {{24{ifid.inst[7]}}, ifid.inst[7:0]};
            id_decode.gpr0_we     = 1'b1;
            id_decode.gpr0_dst    = dec_n_id;
        end
        4'h8: begin
            //R0 displacement accesses and eight-bit conditional branches.
            case(ifid.inst[11:8])
                4'h0, 4'h1: begin
                    id_decode.illegal = 1'b0; id_decode.mem_op = MEM_STORE; id_decode.mem_size = ifid.inst[8] ? SIZE_WORD : SIZE_BYTE; id_decode.addr_op = ADDR_DISP;
                    id_decode.immediate = ifid.inst[8] ? {27'd0, ifid.inst[3:0], 1'b0} : {28'd0, ifid.inst[3:0]};
                    id_decode.src_a_used = 1'b1; id_decode.src_a_id = dec_m_id;
                    id_decode.store_used = 1'b1; id_decode.store_id = dec_r0_id;
                end
                4'h4, 4'h5: begin
                    id_decode.illegal = 1'b0; id_decode.mem_op = MEM_LOAD; id_decode.mem_size = ifid.inst[8] ? SIZE_WORD : SIZE_BYTE; id_decode.addr_op = ADDR_DISP;
                    id_decode.immediate = ifid.inst[8] ? {27'd0, ifid.inst[3:0], 1'b0} : {28'd0, ifid.inst[3:0]};
                    id_decode.src_a_used = 1'b1; id_decode.src_a_id = dec_m_id;
                    id_decode.gpr0_we = 1'b1; id_decode.gpr0_dst = dec_r0_id;
                end
                4'h8: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_CMP_EQ; id_decode.src_a_used = 1'b1; id_decode.src_a_id = dec_r0_id; id_decode.immediate = {{24{ifid.inst[7]}}, ifid.inst[7:0]}; end
                4'h9: begin id_decode.illegal = 1'b0; id_decode.branch_op = BR_BT; id_decode.immediate = ifid.pc + 32'd4 + {{23{ifid.inst[7]}}, ifid.inst[7:0], 1'b0}; end //precompute full BF/BT target in ID (pc+4+disp), so EX needs no branch adder
                4'hB: begin id_decode.illegal = 1'b0; id_decode.branch_op = BR_BF; id_decode.immediate = ifid.pc + 32'd4 + {{23{ifid.inst[7]}}, ifid.inst[7:0], 1'b0}; end //precompute full BF/BT target in ID (pc+4+disp), so EX needs no branch adder
                4'hD: begin id_decode.illegal = 1'b0; id_decode.branch_op = BR_BT; id_decode.branch_delayed = 1'b1; id_decode.immediate = ifid.pc + 32'd4 + {{23{ifid.inst[7]}}, ifid.inst[7:0], 1'b0}; end //precompute full BF/BT target in ID (pc+4+disp), so EX needs no branch adder
                4'hF: begin id_decode.illegal = 1'b0; id_decode.branch_op = BR_BF; id_decode.branch_delayed = 1'b1; id_decode.immediate = ifid.pc + 32'd4 + {{23{ifid.inst[7]}}, ifid.inst[7:0], 1'b0}; end //precompute full BF/BT target in ID (pc+4+disp), so EX needs no branch adder
                default: begin end
            endcase
        end
        4'h9: begin
            //PC-relative word load; architectural PC is instruction PC plus four.
            id_decode.illegal   = 1'b0;
            id_decode.mem_op    = MEM_LOAD;
            id_decode.mem_size  = SIZE_WORD;
            id_decode.addr_op   = ADDR_PC_WORD;
            id_decode.immediate = ifid.pc + 32'd4 + {23'd0, ifid.inst[7:0], 1'b0};
            id_decode.gpr0_we   = 1'b1;
            id_decode.gpr0_dst  = dec_n_id;
        end
        4'hA, 4'hB: begin
            //BRA and BSR use signed twelve-bit displacement and one delay slot.
            id_decode.illegal        = 1'b0;
            id_decode.branch_op      = ifid.inst[15:12] == 4'hA ? BR_BRA : BR_BSR;
            id_decode.branch_delayed = 1'b1;
            id_decode.pr_link        = ifid.inst[15:12] == 4'hB;
            //precompute full BRA/BSR target in ID (pc+4+disp); EX branch needs no adder
            id_decode.immediate      = ifid.pc + 32'd4 + {{19{ifid.inst[11]}}, ifid.inst[11:0], 1'b0};
        end
        4'hC: begin
            //GBR accesses, TRAPA, MOVA, and R0 immediate logical operations.
            case(ifid.inst[11:8])
                4'h0, 4'h1, 4'h2: begin
                    id_decode.illegal = 1'b0; id_decode.mem_op = MEM_STORE; id_decode.mem_size = mem_size_t'(ifid.inst[9:8]); id_decode.addr_op = ADDR_GBR_DISP;
                    id_decode.immediate = {24'd0, ifid.inst[7:0]} << ifid.inst[9:8];
                    id_decode.store_used = 1'b1; id_decode.store_id = dec_r0_id;
                end
                4'h3: begin id_decode.illegal = 1'b0; id_decode.event_trapa = 1'b1; end
                4'h4, 4'h5, 4'h6: begin
                    id_decode.illegal = 1'b0; id_decode.mem_op = MEM_LOAD; id_decode.mem_size = mem_size_t'(ifid.inst[9:8]); id_decode.addr_op = ADDR_GBR_DISP;
                    id_decode.immediate = {24'd0, ifid.inst[7:0]} << ifid.inst[9:8];
                    id_decode.gpr0_we = 1'b1; id_decode.gpr0_dst = dec_r0_id;
                end
                4'h7: begin id_decode.illegal = 1'b0; id_decode.alu_op = ALU_PASS_B; id_decode.immediate = (ifid.pc + 32'd4 & 32'hFFFF_FFFC) + {22'd0, ifid.inst[7:0], 2'b00}; id_decode.gpr0_we = 1'b1; id_decode.gpr0_dst = dec_r0_id; end
                4'h8, 4'h9, 4'hA, 4'hB: begin
                    id_decode.illegal = 1'b0; id_decode.src_a_used = 1'b1; id_decode.src_a_id = dec_r0_id; id_decode.immediate = {24'd0, ifid.inst[7:0]}; id_decode.gpr0_dst = dec_r0_id;
                    case(ifid.inst[9:8])
                        2'd0: begin id_decode.alu_op = ALU_TST; end
                        2'd1: begin id_decode.alu_op = ALU_AND; id_decode.gpr0_we = 1'b1; end
                        2'd2: begin id_decode.alu_op = ALU_XOR; id_decode.gpr0_we = 1'b1; end
                        default: begin id_decode.alu_op = ALU_OR; id_decode.gpr0_we = 1'b1; end
                    endcase
                end
                4'hC, 4'hD, 4'hE, 4'hF: begin
                    //GBR byte logic: sections 8.2.4/47/75/76, pp.148, 233-234, 279-283.
                    id_decode.illegal    = 1'b0;
                    id_decode.mem_op     = MEM_RMW;
                    id_decode.mem_size   = SIZE_BYTE;
                    id_decode.addr_op    = ADDR_GBR_INDEX;
                    id_decode.src_a_used = 1'b1;
                    id_decode.src_a_id   = dec_r0_id;
                    id_decode.immediate  = {24'd0, ifid.inst[7:0]};
                    case(ifid.inst[9:8])
                        2'd0: id_decode.byte_op = BYTE_TST;
                        2'd1: id_decode.byte_op = BYTE_AND;
                        2'd2: id_decode.byte_op = BYTE_XOR;
                        default: id_decode.byte_op = BYTE_OR;
                    endcase
                end
                default: begin end
            endcase
        end
        4'hD: begin
            //PC-relative longword load aligns the architectural PC to four bytes.
            id_decode.illegal   = 1'b0;
            id_decode.mem_op    = MEM_LOAD;
            id_decode.mem_size  = SIZE_LONG;
            id_decode.addr_op   = ADDR_PC_LONG;
            id_decode.immediate = ((ifid.pc + 32'd4) & 32'hFFFF_FFFC) +
                                  {22'd0, ifid.inst[7:0], 2'b00};
            id_decode.gpr0_we   = 1'b1;
            id_decode.gpr0_dst  = dec_n_id;
        end
        4'hE: begin
            //MOV #imm,Rn sign-extends the encoded eight-bit immediate.
            id_decode.illegal     = 1'b0;
            id_decode.alu_op      = ALU_PASS_B;
            id_decode.immediate   = {{24{ifid.inst[7]}}, ifid.inst[7:0]};
            id_decode.gpr0_we     = 1'b1;
            id_decode.gpr0_dst    = dec_n_id;
        end
        4'hF: begin
            //SH-4 port: the FPU's moves (SH-4 software manual, FPU instructions). Memory forms
            //run as 32-bit loads/stores on the integer path; a load's word commits to the FPU
            //register at WB (FOP_DATA), a store's word is read here (id_fpu_sdata, on the store-data
            //mux). Register moves run whole at WB (FOP_INT). ID reads FPU state only behind the
            //fpu_rd / fpu_mode interlocks (id_hazard_early).
            //With FPSCR.SZ = 1 the memory forms move a register pair (DRn, or XDn when bit 0 of the
            //FPU field is set) as two 32-bit micro-ops from one IF/ID packet (split_q, below): the
            //lower address holds FR(2n), as Flycast moves it. @Rm and @Rn: @Rm, then @(4,Rm); @Rm+:
            //two post-increments; @-Rn: two pre-decrements, FR(2n+1) first; @(R0,Rm): R0 + Rm, then
            //bit 2 set (id_pair4: The Rumble Fish 2's FMOV.S @(R0,R9),DR10). Double precision: only
            //what Faster Than Speed runs (2026-12-14, sh4.md): FCNVSD, FCMP, FADD, FSUB, FMUL, FLOAT, FTRC.
            case(ifid.inst[3:0])
                //(the routing is set either way, so predecode and decode agree; an illegal packet
                //faults in EX, which clears its side effects)
                4'h6, 4'h8, 4'h9: begin                     //FMOV @(R0,Rm) / @Rm / @Rm+, FRn (DRn, XDn)
                    id_decode.illegal    = 1'b0;
                    id_decode.mem_op     = MEM_LOAD;
                    id_decode.mem_size   = SIZE_LONG;
                    id_decode.addr_op    = ifid.inst[3:0] == 4'h6 ? ADDR_INDEX :
                                           ifid.inst[3:0] == 4'h9 ? ADDR_POSTINC :
                                           split_q ? ADDR_DISP : ADDR_REG;
                    id_decode.immediate  = 32'd4;           //the second half's displacement (@Rm)
                    id_decode.src_a_used = 1'b1;
                    id_decode.src_a_id   = dec_m_id;
                    id_decode.src_b_used = ifid.inst[3:0] == 4'h6;
                    id_decode.src_b_id   = ifid.inst[3:0] == 4'h6 ? dec_r0_id : 5'd0;
                    id_decode.gpr1_we    = ifid.inst[3:0] == 4'h9;
                    id_decode.gpr1_dst   = dec_m_id;
                    id_decode.fpu_op     = FOP_DATA;
                    id_decode.fpu_dst    = id_sz ? {1'b0, ifid.inst[8], ifid.inst[11:9], split_q}
                                                       : {2'b00, ifid.inst[11:8]};
                    id_decode.fpu_first  = id_split_first;
                end
                4'h7, 4'hA, 4'hB: begin                     //FMOV FRm (DRm, XDm), @(R0,Rn) / @Rn / @-Rn
                    id_decode.illegal    = 1'b0;
                    id_decode.mem_op     = MEM_STORE;
                    id_decode.mem_size   = SIZE_LONG;
                    id_decode.addr_op    = ifid.inst[3:0] == 4'h7 ? ADDR_INDEX :
                                           ifid.inst[3:0] == 4'hB ? ADDR_PREDEC :
                                           split_q ? ADDR_DISP : ADDR_REG;
                    id_decode.immediate  = 32'd4;
                    id_decode.src_a_used = 1'b1;
                    id_decode.src_a_id   = dec_n_id;
                    id_decode.src_b_used = ifid.inst[3:0] == 4'h7;
                    id_decode.src_b_id   = ifid.inst[3:0] == 4'h7 ? dec_r0_id : 5'd0;
                    id_decode.gpr1_we    = ifid.inst[3:0] == 4'hB;
                    id_decode.gpr1_dst   = dec_n_id;
                    id_decode.fpu_first  = id_split_first;
                end
                4'hC: begin                                 //FMOV FRm,FRn (pairs with SZ = 1)
                    id_decode.illegal = 1'b0;
                    id_decode.fpu_op  = FOP_INT;
                    id_decode.fpu_dst = {2'b00, ifid.inst[11:8]};   //(for the value interlock: WB moves by the opcode)
                end
                //Arithmetic, single precision only (FPSCR.PR = 0; the games never set PR for it):
                //FADD FSUB FMUL FDIV FCMP/EQ FCMP/GT FMAC, in MA through sh4_fpu.sv. FCMP compares doubles
                //too (PR = 1, 2026-12-14: Faster Than Speed's number formatter; in MA, ma_pr), so it is never
                //illegal. PR as it will be once an LDS ...,FPSCR in WB commits (id_pr): an arithmetic
                //reader leaves ID behind an FPSCR writer in the clock that writer is in WB.
                //FADD, FSUB and FMUL on doubles too (sh4_dpu.sv, ma_dbl), the same day and for the same game.
                4'h0, 4'h1, 4'h2, 4'h4, 4'h5: begin
                    id_decode.illegal = 1'b0;
                    id_decode.fpu_op  = FOP_ARITH;
                    id_decode.fpu_dst = {2'b00, ifid.inst[11:8]};
                end
                4'h3, 4'hE: begin
                    id_decode.illegal = id_pr;
                    id_decode.fpu_op  = FOP_ARITH;
                    id_decode.fpu_dst = {2'b00, ifid.inst[11:8]};
                end
                4'hD: begin
                    if(ifid.inst[7:4] == 4'h2 || ifid.inst[7:4] == 4'h3 || ifid.inst[7:4] == 4'h6 ||
                       ifid.inst[7:4] == 4'h7) begin
                        //FLOAT FPUL,FRn / FTRC FRm,FPUL / FSQRT FRn / SH-4 port: FSRRA FRn (single precision;
                        //FLOAT and FTRC on doubles too: ma_dbl)
                        id_decode.illegal = id_pr && ifid.inst[6];
                        id_decode.fpu_op  = FOP_ARITH;
                        id_decode.fpu_dst = ifid.inst[7:4] == 4'h3 ? FPU_DST_FPUL : {2'b00, ifid.inst[11:8]};
                    end
                    if(ifid.inst[7:4] == 4'hE) begin
                        //SH-4 port: FIPR FVm,FVn: the dot product to FR(n+3) (sh4_fpu.sv, as Flycast rounds it)
                        id_decode.illegal = id_pr;
                        id_decode.fpu_op  = FOP_ARITH;
                        id_decode.fpu_dst = {2'b00, ifid.inst[11:10], 2'b11};
                    end
                    if(ifid.inst[7:4] == 4'hF && ifid.inst[9:8] == 2'b01) begin
                        //SH-4 port: FTRV XMTRX,FVn: four results, FR(n)..FR(n+3) at WB (fpu_dst 11_00nn)
                        id_decode.illegal = id_pr;
                        id_decode.fpu_op  = FOP_ARITH;
                        id_decode.fpu_dst = {4'b1100, ifid.inst[11:10]};
                    end
                    case(ifid.inst[7:4])
                        //FSTS FPUL,FRn / FLDS FRm,FPUL / FNEG / FABS / FLDI0 / FLDI1
                        4'h0, 4'h1, 4'h4, 4'h5, 4'h8, 4'h9: begin
                            id_decode.illegal = 1'b0;
                            id_decode.fpu_op  = FOP_INT;
                            id_decode.fpu_dst = ifid.inst[7:4] == 4'h1 ? FPU_DST_FPUL : {2'b00, ifid.inst[11:8]};
                        end
                        //FCNVSD FPUL,DRn (2026-12-14, Faster Than Speed): a WB move, FPUL's single to the pair
                        //(cnv_sd), whatever PR is (with PR = 0 the opcode is undefined, and a WB move's PR is
                        //not yet known here)
                        4'hA: begin
                            id_decode.illegal = 1'b0;
                            id_decode.fpu_op  = FOP_INT;
                            id_decode.fpu_dst = {2'b00, ifid.inst[11:8]};
                        end
                        4'hF: if(ifid.inst[11:8] == 4'h3 || ifid.inst[11:8] == 4'hB) begin //FSCHG / FRCHG
                            id_decode.illegal = 1'b0;
                            id_decode.fpu_op  = FOP_INT;
                            id_decode.fpu_dst = FPU_DST_FPSCR;
                            id_decode.fschg   = !ifid.inst[11];
                        end
                        else if(!ifid.inst[8]) begin
                            //FSCA FPUL,DRn: two longword loads from the SH-4's measured table (FSCA_BASE,
                            //0x10000 sines; tools/sh4_fsca), as a micro-op pair like a register-pair FMOV:
                            //sin(FPUL) to FR(n), then sin(FPUL + 0x4000) = cos(FPUL) to FR(n+1). The address
                            //rides the immediate as a PC-relative load's does (pd.apc). Single precision only.
                            id_decode.illegal   = fpscr_r[19];
                            id_decode.mem_op    = MEM_LOAD;
                            id_decode.mem_size  = SIZE_LONG;
                            id_decode.addr_op   = ADDR_PC_LONG;
                            id_decode.immediate = FSCA_BASE + {14'd0, split_q ? fpul_r[15:0] + 16'h4000
                                                                              : fpul_r[15:0], 2'b00};
                            id_decode.fpu_op    = FOP_DATA;
                            id_decode.fpu_dst   = {2'b00, ifid.inst[11:9], split_q};
                            id_decode.fpu_first = id_split_first;
                        end
                        default: begin end
                    endcase
                end
                default: begin end
            endcase
        end
        default: begin end
    endcase

    //When load destination equals post-increment base, the loaded value wins.
    if(id_decode.gpr0_we && id_decode.gpr1_we && id_decode.gpr0_dst == id_decode.gpr1_dst) begin
        id_decode.gpr1_we = 1'b0;
    end

    //Dual issue (see "DUAL ISSUE, FOLD"): the folded second instruction writes lane 1 (the first never does) and
    //reads its source on the store slot (the first is never a store).
    if(ifid_fold) begin
        id_decode.fold       = 1'b1;
        id_decode.finst      = ifid_finst;
        id_decode.gpr1_we    = fold_side_we(ifid_finst);
        id_decode.gpr1_dst   = active_gpr_id(ifid_finst[11:8], r_bank1);
        id_decode.store_used = fold_side_rd(ifid_finst);
        id_decode.store_id   = active_gpr_id(fold_side_src(ifid_finst), r_bank1);
        if(fold_dbr(ifid.inst)) id_decode.branch_delayed = 1'b0;   //the slot is inside: a non-delayed BT/BF to PC+4
    end

    //Illegal-slot detection lives at the ISSUE-TIME slot marking (the idex
    //override below) - ifid carries no slot flag at decode time.

    id_decode.hz_fsr = !id_decode.fschg && fpu_writes_fpscr(1'b1, id_decode.fpu_op, id_decode.fpu_dst, ifid.inst);

    case(id_decode.mem_size)
        SIZE_BYTE: id_mem_step = 32'd1;
        SIZE_WORD: id_mem_step = 32'd2;
        default:   id_mem_step = 32'd4;
    endcase
    //Which adder's result EX takes, if any (MAC.L and MAC.W carry PASS_A).
    id_decode.alu_class = id_decode.mem_op == MEM_MAC ? ALU_CLASS_MAC : alu_class_of(id_decode.alu_op);
end


///////////////////////////////////////////////////////////
//////  Hazard And Stage Control
////

/*
    A stage advances only when its work is complete and the next stage accepts.
    EX launches primary data requests before EX/MA captures.
    MA waits after request acceptance until the matching response arrives.
    A load dependency holds ID because EX/MA has no load value yet.
    Delayed branches hold EX until one sequential instruction can enter ID/EX.
    Control-register changes serialize younger instructions to preserve bank state.
*/

logic           ma_complete;
logic           ma_cpl_now;       //completes with no response (early registered products)
logic           ma_mv_hold;       //a WB move waits in MA for a result in the background (below, fpu_bg_hz)
logic           ma_cpl_on_rsp;    //completes when the D response arrives (early product)
logic           ma_cpl_on_frsp;   //aborts on a FAULTING D response - MAC/RMW (early product)
logic           wb_valid;         //registered WB packet commits on this i_CLK_p edge

//Force the packet-register load enables onto the DFF dedicated clock-enable pin
//instead of a LUT feedback mux; see Quartus direct_enable. The loads above are now
//clean "if(allow) reg <= data" forms so the attribute can bind.
(* direct_enable *) logic exma_allow; //EX/MA can accept a replacement packet
(* direct_enable *) logic idex_allow; //ID/EX can accept a replacement packet

logic           id_hazard;        //decoded instruction must remain in IF/ID
logic           id_hazard_early;  //hazard terms free of ma_complete (rail-invariant)
logic           hz_ex, hz_ma, hz_wb, hz_bg;   //the same by where the older instruction is; hz_bg: background units
logic           hz_ld_exma_hit;   //exma-load source match, completion NOT yet applied
logic           btbf_cancel_base; //taken BT/BF wrong-path issue cancel, exma_allow applied per rail
logic           state_hazard;     //special-register dependency requires serialization
logic           id_issue;         //decoded packet transfers into ID/EX
logic           ex_advance;       //executed packet transfers into EX/MA
logic           data_response;    //accepted MA request returned data or a fault
logic           ex_data_req_valid;//EX AGU request presented before EX/MA captures
logic           ex_data_req_accept;//EX AGU request accepted (driven by u_ma_seq)
//The advance loop's late selects (made with the rails before the running T, used before them): the IF/ID data
//cluster's and the hz_*_id flops' pair_serve / ifid_ld.
(* keep *) logic pair_serve_dat, ifid_ld_dat, pair_serve_hz, ifid_ld_hz, pair_serve_gpr, ifid_ld_gpr;
logic           early_d_req_valid;//EX primary (first) data request is meaningful
logic           wb_fault_pending; //registered fault will flush younger work this edge
logic           mac_dsp_operation;//current EX/MA packet needs the pipelined DSP
logic           id_uses_mac_state;//decoded instruction reads or writes MACH/MACL
logic           id_reads_sr;      //STC/STC.L needs every older SR bit update committed
logic           id_reads_ctrl_misc;//decoded instruction reads GBR/VBR/SSR/SPC/PR
logic           sr_write_pending;  //an older LDC ...,SR may change the active bank
logic           rte_pending;       //an older RTE restores SR and PC
logic           ctrl_misc_write_pending;//older GBR/VBR/SSR/SPC/PR write still uncommitted
logic           pr_write_pending;       //older PR write still uncommitted

logic  retire_int_defer;   //retiree was a delayed branch: slot still owed (pair atomicity)

//PR as ID reads it (STS PR, STS.L PR, RTS): an older write whose value is in a register is taken from there, the
//younger first: in MA a link (JSR/BSR/BSRF) or LDS Rm,PR, in WB any. Only LDS.L @Rm+,PR in EX or MA, or a write
//still in EX, holds the reader (pr_write_pending). A callee's STS.L PR,@-R15 and a leaf's RTS no longer wait for
//the call's link, an epilogue's RTS one clock less for LDS.L @R15+,PR.
wire            pr_byp_ma = exma.valid && exma.pr_we && exma.mem_op != MEM_LOAD;
wire            pr_byp_wb = mawb.valid && mawb.pr_we && !mawb.fault;
wire    [31:0]  pr_id     = pr_byp_ma ? exma.pr_data : pr_byp_wb ? mawb.pr_data : pr;

assign  data_response = data_req_sent && d_rsp_valid;
assign  wb_valid      = mawb.valid;
assign  wb_fault_pending = wb_valid && mawb.fault;

//Interrupt-acceptance defer (exc_handler): killing an ACCEPTED D access orphans its
//response - the held rsp_valid_d wedges the shared L-bus response channel and starves
//every later fetch - and killing between the legs of a locked RMW / MAC pair splits an
//indivisible sequence (dangling bus lock). Acceptance waits until the op leaves MA; a
//not-yet-granted request stays killable (L-bus withdrawal is legal). Registered terms.
wire            ma_inflight   = data_req_sent || (exma.valid && !exma.fault && ma_second_access);

//The pipe OWNS the whole acceptance-boundary invariant and exports ONE bit; the
//exception handler no longer reassembles it from three raw pipeline signals.
//ma_inflight only watches EX/MA. A memory op that has LEFT MA but not yet committed sits
//in MA/WB with its external access already accepted (a store is a notify: it went out at
//the EX/MA edge; a load's response is consumed). Killing it there re-runs the access after
//the handler - invisible on ordinary memory, a duplicated transaction on any device
//register with side effects. Defer one edge, the same idiom as retire_int_defer.
wire            wb_mem_done   = mawb.valid && mawb.mem_done;

assign  o_INT_BOUNDARY = o_RETIRE_VALID && !retire_int_defer && !ma_inflight && !wb_mem_done;

//!i_REDIRECT_VALID: the packet in WB at an interrupt-redirect edge is KILLED (its
//retirement and every other commit lane are suppressed) - without this gate its GPR
//write leaked and the resumed instruction ran twice (interrupt-sweep golden).
assign  gpr_wb0_we    = !i_REDIRECT_VALID && mawb.gpr0_we;
assign  gpr_wb1_we    = !i_REDIRECT_VALID && mawb.gpr1_we;
assign  gpr_wb0_dst   = mawb.gpr0_dst;
assign  gpr_wb1_dst   = mawb.gpr1_dst;
assign  gpr_wb0_data  = mawb.gpr0_data;
assign  gpr_wb1_data  = mawb.gpr1_data;

always_comb begin
    mac_dsp_operation = exma.cp_dsp;

    //FLATTENED completion: the late cen_n terms (data_response, d_rsp_fault) enter at ONE
    //final OR plane; every product below is a registered-field compare (early). Exactly the
    //old priority tree: TST.B retires on its evaluate slot (Fig 10.36, MA EX MA); other RMW
    //ops need the phase-two write response; a faulting response aborts MAC/RMW immediately;
    //DSP ops hold MA for the multiply; a store is a NOTIFY (commits at accept, no response).
    //A multiply leaves MA as its operands are captured (a register form at once, MAC.L/MAC.W
    //on its second read below); u_mac_dsp finishes it in the background and the MAC-state
    //readers wait for it in ID (mac_armed / mac_dsp_busy).
    //(2026-12-28: the instruction's own part of it is decoded in EX, exma.cp_*, cf_* and mv_*; the reference is below)
    ma_cpl_now    = !exma.valid || exma.fault ||
                    (exma.cp_tst && ma_second_access) || (exma.cp_now && !ma_mv_hold) ||
                    //SH-4 port: FPU arithmetic, done, or one for the background starting
                    (exma.arith && ((fpu_started && fpu_done) || fv_last ||
                                    (fpu_bg_op && !ftrv_ma && !ma_dbl &&
                                     (ma_div ? !bgf_busy && !bgd_busy
                                             : (!bgf_busy || (main_wr_now && !ma_vec)) && !div_cf)) ||
                                    (ma_fcmp && fcmp_ok) || dpu_cpl));
    ma_cpl_on_rsp = (exma.cp_snd && ma_second_access) || exma.cp_rsp;
    ma_cpl_on_frsp= exma.cp_snd || exma.cp_tst;
end

//Completion: the FLATTENED early products above, one final OR plane with the live
//response terms (a hit response is combinational off the cache resolve this cycle).
//d_rsp_valid, the operand cache's hit, comes last, against two early terms (2026-12-26): a fault answer is a held one
//(d_rsp_fault), so its product needs no hit. ma_cpl_now is set with MA empty: may MA take a packet is ma_complete itself.
wire    ma_c0   = ma_cpl_now || (ma_cpl_on_frsp && data_req_sent && d_rsp_fault);
wire    ma_c1   = ma_cpl_on_rsp && data_req_sent;
assign  ma_complete = ma_c0 || (ma_c1 && d_rsp_valid);
assign  exma_allow  = ma_complete;
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && d_rsp_fault && !d_rsp_valid) $fatal(1, "a fault answer without an answer");
// synthesis translate_on

//SH-4 port: an FPU move against arithmetic finishing in the background (id_hazard_early): the one in
//the unit (bgf_busy) and any in EX or MA that has not started (it will be in the background when the
//move reaches WB). Fields compared by register pair and either bank.
//FTRV's result is a group of four (grp): any of them. An FTRV in EX or MA holds every move. A field names
//one register, or a pair with FPSCR.SZ = 1 (bit 0 then picks the bank) and for FSCA.
function automatic logic fbg_names(input pd_route_t pd, input logic [15:0] inst, input logic sz,
                                   input logic [3:0] r, input logic grp);
    fbg_names = (pd.fbg_n && inst[11:10] == r[3:2] &&
                 (grp || (inst[9] == r[1] && (sz || pd.fbg_pair || inst[8] == r[0])))) ||
                (pd.fbg_m && inst[7:6] == r[3:2] && (grp || (inst[5] == r[1] && (sz || pd.fbg_pair || inst[4] == r[0]))));
endfunction
wire            fbg_any   = ifid.pd.fbg_n || ifid.pd.fbg_m;
//WB's moves (FMOV FRm,FRn; FSTS, FLDS, FNEG, FABS, FLDI0/1: FOP_INT) do not wait here (2026-12-09): they read and write
//the file in WB, so they wait in MA instead while a result in the background names their registers (ma_mv_hold, below),
//two clocks nearer to it. Every older arithmetic has left MA by the time they are there.
function automatic logic fpu_wbmv(input logic [15:0] inst);
    fpu_wbmv = inst[15:12] == 4'hF && (inst[3:0] == 4'hC ||
                                       (inst[3:0] == 4'hD && (inst[7:5] == 3'b000 || inst[7:5] == 3'b010 || inst[7:5] == 3'b100 ||
                                                              inst[7:4] == 4'hA)));   //(FCNVSD)
endfunction
wire            id_wbmv   = ifid.pd.wbmv;
//a WB move in MA against a result in the background, by register (either bank): FMOV FRm,FRn names two, the F.D moves
//FRn; a pair where SZ (FMOV) or PR (FNEG, FABS) makes it one, either as now or as WB's commit leaves it (fw_sz,
//fw_pr: an FSCHG in WB); a group of four (FTRV's) by its pairs
function automatic logic mv_names(input logic [15:0] inst, input logic [3:0] r, input logic grp, input logic pairs);
    logic whole;
    whole = pairs;
    mv_names = (inst[11:10] == r[3:2] && (grp || (inst[9] == r[1] && (whole || inst[8] == r[0])))) ||
               (inst[3:0] == 4'hC && inst[7:6] == r[3:2] && (grp || (inst[5] == r[1] && (whole || inst[4] == r[0]))));
endfunction
//Its register is compared in EX, as the packet goes to MA (exma.mv_f, mv_d; the divider's for the arithmetic, cf_dcf),
//with the one the unit's result has in the next clock: a unit takes another register only as its operation leaves MA, so
//that is one compare for the packet's whole stay (2026-12-28). Pair or single is still MA's to say.
wire            mv_pairs = exma.mv_c ? (wb_sz || fw_sz) : exma.mv_p && (wb_pr || fw_pr);
assign          ma_mv_hold = exma.valid && ((bgf_busy && (mv_pairs ? exma.mv_f[1] : exma.mv_f[0])) ||
                                            (bgd_busy && (mv_pairs ? exma.mv_d[1] : exma.mv_d[0])));
wire            nxd_go   = fpu_arith_ma && ma_div;                                 //(what is in MA goes to that unit when it
wire            nxf_go   = fpu_arith_ma && fpu_bg_op && !ma_div && !ma_dbl;        // leaves; till then nothing takes these)
wire    [4:0]   nxf_dst  = ftrv_ma ? {1'b1, exma.fpu_dst[1:0], 2'b00} : {1'b0, exma.fpu_dst[3:0]};
wire            ex_mv    = idex.fpu_op == FOP_INT && fpu_wbmv(idex.inst);
wire            ex_mva   = idex.inst[3:0] == 4'hD && idex.inst[7:4] == 4'hA;       //(FCNVSD: DRn, always a pair)
function automatic logic [1:0] mv_hits(input logic [15:0] inst, input logic [3:0] r, input logic grp, input logic pair);
    mv_hits = {mv_names(inst, r, grp, 1'b1), mv_names(inst, r, grp, pair)};
endfunction
wire    [1:0]   ex_mv_f  = nxf_go ? mv_hits(idex.inst, nxf_dst[3:0], nxf_dst[4], ex_mva) :
                                    mv_hits(idex.inst, bgf_dst[3:0], bgf_dst[5], ex_mva);
wire    [1:0]   ex_mv_d  = nxd_go ? mv_hits(idex.inst, exma.fpu_dst[3:0], 1'b0, ex_mva) :
                                    mv_hits(idex.inst, bgd_dst[3:0], 1'b0, ex_mva);
function automatic logic dcf_names(input logic [15:0] inst, input logic [3:0] r);
    dcf_names = (inst[3:0] == 4'hD && inst[7:4] >= 4'hE) || inst[11:8] == r || inst[7:4] == r || (inst[3:0] == 4'hE && r == 4'd0);
endfunction
wire            ex_dcf   = nxd_go ? dcf_names(idex.inst, exma.fpu_dst[3:0]) : dcf_names(idex.inst, bgd_dst[3:0]);
// synthesis translate_off
//all of it against the instruction in MA itself, as it was made until 2026-12-28
wire            mv_pairs_ref = exma.inst[3:0] == 4'hC ? (wb_sz || fw_sz) : ((exma.inst[7:5] == 3'b010 && (wb_pr || fw_pr)) ||
                                                                        exma.inst[7:4] == 4'hA);   //(FCNVSD: DRn)
wire            mv_hold_ref = exma.valid && exma.fpu_op == FOP_INT && fpu_wbmv(exma.inst) &&
                             ((bgf_busy && mv_names(exma.inst, bgf_dst[3:0], bgf_dst[5], mv_pairs_ref)) ||
                              (bgd_busy && mv_names(exma.inst, bgd_dst[3:0], 1'b0, mv_pairs_ref)));
wire            dsp_ref = exma.mac_cmd == MAC_MULL    || exma.mac_cmd == MAC_MULS_W  ||
                          exma.mac_cmd == MAC_MULU_W  || exma.mac_cmd == MAC_DMULS_L ||
                          exma.mac_cmd == MAC_DMULU_L || exma.mac_cmd == MAC_ACCUM_L ||
                          exma.mac_cmd == MAC_ACCUM_W;
wire            div_ref = exma.inst[3:0] == 4'h3 || (exma.inst[3:0] == 4'hD && (exma.inst[7:4] == 4'h6 || exma.inst[7:4] == 4'h7));
wire            vec_ref = exma.inst[3:0] == 4'hD && exma.inst[7:4] >= 4'hE;
wire            dbl_ref = ma_pr && (exma.inst[3:0] <= 4'h2 || exma.inst[3:1] == 3'b010 ||
                                    (exma.inst[3:0] == 4'hD && exma.inst[7:5] == 3'b001));
wire            dcf_ref = bgd_busy && (vec_ref || exma.inst[11:8] == bgd_dst[3:0] || exma.inst[7:4] == bgd_dst[3:0] ||
                                       (exma.inst[3:0] == 4'hE && bgd_dst[3:0] == 4'd0));
logic           cpl_now_ref, cpl_rsp_ref, cpl_frsp_ref;
always_comb begin
    cpl_now_ref   = !exma.valid || exma.fault ||
                    (exma.mem_op == MEM_RMW && exma.byte_op == BYTE_TST && ma_second_access) ||
                    (exma.mem_op != MEM_RMW && exma.mem_op != MEM_MAC && dsp_ref) ||
                    (exma.mem_op != MEM_RMW && !dsp_ref && exma.fpu_op != FOP_ARITH && !mv_hold_ref &&
                     (exma.mem_op == MEM_NONE || exma.mem_op == MEM_STORE)) ||
                    //SH-4 port: FPU arithmetic, done, or one for the background starting
                    (exma.fpu_op == FOP_ARITH && ((fpu_started && fpu_done) || fv_last ||
                                                  ((!fpu_is_fcmp(exma.inst) && (!exma.fpu_dst[5] || exma.fpu_dst[4])) && !ftrv_ma && !dbl_ref &&
                                                   (div_ref ? !bgf_busy && !bgd_busy
                                                           : (!bgf_busy || (main_wr_now && !vec_ref)) && !dcf_ref)) ||
                                                  (fpu_is_fcmp(exma.inst) && ((!bgf_busy || main_wr_now) && !dcf_ref && !fc_wbhit_q && !ma_pr)) || (fpu_arith_ma && dbl_ref && dpu_fin)));
    cpl_rsp_ref   = (exma.mem_op == MEM_RMW && exma.byte_op != BYTE_TST && ma_second_access) ||
                    (exma.mem_op == MEM_MAC && ma_second_access) ||
                    (exma.mem_op != MEM_RMW && !dsp_ref &&
                     exma.mem_op != MEM_NONE && exma.mem_op != MEM_STORE);
    cpl_frsp_ref  = (exma.mem_op == MEM_MAC || exma.mem_op == MEM_RMW);
end
always @(posedge i_CLK) if(cen && i_RST_n) begin
    if((exma.valid && exma.cp_ld !== (exma.mem_op == MEM_LOAD)) || exma.arith !== (exma.valid && exma.fpu_op == FOP_ARITH))
        $fatal(1, "a load or an arithmetic in MA decoded in EX is not the instruction's: inst=%04x", exma.inst);
    if(ma_cpl_now !== cpl_now_ref || ma_mv_hold !== mv_hold_ref)
        $fatal(1, "MA's completion decoded in EX is not the instruction's: inst=%04x", exma.inst);
    if(exma.valid && !exma.fault && (ma_cpl_on_rsp !== cpl_rsp_ref || ma_cpl_on_frsp !== cpl_frsp_ref ||
                                     mac_dsp_operation !== dsp_ref))
        $fatal(1, "MA's answer decoded in EX is not the instruction's: inst=%04x", exma.inst);
    if(fpu_arith_ma && (ma_div !== div_ref || ma_vec !== vec_ref || ma_dbl !== dbl_ref || div_cf !== dcf_ref ||
                        ma_fcmp !== fpu_is_fcmp(exma.inst)))
        $fatal(1, "MA's FPU operation decoded in EX is not the instruction's: inst=%04x", exma.inst);
end
// synthesis translate_on
//A single result written in this clock holds nothing (12-06's speed set): the reader reads the file a clock on at the
//soonest, or writes its register later.
wire            fpu_bg_hz_b = !id_wbmv && ((bgf_busy && fbg_names(ifid.pd, ifid.inst, id_sz, bgf_dst[3:0], bgf_dst[5]) && !st_fwd_f && !st_soon_f &&
                                          !(bgf_wr && !bgf_dst[5])) ||
                            (bgd_busy && fbg_names(ifid.pd, ifid.inst, id_sz, bgd_dst[3:0], 1'b0) && !st_fwd_d && !st_soon_d && !bgd_wr) ||
                            (exma.arith &&
                             ((fbg_any && exma.fpu_dst[5:4] == 2'b11) ||
                              fbg_names(ifid.pd, ifid.inst, id_sz, exma.fpu_dst[3:0], 1'b0))));
wire            fpu_bg_hz_ex = !id_wbmv && idex.valid && idex.fpu_op == FOP_ARITH &&
                             ((fbg_any && idex.fpu_dst[5:4] == 2'b11) ||
                              fbg_names(ifid.pd, ifid.inst, id_sz, idex.fpu_dst[3:0], 1'b0));

//SH-4 port: the FPU value interlock (2026-12-05: register-exact; it was any FPU packet). A packet in EX, MA or WB
//that writes what the ID reader reads (pd.frd_pairs, pd.frd_ul): an FR pair (fpu_dst [3:1], either bank), FTRV's
//four (two pairs), FPUL; an FPSCR writer (LDS FPSCR, FSCHG, FRCHG: the mode and the bank) holds every reader,
//except FSCHG the F-coded ones (id_sz has it already). Every FPU packet carries its destination in fpu_dst, the WB moves (FOP_INT) too; FCMP's names its FRn (a reader of
//it waits for the FCMP, needlessly: rare). The readers' masks are predecoded, the destinations registered.
function automatic logic fpu_writes_read(input logic v, input fpu_op_t op, input logic [5:0] d,
                                         input logic [7:0] rp, input logic rul);
    fpu_writes_read = v && op != FOP_NONE &&
                      (d[5] ? (d[4] ? (rp[{d[1:0], 1'b0}] || rp[{d[1:0], 1'b1}]) : (d[0] || rul)) : rp[d[3:1]]);
endfunction
//What the packet writes, as a mask to set against the reader's: [7:0] FR pairs, [8] FPUL, [9] FPSCR (every reader).
//fpu_writes_read(v, op, d, rp, rul) = v && fpu_mask_hit(fpu_wmask(op, d), rp, rul): MA's is registered with it
//(exma.fpu_wm, 2026-12-25), so its destination need not be decoded in the clock of the interlock. A faulting packet writes nothing.
function automatic logic [9:0] fpu_wmask(input fpu_op_t op, input logic [5:0] d);
    fpu_wmask = 10'd0;
    if(op != FOP_NONE) begin
        if(!d[5])     fpu_wmask[d[3:1]] = 1'b1;
        else if(d[4]) begin fpu_wmask[{1'b0, d[1:0], 1'b0}] = 1'b1; fpu_wmask[{1'b0, d[1:0], 1'b1}] = 1'b1; end
        else          fpu_wmask[9:8] = {d[0], 1'b1};
    end
endfunction
function automatic logic fpu_mask_hit(input logic [9:0] m, input logic [7:0] rp, input logic rul);
    fpu_mask_hit = |(m[7:0] & rp) || (m[8] && rul) || m[9];
endfunction
wire            ma_fpu_wr = exma.valid && !exma.fault && !(id_fop && exma.fschg) &&
                            fpu_mask_hit(exma.fpu_wm, ifid.pd.frd_pairs, ifid.pd.frd_ul);
wire            wb_fpu_wr = mawb.valid && !mawb.fault && !(id_fop && mawb.fschg) &&
                            fpu_mask_hit(mawb.fpu_wm, ifid.pd.frd_pairs, ifid.pd.frd_ul);     //(2026-12-29, as MA's)
wire            ex_fpu_wr = fpu_writes_read(idex.valid && !(id_fop && idex.fschg), idex.fpu_op, idex.fpu_dst,
                                            ifid.pd.frd_pairs, ifid.pd.frd_ul);
//by stage: EX's, MA's and WB's
wire            fpu_hz_ex = (ifid.pd.fpu_rd && ex_fpu_wr && !stx_ex) || (ifid.pd.fpu_rd_ma && ex_fpu_wr);
wire            fpu_hz_ma = (ifid.pd.fpu_rd && ma_fpu_wr && !(st_store && exma.hz_fld)) ||
                            (ifid.pd.fpu_rd_ma && ma_fpu_wr && !(exma.hz_fwb && !ifid.pd.frd_vec));
wire            fpu_hz_wb = ifid.pd.fpu_rd && wb_fpu_wr && !(st_store && mawb.hz_fld);
//synthesis translate_off
always @(posedge i_CLK) if(i_RST_n && cen && ifid.valid && ma_fpu_wr !==
    fpu_writes_read(exma.valid && !(id_fop && exma.fschg), exma.fpu_op, exma.fpu_dst, ifid.pd.frd_pairs, ifid.pd.frd_ul))
    $fatal(1, "exma.fpu_wm differs from fpu_dst");
wire            fpu_val_hz =          //as it was made until 2026-12-29
    (ifid.pd.fpu_rd && ((ex_fpu_wr && !stx_ex) || (ma_fpu_wr && !stx_ma) ||
                        (fpu_writes_read(mawb.valid && !(id_fop && mawb.fschg), mawb.fpu_op, mawb.fpu_dst, ifid.pd.frd_pairs, ifid.pd.frd_ul) && !stx_wb))) ||
    (ifid.pd.fpu_rd_ma && (ex_fpu_wr || (ma_fpu_wr && !(exma_wbfwd && !ifid.pd.frd_vec))));
always @(posedge i_CLK) if(i_RST_n && cen && ifid.valid && fpu_val_hz !== (fpu_hz_ex || fpu_hz_ma || fpu_hz_wb))
    $fatal(1, "the FPU value interlock by stages is not the packets': inst %04x", ifid.inst);
always @(posedge i_CLK) if(i_RST_n && cen && ifid.valid && (ifid.pd.fpu_rd || ifid.pd.fpu_rd_ma) &&
                           (ifid.inst[15:12] != 4'hF || ifid.inst[7:0] == 8'hFD && !ifid.inst[8]) && ifid.pd.frd_pairs != 8'd0)
    $fatal(1, "frd_pairs of an instruction that reads no FR: %04x", ifid.inst);
//synthesis translate_on
//A load or WB move in MA (an FR, not FPSCR) does not hold a scalar arithmetic reader (2026-12-05): its word
//reaches the units' operand latch from WB (wbf_*, fpu_opnd), while the reader is in EX, or in MA (no go then:
//ex_stale). FIPR and FTRV read the registers in MA themselves, so they still wait.
//Nor does a word for FPUL (LDS, 2026-12-22): FLOAT takes it from WB the same way (fpul_u).
wire            exma_wbfwd = ((exma.fpu_op == FOP_DATA || exma.fpu_op == FOP_INT) && !exma.fpu_dst[5]) ||
                             (exma.fpu_op == FOP_DATA && exma.fpu_dst == FPU_DST_FPUL);
wire    [31:0]  fpul_u = wb_valid && !mawb.fault && mawb.fpu_op == FOP_DATA && mawb.fpu_dst == FPU_DST_FPUL ? mawb.gpr0_data : fpul_r;

always_comb begin
    //Only two cases serialize every younger instruction: an LDC ...,SR (it may
    //change SR.MD/RB and thus the active register bank, see int_pipe.md sec 2.1)
    //and an RTE (it restores SR and PC). Software manual 10.2.3, p.432 lists no
    //general stall behind GBR/VBR/SSR/SPC/PR writes, so those hold only the rare
    //instructions that actually read that state. The idex branch-delayed packet
    //is excluded: its delay slot must always issue and cannot serialize on it.
    sr_write_pending = (idex.valid && !idex.branch_delayed && idex.ctrl_dst == CTRL_SR) ||
                       (exma.valid && exma.ctrl_dst == CTRL_SR) ||
                       (mawb.valid && mawb.ctrl_dst == CTRL_SR);
    rte_pending      = (idex.valid && !idex.branch_delayed && idex.event_rte) ||
                       (exma.valid && exma.event_rte) ||
                       (mawb.valid && mawb.event_rte);
    //A non-NONE, non-SR ctrl_dst is one of GBR/VBR/SSR/SPC; pr_we is the PR write.
    //Two classes: a PR write (JSR/BSR's link too) holds only PR's readers, a GBR/VBR/SSR/SPC write
    //only the others (a callee's first GBR-relative load does not wait for the call's link).
    ctrl_misc_write_pending =
        (idex.valid && !idex.branch_delayed && idex.ctrl_dst != CTRL_NONE && idex.ctrl_dst != CTRL_SR) ||
        (exma.valid && exma.ctrl_dst != CTRL_NONE && exma.ctrl_dst != CTRL_SR) ||
        (mawb.valid && mawb.ctrl_dst != CTRL_NONE && mawb.ctrl_dst != CTRL_SR);
    pr_write_pending =
        (idex.valid && !idex.branch_delayed && idex.pr_we) ||
        (exma.valid && exma.pr_we && exma.mem_op == MEM_LOAD);
    //Readers of GBR/VBR/SSR/SPC/PR: PRE-DECODED at fetch time (pd.reads_cmisc; the
    //live ifid.inst decode sat on the id_hazard -> id_issue -> IF/ID CE cone).
    id_reads_ctrl_misc = ifid.pd.reads_cmisc;
    state_hazard = sr_write_pending || rte_pending ||
                   (id_reads_ctrl_misc && (ifid.pd.reads_pr ? pr_write_pending : ctrl_misc_write_pending));

    //Check all semantic sources: arithmetic A/B and independent store data.
    //SR-state and MAC-state interlock conditions are decoded first, then every
    //hazard term is OR-reduced in one flat expression so the tool builds a
    //balanced reduction tree rather than the 9-deep mux chain a sequential
    //id_hazard |= ... waterfall infers. id_hazard gates id_issue and ex_advance,
    //which sit on the global EX/MA register critical path, so depth here matters.
    id_reads_sr       = ifid.pd.reads_sr;      //pre-decoded at fetch (see pd_route)
    id_uses_mac_state = ifid.pd.uses_mac;      //pre-decoded at fetch (see pd_route)
    //Rail split: the exma-load interlock is the ONLY hazard term carrying ma_complete (the
    //cache late bits). Its registered-compare product (hz_ld_exma_hit) is factored out here;
    //the rail block ANDs it with !ma_complete per rail. Everything in id_hazard_early is a
    //registered-field product - identical Boolean, one distribution step.
    //The old (ifid.valid && !gpr_read_ready) term is DELETED as provably constant-0: after
    //the clear-path removal, ready was a bare cen_n resample of ifid.valid, and with strict
    //cen_p/cen_n alternation every cen_p consumer edge sees them equal (the cen_n reload
    //between any two cen_p edges reads the already-updated ifid.valid). Its live content
    //(ports_ready) died when the two-line read-port count guard proved constant.
    //By stage (2026-12-29), MA's and WB's from classes made as the packet enters them (exma.hz_*, mawb.hz_*): none of
    //EX's counts while a delayed branch is there, so its own wait for the slot (ex_dbr_wait, which holds all of ID/EX)
    //takes the others alone.
    hz_ma = (exma.valid && !exma.fault &&
             |{ exma.hz_sr,
                id_reads_ctrl_misc && (ifid.pd.reads_pr ? exma.hz_pr : exma.hz_ctl),
                ifid.pd.reads_t && exma.hz_cmp,
                id_reads_sr && exma.hz_rmw,
                id_uses_mac_state && exma.hz_mac,
                ifid.pd.fpu_mode && exma.hz_fsr }) ||
            (exma.valid && (exma.hz_rte || (id_reads_sr && exma.hz_tsm))) || fpu_hz_ma;
    hz_wb = (mawb.valid &&
             |{ mawb.hz_sr, mawb.hz_rte,
                id_reads_ctrl_misc && !ifid.pd.reads_pr && mawb.hz_ctl,
                id_reads_sr && mawb.hz_tsm,
                id_uses_mac_state && mawb.hz_mac,
                ifid.pd.fpu_mode && mawb.hz_fsr && !mawb.fault }) || fpu_hz_wb;
    hz_bg = (id_uses_mac_state && (mac_armed || (mac_dsp_busy && !mac_dsp_fwd))) || fpu_bg_hz_b;
    hz_ex = idex.valid && |{
        !idex.branch_delayed && (idex.ctrl_dst == CTRL_SR || idex.event_rte),
        !idex.branch_delayed && id_reads_ctrl_misc && (ifid.pd.reads_pr ? idex.pr_we :
                                                       idex.ctrl_dst != CTRL_NONE && idex.ctrl_dst != CTRL_SR),
        idex.mem_op == MEM_RMW || idex.mem_op == MEM_MAC,
        ifid.pd.reads_t && ((idex.fpu_op == FOP_ARITH && fpu_is_fcmp(idex.inst)) || ar_late),
        id_reads_sr && !idex.branch_delayed,
        id_uses_mac_state && idex.mac_cmd != MAC_NONE,
        ifid.pd.fpu_mode && idex.hz_fsr,
        fpu_hz_ex, fpu_bg_hz_ex,
        source_matches_load(ifid.pd.a_used, hz_a_id, idex.mem_op == MEM_LOAD, idex.gpr0_we, idex.gpr0_dst),
        source_matches_load(ifid.pd.b_used, hz_b_id, idex.mem_op == MEM_LOAD, idex.gpr0_we, idex.gpr0_dst),
        source_matches_load(ifid.pd.st_used, hz_st_id, idex.mem_op == MEM_LOAD, idex.gpr0_we, idex.gpr0_dst)
    };
    id_hazard_early = hz_ex || hz_ma || hz_wb || hz_bg;
    hz_ld_exma_hit = |{
        sts_ma,                                                                //an FPU store of the word loaded in MA
        exma.valid && (exma.mem_op == MEM_RMW || exma.mem_op == MEM_MAC),      //second_hold
        source_matches_load(ifid.pd.a_used, hz_a_id,
                            exma.valid && exma.mem_op == MEM_LOAD,
                            exma.gpr0_we, exma.gpr0_dst),
        source_matches_load(ifid.pd.b_used, hz_b_id,
                            exma.valid && exma.mem_op == MEM_LOAD,
                            exma.gpr0_we, exma.gpr0_dst),
        source_matches_load(ifid.pd.st_used, hz_st_id,
                            exma.valid && exma.mem_op == MEM_LOAD,
                            exma.gpr0_we, exma.gpr0_dst)
    };
    //Taken BT/BF cancels the wrong-path issue; the exma_allow qualifier is applied per rail.
    //Prediction: a taken BT/BF whose target was predicted has its target behind it, not the wrong path; any other
    //instruction with pred has the wrong path behind it.
    btbf_cancel_base = idex.valid &&
                       (((idex.branch_op == BR_BT || idex.branch_op == BR_BF) && !idex.branch_delayed && branch_taken)
                            ? !(idex_pred && idex_pred_m) : idex_pred);
end

// synthesis translate_off
logic           hz_early_ref;         //as it was made until 2026-12-29
always_comb begin
    hz_early_ref = |{
        state_hazard,
        //2026-12-23: nothing follows a byte RMW (AND.B, OR.B, XOR.B, TST.B, TAS.B) or a MAC into EX before it leaves MA
        //(second_hold; its MA half is in hz_ld_exma_hit). Its second access takes agu_base_q, and nothing gave the
        //waiting instruction its own address back: TAS.B @R8 then MOV.L @R9,R1 read (and a store wrote) at R8. And an
        //STC SR one or two behind a TST.B or TAS.B read the T of before it (also id_reads_sr, below).
        idex.valid && (idex.mem_op == MEM_RMW || idex.mem_op == MEM_MAC),
        //SH-4 port: an FCMP's T comes out of MA, into the running T as it leaves (r_t; a single one's a clock after,
        //fc_pend, as the reader reaches EX): a T reader waits while it is in EX or MA (2026-12-05; it held every
        //younger instruction until past WB). STC SR's committed view waits for it in WB too (mawb.t_we, below).
        ifid.pd.reads_t && ((idex.valid && idex.fpu_op == FOP_ARITH && fpu_is_fcmp(idex.inst)) ||
                            (exma.valid && exma.fpu_op == FOP_ARITH && ma_fcmp)),
        ifid.pd.reads_t && idex.valid && ar_late,       //the adder's T, deposited a clock after EX (arq_*)
        //STC SR waits for whatever is in EX: most instructions there can write T (CMP/EQ then STC SR read the T of
        //before, 2026-12-23). Not for a delayed branch, which waits for its slot and writes none.
        id_reads_sr && ((idex.valid && !idex.branch_delayed) ||
                        (exma.valid && (exma.t_we || exma.s_we || |exma.mq_we ||
                                        exma.mem_op == MEM_RMW)) ||     //(its T is known in MA: mawb.t_we from there)
                        (mawb.valid && (mawb.t_we || mawb.s_we || |mawb.mq_we))),
        id_uses_mac_state && ((idex.valid && idex.mac_cmd != MAC_NONE) ||
                              (exma.valid && exma.mac_cmd != MAC_NONE) ||
                              (mawb.valid && mawb.mac_cmd != MAC_NONE) ||
                              mac_armed || (mac_dsp_busy && !mac_dsp_fwd)),
        //SH-4 port: FPU state is read with little forwarding (stores of a result: st_fwd_*, st_soon_*). A reader in ID waits for every older FPU
        //write of what it reads (fpu_val_hz); arithmetic, which reads in MA, for those in EX and MA
        //(one in WB has committed by then); an FMOV memory form waits for older FPSCR writes (but FSCHG: id_sz).
        fpu_val_hz,
        ifid.pd.fpu_mode && (fpu_writes_fpscr(idex.valid && !idex.fschg, idex.fpu_op, idex.fpu_dst, idex.inst) ||
                             fpu_writes_fpscr(exma.valid && !exma.fschg, exma.fpu_op, exma.fpu_dst, exma.inst) ||
                             fpu_writes_fpscr(mawb.valid && !mawb.fschg, mawb.fpu_op, mawb.fpu_dst, mawb.inst)),
        //SH-4 port: an FPU result in the background (bgf_busy, bgf_dst), or arithmetic in EX or MA that
        //will be: a move naming its register waits (fields compared by register pair and either bank: an
        //SZ = 1 move names a pair, XD the other bank).
        fpu_bg_hz_ex, fpu_bg_hz_b,
        //Load-use interlock reads the PREDECODED source identities (ifid.pd/hz_*_id), so the
        //~3-level ID decode leaves this cone - the decode->issue->cache victim_tag limiter.
        source_matches_load(ifid.pd.a_used, hz_a_id,
                            idex.valid && idex.mem_op == MEM_LOAD,
                            idex.gpr0_we, idex.gpr0_dst),
        source_matches_load(ifid.pd.b_used, hz_b_id,
                            idex.valid && idex.mem_op == MEM_LOAD,
                            idex.gpr0_we, idex.gpr0_dst),
        source_matches_load(ifid.pd.st_used, hz_st_id,
                            idex.valid && idex.mem_op == MEM_LOAD,
                            idex.gpr0_we, idex.gpr0_dst)
    };
end
always @(posedge i_CLK) if(cen && i_RST_n && ifid.valid) begin
    if(id_hazard_early !== hz_early_ref) $fatal(1, "the interlock by stages is not the packets': inst %04x", ifid.inst);
    if(idex.valid && idex.branch_delayed && hz_ex) $fatal(1, "a delayed branch in EX holds its slot: inst %04x", idex.inst);
end
// synthesis translate_on

//Debug only (tb_trace -stall): the writers an FPU value reader waits for, by stage: the kind (fpu_op) of the packet in
//EX [1:0], MA [3:2], WB [5:4] that writes what it reads (0: none there), [6] the reader reads in ID (else in MA)
wire    [6:0]   dbg_fpu_val = {ifid.pd.fpu_rd,
    fpu_writes_read(mawb.valid && !(id_fop && mawb.fschg), mawb.fpu_op, mawb.fpu_dst, ifid.pd.frd_pairs, ifid.pd.frd_ul) && ifid.pd.fpu_rd ? mawb.fpu_op : FOP_NONE,
    ma_fpu_wr ? exma.fpu_op : FOP_NONE,
    fpu_writes_read(idex.valid && !(id_fop && idex.fschg), idex.fpu_op, idex.fpu_dst, ifid.pd.frd_pairs, ifid.pd.frd_ul) ? idex.fpu_op : FOP_NONE};
//Debug only (tb_trace -stall): what holds an FPU value reader in ID. [0] what the coarse interlock before 2026-12-05
//held (any FPU packet in EX, MA or WB for the ID readers, in EX or MA for arithmetic), [1] the exact one (fpu_val_hz),
//[2] a result in the background (fpu_bg_hz)
wire    [2:0]   dbg_fpu_split = {fpu_bg_hz_ex || fpu_bg_hz_b, fpu_hz_ex || fpu_hz_ma || fpu_hz_wb,
    (ifid.pd.fpu_rd && ((idex.valid && idex.fpu_op != FOP_NONE) || (exma.valid && exma.fpu_op != FOP_NONE) ||
                        (mawb.valid && mawb.fpu_op != FOP_NONE))) ||
    (ifid.pd.fpu_rd_ma && ((idex.valid && idex.fpu_op != FOP_NONE) || (exma.valid && exma.fpu_op != FOP_NONE)))};

//Debug only (tb_trace -stall; nothing reads it, so synthesis drops it): which hazard terms are up.
//[0] state (SR/RTE/ctrl), [1] SR readers behind T/S/M/Q writers, [2] MAC state, [3] FPU value reader,
//[4] FPU mode (FPSCR), [5] load-use behind the EX load, [6] load-use behind the MA load (not yet complete)
wire    [6:0]   dbg_hz_terms = {
    hz_ld_exma_hit && !ma_complete,
    source_matches_load(ifid.pd.a_used, hz_a_id, idex.valid && idex.mem_op == MEM_LOAD, idex.gpr0_we, idex.gpr0_dst) ||
    source_matches_load(ifid.pd.b_used, hz_b_id, idex.valid && idex.mem_op == MEM_LOAD, idex.gpr0_we, idex.gpr0_dst) ||
    source_matches_load(ifid.pd.st_used, hz_st_id, idex.valid && idex.mem_op == MEM_LOAD, idex.gpr0_we, idex.gpr0_dst),
    ifid.pd.fpu_mode && (fpu_writes_fpscr(idex.valid && !idex.fschg, idex.fpu_op, idex.fpu_dst, idex.inst) ||
                         fpu_writes_fpscr(exma.valid && !exma.fschg, exma.fpu_op, exma.fpu_dst, exma.inst) ||
                         fpu_writes_fpscr(mawb.valid && !mawb.fschg, mawb.fpu_op, mawb.fpu_dst, mawb.inst)),
    fpu_hz_ex || fpu_hz_ma || fpu_hz_wb || fpu_bg_hz_ex || fpu_bg_hz_b,
    id_uses_mac_state && ((idex.valid && idex.mac_cmd != MAC_NONE) || (exma.valid && exma.mac_cmd != MAC_NONE) ||
                          (mawb.valid && mawb.mac_cmd != MAC_NONE) || mac_armed || (mac_dsp_busy && !mac_dsp_fwd)),
    (id_reads_sr && ((idex.valid && !idex.branch_delayed) ||
                     (exma.valid && (exma.t_we || exma.s_we || |exma.mq_we)) ||
                     (mawb.valid && (mawb.t_we || mawb.s_we || |mawb.mq_we)))) ||
    (ifid.pd.reads_t && ((idex.valid && idex.fpu_op == FOP_ARITH && fpu_is_fcmp(idex.inst)) ||
                         (exma.valid && exma.fpu_op == FOP_ARITH && ma_fcmp))) ||
    (ifid.pd.reads_t && idex.valid && ar_late),
    state_hazard };

//A delayed branch cannot leave EX without securing its sequential packet; a memory op
//cannot leave EX until the cache accepts the live AGU request (ex_data_req_accept).
assign  id_hazard  = id_hazard_early || (hz_ld_exma_hit && !ma_complete);
//EX's packet moves on (ex_go) only with exma_allow: a load in MA has then completed, so the delayed branch's test needs
//id_hazard_early alone, and the request's needs no exma_allow of its own. The operand cache's hit (ma_complete) comes
//in once, at the end, instead of three times (2026-12-23).
(* keep *) wire dbr_slot_ok = ifid.valid && !(hz_ma || hz_wb || hz_bg);
wire    ex_dbr_wait = idex.branch_delayed && !dbr_slot_ok;
//The request's test leaves out the address error, which comes off the forwarded operand and the AGU: a misaligned access
//never goes out (early_d_req_base), it only waits for the cache's ready before it takes its fault along.
logic   early_d_req_wait;     //early_d_req_base without the address error
wire    ex_d_ready;           //the cache takes a first request now, if one is up
wire    ex_req_wait = early_d_req_wait && !ex_d_ready;
wire    ex_go       = exma_allow && !ex_dbr_wait && !ex_req_wait;
//The cache's hit and its ready enter ID/EX's enable in one gate (2026-12-26), against terms made before them; they went
//through ma_complete and ex_d_ready. A delayed branch makes no request: its test is on the ready's side alone.
(* keep *) wire al_a0 = !idex.valid || ma_c0;
(* keep *) wire al_a1 = ma_c1;
(* keep *) wire al_b0 = !idex.valid || (!ex_dbr_wait && !early_d_req_wait);
(* keep *) wire al_b1 = !idex.branch_delayed && !i_DBG_HOLD_D && !ma_second_access;
assign  idex_allow  = (al_a0 || (al_a1 && d_rsp_valid)) && (al_b0 || (al_b1 && L_BUS.req_ready));
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && (idex_allow !== (!idex.valid || ex_go) || idex_allow_opa !== idex_allow))
    $fatal(1, "idex_allow differs from its terms: %b %b", idex_allow, ex_go);
// synthesis translate_on

//Per-cluster duplicates of idex_allow: the single net fans to ~266 loads (every idex
//bit) and its one LUT paid ~2 ns of cross-die routing into the operand captures. keep
//blocks the merge so the fitter places one copy at each 32-bit capture cluster.
//D-cones are identical, so the split loads below stay bit-exact.
(* keep *) wire idex_allow_opa = (al_a0 || (al_a1 && d_rsp_valid)) && (al_b0 || (al_b1 && L_BUS.req_ready));
(* keep *) wire idex_allow_opb = (al_a0 || (al_a1 && d_rsp_valid)) && (al_b0 || (al_b1 && L_BUS.req_ready));

//Kill-product duplicate for the issue/advance cluster: wb_fault_pending is one merged
//LUT with ~1060 loads placed at the whole-pipe centroid (fit4 fanout table).
(* keep *) wire wb_kill_issue = wb_valid && mawb.fault;

//ID issues and EX advances with the operand cache's two late inputs (ma_complete, ex_d_ready) in one gate with early
//terms (2026-12-26): both in time (adv_go), or not needed (go_ma, go_d), and what else either one needs (id_go1, ex_go1).
//With EX full an issue needs exma_allow, which is no load left in MA: the MA load's interlock counts with EX empty only.
//EX's own wait for its slot is id_go1's hazard again, and a cancelled issue has a branch in EX.
(* keep *) wire go_ma  = idex.valid ? !exma.valid : !hz_ld_exma_hit;
wire            go_d   = !early_d_req_wait;                             //(0 with EX empty)
wire            adv_go = (go_ma || ma_complete) && (go_d || ex_d_ready);
(* keep *) wire id_go1 = ifid.valid && !id_hazard_early && !fault_hold && !wb_kill_issue && !pt_fire && !btbf_cancel_base;
(* keep *) wire ex_go1 = idex.valid && !ex_dbr_wait && !wb_kill_issue;
assign  id_issue   = adv_go && id_go1;
assign  ex_advance = adv_go && ex_go1;
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n) begin
    if(id_issue !== (ifid.valid && idex_allow && !id_hazard && !fault_hold && !wb_kill_issue && !pt_fire &&
                     !(btbf_cancel_base && exma_allow)))
        $fatal(1, "id_issue differs from its terms");
    if(ex_advance !== (idex.valid && ex_go && !wb_kill_issue)) $fatal(1, "ex_advance differs from its terms");
    if(split_keep && iss_dbr !== (branch_event && branch_delayed)) $fatal(1, "a pair's first half: slot %b", iss_dbr);
    if(id_issue && (iss_dbr && branch_taken) !== (branch_event && branch_delayed && branch_taken)) $fatal(1, "iss_dbr");
end
// synthesis translate_on

//The AGU's addend gate for the packet in ID (2026-12-26). Without id_issue: the sum of a packet that did not issue is
//not read, but for the clocks where MA's MAC or byte RMW dispatches its second access with it, address alone. The gate
//(and the pair's bit 2) are therefore clear when such a clock may follow: MA holds one, before its second request is
//taken. A TST.B has no second request: it leaves in its second phase's first clock, and the next may issue behind it.
wire            ma_second_nx = exma.valid && (exma.mem_op == MEM_MAC || exma.mem_op == MEM_RMW) &&
                               !(ma_second_access && (data_req_sent || exma.byte_op == BYTE_TST));
wire            id_agu_en    = !(id_decode.addr_op == ADDR_NONE || id_decode.addr_op == ADDR_REG ||
                                 id_decode.addr_op == ADDR_POSTINC || id_decode.addr_op == ADDR_MAC) && !ma_second_nx;

logic   [31:0]  id_src_a_value, id_src_b_value, id_store_value;
logic   [31:0]  id_mem_step;     //decoded transfer byte count for predecrement

//Early-target class of the decoded branch (-> idex.br_mode, and the AGU addend gate for
//addr_op NONE): 0 none, 1 always taken, 2 taken on T, 3 taken on !T. The addend forms
//are the PC-relative branches (base 0 + target) and BRAF/BSRF (Rn + pc+4).
wire    [1:0]   id_br_mode   = (id_decode.branch_op == BR_NONE || ifid.pred) ? 2'd0 :   //predicted: no early fetch
                               (id_decode.branch_op == BR_BT)   ? 2'd2 :
                               (id_decode.branch_op == BR_BF)   ? 2'd3 : 2'd1;
wire            id_br_addend = id_decode.branch_op == BR_BT   || id_decode.branch_op == BR_BF   ||
                               id_decode.branch_op == BR_BRA  || id_decode.branch_op == BR_BSR  ||
                               id_decode.branch_op == BR_BRAF || id_decode.branch_op == BR_BSRF;


///////////////////////////////////////////////////////////
//////  Operand Select - LAST-LEVEL flat mux: every LATE word crosses exactly ONE level
////

/*
    The late data sources are the GPR BRAM read words (DOA/DOB); the MA load word, MA's other gpr0
    words and the LIVE EX-result tail do not enter this mux at all - they are the EX-head lanes'
    (fwd_lane_*): the load word DEPOSITS into a shadow register at its completion edge, and the EX
    producer's result is read from the EX/MA packet one cycle later. Every early candidate here
    (MA's address update, WB lanes, R0 mirrors, GBR/PC/imm/PREDEC) is a REGISTERED field, so this cone
    carries no ALU or cache term. Final mux per source: {DOA, DOB, registers' words, not a GPR} - one ALM level.
*/

//EX-head lane picks (registered compares; latched into fwd_lane_* at issue). The
//address-op overrides mirror the sel_* steering below: GBR/PC bases never patch
//(source a), GBR-INDEX rides source A's RAW pick (the R0 forward), and the
//PREDEC / immediate legs never patch.
//(2026-12-26) Any gpr0 word of MA's goes that way, not a load's alone: its packet leaves MA as the consumer enters EX (the
//one that waits there is MAC.L or MAC.W, and nothing issues behind it before, second_hold), so it is in WB then.
//(a MAC's not before its second access is out: the AGU's lanes stay off while MA dispatches it)
wire        ma_g0_out = exma.gpr0_we && (exma.mem_op != MEM_MAC || (ma_second_access && data_req_sent));
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && id_issue && ma_g0_out && !ma_complete && !ifid.fetch_fault &&
                           ((id_lane_a  == FWD_WB && exma.gpr0_dst == hz_a_id) || (id_lane_b == FWD_WB && exma.gpr0_dst == hz_b_id) ||
                            (id_lane_st == FWD_WB && exma.gpr0_dst == hz_st_id && !sts_ma)))
    $fatal(1, "an instruction issues for a word MA keeps: inst %04x", ifid.inst);
// synthesis translate_on
fwd_lane_t  id_lane_a_raw, id_lane_a, id_lane_b, id_lane_st;
assign  id_lane_a_raw = fwd_lane_pick(ifid.pd.a_used, hz_a_id, idex, exma, ma_g0_out);
assign  id_lane_a  = (ifid.pd.agbr || ifid.pd.apc || ifid.pd.bpc || ifid.pd.bctl) ? FWD_NONE : id_lane_a_raw;
assign  id_lane_b  = ifid.pd.pdec ? FWD_NONE :
                     ifid.pd.gbrx ? id_lane_a_raw :
                                    fwd_lane_pick(ifid.pd.b_used, hz_b_id, idex, exma, ma_g0_out);
assign  id_lane_st = sts_ma ? FWD_WB :
                     (ifid.pd.gbrx || !ifid.pd.st_used) ? FWD_NONE :
                     fwd_lane_pick(ifid.pd.st_used, hz_st_id, idex, exma, ma_g0_out);

//WB-lane in-flight overrides: the LIVE lanes (writing the file at the coming edge) plus
//the one-cycle SHADOW lanes (wrote at the last edge - the same edge this read's address
//was captured, so the RAM q excludes them). Any hit here must steer the source OFF the
//RAM legs onto the early residue below.
//(2026-12-25: a packet that is empty or faults has its gpr0_we and gpr1_we clear, in EX/MA and so in MA/WB: the enables
//here, the forwards' and the register file's writes are those bits alone.)
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n) begin
    if((exma.gpr0_we || exma.gpr1_we) && !(exma.valid && !exma.fault)) $fatal(1, "exma writes a GPR, empty or faulting");
    if((mawb.gpr0_we || mawb.gpr1_we) && !(mawb.valid && !mawb.fault)) $fatal(1, "mawb writes a GPR, empty or faulting");
end
// synthesis translate_on
//PER-PORT (* keep *) lane-enable duplicates (idex_allow_op* pattern): the shared
//gpr_wb*_we LUTs served the RAM write ports, the shadow captures, and all three
//hit/base clusters from one placement centroid (fit4 mawb.valid -> src_b class); one
//pair per port keeps each cluster's enables local. D-cones identical = bit-exact.
(* keep *) wire wb0_we_opa  = mawb.gpr0_we;
(* keep *) wire wb1_we_opa  = mawb.gpr1_we;
(* keep *) wire wb0_we_opb  = mawb.gpr0_we;
(* keep *) wire wb1_we_opb  = mawb.gpr1_we;
(* keep *) wire wb0_we_opst = mawb.gpr0_we;
(* keep *) wire wb1_we_opst = mawb.gpr1_we;

//Each source's hits: the lanes write the register its id names. An unused source's do not matter (its word is not read,
//or is chosen below). [4] MA's address update, [3] live lane 1, [2] live lane 0, [1] shadow lane 1, [0] shadow lane 0:
//the newest first.
wire    [4:0]   wb_h_a  = {exma.gpr1_we  && exma.gpr1_dst == hz_a_id,
                           wb1_we_opa && gpr_wb1_dst == hz_a_id, wb0_we_opa && gpr_wb0_dst == hz_a_id,
                           wb1z_we    && wb1z_dst    == hz_a_id, wb0z_we    && wb0z_dst    == hz_a_id};
wire    [4:0]   wb_h_b  = {exma.gpr1_we  && exma.gpr1_dst == hz_b_id,
                           wb1_we_opb && gpr_wb1_dst == hz_b_id, wb0_we_opb && gpr_wb0_dst == hz_b_id,
                           wb1z_we    && wb1z_dst    == hz_b_id, wb0z_we    && wb0z_dst    == hz_b_id};
wire    [4:0]   wb_h_st = {exma.gpr1_we  && exma.gpr1_dst == hz_st_id,
                           wb1_we_opst && gpr_wb1_dst == hz_st_id, wb0_we_opst && gpr_wb0_dst == hz_st_id,
                           wb1z_we    && wb1z_dst    == hz_st_id, wb0z_we    && wb0z_dst    == hz_st_id};
//R0 of either bank (ids 0 and 8) comes from its mirror
wire            r0_a  = {hz_a_id[4],  hz_a_id[2:0]}  == 4'd0;
wire            r0_b  = {hz_b_id[4],  hz_b_id[2:0]}  == 4'd0;
wire            r0_st = {hz_st_id[4], hz_st_id[2:0]} == 4'd0;

//The read port of any other source follows from the predecode (2026-12-26; it was found by comparing the ids with the
//read addresses): the n field's register is on port A (pd.need_a), the m field's and the inactive bank's on port B, a
//fold's source on whichever the first instruction leaves (see gpr_read0_address).
wire            port_a  = ifid.pd.a_sel[0];
wire            port_b  = ifid.pd.b_sel[0];
wire            port_st = ifid_fold ? ifid.pd.need_a : ifid.pd.st_sel[0];

//The registered words: MA's address update, WB's lanes, their shadows, the mirrors (read only when one of them hits, or for
//R0). MA's gpr0 and EX's words come by the EX-head lanes.
wire    [31:0]  early_src_a  = |wb_h_a[4:2] ? (wb_h_a[4] ? exma.gpr1_data : wb_h_a[3] ? gpr_wb1_data : gpr_wb0_data) :
                               |wb_h_a[1:0]  ? (wb_h_a[1]  ? wb1z_data : wb0z_data) : hz_a_id[3]  ? gpr_r0_bank1 : gpr_r0_bank0;
wire    [31:0]  early_src_b  = |wb_h_b[4:2] ? (wb_h_b[4] ? exma.gpr1_data : wb_h_b[3] ? gpr_wb1_data : gpr_wb0_data) :
                               |wb_h_b[1:0]  ? (wb_h_b[1]  ? wb1z_data : wb0z_data) : hz_b_id[3]  ? gpr_r0_bank1 : gpr_r0_bank0;

//addr_op overrides.
//All REGISTERED pd bits (fetch-time addr-op class, asserted above): the id_decode.addr_op
//forms kept the live ifid.inst case cone on every sel_a/sel_b/sel_st leg (fit4).
wire            addr_a_gbr  = ifid.pd.agbr;
wire            addr_a_pc   = ifid.pd.apc || ifid.pd.bpc;   //PC-rel load EA and PC-rel branch target both ride the immediate
wire            addr_a_ctl  = ifid.pd.bctl;                  //RTS/RTE: PR / SPC is the AGU base (target)
wire            addr_a_ovr  = addr_a_gbr || addr_a_pc || addr_a_ctl;
wire            st_use_imm  = ifid.pd.gbrx || !ifid.pd.st_used;
//The store slot's registered words
wire    [1:0]   est_s       = |wb_h_st[4:2] ? 2'd0 : |wb_h_st[1:0] ? 2'd1 : 2'd2;

//Final selects, two bits of register compares: 0 the registered words above, 1 and 2 the GPR BRAM's ports, 3 what is
//not a GPR (GBR, PR, SPC, an immediate, a step, an FPU store's word), which has an input of its own in the last mux
//(2026-12-26) instead of one behind the forwards.
//GBR-INDEX's address adds R0 on the b side: hz_b_id names it there (pd.b_sel), its lanes are the a side's raw pick.
wire    [1:0]   sel_a = addr_a_ovr ? 2'd3 : (|wb_h_a || r0_a) ? 2'd0 : port_a ? 2'd2 : 2'd1;
wire    [31:0]  ctl_a = addr_a_gbr ? i_GBR :
                        addr_a_ctl ? (ifid.inst[5] ? i_SPC : pr_id) :  //RTE (002B) / RTS (000B) target base
                                     32'd0;                            //PC-rel addr/target rides the immediate

wire    [1:0]   sel_b = !(ifid.pd.b_used || ifid.pd.gbrx) ? 2'd3 : (|wb_h_b || r0_b) ? 2'd0 : port_b ? 2'd2 : 2'd1;
wire    [1:0]   sel_st = (ifid.pd.fpu_rd || st_use_imm) ? 2'd3 : (|wb_h_st || r0_st) ? 2'd0 : port_st ? 2'd2 : 2'd1;
//The step of an address update, from the opcode's own fields (au_addend_q; src_b of a pre-decrement): 2nmX and 6nmX
//have their size in the last two bits; 4nmF is MAC.W; the others with an update are longwords.
wire            au_mac     = ifid.inst[3:0] == 4'hF;                           //0nmF, 4nmF: both pointers; the same one, twice
wire    [1:0]   au_sz      = (ifid.inst[13] && !ifid.inst[12]) ? ifid.inst[1:0] : (au_mac && ifid.inst[14]) ? 2'd1 : 2'd2;
wire    [31:0]  id_step    = {29'd0, au_sz[1], au_sz == 2'd1, au_sz == 2'd0};
wire    [31:0]  id_step_n  = {30'h3FFF_FFFF, 2'b00} | {30'd0, au_sz == 2'd1, 1'b0} | {30'd0, {2{au_sz == 2'd0}}};
wire    [31:0]  id_au      = ifid.pd.pdec ? id_step_n :
                             (au_mac && ifid.inst[11:8] == ifid.inst[7:4]) ? {id_step[30:0], 1'b0} : id_step;
//The immediate, one for each thing that reads it (2026-12-25), instead of id_decode.immediate's one mux of all of them
//behind the whole decode: what an opcode never reads is left out (a branch's target in src_b, a displacement in the store
//slot), so few bits choose. id_decode.immediate stays as the reference the checks below compare with.
//The system register an STC, STS, STC.L or STS.L reads, by the predecode (2026-12-29; it was the opcode's bits, three
//gates in front of 13 registers): MACH and MACL, as a multiply leaves them, have the last gate.
logic   [31:0]  imm_ctl, ctl_lo, ctl_hi;
always_comb begin
    case(ifid.pd.ctl_s[1:0])
        2'd0:    ctl_lo = sr_id_view;
        2'd1:    ctl_lo = i_GBR;
        2'd2:    ctl_lo = i_VBR;
        default: ctl_lo = i_SSR;
    endcase
    case(ifid.pd.ctl_s[1:0])
        2'd0:    ctl_hi = i_SPC;
        2'd1:    ctl_hi = pr_id;
        2'd2:    ctl_hi = i_SGR;
        default: ctl_hi = i_DBR;
    endcase
    case(ifid.pd.ctl_s[3:2])
        2'd0:    imm_ctl = ctl_lo;
        2'd1:    imm_ctl = ctl_hi;
        2'd2:    imm_ctl = ifid.pd.ctl_s[0] ? fpscr_r : fpul_r;
        default: imm_ctl = ifid.pd.ctl_s[0] ? macl_id : mach_id;
    endcase
end
// synthesis translate_off
logic   [31:0]  imm_ctl_ref;
always_comb begin
    if(ifid.inst[14] ? ifid.inst[0] : !ifid.inst[3])
        imm_ctl_ref = control_read_value(ifid.inst[6:4], sr_id_view, i_GBR, i_VBR, i_SSR, i_SPC);
    else case(ifid.inst[6:4])
        3'd0:    imm_ctl_ref = mach_id;
        3'd1:    imm_ctl_ref = macl_id;
        3'd2:    imm_ctl_ref = pr_id;
        3'd3:    imm_ctl_ref = i_SGR;
        3'd5:    imm_ctl_ref = fpul_r;
        3'd6:    imm_ctl_ref = fpscr_r;
        default: imm_ctl_ref = i_DBR;                                          //(F)
    endcase
end
always @(posedge i_CLK) if(cen && i_RST_n && ifid.valid && !ifid.fetch_fault && imm_ctl !== imm_ctl_ref)
    $fatal(1, "imm_ctl %08x for %08x, inst %04x", imm_ctl, imm_ctl_ref, ifid.inst);
// synthesis translate_on
//PC-relative loads and MOVA: a word's displacement x2 from PC + 4, a longword's x4 from that aligned down
wire            imm_w      = !ifid.inst[14];                 //(9; the others are D and C)
wire    [31:0]  imm_pc     = {ifid.pc[31:2], ifid.pc[1:0] & {2{imm_w}}} + 32'd4 +
                             (imm_w ? {23'd0, ifid.inst[7:0], 1'b0} : {22'd0, ifid.inst[7:0], 2'b00});
logic   [31:0]  imm_e, imm_b;                                                  //for src_b
always_comb begin
    case(ifid.inst[15:12])
        4'h1, 4'h5: imm_e = {26'd0, ifid.inst[3:0], 2'b00};                    //MOV.L @(disp,Rn)
        4'h2, 4'h4: imm_e = ifid.pd.pdec ? id_step_n : 32'd0;                  //-step for @-Rn
        4'h7, 4'hE: imm_e = {{24{ifid.inst[7]}}, ifid.inst[7:0]};              //ADD #imm, MOV #imm
        4'h8:       imm_e = ifid.inst[11] ? {{24{ifid.inst[7]}}, ifid.inst[7:0]} :                       //CMP/EQ #imm
                            ifid.inst[8]  ? {27'd0, ifid.inst[3:0], 1'b0} : {28'd0, ifid.inst[3:0]};     //MOV.B, MOV.W
        4'hC:       imm_e = ifid.inst[11] ? {24'd0, ifid.inst[7:0]} :                                    //TST ... OR.B #imm
                                            {24'd0, ifid.inst[7:0]} << ifid.inst[9:8];                   //@(disp,GBR)
        4'hF:       imm_e = ifid.inst[2] ? FSCA_BASE + {14'd0, split_q ? fpul_r[15:0] + 16'h4000         //FSCA
                                                                       : fpul_r[15:0], 2'b00} :
                            ifid.pd.pdec ? id_step_n : 32'd4;                  //@-Rn; a pair's second half
        default:    imm_e = 32'd0;
    endcase
    //the late ones last: the PC-relative adder, the system registers (MACH and MACL as a multiply leaves them)
    imm_b = ifid.pd.imm_s[0] ? imm_pc : ifid.pd.imm_s[1] ? imm_ctl : imm_e;
end
//the store slot, what is not a GPR: a GBR RMW's mask; STC.L, STS.L (FPUL's and FPSCR's too); an FPU store's word
wire    [31:0]  imm_st     = ifid.pd.gbrx ? {24'd0, ifid.inst[7:0]} : ifid.pd.fop ? id_fpu_sdata : imm_ctl;
//a branch's target (BRAF, BSRF: PC + 4)
wire    [31:0]  imm_br     = ifid.pc + 32'd4 + (!ifid.inst[15] ? 32'd0 :
                             ifid.inst[13] ? {{19{ifid.inst[11]}}, ifid.inst[11:0], 1'b0} : {{23{ifid.inst[7]}}, ifid.inst[7:0], 1'b0});
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && id_issue && idex_allow && !ifid.fetch_fault && !id_decode.illegal && !id_decode.fold) begin
    if(!ifid.pd.pdec && !ifid.pd.gbrx && !ifid.pd.b_used && id_decode.branch_op == BR_NONE &&
       (id_decode.mem_op != MEM_NONE || (id_decode.fpu_op == FOP_NONE && id_decode.alu_op != ALU_PASS_A)) &&
       id_decode.addr_op != ADDR_REG && id_decode.addr_op != ADDR_POSTINC && imm_b !== id_decode.immediate)
        $fatal(1, "imm_b %08x for %08x, inst %04x", imm_b, id_decode.immediate, ifid.inst);
    if(st_use_imm && !ifid.pd.fpu_rd && (ifid.pd.gbrx || id_decode.mem_op == MEM_STORE) && imm_st !== id_decode.immediate)
        $fatal(1, "imm_st %08x for %08x, inst %04x", imm_st, id_decode.immediate, ifid.inst);
    if((id_decode.branch_op == BR_BT || id_decode.branch_op == BR_BF || id_decode.branch_op == BR_BRA || id_decode.branch_op == BR_BSR ||
        id_decode.branch_op == BR_BRAF || id_decode.branch_op == BR_BSRF) && imm_br !== id_decode.immediate)
        $fatal(1, "imm_br %08x for %08x, inst %04x", imm_br, id_decode.immediate, ifid.inst);
    if(id_decode.addr_op == ADDR_PREDEC || id_decode.addr_op == ADDR_POSTINC || id_decode.addr_op == ADDR_MAC) begin
        if(id_au !== (id_decode.addr_op == ADDR_PREDEC ? -id_mem_step :
                      id_decode.addr_op == ADDR_MAC && id_decode.src_a_id == id_decode.src_b_id ? id_mem_step << 1 : id_mem_step))
            $fatal(1, "id_au %08x, step %0d, inst %04x", id_au, id_mem_step, ifid.inst);
    end
    else if(id_decode.gpr1_we) $fatal(1, "gpr1 without an address update, inst %04x", ifid.inst);
end
// synthesis translate_on
logic   [31:0]  early_src_st;
always_comb begin
    case(est_s)
        2'd0:    early_src_st = wb_h_st[4] ? exma.gpr1_data : wb_h_st[3] ? gpr_wb1_data : gpr_wb0_data;
        2'd1:    early_src_st = wb_h_st[1]  ? wb1z_data    : wb0z_data;
        default: early_src_st = hz_st_id[3] ? gpr_r0_bank1 : gpr_r0_bank0;
    endcase
end

//Flat muxes as EXPLICIT case statements (one always_comb per source) so each maps to a
//single ALM level per bit. BOTH late words (the GPR BRAM ports) are direct data inputs.
always_comb begin
    case(sel_a)
        2'd0:    id_src_a_value = early_src_a;
        2'd1:    id_src_a_value = gpr_read_data_a;
        2'd2:    id_src_a_value = gpr_read_data_b;
        default: id_src_a_value = ctl_a;
    endcase
end
always_comb begin
    case(sel_b)
        2'd0:    id_src_b_value = early_src_b;
        2'd1:    id_src_b_value = gpr_read_data_a;
        2'd2:    id_src_b_value = gpr_read_data_b;
        default: id_src_b_value = imm_b;
    endcase
end
always_comb begin
    case(sel_st)
        2'd0:    id_store_value = early_src_st;
        2'd1:    id_store_value = gpr_read_data_a;
        2'd2:    id_store_value = gpr_read_data_b;
        default: id_store_value = imm_st;
    endcase
end
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && ifid.valid && !ifid.fetch_fault) begin
    if((ifid.pd.a_used && !addr_a_ovr && !r0_a && hz_a_id != (port_a ? gpr_read1_address : gpr_read0_address)) ||
       (ifid.pd.b_used && !r0_b && hz_b_id != (port_b ? gpr_read1_address : gpr_read0_address)) ||
       (ifid.pd.st_used && !r0_st && hz_st_id != (port_st ? gpr_read1_address : gpr_read0_address)))
        $fatal(1, "a source is not on the read port its predecode says: inst %04x", ifid.inst);
    if((ifid.pd.pdec && (ifid.pd.b_used || ifid.pd.gbrx)) || (ifid.pd.gbrx && (ifid.pd.st_used || !r0_b)) ||
       (ifid.pd.fpu_rd && ifid.pd.st_used))
        $fatal(1, "an operand has two sources: inst %04x", ifid.inst);
    if(ifid.pd.pdec && imm_b !== id_step_n) $fatal(1, "a pre-decrement's step: inst %04x", ifid.inst);
end
// synthesis translate_on


///////////////////////////////////////////////////////////
//////  Execute
////

/*
    EX consumes operand values registered in ID/EX on E2.
    ALU means arithmetic logic unit; A/B are its semantic operand buses.
    T forwarding supports compare-to-branch and carry-dependent instructions.
    Instruction operations follow manual tables 2.6-2.10, pp.38-46.
*/

logic   [31:0]  ex_a, ex_b, ex_store; //registered operands and store data
logic           ex_t;                 //newest visible SR.T value (= r_t, the running flag)
logic           r_t;                  //running SR.T register read by EX; latched at EX/MA
logic           ex_s;                 //newest visible SR.S saturation control
logic           r_s;                  //running SR.S register read by EX/MAC; latched at EX/MA
logic           ex_m, ex_q;           //newest visible SR.M/Q division state
logic           r_m, r_q;             //running SR.M/Q registers read by EX/DIV1; latched at EX/MA

logic   [1:0]   div_mq_we, div_mq_data;//SR.M/Q updates from divide instructions

logic   [31:0]  effective_addr;        //first byte address sent to MA
logic   [31:0]  effective_addr_second; //second MAC.W/MAC.L byte address
logic   [31:0]  address_update;        //first post-increment result
//Dual issue: the folded second instruction's result (lane 1): its source (store slot) or 0, plus its immediate.
wire    [31:0]  fold_value = (fold_side_rd(idex.finst) ? ex_store : 32'd0) +
                             ((idex.finst[15:12] == 4'h7 || idex.finst[15:12] == 4'hE) ?
                                  {{24{idex.finst[7]}}, idex.finst[7:0]} : 32'd0);
logic   [31:0]  address_update_second; //second post-increment result
logic           address_error;        //word or longword alignment violation
logic           ea_mis_0, ea_mis_1;   //the address's bit 0 set; its bit 1, read with bit 0 clear (MAC: either address's)
logic   [31:0]  aligned_store_data;   //store value replicated or lane-aligned
logic   [3:0]   store_strobe;         //one bit enables each byte lane
logic   [1:0]   store_lane;           //low address bits used for store strobes
logic   [31:0]  ea_step;              //transfer byte count: 1, 2, or 4
logic   [31:0]  ea_addr_base;         //selected base for the primary cache address
logic   [31:0]  ea_addr_addend;       //selected addend for the primary cache address
logic   [31:0]  ea_addr_sum;          //single primary-address carry chain
logic   [31:0]  ea_update_addend;     //post/pre update increment for writeback
logic           early_ex_fault;       //fault condition known before request capture

logic           early_d_req_base;     //ditto without the exma_allow leg (rail-invariant)
dbus_req_pkt_t  ex_req;               //EX primary request handed to the MA sequencer
dbus_req_pkt_t  early_bus_d_req;      //unified D request from u_ma_seq (EX or second access)
logic           ma_flush;             //redirect or recognized WB fault clears the sequencer
logic           ma_active;            //held MA packet may drive a second access
logic   [31:0]  ma_capture_value;     //first-response value latched by the sequencer
//SHAD/SHLD in EX: their result is only a GPR's, not PR's or a control register's
wire            ex_dyn = idex.alu_op == ALU_SHAD || idex.alu_op == ALU_SHLD;

//EX-head operand patch - the registered forward lanes replace the old ID-mux LIVE
//legs (the ex_result ALU tail and the ld_word aligner).
//WB-view leg per port: the producer's word read from the registered mawb packet on
//its one live cycle (lane FWD_WB at issue = load release; or a G0/G1 producer that
//drained under a held consumer - the lane turns to FWD_WB at the drain edge),
//then from the deposited shadow. Selects are single FFs and the data legs
//are FFs, so the hot G0/G1/idex legs cross ONE 4:1 level and the WB leg two.
fwd_lane_t      fwd_lane_a_d, fwd_lane_b_d, fwd_lane_st_d;   //the lanes of the next clock (g_lane_rail, below)
wire    [31:0]  fwd_mawb_word_a  = fwd_g1_a  ? mawb.gpr1_data : mawb.gpr0_data;
wire    [31:0]  fwd_mawb_word_b  = fwd_g1_b  ? mawb.gpr1_data : mawb.gpr0_data;
wire    [31:0]  fwd_mawb_word_st = fwd_g1_st ? mawb.gpr1_data : mawb.gpr0_data;
wire    [31:0]  fwd_wb_a  = fwd_dep_a  ? fwd_shadow_a  : fwd_mawb_word_a;
wire    [31:0]  fwd_wb_b  = fwd_dep_b  ? fwd_shadow_b  : fwd_mawb_word_b;
wire    [31:0]  fwd_wb_st = fwd_dep_st ? fwd_shadow_st : fwd_mawb_word_st;
//The AGU's operands: ex_a's and ex_b's patches from the (* preserve *) duplicates, so
//the address mux places at the adder (32-bit data legs are shared nets).
wire    [31:0]  agu_live_a = fwd_wbsel_a_agu ? (fwd_lane_a_agu[0] ? mawb.gpr1_data : mawb.gpr0_data)
                                             : (fwd_lane_a_agu[0] ? exma.gpr1_data : exma.gpr0_data);
wire    [31:0]  agu_live_b = fwd_wbsel_b_agu ? (fwd_lane_b_agu[0] ? mawb.gpr1_data : mawb.gpr0_data)
                                             : (fwd_lane_b_agu[0] ? exma.gpr1_data : exma.gpr0_data);
//Cache-index-slice twins of the same folds ([11:0] only), from the _idx duplicates.
wire    [11:0]  agu_wb_a_idx = fwd_dep_a_idx ? fwd_shadow_a[11:0] :
                              (fwd_lane_a_idx == FWD_EXMA_G1 ? mawb.gpr1_data[11:0] : mawb.gpr0_data[11:0]);
wire    [11:0]  agu_wb_b_idx = fwd_dep_b_idx ? fwd_shadow_b[11:0] :
                              (fwd_lane_b_idx == FWD_EXMA_G1 ? mawb.gpr1_data[11:0] : mawb.gpr0_data[11:0]);
always_comb begin
    case(fwd_lane_a)
        FWD_EXMA_G0: ex_a = exma.gpr0_data;      //producer result, one stage ahead
        FWD_EXMA_G1: ex_a = exma.gpr1_data;      //producer address update
        FWD_WB:      ex_a = fwd_wb_a;            //mawb word / deposited shadow
        default:     ex_a = idex.src_a_value;    //ID-resolved operand
    endcase
    case(fwd_lane_b)
        FWD_EXMA_G0: ex_b = exma.gpr0_data;
        FWD_EXMA_G1: ex_b = exma.gpr1_data;
        FWD_WB:      ex_b = fwd_wb_b;
        default:     ex_b = idex.src_b_value;
    endcase
    case(fwd_lane_st)
        FWD_EXMA_G0: ex_store = exma.gpr0_data;
        FWD_EXMA_G1: ex_store = exma.gpr1_data;
        FWD_WB:      ex_store = fwd_wb_st;
        default:     ex_store = ex_st[1] ? (ex_st[0] ? st_sh : div_res) : ex_st[0] ? fpu_res : idex.store_value;
    endcase
end

always_comb begin
    //Forward the older EX/MA T value, including a completing byte-memory test.
    //SR.T for EX is a registered running flag (r_t), latched at the EX/MA boundary as each
    //T-writing instruction leaves EX (see the pipeline state block). The next EX reads it as
    //a plain register - no forward mux on the EX T path / DIV1 carry chain - and it persists
    //across bubbles, the case the old i_SR+forward missed (the cacheable DT;BF off-by-one).
    ex_t = r_t;
    //A byte RMW's T (TST.B, TAS.B) is known in MA: nothing is in EX behind one (second_hold), so it has reached r_t
    //when the next instruction reads it.
end
// synthesis translate_off
always_ff @(posedge i_CLK)
    if(i_RST_n && idex.valid && exma.valid && (exma.mem_op == MEM_RMW || exma.mem_op == MEM_MAC))
        $fatal(1, "an instruction in EX behind a byte RMW or MAC.L/MAC.W in MA: inst=%04x", idex.inst);
// synthesis translate_on

always_comb begin
    //SR.M/Q for EX are running registers (r_m/r_q), latched at the EX/MA boundary like r_t -
    //no forward mux on the DIV1 carry-chain input (ex_m/ex_q pick add-vs-subtract via div_add)
    //and they hold across bubbles, the 2-ahead hole the old i_SR+exma forward missed.
    //DIV0S/DIV0U initialize M/Q/T; DIV1 is one shifted add/subtract carry chain (compute below).
    ex_m = r_m;
    ex_q = r_q;

end

//DIV1's step, one carry chain: {Rn[30:0], T} plus Rm (Q != M) or minus it. Its T is Q' == M.
wire            div_sub  = ex_q ~^ ex_m;
wire    [33:0]  div_w    = {1'b0, ex_a[30:0], ex_t, 1'b1} + {1'b0, ex_b ^ {32{div_sub}}, div_sub};
wire            div_step = idex.div_op == DIV_STEP;
always_comb begin
    div_mq_we   = 2'b00;
    div_mq_data = {ex_m, ex_q};
    case(idex.div_op)
        DIV_INIT_UNSIGNED: begin
            div_mq_we   = 2'b11;
            div_mq_data = 2'b00;
        end
        DIV_INIT_SIGNED: begin
            div_mq_we   = 2'b11;
            div_mq_data = {ex_b[31], ex_a[31]};
        end
        DIV_STEP: begin
            div_mq_we      = 2'b01;
            //Manual p.174 captures Q from Rn[31] before shifting Rn.
            div_mq_data[0] = div_w[33] ^ div_sub ^ ex_a[31] ^ ex_m;
        end
        default: begin end
    endcase
end

always_comb begin
    //SR.S for EX is a running register (r_s), latched at the EX/MA boundary like r_t; MAC.W/
    //MAC.L read it with no forward mux (keeps the {i_SR,exma} select off the saturation path).
    ex_s = r_s;
end

//EX's result and T (2026-12-26). The worst paths of the CPU ran from a forwarded operand into exma.gpr0_data: through
//SHAD/SHLD's shifter (reversed, shifted right in five steps, reversed again), or an adder of a dozen behind the case of
//its operation, the class select and two selects more. Now each result bit has the shifter in its last gate and the
//adders in the one before it (alu_other).
//
//The adder: x + y + carry in, one chain for all of them. y is Rm, ~Rm, 0 with Rn inverted (NEG, NEGC: -Rm comes on
//the a side) or -1 (DT); the 34th bit is the carry out.
wire            ad_sub   = idex.alu_op == ALU_SUB || idex.alu_op == ALU_SUBC || idex.alu_op == ALU_SUBV;
wire            ad_neg   = idex.alu_op == ALU_NEG || idex.alu_op == ALU_NEGC;
wire    [1:0]   ad_m     = {ad_neg || idex.alu_op == ALU_DT, ad_sub || idex.alu_op == ALU_DT};
wire            ad_t     = idex.alu_op == ALU_ADDC || idex.alu_op == ALU_SUBC || idex.alu_op == ALU_NEGC;
wire            ad_v     = idex.alu_op == ALU_ADDV || idex.alu_op == ALU_SUBV;
wire            ad_ci    = (ad_t && ex_t) ^ (ad_sub || ad_neg);
wire    [31:0]  ad_x     = ex_a ^ {32{ad_m == 2'b10}};
wire    [31:0]  ad_y     = (ex_b & {32{!ad_m[1]}}) ^ {32{ad_m[0]}};
wire    [33:0]  ad_w     = {1'b0, ad_x, 1'b1} + {1'b0, ad_y, ad_ci};
//T: carry, borrow; or the signed overflow
wire            arith_t_value = ad_v ? !(ex_a[31] ^ ex_b[31] ^ ad_sub) && (ex_a[31] ^ ad_w[32])
                                : ad_w[33] ^ (ad_sub || ad_neg);

//SHAD/SHLD: both directions are one rotation to the left by Rm[4:0] (right by 32 - Rm[4:0] when Rm < 0). A left shift by
//n keeps bits n and up of it, a right one the bits below n (none when n is 0: the shift by 32); the others take the
//fill, SHAD's sign on the way right.
logic   [31:0]  rot_1, rot_2;         //rotated by Rm[1:0], and by Rm[3:2]
logic   [31:0]  sh_ge;                //bit i: i >= Rm[4:0]
always_comb begin
    for(int i = 0; i < 32; i++) begin
        case(ex_b[1:0])
            2'd0:    rot_1[i] = ex_a[i];
            2'd1:    rot_1[i] = ex_a[(i + 31) % 32];
            2'd2:    rot_1[i] = ex_a[(i + 30) % 32];
            default: rot_1[i] = ex_a[(i + 29) % 32];
        endcase
        sh_ge[i] = 1'b0;
        for(int j = 0; j <= i; j++) if(ex_b[4:0] == j[4:0]) sh_ge[i] = 1'b1;
    end
end
always_comb begin
    for(int i = 0; i < 32; i++)
        case(ex_b[3:2])
            2'd0:    rot_2[i] = rot_1[i];
            2'd1:    rot_2[i] = rot_1[(i + 28) % 32];
            2'd2:    rot_2[i] = rot_1[(i + 24) % 32];
            default: rot_2[i] = rot_1[(i + 20) % 32];
        endcase
end
wire            sh_fill  = idex.alu_op == ALU_SHAD && ex_b[31] && ex_a[31];

//Everything else: ORed from terms that are 0 unless their operation is in EX. rl_t: the truth table of a gate of Rn and
//Rm, {~a~b, ~ab, a~b, ab}, for the logic operations and the moves (an operation not named here passes Rn).
logic   [3:0]   rl_hi, rl_mid, rl_lo;         //bits 31:16, 15:8, 7:0
always_comb begin
    case(idex.alu_op)
        ALU_AND:            rl_lo = 4'b0001;
        ALU_OR:             rl_lo = 4'b0111;
        ALU_XOR:            rl_lo = 4'b0110;
        ALU_NOT:            rl_lo = 4'b1100;
        ALU_PASS_B:         rl_lo = 4'b0101;
        ALU_MOVT, ALU_SWAP_B, ALU_SWAP_W, ALU_XTRCT, ALU_SHLL, ALU_SHLR, ALU_SHAR, ALU_ROTL, ALU_ROTR, ALU_ROTCL, ALU_ROTCR,
        ALU_SHLL2, ALU_SHLL8, ALU_SHLL16, ALU_SHLR2, ALU_SHLR8, ALU_SHLR16, ALU_SHAD, ALU_SHLD:
                            rl_lo = 4'b0000;
        default:            rl_lo = 4'b0011;
    endcase
    rl_mid = (idex.alu_op == ALU_EXTU_B || idex.alu_op == ALU_EXTS_B) ? 4'b0000 : rl_lo;
    rl_hi  = (idex.alu_op == ALU_EXTU_W || idex.alu_op == ALU_EXTS_W) ? 4'b0000 :
             idex.alu_op == ALU_SWAP_B ? 4'b0011 : rl_mid;
end
wire            rs_l1    = idex.alu_op == ALU_SHLL || idex.alu_op == ALU_ROTL || idex.alu_op == ALU_ROTCL;
wire            rs_r1    = idex.alu_op == ALU_SHLR || idex.alu_op == ALU_SHAR || idex.alu_op == ALU_ROTR ||
                           idex.alu_op == ALU_ROTCR;
wire            rs_l2    = idex.alu_op == ALU_SHLL2;
wire            rs_r2    = idex.alu_op == ALU_SHLR2;
wire            rs_l8    = idex.alu_op == ALU_SHLL8;
wire            rs_r8    = idex.alu_op == ALU_SHLR8;
wire            rs_l8m   = rs_l8 || idex.alu_op == ALU_SWAP_B;            //into bits 15:8
wire            rs_r8l   = rs_r8 || idex.alu_op == ALU_SWAP_B;            //into bits 7:0
wire            rs_l16   = idex.alu_op == ALU_SHLL16 || idex.alu_op == ALU_SWAP_W;
wire            rs_r16   = idex.alu_op == ALU_SHLR16 || idex.alu_op == ALU_SWAP_W || idex.alu_op == ALU_XTRCT;
wire            rs_xt    = idex.alu_op == ALU_XTRCT;
wire            rs_b31   = (idex.alu_op == ALU_SHAR && ex_a[31]) || (idex.alu_op == ALU_ROTR && ex_a[0]) ||
                           (idex.alu_op == ALU_ROTCR && ex_t);
wire            rs_b0    = (idex.alu_op == ALU_ROTL && ex_a[31]) ||
                           ((idex.alu_op == ALU_ROTCL || idex.alu_op == ALU_MOVT) && ex_t);
wire            rx_b     = idex.alu_op == ALU_EXTS_B && ex_a[7];
wire            rx_w     = rx_b || (idex.alu_op == ALU_EXTS_W && ex_a[15]);
function automatic logic [31:0] tt_ab(input logic [31:0] a, input logic [31:0] b, input logic [3:0] t);
    tt_ab = ({32{t[0]}} & a & b) | ({32{t[1]}} & a & ~b) | ({32{t[2]}} & ~a & b) | ({32{t[3]}} & ~a & ~b);
endfunction
wire    [31:0]  rt_hi    = tt_ab(ex_a, ex_b, rl_hi);
wire    [31:0]  rt_mid   = tt_ab(ex_a, ex_b, rl_mid);
wire    [31:0]  rt_lo    = tt_ab(ex_a, ex_b, rl_lo);
wire    [31:0]  alu_rest =
    {rt_hi[31:16], rt_mid[15:8], rt_lo[7:0]} |
    ({32{rs_l1}} & {ex_a[30:0], 1'b0}) | ({32{rs_r1}} & {1'b0, ex_a[31:1]}) | ({32{rs_l2}} & {ex_a[29:0], 2'd0}) |
    ({32{rs_r2}} & {2'd0, ex_a[31:2]}) |
    ({{16{rs_l8}}, {16{rs_l8m}}} & {ex_a[23:0], 8'd0}) | ({{24{rs_r8}}, {8{rs_r8l}}} & {8'd0, ex_a[31:8]}) |
    {({16{rs_l16}} & ex_a[15:0]) | ({16{rs_xt}} & ex_b[15:0]), {16{rs_r16}} & ex_a[31:16]} |
    {{16{rx_w}}, {8{rx_b}}, 8'd0} | {rs_b31, 30'd0, rs_b0} | {32{sh_fill}};

//alu_other: every result but SHAD/SHLD's kept bits. Kept, so that the shifter stays in the last gate alone.
(* keep *) wire [31:0] alu_other = idex.alu_class == ALU_CLASS_SUM ? ad_w[32:1] :
                                  idex.alu_class == ALU_CLASS_DIV ? div_w[32:1] :
                                  idex.alu_class == ALU_CLASS_MAC ? address_update : alu_rest;
wire    [31:0]  sh_keep  = sh_ge ^ {32{ex_b[31]}};
wire    [31:0]  sh_rot   = ex_b[4] ? {rot_2[15:0], rot_2[31:16]} : rot_2;
wire    [31:0]  ex_gpr0  = ({32{ex_dyn}} & sh_keep & sh_rot) | (~({32{ex_dyn}} & sh_keep) & alu_other);

//EX's T as the running T takes it (2026-12-05). The magnitude compares, CMP/PZ and CMP/PL (against 0) are the carry of
//one chain (t_mag): Rn - Rm, less one for a "greater than"; a signed compare is the unsigned one with both signs turned
//over. The register's input chooses it last (r_t_d). Every other T from EX is t_ex_rest; the adder's late ones aside.
wire            cmp_z    = idex.alu_op == ALU_CMP_PZ || idex.alu_op == ALU_CMP_PL;
wire            cmp_gt   = idex.alu_op == ALU_CMP_HI || idex.alu_op == ALU_CMP_GT || idex.alu_op == ALU_CMP_PL;
wire            cmp_sgn  = idex.alu_op == ALU_CMP_GE || idex.alu_op == ALU_CMP_GT || cmp_z;
wire            cmp_mag  = idex.alu_op == ALU_CMP_HS || idex.alu_op == ALU_CMP_HI || cmp_sgn;
wire    [31:0]  cmp_y    = ~(ex_b & {32{!cmp_z}});
wire    [33:0]  cmp_w    = {1'b0, ex_a[31] ^ cmp_sgn, ex_a[30:0], 1'b1} +
                           {1'b0, cmp_y[31] ^ cmp_sgn, cmp_y[30:0], !cmp_gt};
(* keep *) wire t_mag    = cmp_w[33];
//TST, CMP/EQ, CMP/STR, DT: 32 bits against 0, each its own difference
wire            zt_xor   = idex.alu_op == ALU_CMP_EQ || idex.alu_op == ALU_CMP_STR;
wire            zt_and   = idex.alu_op == ALU_TST;
wire            zt_use   = zt_xor || zt_and || idex.alu_op == ALU_DT;
wire    [31:0]  zt_d     = zt_xor ? ex_a ^ ex_b : zt_and ? ex_a & ex_b : {ex_a[31:1], !ex_a[0]};
wire    [3:0]   zt_b     = {zt_d[31:24] == 8'd0, zt_d[23:16] == 8'd0, zt_d[15:8] == 8'd0, zt_d[7:0] == 8'd0};
wire            zt_t     = idex.alu_op == ALU_CMP_STR ? |zt_b : &zt_b;
//the fixed shifts' bit out, DIV0S, DIV0U; the decode's own
wire            te_31    = idex.alu_op == ALU_SHLL || idex.alu_op == ALU_ROTL || idex.alu_op == ALU_ROTCL;
wire            te_0     = idex.alu_op == ALU_SHLR || idex.alu_op == ALU_SHAR || idex.alu_op == ALU_ROTR ||
                           idex.alu_op == ALU_ROTCR;
//T written: SETT/CLRT, or the operation's
wire            alu_t_we = idex.t_write_decode || idex.div_op != DIV_NONE || ar_late || cmp_mag || zt_use || te_31 || te_0;
wire            t_early  = te_31 ? ex_a[31] : te_0 ? ex_a[0] :
                           idex.div_op == DIV_INIT_SIGNED ? ex_a[31] ^ ex_b[31] :
                           idex.div_op != DIV_INIT_UNSIGNED && idex.t_decode_value;
(* keep *) wire t_ex_rest = div_step ? !(div_w[33] ^ div_sub ^ ex_a[31]) : zt_use ? zt_t : t_early;
wire            t_ex     = cmp_mag ? t_mag : t_ex_rest;

// synthesis translate_off
//The results as the manual has them, one line each (what the units above replaced), against EX's every clock.
logic   [32:0]  ref_w;
logic   [31:0]  ref_alu;
logic           ref_t_we, ref_t;
wire    [4:0]   ref_n = ex_b[4:0];
always_comb begin
    ref_alu  = ex_a;
    ref_w    = 33'd0;
    ref_t_we = idex.t_write_decode;
    ref_t    = idex.t_decode_value;
    if(idex.div_op != DIV_NONE) begin
        ref_t_we = 1'b1;
        ref_t    = idex.div_op == DIV_INIT_SIGNED && (ex_a[31] ^ ex_b[31]);
    end
    case(idex.alu_op)
        ALU_ADD:    ref_alu = ex_a + ex_b;
        ALU_ADDC:   begin ref_w = {1'b0, ex_a} + {1'b0, ex_b} + {32'd0, ex_t}; ref_alu = ref_w[31:0]; ref_t_we = 1'b1; ref_t = ref_w[32]; end
        ALU_ADDV:   begin ref_alu = ex_a + ex_b; ref_t_we = 1'b1; ref_t = ex_a[31] == ex_b[31] && ref_alu[31] != ex_a[31]; end
        ALU_SUB:    ref_alu = ex_a - ex_b;
        ALU_SUBC:   begin ref_w = {1'b0, ex_a} - {1'b0, ex_b} - {32'd0, ex_t}; ref_alu = ref_w[31:0]; ref_t_we = 1'b1; ref_t = ref_w[32]; end
        ALU_SUBV:   begin ref_alu = ex_a - ex_b; ref_t_we = 1'b1; ref_t = ex_a[31] != ex_b[31] && ref_alu[31] != ex_a[31]; end
        ALU_NEG:    ref_alu = 32'd0 - ex_a;
        ALU_NEGC:   begin ref_alu = 32'd0 - ex_a - {31'd0, ex_t}; ref_t_we = 1'b1; ref_t = ex_a != 32'd0 || ex_t; end
        ALU_DT:     begin ref_alu = ex_a - 32'd1; ref_t_we = 1'b1; ref_t = ref_alu == 32'd0; end
        ALU_DIV1:   begin
            ref_w   = ex_q == ex_m ? {1'b0, ex_a[30:0], ex_t} - {1'b0, ex_b} : {1'b0, ex_a[30:0], ex_t} + {1'b0, ex_b};
            ref_alu = ref_w[31:0];
            ref_t   = (ref_w[32] ^ ex_a[31] ^ ex_m) == ex_m;
        end
        ALU_AND:    ref_alu = ex_a & ex_b;
        ALU_OR:     ref_alu = ex_a | ex_b;
        ALU_XOR:    ref_alu = ex_a ^ ex_b;
        ALU_NOT:    ref_alu = ~ex_a;
        ALU_PASS_B: ref_alu = ex_b;
        ALU_MOVT:   ref_alu = {31'd0, ex_t};
        ALU_EXTU_B: ref_alu = {24'd0, ex_a[7:0]};
        ALU_EXTU_W: ref_alu = {16'd0, ex_a[15:0]};
        ALU_EXTS_B: ref_alu = {{24{ex_a[7]}}, ex_a[7:0]};
        ALU_EXTS_W: ref_alu = {{16{ex_a[15]}}, ex_a[15:0]};
        ALU_SWAP_B: ref_alu = {ex_a[31:16], ex_a[7:0], ex_a[15:8]};
        ALU_SWAP_W: ref_alu = {ex_a[15:0], ex_a[31:16]};
        ALU_XTRCT:  ref_alu = {ex_b[15:0], ex_a[31:16]};
        ALU_SHLL:   begin ref_alu = {ex_a[30:0], 1'b0};     ref_t_we = 1'b1; ref_t = ex_a[31]; end
        ALU_SHLR:   begin ref_alu = {1'b0, ex_a[31:1]};     ref_t_we = 1'b1; ref_t = ex_a[0];  end
        ALU_SHAR:   begin ref_alu = {ex_a[31], ex_a[31:1]}; ref_t_we = 1'b1; ref_t = ex_a[0];  end
        ALU_ROTL:   begin ref_alu = {ex_a[30:0], ex_a[31]}; ref_t_we = 1'b1; ref_t = ex_a[31]; end
        ALU_ROTR:   begin ref_alu = {ex_a[0], ex_a[31:1]};  ref_t_we = 1'b1; ref_t = ex_a[0];  end
        ALU_ROTCL:  begin ref_alu = {ex_a[30:0], ex_t};     ref_t_we = 1'b1; ref_t = ex_a[31]; end
        ALU_ROTCR:  begin ref_alu = {ex_t, ex_a[31:1]};     ref_t_we = 1'b1; ref_t = ex_a[0];  end
        ALU_SHLL2:  ref_alu = ex_a << 2;
        ALU_SHLL8:  ref_alu = ex_a << 8;
        ALU_SHLL16: ref_alu = ex_a << 16;
        ALU_SHLR2:  ref_alu = ex_a >> 2;
        ALU_SHLR8:  ref_alu = ex_a >> 8;
        ALU_SHLR16: ref_alu = ex_a >> 16;
        ALU_SHAD:   if(!ex_b[31]) ref_alu = ex_a << ref_n; else ref_alu = $signed(ex_a) >>> (6'd32 - {1'b0, ref_n});
        ALU_SHLD:   if(!ex_b[31]) ref_alu = ex_a << ref_n; else ref_alu = ex_a >> (6'd32 - {1'b0, ref_n});
        ALU_TST:    begin ref_t_we = 1'b1; ref_t = (ex_a & ex_b) == 32'd0; end
        ALU_CMP_EQ: begin ref_t_we = 1'b1; ref_t = ex_a == ex_b; end
        ALU_CMP_HS: begin ref_t_we = 1'b1; ref_t = ex_a >= ex_b; end
        ALU_CMP_GE: begin ref_t_we = 1'b1; ref_t = $signed(ex_a) >= $signed(ex_b); end
        ALU_CMP_HI: begin ref_t_we = 1'b1; ref_t = ex_a > ex_b; end
        ALU_CMP_GT: begin ref_t_we = 1'b1; ref_t = $signed(ex_a) > $signed(ex_b); end
        ALU_CMP_PZ: begin ref_t_we = 1'b1; ref_t = !ex_a[31]; end
        ALU_CMP_PL: begin ref_t_we = 1'b1; ref_t = !ex_a[31] && ex_a != 32'd0; end
        ALU_CMP_STR: begin
            ref_t_we = 1'b1;
            ref_t    = ex_a[31:24] == ex_b[31:24] || ex_a[23:16] == ex_b[23:16] ||
                       ex_a[15:8] == ex_b[15:8] || ex_a[7:0] == ex_b[7:0];
        end
        default: begin end
    endcase
end
always_ff @(posedge i_CLK) if(i_RST_n && cen && idex.valid) begin
    if(ex_gpr0 !== (idex.mem_op == MEM_MAC ? address_update : ref_alu))
        $fatal(1, "EX's result %08x, not %08x: alu_op=%0d a=%08x b=%08x t=%b", ex_gpr0, ref_alu, idex.alu_op, ex_a, ex_b, ex_t);
    if(alu_t_we !== ref_t_we || (ar_late ? arith_t_value : ref_t_we ? t_ex : ref_t) !== ref_t)
        $fatal(1, "EX's T: we %b/%b, late %b %b, %b, not %b: alu_op=%0d a=%08x b=%08x", alu_t_we, ref_t_we, ar_late, arith_t_value,
               t_ex, ref_t, idex.alu_op, ex_a, ex_b);
end
// synthesis translate_on

always_comb begin
    //Address modes implement manual table 2.2, pp.28-31.
    case(idex.mem_size)
        SIZE_BYTE: ea_step = 32'd1;
        SIZE_WORD: ea_step = 32'd2;
        default:   ea_step = 32'd4;
    endcase

    //AGU base: agu_base_q keeps the idex.src_a leg role (same D/CE plus the MAC/RMW
    //second-access hold-load); the EX-head lanes patch it exactly like ex_a. While a
    //second access is dispatched the lanes are FWD_NONE by themselves (EX is empty then
    //and MA holds no load, see fwd_lane_pick), so the held address needs no select (2026-12-26);
    //the lane/dep terms read the AGU-cluster (* preserve *) duplicates.
    ea_addr_base = !fwd_lane_a_agu[1] ? agu_base_q :      //ID-resolved base / held 2nd-access addr
                   fwd_dep_a_agu ? fwd_shadow_a : agu_live_a;
    //Addend: same lane patch on the b port, from its own AGU-cluster duplicates
    //(ea_addr_addend used to alias ex_b; a shared net dragged the ALU cluster's
    //placement onto the adder). The en-gate (PRE-DECODED idex.agu_en_mode) still
    //NULLs it for REG/POSTINC/MAC, so no EX addr_op decode sits on the carry cone.
    ea_addr_addend = !fwd_lane_b_agu[1] ? idex.src_b_value :
                     fwd_dep_b_agu ? fwd_shadow_b : agu_live_b;
    ea_update_addend = ea_step;

    //effective_addr is exactly that one sum (= ex_a when the addend is zero), so no
    //post-adder select sits on the half-cycle address path to the cache. ea_addr_sum is
    //driven by the shared AGU instance (u_agu_d) below - the addend is already nulled in
    //the case above, so the AGU runs en_mode=FORCE (i_USE_BASE=1, no PC+2 carry).
    effective_addr        = {ea_addr_sum[31:3], ea_addr_sum[2] | idex_pair4_agu,
                             ea_addr_sum[1:0]};
    //Equal MAC pointer registers expose the first increment to the second read.
    effective_addr_second = (idex.addr_op == ADDR_MAC &&
                             idex.src_a_id == idex.src_b_id) ? ex_a + ea_step : ex_b;
    //Address updates: ONE bare adder each, no addr_op decode in EX. au_addend_q is the
    //ID-pre-decoded addend (PREDEC's old effective_addr leg == ex_a - step, base = src_a).
    //update_second is consumed only by a MAC gpr1 writeback, so it is unconditional.
    address_update        = ex_a + au_addend_q;
    address_update_second = ex_b + ea_step;

    //Byte accesses are always aligned; word and longword accesses are constrained.
    //PREF addresses the line containing Rn, so it never raises an address error.
    //From the operands' two low bits and not from the AGU's sum (2026-12-26): one LUT a bit. With bit 0 of the sum clear
    //the carry into bit 1 is the base's bit 0. MAC's gate is off and its addend's leg is the second address (with both
    //pointers one register the first increment is the access's size: the same low bits).
    ea_mis_0 = idex_en_agu ? ea_addr_base[0] ^ ea_addr_addend[0] :
                             ea_addr_base[0] | (idex.mem_op == MEM_MAC && ea_addr_addend[0]);
    ea_mis_1 = idex_en_agu ? ea_addr_base[1] ^ ea_addr_addend[1] ^ ea_addr_base[0] :
                             ea_addr_base[1] | (idex.mem_op == MEM_MAC && ea_addr_addend[1]);
    address_error = idex.mem_op != MEM_NONE && idex.mem_op != MEM_PREF && idex.mem_size != SIZE_BYTE &&
                    (ea_mis_0 || (idex.mem_size == SIZE_LONG && ea_mis_1));
end
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && idex.valid && idex.mem_op != MEM_NONE && idex.mem_op != MEM_PREF &&
    !(idex.fetch_fault || idex.illegal || (wb_valid && mawb.fault)) &&
    address_error !== ((idex.mem_size == SIZE_WORD && (effective_addr[0] || (idex.mem_op == MEM_MAC && effective_addr_second[0]))) ||
                       (idex.mem_size == SIZE_LONG && (|effective_addr[1:0] || (idex.mem_op == MEM_MAC && |effective_addr_second[1:0])))))
    $fatal(1, "address_error differs from the addresses' low bits, inst %04x", idex.inst);
// synthesis translate_on

//The MAC/RMW second access presents its address from the AGU only while it is being DISPATCHED
//(second_access && !req_sent). Keying on !req_sent - not the whole MA residency - is what frees
//the AGU on the completion cycle (req_sent is still 1 when the 2nd response lands), so the next
//EX instruction gets the AGU that cycle instead of being forced to the second address.
//(2026-12-26: no select of the AGU's depends on it. EX is empty then, the forward lanes are FWD_NONE and the addend's
//gate and idex_pair4 are clear, all of them registers loaded that way; checked below in simulation.)

//SHALLOW "data access presented this cycle" (was the o_D_REQ_RAW sideband). Drives the L bus
//req_fetch: a fetch is presented only when this is 0 (DATA priority).
//idex.is_data = (valid && mem_op!=NONE) is PRE-DECODED in ID (a flop), so the AGU base-select sees
//flop + one OR, NOT the mem_op decode - keeps the mem_op->l_is_data->agu_x cone off the 5 ns cen_n
//bram_addr path. ma_second_access is live MA-seq state (MAC/RMW 2nd access) and cannot pre-register.
wire            l_is_data     = idex.is_data || ma_second_access;
//Early branch target on the AGU (see br_spec): the base leg carries the target base
//(0 / Rn with lanes / PR / SPC, loaded by ID like a data EA) and the addend gate adds
//the immediate for the PC-relative and BRAF/BSRF forms. AGU-cluster copy of br_spec.
//(EARLY_TGT = 0: a constant 0, said here because its registers are preserved ones and stayed in the address's way, 2026-12-22)
wire            br_spec_agu   = EARLY_TGT && (br_mode_agu == 2'd1 ||
                                 (br_mode_agu == 2'd2 &&  r_t_agu) ||
                                 (br_mode_agu == 2'd3 && !r_t_agu)) && (!idex_br_dslot_agu || ifid_valid_agu);
//The fetch has its own bus: this adder's sum is read for data (and an early target) only, so its base is never the
//fetch's address (2026-12-25; the operand cache's RAMs read something harmless in the other clocks).
wire            use_base_agu  = 1'b1;

//Shared time-shared AGU (agu.sv) - the SINGLE address source for the L bus. On a data cycle
//(2026-12-25: fetches have a bus and an address of their own, bp_key; i_USE_BASE is a constant 1 and the fetch cycle
//described here is history.)
//(l_is_data=1) i_USE_BASE=1 selects agu_base_q (EA base, or the held EA2/write addr while a 2nd
//access dispatches) and en_mode=FORCE/NULL adds the offset. On a fetch cycle (l_is_data=0)
//i_USE_BASE=0 selects i_FETCH_PC=fetch_pc with en_mode=NULL, so o_ADDR = fetch_pc: the cache reads
//the fetch address off the SAME adder, no separate I address.
//NOTE (1a): folding the fetch PC INTO agu_base_q (to delete this per-bit fetch mux and pack each AGU
//bit into 1 ALM) was attempted and REVERTED - the shared base register clobbers the held second-access
//address on MAC/RMW/TAS.B cycles that branch1 does not preload (BYTE_TST is excluded). Kept the mux.
//effective_addr = ea_addr_sum is only consumed by the data path when idex has a mem op, so the
//fetch_pc value leaking onto it on a fetch cycle is masked (address_error etc. gate on mem_op).
agu u_agu_d (
    .i_AGU_A    (ea_addr_base                  ),  //pre-selected base: EA base / EA2 (agu_base_q)
    .i_AGU_B    (ea_addr_addend                ),
    .i_FETCH_PC (fetch_pc                      ),  //IF sequential PC (data/fetch time-share mux)
    .i_USE_BASE (use_base_agu                  ),  //1: EX/2nd base (MA) or early branch target; 0: fetch PC (IF)
    .i_EN_MODE  (br_spec_agu ? idex.agu_en_mode : {1'b0, idex_en_agu}),  //ID-decoded gate; NULL on 2nd access
    .i_R_T      (1'b0                          ),
    .i_PC_INC   (1'b0                          ),
    .o_ADDR     (ea_addr_sum                   )
);

//CACHE-INDEX SLICE TWIN: a 12-bit copy of the whole u_agu_d cone (operand muxes +
//adder), re-rooted on the private (* preserve *) _idx select/state duplicates. Sum
//bits [11:0] depend only on operand bits [11:0], so l_addr_idx == ea_addr_sum[11:0]
//every cycle (sim-asserted below). Its ONLY consumer is L_BUS.req_addr_idx -> the
//cache RAM read index + WT-bypass compares, so the fitter can drop the whole slice
//at the RAM block instead of routing the shared adder across the die (Wall A/B).
//en mirror: u_agu_d runs i_R_T=0, so agu.sv's en = mode[0] exactly.
logic   [11:0]  ea_base_idx, ea_addend_idx;
always_comb begin
    case(fwd_wbsel_a_idx ? FWD_WB : fwd_lane_a_idx)
        FWD_EXMA_G0: ea_base_idx = exma.gpr0_data[11:0];
        FWD_EXMA_G1: ea_base_idx = exma.gpr1_data[11:0];
        FWD_WB:      ea_base_idx = agu_wb_a_idx;
        default:     ea_base_idx = agu_base_q[11:0];
    endcase
    case(fwd_wbsel_b_idx ? FWD_WB : fwd_lane_b_idx)
        FWD_EXMA_G0: ea_addend_idx = exma.gpr0_data[11:0];
        FWD_EXMA_G1: ea_addend_idx = exma.gpr1_data[11:0];
        FWD_WB:      ea_addend_idx = agu_wb_b_idx;
        default:     ea_addend_idx = idex.src_b_value[11:0];
    endcase
end
wire            br_spec_idx   = EARLY_TGT && (br_mode_idx == 2'd1 ||
                                 (br_mode_idx == 2'd2 &&  r_t_idx) ||
                                 (br_mode_idx == 2'd3 && !r_t_idx)) && (!idex_br_dslot_idx || ifid_valid_idx);
wire            use_base_idx  = 1'b1;
wire            agu_en_idx    = br_spec_idx ? idex.agu_en_mode[0] : idex_en_idx;
wire    [11:0]  agu_x_idx     = use_base_idx ? ea_base_idx : fetch_pc[11:0];
wire    [11:0]  l_addr_idx    = agu_x_idx + (agu_en_idx ? ea_addend_idx :
                                             12'd0);

// synthesis translate_off
//The AGU's registered selects against what they stand for: a second access being dispatched takes the held address
//alone, EX's own the addend its mode says.
always @(posedge i_CLK) if(cen && i_RST_n) begin
    if(ma_second_access && !data_req_sent && (idex.valid || fwd_wbsel_a_agu || fwd_lane_a_agu[1] ||
                                              fwd_wbsel_a_idx || fwd_lane_a_idx != FWD_NONE || idex_en_agu || idex_en_idx ||
                                              idex_pair4_agu || idex_pair4_idx))
        $fatal(1, "a second access's address is not the held one alone");
    if(idex.is_data && !(wb_valid && mawb.fault) && (idex_en_agu !== idex.agu_en_mode[0] || idex_en_idx !== idex_en_agu))
        $fatal(1, "idex_en_agu differs from idex.agu_en_mode, inst %04x", idex.inst);
    if(l_addr_idx !== ea_addr_sum[11:0]) $fatal(1, "the index slice differs from the AGU");
    if(ma_second_access && idex.valid) $fatal(1, "a packet in EX during a second access");
    if(fwd_lane_a_agu !== {fwd_lane_a != FWD_NONE, fwd_g1_a} || fwd_lane_b_agu !== {fwd_lane_b != FWD_NONE, fwd_g1_b} ||
       fwd_wbsel_a_agu !== fwd_wbsel_a || fwd_wbsel_b_agu !== fwd_wbsel_b)
        $fatal(1, "the AGU's forward lanes differ from EX's");
    if(ea_addr_addend !== ex_b || (idex.valid && !idex.branch_delayed && !(wb_valid && mawb.fault) && ea_addr_base !== ex_a))
        $fatal(1, "the AGU's operands differ from EX's, inst %04x", idex.inst);
end
// synthesis translate_on

`ifdef HS3_TEST
// synthesis translate_off
//Index-slice equivalence: the twin must equal the shared AGU's low bits every cycle -
//proves the _idx duplicate set and the 12-bit slice against the original cone.
always_comb begin
    if(l_addr_idx !== ea_addr_sum[11:0])
        $fatal(1, "cache-index slice twin mismatch: idx=%03x agu=%03x",
               l_addr_idx, ea_addr_sum[11:0]);
    //Early-target invariants: the duplicates equal the originals; a tagged fire presents
    //exactly the EX branch target; a tagged redirect finds fetch_pc == that target.
    if(br_spec_agu !== br_spec || br_spec_idx !== br_spec)
        $fatal(1, "br_spec duplicate mismatch: %b %b %b", br_spec, br_spec_agu, br_spec_idx);
    if(EARLY_TGT && br_spec !== ((idex.br_mode == 2'd1 || (idex.br_mode == 2'd2 && r_t) || (idex.br_mode == 2'd3 && !r_t)) &&
                    !tgt_fired_q && agu_base_own && (!idex.branch_delayed || (ifid.valid && !ifid.pred))))
        $fatal(1, "br_spec != reference (mode_q=%0d mode=%0d own=%b fired=%b)", br_mode_q, idex.br_mode, agu_base_own, tgt_fired_q);
    if(tgt_fire && (ea_addr_sum !== branch_target))
        $fatal(1, "early target fire address %08x != branch_target %08x (op %0d)",
               ea_addr_sum, branch_target, idex.branch_op);
    if(branch_redirect && tgt_pend && (fetch_pc !== branch_target))
        $fatal(1, "tagged redirect: fetch_pc %08x != branch_target %08x", fetch_pc, branch_target);
end
// synthesis translate_on
`endif

always_comb begin
    //Convert the register value into normalized 32-bit memory lanes.
    aligned_store_data = ex_store;
    store_strobe       = 4'b0000;
    store_lane         = ea_addr_sum[1:0];
    case(idex.mem_size)
        SIZE_BYTE: begin
            if(BIG_ENDIAN) begin
                aligned_store_data = {4{ex_store[7:0]}};
                store_strobe       = 4'b1000 >> store_lane;
            end
            else begin
                aligned_store_data = {4{ex_store[7:0]}};
                store_strobe       = 4'b0001 << store_lane;
            end
        end
        SIZE_WORD: begin
            aligned_store_data = {2{ex_store[15:0]}};
            if(BIG_ENDIAN) store_strobe = store_lane[1] ? 4'b0011 : 4'b1100;
            else           store_strobe = store_lane[1] ? 4'b1100 : 4'b0011;
        end
        default: begin
            aligned_store_data = ex_store;
            store_strobe       = 4'b1111;
        end
    endcase
end

wire            drop_ahead = (exma.valid && (exma.event_trapa || exma.fault)) || (mawb.valid && mawb.event_trapa);
//Kill-product duplicate for the EX request cluster (see wb_kill_issue).
(* keep *) wire wb_kill_ex = wb_valid && mawb.fault;
always_comb begin
    //EX assembles the primary (first) data request. u_ma_seq phase-selects it
    //against its own second access onto the single D bus.
    early_ex_fault = idex.fetch_fault || idex.illegal ||
                     (idex.privileged && !ex_md_view);
    //Request-valid base: everything except the exma_allow qualifier, which carries the
    //cache late bits and is ANDed in per rail (see the 4-rail block below u_ma_seq).
    //!i_REDIRECT_VALID: a D request granted AT a kill edge runs wrong-path and its
    //response is orphaned (the fetch drop_d leak's D-side twin). !(data_response &&
    //d_rsp_fault): the elder MA op's SAME-EDGE fault response must block this fire -
    //wb_kill_ex sees the fault one cycle too late; the unfired op stalls in MA until
    //the fault redirect kills it. Both found by the exception/interrupt sweeps.
    //!drop_ahead (2026-12-23): nor may the access behind a TRAPA go out while the TRAPA is in MA or WB, nor the one
    //behind a fault known in EX (illegal, privileged, address error, fetch fault) while that is in MA. The redirect comes
    //the clock after and drops that access; accepted, and still missing in the cache, its response had no taker and the
    //data side stayed shut: the core stopped for good at the next access. Unfired it waits in MA for the redirect, as
    //behind a fault.
    early_d_req_wait = idex.valid && !drop_ahead &&
                        !fault_hold && !wb_kill_ex &&
                        !early_ex_fault && idex.mem_op != MEM_NONE &&
                        !i_REDIRECT_VALID &&
                        !(data_req_sent && d_rsp_fault);    //(a fault answer is a held one: no hit in this)
    early_d_req_base = early_d_req_wait && !address_error;
    ex_req       = '0;
    ex_req.valid = early_d_req_valid;
    ex_req.write = idex.mem_op == MEM_STORE;
    ex_req.size  = idex.mem_size;
    ex_req.addr  = effective_addr;
    ex_req.wdata = aligned_store_data;
    ex_req.wraw  = ex_store;
    ex_req.wstrb = idex.mem_op == MEM_STORE ? store_strobe : 4'b0000;
    ex_req.lock  = idex.mem_op == MEM_RMW && idex.byte_op != BYTE_TST;
    ex_req.pref  = idex.mem_op == MEM_PREF;
    ex_req.cbop  = idex.mem_op == MEM_PREF ? idex.inst[5:4] : 2'd0;                //SH-4 port
    ex_req.movca = idex.mem_op == MEM_STORE && idex.inst[15:12] == 4'h0 && idex.inst[7:0] == 8'hC3;
end

always_comb begin
    //PC-relative targets (BT/BF/BRA/BSR) are precomputed in ID as idex.immediate = pc+4+disp,
    //so EX needs NO branch adder for them. BRAF/BSRF carry pc+4 in immediate and add Rn here
    //(one 2-input add). Register/return targets (JMP/JSR/RTS/RTE) are plain register reads.
    branch_taken   = 1'b0;
    branch_delayed = idex.branch_delayed;
    case(idex.branch_op)
        BR_BT:   branch_taken = ex_t;
        BR_BF:   branch_taken = !ex_t;
        BR_BRA:  branch_taken = 1'b1;
        BR_BSR:  branch_taken = 1'b1;
        BR_BRAF: branch_taken = 1'b1;
        BR_BSRF: branch_taken = 1'b1;
        BR_JMP:  branch_taken = 1'b1;
        BR_JSR:  branch_taken = 1'b1;
        BR_RTS:  branch_taken = 1'b1;
        BR_RTE:  branch_taken = 1'b1;
        default: branch_taken = 1'b0;
    endcase
end
//The target: three sources off the operand's forward (one gate: op[3] is JSR, RTS, RTE, and JSR takes ex_a), then ex_a,
//then BRAF/BSRF's sum (pc+4 in immediate). With no branch in EX it is not read.
wire    [3:0]   br_opb     = idex.branch_op;
wire            ex_braf    = idex.branch_op == BR_BRAF || idex.branch_op == BR_BSRF;
wire            ex_jreg    = idex.branch_op == BR_JMP || idex.branch_op == BR_JSR;
wire    [31:0]  br_oth     = !br_opb[3] ? idex.immediate : br_opb[1] ? i_SPC : idex_pr;
wire    [31:0]  br_sum     = idex.immediate + ex_a;
assign  branch_target      = ex_braf ? br_sum : ex_jreg ? ex_a : br_oth;

assign branch_event    = ex_advance && idex.branch_op != BR_NONE;
assign branch_redirect = branch_event && branch_taken;

//Prediction check (see the note at bq_first's declaration). redir_eff is what the fetch side follows.
wire            ex_nd_br   = (idex.branch_op == BR_BT || idex.branch_op == BR_BF) && !idex.branch_delayed;
wire            pred_ok_nd = idex.valid && idex_pred && idex_pred_m && branch_taken;
//BRAF/BSRF's target is an add of a forwarded register: checking a prediction against it was the CPU clock's longest
//path, so those two never count as predicted (a predicted one redirects as a wrong target does). For the others the
//compare is with ex_a and with the other sources, in four parts, each to a register (2026-12-26: it was one compare a
//source, nine, and all of it in this clock); the parts meet in pt_fire's gate.
logic   [3:0]   pt_ne_d;
always_comb begin
    pt_ne_d[0] = ex_jreg ? ifid_ptgt[8:1]   != ex_a[8:1]   : ifid_ptgt[8:1]   != br_oth[8:1];
    pt_ne_d[1] = ex_jreg ? ifid_ptgt[16:9]  != ex_a[16:9]  : ifid_ptgt[16:9]  != br_oth[16:9];
    pt_ne_d[2] = ex_jreg ? ifid_ptgt[24:17] != ex_a[24:17] : ifid_ptgt[24:17] != br_oth[24:17];
    pt_ne_d[3] = ex_jreg ? ifid_ptgt[31:25] != ex_a[31:25] : ifid_ptgt[31:25] != br_oth[31:25];
end
//A delayed branch whose slot was predicted goes on as if the target were right (pred_go_d); the compare ends in a
//register, and a wrong target redirects a clock later (pt_fire): what follows the slot has not left IF/ID by then.
//A slot that issues in two halves keeps IF/ID for the second one: pt_fire waits for it (split_q).
wire            pred_go_d  = idex.branch_delayed && idex.branch_op != BR_NONE && branch_taken && !ex_braf &&
                             ifid.valid && ifid.pred;
logic           pt_c;         //a delayed branch left EX, its slot predicted; pt_ne: the target in parts, wrong if any
logic   [3:0]   pt_ne;
wire            pt_bad     = pt_c && |pt_ne;   //a wrong predicted target, not redirected yet
logic   [31:0]  pt_tgt;       //the branch's own target
logic           tr_dbr;
wire            tr_neq     = tr_dbr && |pt_ne; //the training packet's target was not the predicted one (read if it had one)
assign          pt_fire    = pt_c && |pt_ne && !split_q;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        pt_c   <= 1'b0;
        pt_ne  <= 4'd0;
        tr_dbr <= 1'b0;
    end
    else if(cen) begin
        tr_dbr <= idex.branch_delayed;
        if(!pt_bad) pt_ne <= pt_ne_d;
        if(i_REDIRECT_VALID || wb_fault_kill) pt_c <= 1'b0;
        else if(pt_bad)                       pt_c <= split_q;
        else                                  pt_c <= branch_redirect && pred_go_d;
    end
end
always_ff @(posedge i_CLK) if(cen && !pt_bad) pt_tgt <= branch_target;
wire            ex_repair  = idex.valid && idex_pred && !(ex_nd_br && branch_taken);
wire            redir_eff  = (branch_redirect && !pred_ok_nd && !pred_go_d) || (ex_advance && ex_repair) || pt_fire;
wire    [31:0]  redir_target = ex_repair ? idex.pc + (idex.fold ? 32'd4 : 32'd2) : branch_target;
//what redirects as EX advances, for the fetch side's picks
wire            red1       = (ex_go1 && ((idex.branch_op != BR_NONE && branch_taken && !pred_ok_nd && !pred_go_d) || ex_repair)) || pt_fire;
// synthesis translate_off
//pt_bad, tr_neq and branch_target as they were made
logic   [31:0]  bt_ref;
always_comb case(idex.branch_op)
    BR_BRAF, BR_BSRF: bt_ref = idex.immediate + ex_a;
    BR_JMP, BR_JSR:   bt_ref = ex_a;
    BR_RTS:           bt_ref = idex_pr;
    BR_RTE:           bt_ref = i_SPC;
    default:          bt_ref = idex.immediate;
endcase
logic           pt_bad_ref, tr_neq_ref;
always_ff @(posedge i_CLK or negedge i_RST_n)
    if(!i_RST_n) begin pt_bad_ref <= 1'b0; tr_neq_ref <= 1'b0; end
    else if(cen) begin
        tr_neq_ref <= idex.branch_delayed && ifid_ptgt != bt_ref[31:1];
        if(i_REDIRECT_VALID || wb_fault_kill) pt_bad_ref <= 1'b0;
        else if(pt_bad_ref)                   pt_bad_ref <= split_q;
        else                                  pt_bad_ref <= branch_redirect && pred_go_d && ifid_ptgt != bt_ref[31:1];
        if(pt_bad !== pt_bad_ref) $fatal(1, "pt_bad %b for %b", pt_bad, pt_bad_ref);
        if(tr_v && tr_meta[9] && tr_neq !== tr_neq_ref) $fatal(1, "tr_neq %b for %b", tr_neq, tr_neq_ref);
        if(idex.branch_op != BR_NONE && branch_target !== bt_ref) $fatal(1, "branch_target %08x for %08x", branch_target, bt_ref);
    end
// synthesis translate_on
wire    [31:0]  id_bt_tgt  = ifid.pc + 32'd4 + {{23{ifid.inst[7]}}, ifid.inst[7:0], 1'b0};

/*
    EARLY TARGET FETCH. A taken branch in EX presents its target on the L bus in
    this very cycle (the AGU base/addend legs carry it, see u_agu_d), one cycle
    before branch_redirect updates fetch_pc: the target reaches ID one slot after
    the delay slot, which is the manual's 1-bubble BF/S / BRA cost (SW manual figs
    10.42/10.44) and 2 bubbles for non-delayed BT/BF (fig 10.40). The request is
    speculative w.r.t. ex_advance only: it fires whether or not the branch leaves EX
    this cycle, and is tagged (tgt_pend) so the later redirect keeps it instead of
    dropping it. br_spec is SHALLOW on purpose (registered mode + r_t + two flags):
    the deep ex_advance / hazard cones never touch the AGU select or the L-bus valid.
      !tgt_pend     : the target is already in flight - fetch sequentially from it
      agu_base_own  : agu_base_q is this branch's own ID-loaded base (an older MAC /
                      byte-RMW second-access hold-load clobbers it -> late path)
      slot secured  : a delayed branch fires only once its slot sits in IF/ID - the
                      fetch stream must not jump to the target before the slot
    Stale T: r_t lags ex_t only inside a byte-RMW evaluate slot (TAS/TST in MA); a
    tagged fetch that speculated across one is killed there (tgt_kill). The tagged
    response is HELD in the cache until the redirect edge (tgt_open): before it, IF/ID
    belongs to the slot / the fall-through, and inserting the target there would run
    it as the slot (seen on RTE with an unfetched slot).
*/
wire            br_spec = (br_mode_q == 2'd1 ||
                           (br_mode_q == 2'd2 &&  r_t) ||
                           (br_mode_q == 2'd3 && !r_t)) && (!idex.branch_delayed || (ifid.valid && !ifid.pred));

wire            ex_dsp       = idex.mac_cmd == MAC_MULL    || idex.mac_cmd == MAC_MULS_W  || idex.mac_cmd == MAC_MULU_W  ||
                               idex.mac_cmd == MAC_DMULS_L || idex.mac_cmd == MAC_DMULU_L || idex.mac_cmd == MAC_ACCUM_L ||
                               idex.mac_cmd == MAC_ACCUM_W;
wire            ex_fault_dec = idex.fetch_fault || idex.illegal || (idex.privileged && !ex_md_view);

always_comb begin
    //Build one registered EX result; fault handling below removes every side effect.
    ex_result = '0;
    ex_result.valid         = idex.valid;
    ex_result.pc            = idex.pc;
    ex_result.inst          = idex.inst;
    ex_result.arith         = idex.fpu_op == FOP_ARITH;     //(no fault: below)
    ex_result.fpu_fra       = idex.fpu_fra;
    ex_result.fpu_opc       = idex.fpu_opc;
    //When it leaves MA (ma_cpl_now). A fault leaves at once whatever these say
    ex_result.cp_dsp        = ex_dsp;
    ex_result.cp_ld         = idex.mem_op == MEM_LOAD;
    ex_result.cp_now        = idex.mem_op != MEM_RMW && (ex_dsp ? idex.mem_op != MEM_MAC : idex.fpu_op != FOP_ARITH &&
                                                         (idex.mem_op == MEM_NONE || idex.mem_op == MEM_STORE));
    ex_result.cp_tst        = idex.mem_op == MEM_RMW && idex.byte_op == BYTE_TST;
    ex_result.cp_snd        = (idex.mem_op == MEM_RMW && idex.byte_op != BYTE_TST) || idex.mem_op == MEM_MAC;
    ex_result.cp_rsp        = idex.mem_op != MEM_RMW && !ex_dsp && idex.mem_op != MEM_NONE && idex.mem_op != MEM_STORE;
    ex_result.cf_cmp        = fpu_is_fcmp(idex.inst);
    ex_result.cf_div        = idex.inst[3:0] == 4'h3 || (idex.inst[3:0] == 4'hD && idex.inst[7:5] == 3'b011);
    ex_result.cf_vec        = idex.inst[3:0] == 4'hD && idex.inst[7:5] == 3'b111;
    ex_result.cf_dbl        = idex.inst[3:0] <= 4'h2 || idex.inst[3:1] == 3'b010 ||
                              (idex.inst[3:0] == 4'hD && idex.inst[7:5] == 3'b001);
    ex_result.cf_bg         = !fpu_is_fcmp(idex.inst) && (!idex.fpu_dst[5] || idex.fpu_dst[4]);
    ex_result.cf_dcf        = ex_dcf;
    ex_result.mv_c          = idex.inst[3:0] == 4'hC;
    ex_result.mv_p          = idex.inst[7:5] == 3'b010;
    ex_result.mv_f          = ex_mv && !ex_fault_dec ? ex_mv_f : 2'b00;
    ex_result.mv_d          = ex_mv && !ex_fault_dec ? ex_mv_d : 2'b00;
    ex_result.delay_slot    = idex.delay_slot;
    ex_result.gpr0_we       = idex.gpr0_we;
    ex_result.gpr0_dst      = idex.gpr0_dst;
    ex_result.gpr0_data     = ex_gpr0;
    ex_result.gpr1_we       = idex.gpr1_we;
    ex_result.gpr1_dst      = idex.gpr1_dst;
    ex_result.gpr1_data     = idex.mem_op == MEM_MAC ? address_update_second : idex.fold ? fold_value : address_update;
    ex_result.fold          = idex.fold;
    ex_result.finst         = idex.finst;
    ex_result.mem_op        = idex.mem_op;
    ex_result.dbr           = idex.branch_delayed ||    //interrupt-defer marker (pair atomicity)
                              idex.fpu_first;           //SH-4 port: also the first half of a pair FMOV
    ex_result.fpu_first     = idex.fpu_first;
    ex_result.fschg         = idex.fschg;
    ex_result.fv_m          = idex.inst[3] ? idex.inst[9:8] : idex.inst[7:6];  //FIPR (..1101): FVm; FCMP (..010x): FRm's
    ex_result.nd_taken      = idex.branch_op != BR_NONE && !idex.branch_delayed &&
                              branch_taken;         //commit successor = redirect target
    ex_result.pair_taken    = idex.pair_taken;      //taken-pair slot marker (see arch_next_pc)
    ex_result.mem_size      = idex.mem_size;
    ex_result.load_signed   = idex.load_signed;
    ex_result.byte_op       = idex.byte_op;
    ex_result.mem_addr      = effective_addr;
    ex_result.mem_addr_second = effective_addr_second;
    ex_result.store_wdata   = aligned_store_data;
    ex_result.store_wstrb   = store_strobe;
    ex_result.mac_cmd       = idex.mac_cmd;
    ex_result.mac_a         = ex_a; //multiplicand for MUL; load data for LDS to MACH/MACL
    ex_result.mac_b         = idex.addr_op == ADDR_GBR_INDEX ? ex_store : ex_b; //RMW immediate
    ex_result.mac_saturate  = ex_s;
    ex_result.pr_we         = idex.pr_we || idex.pr_link;
    ex_result.pr_data       = idex.pr_link ? idex.pc + 32'd4 : ex_a;   //(LDS Rm,PR: the operand itself)
    ex_result.ctrl_dst      = idex.ctrl_dst;
    ex_result.t_we          = alu_t_we;
    ex_result.t_data        = ar_late ? arith_t_value : t_ex;
    ex_result.s_we          = idex.s_write_decode;
    ex_result.s_data        = idex.s_decode_value;
    ex_result.mq_we         = div_mq_we;
    ex_result.mq_data       = div_mq_data;
    ex_result.fpu_op        = idex.fpu_op;     //SH-4 port; data rides gpr0_data (EX's result / load)
    ex_result.fpu_dst       = idex.fpu_dst;
    ex_result.fpu_wm        = fpu_wmask(idex.fpu_op, idex.fpu_dst);
    //What it will make ID wait for (hz_ma): read without a fault only
    ex_result.hz_sr         = idex.ctrl_dst == CTRL_SR;
    ex_result.hz_ctl        = idex.ctrl_dst != CTRL_NONE && idex.ctrl_dst != CTRL_SR;
    ex_result.hz_pr         = idex.pr_we && idex.mem_op == MEM_LOAD;   //(a pr_link makes no access)
    ex_result.hz_mac        = idex.mac_cmd != MAC_NONE;
    ex_result.hz_cmp        = idex.fpu_op == FOP_ARITH && fpu_is_fcmp(idex.inst);
    ex_result.hz_rmw        = idex.mem_op == MEM_RMW;
    ex_result.hz_fsr        = idex.hz_fsr;
    ex_result.hz_fld        = idex.fpu_op == FOP_DATA && !idex.fpu_dst[5];
    ex_result.hz_fwb        = ((idex.fpu_op == FOP_DATA || idex.fpu_op == FOP_INT) && !idex.fpu_dst[5]) ||
                              (idex.fpu_op == FOP_DATA && idex.fpu_dst == FPU_DST_FPUL);
    ex_result.event_trapa   = idex.event_trapa;
    ex_result.event_rte     = idex.event_rte;
    ex_result.event_sleep   = idex.event_sleep;
    ex_result.event_ldtlb   = idex.event_ldtlb;
    // Address-error events need read/write and faulting address metadata.
    ex_result.fault_write   = idex.mem_op == MEM_STORE;
    ex_result.fault_addr    = idex.mem_op == MEM_NONE ? idex.pc : effective_addr;

    //Fault priority follows pipeline age: fetch, decode legality, privilege, address.
    if(idex.fetch_fault) begin
        ex_result.fault       = 1'b1;
        ex_result.fault_cause = EXC_IFETCH;
        ex_result.fault_write = 1'b0;
        ex_result.fault_addr  = idex.pc;
    end
    else if(idex.illegal) begin
        ex_result.fault       = 1'b1;
        ex_result.fault_cause = EXC_ILLEGAL;
        ex_result.fault_write = 1'b0;
        ex_result.fault_addr  = idex.pc;
    end
    else if(idex.privileged && !ex_md_view) begin
        ex_result.fault       = 1'b1;
        ex_result.fault_cause = EXC_PRIVILEGE;
        ex_result.fault_write = 1'b0;
        ex_result.fault_addr  = idex.pc;
    end
    else if(address_error) begin
        ex_result.fault       = 1'b1;
        ex_result.fault_cause = EXC_ADDRESS;
    end

    //A faulting instruction may report metadata but cannot change architectural state.
    //An address error comes last (off the forwarded operands, 2026-12-26): what no access has (T, S, M and Q from EX, an
    //FPU operation, FSCHG) is cleared by the other faults alone.
    if(ex_fault_dec) begin
        ex_result.t_we       = 1'b0;
        ex_result.s_we       = 1'b0;
        ex_result.mq_we      = 2'b00;
        ex_result.arith      = 1'b0;
        ex_result.fschg      = 1'b0;
    end
    //(these two whatever the fault)
    ex_result.hz_rte = idex.event_rte;
    ex_result.hz_tsm = ex_result.t_we || ex_result.s_we || |ex_result.mq_we;
    if(ex_result.fault) begin
        ex_result.cp_ld      = 1'b0;
        ex_result.gpr0_we    = 1'b0;
        ex_result.gpr1_we    = 1'b0;
        ex_result.mem_op     = MEM_NONE;
        ex_result.mac_cmd    = MAC_NONE;
        ex_result.pr_we      = 1'b0;
        ex_result.ctrl_dst   = CTRL_NONE;
        ex_result.fpu_op     = FOP_NONE;
    end
end
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && idex.valid && ex_result.fault &&
                           (ex_result.t_we || ex_result.s_we || ex_result.mq_we != 2'b00 || ex_result.arith || ex_result.fschg))
    $fatal(1, "a faulting packet keeps a side effect, inst %04x", idex.inst);
// synthesis translate_on



///////////////////////////////////////////////////////////
//////  Memory Access
////

/*
    EX issues the primary ordered request before EX/MA captures context.
    MA waits for the matching completion response.
    The response contains the aligned 32-bit word surrounding the byte address.
    Byte/word selection and sign extension follow manual section 2.2,
    p.25. Stores also wait for acknowledgement before retirement.
*/

logic   [31:0]  memory_read_addr;
logic   [31:0]  load_hit,     load_miss;      //per-source aligned/extended load word

//DUAL ALIGNER: lane-select + sign-extend computed ONCE PER SOURCE (the cache hit word and
//the early registered miss word), and the hit select re-applied at the END. Every aligner
//select (address low bits, size) is an early registered field. Boolean-identical: the aligner is
//pure per-bit muxing, so align(hit ? A : B) == hit ? align(A) : align(B).
//2026-12-26: the low byte is one of the word's four (a longword's own, a halfword's low one), the sign one of their four
//top bits, by two bits each made here; a halfword or a byte is always sign-extended (p.25). A load reads at
//exma.mem_addr alone: MAC's second address has its own aligner below.
wire            ld_byte   = exma.mem_size == SIZE_BYTE;
wire            ld_word   = exma.mem_size == SIZE_WORD;
wire            ld_hw_hi  = BIG_ENDIAN ^ exma.mem_addr[1];                     //the halfword in bits 31:16
wire    [1:0]   ld_lane   = ld_byte ? exma.mem_addr[1:0] ^ {2{BIG_ENDIAN}} : {ld_word && ld_hw_hi, 1'b0};
wire    [1:0]   ld_slane  = {ld_hw_hi, ld_byte ? ld_lane[0] : 1'b1};
function automatic logic pick_lane(input logic [3:0] b, input logic [1:0] l);
    case(l)
        2'd0:    pick_lane = b[0];
        2'd1:    pick_lane = b[1];
        2'd2:    pick_lane = b[2];
        default: pick_lane = b[3];
    endcase
endfunction
function automatic logic [31:0] ld_align(input logic [31:0] w, input logic [1:0] lane, input logic [1:0] slane,
                                         input logic is_b, input logic is_w);
    logic sgn;
    begin
        sgn = pick_lane({w[31], w[23], w[15], w[7]}, slane);
        for(int i = 0; i < 8; i++) ld_align[i] = pick_lane({w[24+i], w[16+i], w[8+i], w[i]}, lane);
        ld_align[15:8]  = is_b ? {8{sgn}} : lane[1] ? w[31:24] : w[15:8];
        ld_align[31:16] = (is_b || is_w) ? {16{sgn}} : w[31:16];
    end
endfunction

always_comb begin
    memory_read_addr = exma.mem_op == MEM_MAC && ma_second_access ?
                       exma.mem_addr_second : exma.mem_addr;
    load_hit  = ld_align(L_BUS.rsp_rdata_hit,  ld_lane, ld_slane, ld_byte, ld_word);
    load_miss = ld_align(L_BUS.rsp_rdata_miss, ld_lane, ld_slane, ld_byte, ld_word);
end

//MAC.W/MAC.L's operand: a halfword (always signed) or a longword, at the first address or the second.
wire            mac_w     = exma.mem_size == SIZE_WORD;
wire            mac_hw_hi = mac_w && (BIG_ENDIAN ^ (ma_second_access ? exma.mem_addr_second[1] : exma.mem_addr[1]));
function automatic logic [31:0] mac_align(input logic [31:0] w, input logic hi, input logic is_w);
    mac_align = {is_w ? {16{hi ? w[31] : w[15]}} : w[31:16], hi ? w[31:16] : w[15:0]};
endfunction
wire    [31:0]  mac_hit   = mac_align(L_BUS.rsp_rdata_hit,  mac_hw_hi, mac_w);
wire    [31:0]  mac_miss  = mac_align(L_BUS.rsp_rdata_miss, mac_hw_hi, mac_w);
wire    [31:0]  mac_load_value = L_BUS.rsp_hit_d ? mac_hit : mac_miss;
//the multiplier's operand but for the cache's word, which the hit picks at the register (mac_operand_b); kept, so it does
(* keep *) wire [31:0] mac_b_early = exma.mem_op == MEM_MAC ? mac_miss : exma.mac_b;

// synthesis translate_off
//the aligners against the manual's words (section 2.2)
wire    [31:0]  ref_ldw = L_BUS.rsp_hit_d ? L_BUS.rsp_rdata_hit : L_BUS.rsp_rdata_miss;
wire    [31:0]  ref_ldr = BIG_ENDIAN ? ref_ldw << {memory_read_addr[1:0], 3'd0}      //the addressed byte at the top
                                     : {ref_ldw[7:0], ref_ldw[15:8], ref_ldw[23:16], ref_ldw[31:24]} << {memory_read_addr[1:0], 3'd0};
wire    [15:0]  ref_ldh = BIG_ENDIAN ? ref_ldr[31:16] : {ref_ldr[23:16], ref_ldr[31:24]};
wire    [31:0]  ref_ldv = exma.mem_size == SIZE_BYTE ? {{24{ref_ldr[31]}}, ref_ldr[31:24]} :
                          exma.mem_size == SIZE_WORD ? {{16{ref_ldh[15]}}, ref_ldh} : ref_ldw;
always_ff @(posedge i_CLK) if(i_RST_n && cen && exma.valid && !exma.fault && L_BUS.rsp_valid) begin
    if(exma.mem_op == MEM_LOAD && (!exma.load_signed || (L_BUS.rsp_hit_d ? load_hit : load_miss) !== ref_ldv))
        $fatal(1, "load value %08x of %08x at %0d, size %0d", ref_ldv, ref_ldw, exma.mem_addr[1:0], exma.mem_size);
    if(exma.mem_op == MEM_MAC && (!exma.load_signed || exma.mem_size == SIZE_BYTE || mac_load_value !== ref_ldv ||
                                  mac_operand_b !== ref_ldv))
        $fatal(1, "MAC operand %08x of %08x, size %0d", ref_ldv, ref_ldw, exma.mem_size);
    if(exma.mem_op == MEM_RMW && !ma_second_access && ma_capture_value !== {24'd0, ref_ldr[31:24]})
        $fatal(1, "RMW byte %02x of %08x at %0d, size %0d", ma_capture_value, ref_ldw, exma.mem_addr[1:0], exma.mem_size);
end
// synthesis translate_on

//MA sequencer: owns the second-access phase and builds the one D request. The
//first access of every memory op is the EX primary (ex_req); the sequencer issues
//the MAC second read or the RMW write. EX and second access are mutually
//exclusive, so the request is a parallel phase-select, not a priority overlay.
//Kill-product duplicate for the MA cluster (see wb_kill_issue).
(* keep *) wire wb_kill_ma = wb_valid && mawb.fault;
assign  ma_flush         = i_REDIRECT_VALID || wb_kill_ma;
assign  ma_active        = exma.valid && !exma.fault && !fault_hold && !wb_kill_ma;
assign  ma_capture_value = exma.mem_op == MEM_MAC ? mac_load_value :
                           {24'd0, L_BUS.rsp_hit_d ? load_hit[7:0] : load_miss[7:0]};     //a byte RMW's

ma_seq #(.BIG_ENDIAN(BIG_ENDIAN)) u_ma_seq (
    .i_CLK          (i_CLK                ),
    .i_RST_n        (i_RST_n              ),
    .i_CEN          (cen                  ),
    .i_ADVANCE      (exma_allow           ),
    .i_FLUSH        (ma_flush             ),
    .i_EX_REQ       (ex_req               ),
    .i_EX_VALID     (early_d_req_valid    ),
    .i_EX_VALID_E   (early_d_req_base     ),
    .i_EX_READY     (ex_d_ready           ),
    .i_MA_BUSY      (exma.valid           ),
    .i_MA_COMPLETE  (ma_complete          ),
    .o_EX_ACCEPT    (ex_data_req_accept   ),
    .i_MA_ACTIVE    (ma_active            ),
    .i_MA_OP        (exma.mem_op          ),
    .i_MA_BYTE_OP   (exma.byte_op         ),
    .i_MA_SIZE      (exma.mem_size        ),
    .i_MA_ADDR      (exma.mem_addr        ),
    .i_MA_ADDR2     (exma.mem_addr_second ),
    .i_MA_IMM       (exma.mac_b[7:0]      ),
    .i_MA_CAPTURE   (ma_capture_value     ),
    .i_REQ_READY    (L_BUS.req_ready && !i_DBG_HOLD_D),  //D ready whenever a D request is up (l_is_data)
    .i_RSP_VALID    (d_rsp_valid          ),
    .i_RSP_FAULT    (d_rsp_fault          ),
    .o_REQ          (early_bus_d_req      ),
    .o_SECOND       (ma_second_access     ),
    .o_REQ_SENT     (data_req_sent        ),
    .o_FIRST_VALUE  (ma_first_value       )
);

assign  ex_d_ready = L_BUS.req_ready && !i_DBG_HOLD_D;   //(ma_seq's ex_accept without its valid)

///////////////////////////////////////////////////////////
//////  Handshake Tail (scalar; the dual-CEN 4-rail machinery is deleted)
////

//AGU base-shadow hold-load, early factors (see the agu_base_q capture): a held MA
//MAC / byte-RMW (not TAS) packet reloads the base with its 2nd-access address.
wire            agu_hold_base = exma.valid && !exma.fault &&
                                (exma.mem_op == MEM_MAC ||
                                 (exma.mem_op == MEM_RMW && exma.byte_op != BYTE_TST));

//WB-recognized fault this edge - kills younger packets (see the fault block).
//keep: identical product to wb_fault_pending/wb_kill_* - blocks the merge so the fetch
//cluster owns a local copy (fit4: one merged node, 1060 loads, whole-pipe centroid).
(* keep *) wire wb_fault_kill = wb_valid && mawb.fault;

//IF/ID + fetch-slot capture compositions. Each is the register's whole CE (or data
//select) with every term folded in - external redirect, WB fault kill, branch clear,
//drop/pending flags - priorities preserved exactly from the pre-rail procedural code:
//redirect > WB fault kill > branch clear > response insert > issue clear (ifid);
//fault > accept > branch redirect (fetch_drop, last-write-wins order).
//Insert leg gated on !pair_ready: the held sibling is OLDER than any waiting response,
//so it must reach IF/ID first (the response holds loss-free in the cache meanwhile).
//The drop/redirect consume legs stay pair-blind.
//A tagged target response is held until its branch redirects (tgt_open, or the redirect
//edge itself); after that it inserts under the normal IF/ID-free rule.
//The fetch side's advance picks (2026-12-26). Whether ID issues and EX advances (adv_go, the operand cache's hit)
//went one after the other through the consume, the response's ready, its accept, the fetch and each register's own
//terms. Here all of that is made twice, for adv_go = 1 (_1) and 0 (_0), and adv_go picks at the end of each net and
//in the register's gate. (EARLY_TGT = 0: br_spec and tgt_pend are 0 and left out.) Checked against the originals below.
wire            fkill      = i_REDIRECT_VALID || wb_fault_kill;
wire            cons_1     = id_go1 && !id_split_first;
//A redirect or a fault (fkill, late too: the interrupt's accept) overrides the rest in each register, in front of
//adv_go's pick alone: take_1 and take_0, the accept as it is without a redirect, are read with none.
wire            rdy_1e     = fetch_drop || ((!ifid.valid || cons_1) && !pair_ready) || red1;
wire            rdy_0e     = fetch_drop || (!ifid.valid && !pair_ready) || pt_fire;
wire            take_1     = fetch_pending && i_rsp_valid && rdy_1e;
wire            take_0     = fetch_pending && i_rsp_valid && rdy_0e;
(* keep *) wire rdy_1      = fetch_pending && (rdy_1e || i_REDIRECT_VALID);
(* keep *) wire rdy_0      = fetch_pending && (rdy_0e || i_REDIRECT_VALID);
assign  i_rsp_ready = adv_go ? rdy_1 : rdy_0;
assign  if_accept   = i_rsp_valid && (adv_go ? rdy_1 : rdy_0);

//Prediction, fetch side. bp_byp: the outstanding response delivers F first, so a fetch fired as it is accepted goes
//to the target (registers only: such a fetch fires only with the accept). An early target of the branch in EX
//(br_spec) comes first and, the instructions behind that branch being most likely the wrong path, nothing is
//predicted while it is up.
wire            bp_byp    = fetch_pending && !fetch_drop && bq_first;
//Dual issue: F is the second half of the outstanding (paired) fetch - the predicted target is asked for in the pair's
//own clock too (it waits in the cache while the slot serves the sibling; with a fold it goes straight in).
wire            bp_byp2   = fetch_pending && !fetch_drop && bq_second && !arm_v;
wire            bp_sel    = arm_v || bp_byp || bp_byp2;
wire    [31:0]  bp_tgt    = {arm_v ? arm_tgt : bq_tgt, 1'b0};
//FETCH AHEAD (2026-12-19, step 0 of dual issue): the response to an even sequential fetch brings a pair, and the
//slot serves the sibling next clock; the fetch fired in that clock now asks for the NEXT longword (sibling + 2)
//instead of waiting a clock, so the front end can deliver two instructions a clock (a waiting response holds in
//the cache while the slot is full, see i_rsp_ready). ahead_ok is from registers only: the outstanding fetch is
//even, sequential (not dropped, not an early target), with no prediction attached (bq_first/bq_second, arm_v).
`ifdef AW_NO_FETCH_AHEAD
localparam bit  FETCH_AHEAD    = 1'b0;   //(bench A/B builds)
`else
localparam bit  FETCH_AHEAD    = 1'b1;
`endif
wire            ahead_ok       = FETCH_AHEAD && fetch_pending && !fetch_drop && !tgt_pend && !fpp_1 &&
                                 !bq_first && !bq_second && !arm_v;
//The address a fetch fired now has (br_spec aside): a predicted target; fetch_pc + 2 for a fetch ahead (past the
//sibling); or fetch_pc. fetch_pc + 2 is a register too, not a sum before the branch table's read: a fetch ahead needs a
//live fetch outstanding, so fpc_s is 2 (it fired at the last edge: fpc_f2) or 0 (it waits: fpc_a, taken then), never 1
//(a pair taken, nothing fired) or 3 (a redirect: the fetch outstanding is dropped).
wire            key_f2    = ahead_ok && fpc_s[1];
wire            key_s0    = ahead_ok || fpc_s[0];
wire    [31:0]  key_seq   = fpc_s[1] ? (key_s0 ? fpc_t : fpc_f) : (key_s0 ? fpc_a : fpc_h);
wire    [31:0]  bp_key    = bp_sel ? bp_tgt : key_f2 ? fpc_f2 : key_seq;
// synthesis translate_off
initial if(EARLY_TGT) $fatal(1, "EARLY_TGT = 1 is not kept up (2026-12-25): fetch_pc, src_b's immediate and the AGU's base");
logic   [31:0]  fetch_pc_ref;      //fetch_pc as one register with its enable and its selects
always @(posedge i_CLK) if(!i_RST_n) fetch_pc_ref <= RESET_PC; else if(cen) begin
    if(fetch_pc !== fetch_pc_ref) $fatal(1, "fetch_pc %08x for %08x, s %b", fetch_pc, fetch_pc_ref, fpc_s);
    if(fetch_pending && fpp_1 !== fetch_pending_pc[1]) $fatal(1, "fpp_1");
    if(i_REDIRECT_VALID)              fetch_pc_ref <= i_REDIRECT_PC;
    else if(pt_fire)                  fetch_pc_ref <= pt_tgt;
    else if(redir_eff)                fetch_pc_ref <= redir_target;
    else if(i_req_fire && !bp_bogus)  fetch_pc_ref <= (bp_sel ? bp_tgt : fetch_pc_ref) + (ahead_ok && !bp_sel ? 32'd4 : 32'd2);
    else if(pair_take)                fetch_pc_ref <= fetch_pc_ref + 32'd2;
end
always @(posedge i_CLK) if(cen && i_RST_n && !bp_sel) begin
    if(bp_key !== (ahead_ok ? fetch_pc + 32'd2 : fetch_pc))
        $fatal(1, "fetch key %08x: fetch_pc %08x ahead %b s %b", bp_key, fetch_pc, ahead_ok, fpc_s);
end
// synthesis translate_on
wire            bt_hit    = BPRED && bt_meta_q[10] && (bt_meta_q[7:0] == bp_key[17:10]);

//A usable pair rides the live fetch response: the same-edge request fire MUST be
//suppressed - fetch_pc is the sibling's own PC, which the pair slot satisfies.
//Kill-gated only (NOT insert-gated: an unconsumed paired response keeps suppressing);
//under a redirect the fire is the TARGET fetch and proceeds (drop_d marks wrong-path).
wire            rsp_pair_ok = i_rsp_valid && L_IBUS.rsp_pair && !i_rsp_fault &&
                              fetch_pending && !fetch_drop &&
                              !i_REDIRECT_VALID && !(redir_eff && !tgt_pend) && !wb_fault_kill;

//Pipelined fetch "want to issue". A wrong-path fetch is marked via fetch_drop and its
//line fill aborted (o_I_SQUASH).
//rsp_pair_ok never holds a fetch back with the fetch ahead on: a pair answers an even fetch, which has an entry of its
//own (bp_byp, bp_byp2) or is ahead_ok; arm_v is not up with a fetch outstanding. (Checked below, i_raw_ref.)
wire            pair_hold  = !FETCH_AHEAD && L_IBUS.rsp_pair && !i_rsp_fault && !fetch_drop && !(bp_byp || bp_byp2);
wire            raw_1e     = !fault_hold && (!fetch_pending || (take_1 && !(pair_hold && !red1)));      //(without fkill, as take_1)
wire            raw_0e     = !fault_hold && (!fetch_pending || (take_0 && !(pair_hold && !pt_fire)));
(* keep *) wire raw_1      = raw_1e && !fkill;
(* keep *) wire raw_0      = raw_0e && !fkill;
assign  early_i_req_raw_valid = adv_go ? raw_1 : raw_0;
//SH-4 port: on its own bus a fetch fires whatever the data side does, except an early branch target, which needs the
//AGU a data access has (with HS3's one bus, lbus_merge's ready carries HS3's !l_is_data).
wire            i_req_agu   = br_spec && l_is_data;
assign  i_req_fire  = early_i_req_raw_valid && !i_req_agu && L_IBUS.req_ready;

wire            ifid_clr  = redir_eff;
//A tagged (early-target) response is INSERTED at its branch's redirect edge instead of
//being cleared with the wrong path: the clear applies only to untagged fetches.
wire            ifid_clr_u = ifid_clr && !tgt_pend;   //clear that also blocks the insert
wire            ifid_ld   = !i_REDIRECT_VALID && !wb_fault_kill && !ifid_clr_u &&
                            if_accept && !fetch_drop;               //response insert into IF/ID
//(its data-cluster CE copy, ifid_ld_dat, and the hz_*_id flops' ifid_ld_hz: late selects, see the advance rails)

//Pair slot events. Capture = the response inserts into IF/ID this edge AND pairs
//(ifid_ld already folds every kill term); at that edge fetch_pc == the sibling's PC
//(it only advances on fire/capture, and any redirect in between killed the capture).
//Serve = IF/ID can take the held sibling (kill terms mirror ifid_ld; exclusive with
//ifid_ld by the i_rsp_ready gate above).
//F delivered first (a delayed branch or a faulted fetch is never F: a fetch already fired to the target is then
//dropped, bp_bogus, and the stream goes on as it was).
wire            bp_p1_bad = pd_fetch.is_dbr || i_rsp_fault;
wire            bp_p1_ok  = bq_first && !br_spec && !bp_p1_bad;
wire            bp_bogus  = i_req_fire && !br_spec && !arm_v && ((bp_byp && bp_p1_bad) ||
                            (bp_byp2 && (pd_fetch_sib.is_dbr || i_rsp_fault || !L_IBUS.rsp_pair)));   //F turned out no F
`ifdef AW_FOLD
localparam bit  FOLD = 1'b1;
`else
localparam bit  FOLD = 1'b0;   //2026-12-20: the fold is off (no board-visible gain for its room); the fetch ahead and
                               //the 115.7 fetch chain fixes stay
`endif
//The response folds its sibling (see "DUAL ISSUE, FOLD"): no prediction attached to either half, not a slot.
wire            fold_rsp     = FOLD && L_IBUS.rsp_pair && !i_rsp_fault && !bq_first && (!bq_second || fold_dbr(i_rsp_inst)) &&
                               !fold_last_dbr &&
                               fold_pair(i_rsp_inst, i_rsp_sib, pd_fetch);
wire            pair_take    = ifid_ld && L_IBUS.rsp_pair && !bp_p1_ok;    //the sibling is taken (slot or fold)
wire            pair_capture = pair_take && !fold_rsp;                     //... into the pair slot
wire            bp_p2_any = bq_second && !br_spec && pair_take && !pd_fetch_sib.is_dbr;      //... in the slot or folded
wire            pair_serve   = pair_ready && !i_REDIRECT_VALID && !wb_fault_kill && !ifid_clr &&
                               (!ifid.valid || id_consume);
wire            ifid_zero = i_REDIRECT_VALID || wb_fault_kill ||
                            (ifid_clr && !split_keep && !(tgt_pend && if_accept)) ||
                            (id_consume && !ifid_ld && !pair_serve);  //every '0 load of the IF/ID packet
//fetch_pc's next value (fpc_s, see its declaration): an EX branch's target at its redirect, unless an exception or a
//corrected target redirects; past a fetch that fired (past its sibling too for a fetch ahead, which asked for the
//sibling's successor: true next = its own sibling); past the sibling when a pair is taken; or as it was.
//(EARLY_TGT = 1 is not kept up here: a tagged target needed fetch_pc to stay on the target.)
wire            tgt_fire  = i_req_fire && br_spec;   //this edge's request is the EX branch's target (EARLY_TGT)
wire            fpc_go    = i_req_fire && !bp_bogus;
wire            fpc_red   = i_REDIRECT_VALID || pt_fire;                 //(registers)
wire            fpc_br    = redir_eff && !fpc_red;
wire    [1:0]   fpc_s_nx  = {fpc_red || redir_eff || fpc_go, fpc_br || (pair_take && !fpc_red && !fpc_go)};
wire    [31:0]  fpc_f_nx  = i_REDIRECT_VALID ? i_REDIRECT_PC : pt_fire ? pt_tgt :
                            bp_key + 32'd2;
//An early target fired for the branch in EX while a predicted target was still to be asked for: the prediction
//is dropped whole (flags and all), so the stream behind F is the sequential one again.
wire            bp_cancel = tgt_fire && arm_v;
wire            fp_ce     = i_req_fire || if_accept;                //fetch_pending capture
//Stale-T guard: a byte-RMW evaluate slot (TAS/TST in MA) is the one window where the
//running r_t the early fire used can differ from ex_t; a tagged fetch of a T-conditional
//branch STILL IN EX (idex.br_mode[1]) that crossed it is dropped and the branch takes the
//late path. Cheap over-approximation: any 2nd access. Never after the redirect - fetch_pc
//already lags past the target then, so the pending fetch is the only copy of it.
wire            tgt_kill  = ma_second_access && tgt_pend && idex.br_mode[1] &&
                            fetch_pending && !if_accept;

//The registers' next values, both ways (see "The fetch side's advance picks").
wire            bogus_c    = !arm_v && ((bp_byp && bp_p1_bad) ||
                                        (bp_byp2 && (pd_fetch_sib.is_dbr || i_rsp_fault || !L_IBUS.rsp_pair)));  //bp_bogus at a fire
wire            arm_c      = bp_p1_ok || (bq_second && L_IBUS.rsp_pair && !pd_fetch_sib.is_dbr);    //F comes with this response
wire            cap_c      = L_IBUS.rsp_pair && !bp_p1_ok && !fold_rsp;                             //pair_capture at an insert
logic   [1:0]   nx_free, nx_pend, nx_drop, nx_arm_s, nx_arm_v, nx_pair_s, nx_valid;
genvar g_fp;
generate for(g_fp = 0; g_fp < 2; g_fp = g_fp + 1) begin : g_fetch_pick
    wire cons  = (g_fp == 1) ? cons_1 : 1'b0;
    wire keep  = (g_fp == 1) ? id_go1 && id_split_first : 1'b0;
    wire red   = (g_fp == 1) ? red1 : pt_fire;
    //(all of these with fkill down)
    wire acc   = (g_fp == 1) ? take_1 : take_0;
    wire fire  = ((g_fp == 1) ? raw_1e : raw_0e) && L_IBUS.req_ready;
    wire ins   = acc && !fetch_drop && !red;                      //ifid_ld
    wire serve = pair_ready && !red && (!ifid.valid || cons);     //pair_serve
    wire drop  = acc ? fire && (red || bogus_c) : red ? fetch_pending || fire : fetch_drop;
    wire arm   = ins && !fire && arm_c;
    assign nx_free[g_fp]   = !fetch_pending || acc || (i_rsp_valid && i_REDIRECT_VALID);
    assign nx_pend[g_fp]   = i_REDIRECT_VALID ? fetch_pending && !i_rsp_valid :
                             (fire && !wb_fault_kill) || (fetch_pending && !acc);
    assign nx_drop[g_fp]   = i_REDIRECT_VALID ? fetch_pending && !i_rsp_valid :
                             wb_fault_kill    ? fetch_pending : drop;
    assign nx_arm_s[g_fp]  = !fkill && arm;
    assign nx_arm_v[g_fp]  = !fkill && (arm || (arm_v && !fire && !red));
    assign nx_pair_s[g_fp] = !fkill && ins && cap_c;
    assign nx_valid[g_fp]  = !fkill && (red ? keep : ins || serve || (ifid.valid && !cons));
end endgenerate
wire            fetch_free       = nx_free[adv_go];      //none outstanding, or it is answered: a fetch may fire
wire            fetch_pending_nx = nx_pend[adv_go];
wire            fetch_drop_nx    = nx_drop[adv_go];
wire            arm_s_nx         = nx_arm_s[adv_go];
wire            arm_v_nx         = nx_arm_v[adv_go];
wire            pair_s_nx        = nx_pair_s[adv_go];
wire            ifid_valid_nx    = nx_valid[adv_go];
//With split_q EX holds the first half or nothing: no branch redirects, and only the second half's issue empties IF/ID.
(* keep *) wire split_1          = !fkill && (id_go1 ? id_split_first : split_q);
(* keep *) wire split_0          = !fkill && split_q;
assign          split_q_nx       = adv_go ? split_1 : split_0;
//fetch_drop's enable and next value as they were, for the check of the picks alone (below; synthesis drops them)
wire            drop_ce   = i_REDIRECT_VALID || wb_fault_kill || redir_eff || if_accept || tgt_kill;

//accept arm: a request FIRED at a branch-redirect edge still carries the old fetch_pc
//(the target loads at this edge) - mark it dropped, else its response inserts as if it
//were the branch target and a wrong-path instruction RETIRES (found by the cacheable
//squash sweep: the +3-ahead slot leaked on every full-speed taken branch). A request
//fired WITH the target (tgt_fire) and a pending tagged target are kept.
wire    drop_d    = i_REDIRECT_VALID ? (if_accept ? 1'b0 : fetch_pending) :
                    wb_fault_kill    ? fetch_pending :
                    tgt_kill         ? 1'b1 :
                    if_accept        ? ((redir_eff && !tgt_pend && i_req_fire && !br_spec) || bp_bogus) :
                                       (!tgt_pend && (fetch_pending ||
                                                      (i_req_fire && !br_spec)));   //fetch_drop next value
//agu_base_q source: MA's 2nd-access address, until its request is taken. (2026-12-26: it was until ma_complete, the
//operand cache's hit; a MAC or byte RMW completes only after that request, but for a fault, which kills what follows.
//EX is empty meanwhile, so idex_allow is up and alone enables the capture.)
wire    agu_hold_sel = agu_hold_base && !(ma_second_access && data_req_sent);
//(A delayed branch waiting in EX for its slot makes no request and does not read the base: that wait, which carries ID's
//hazards, is left out, 2026-12-26.)
(* keep *) wire agu_b0 = !idex.valid || !early_d_req_wait;
wire    agu_ce    = (al_a0 || (al_a1 && d_rsp_valid)) && (agu_b0 || (al_b1 && L_BUS.req_ready));
// synthesis translate_off
always @(posedge i_CLK) if(cen && i_RST_n && agu_hold_base && !idex_allow) $fatal(1, "the held address is not loaded");
// synthesis translate_on

//GPR NEXT-cycle read addresses (declared at the GPR file section). Bank select: the one
//writer that can change the active bank without a pipeline redirect is a retiring
//LDC ...,SR (RTE and exception entry both redirect, flushing IF/ID); its new bank bits
//must address the read captured at its own commit edge, one cycle before i_SR shows them.
wire            sr_wr_wb  = wb_valid && !i_REDIRECT_VALID && !mawb.fault &&
                            mawb.ctrl_dst == CTRL_SR;

//An RTE restores SR from SSR with NO external redirect (its PC redirect is
//internal, and the serialized target WAITS live in IF/ID), so the mirror must
//snoop the restore like the LDC arm - found by the RB-flip SR-race sweep and the
//random-interrupt oracle (an RTE back into the OTHER bank read the target's
//operands from the handler bank). TWO phases are needed: the WB-cycle arm
//(rte_wr_wb) gives the one-cycle LOOKAHEAD the read-address capture needs - the
//serialized target can issue on the cycle right after the pulse, and its GPR
//BRAM read is addressed AT the pulse edge; the pulse arm (o_RTE_VALID) then
//holds the value through the cycle where ctrl_reg commits SR<=SSR. A general
//exception cannot share the pulse (one commit point), and the RTE's own dbr
//defer blocks an interrupt redirect there, so both arms always mean "the
//restore commits". SSR is stable across both cycles (nothing else commits).
wire            rte_wr_wb = wb_valid && !i_REDIRECT_VALID && !mawb.fault &&
                            mawb.event_rte;
//RTE-slot bank lookahead (sw manual 8.2.53 p.241: the slot uses the restored SR,
//RB/MD included): the slot's GPR read is ADDRESSED while its RTE occupies
//ID-issue/EX/MA, long before the WB arms. In-order issue means every read
//addressed under these terms belongs to the slot - or to the serialized target,
//for which the restored bank is equally the architectural one. A killed RTE
//flushes IF/ID and r_bank1 re-converges off the live SR before any refetch.
//The ID arm keys on the SHALLOW decode field, not id_issue (the deep hazard cone
//must stay off the GPR address path): while the RTE occupies IF/ID the only
//meaningful read addressed is its pair-sibling slot's, at the issue edge.
wire            rte_pre_wb = (ifid.valid  && id_decode.event_rte) ||
                             (idex.valid && idex.event_rte)       ||
                             (exma.valid && exma.event_rte);
wire            bank1_nx  = (rte_pre_wb || rte_wr_wb || o_RTE_VALID)
                                        ? (i_SSR[30] && i_SSR[29]) :
                            sr_wr_wb    ? (mawb.gpr0_data[30] && mawb.gpr0_data[29]) :
                                          gpr_active_bank1;

// synthesis translate_off
//The fetch side's advance picks against the original expressions
wire            i_rdy_ref  = fetch_pending &&
                      (fetch_drop || ((!ifid.valid || id_consume) && !pair_ready && !(tgt_pend && !tgt_open)) ||
                       i_REDIRECT_VALID || (redir_eff && !(split_keep && tgt_pend)));
wire            i_raw_ref  = (!fetch_pending || if_accept) && (!rsp_pair_ok || (bp_byp && !br_spec) || (bp_byp2 && !br_spec) || (ahead_ok && !br_spec)) &&
                             !i_REDIRECT_VALID && !fault_hold && !wb_fault_kill;
wire            bp_fire    = i_req_fire && !br_spec && bp_sel && !bp_bogus;
wire            bp_p2_arm  = bp_p2_any && !(i_req_fire && !br_spec);
wire            arm_clr_ref= i_REDIRECT_VALID || wb_fault_kill || redir_eff || tgt_fire || (bp_fire && arm_v);
wire            arm_set_ref= (ifid_ld && bp_p1_ok && !i_req_fire) || bp_p2_arm;
always @(posedge i_CLK) if(cen && i_RST_n) begin
    if(i_rsp_ready !== i_rdy_ref || early_i_req_raw_valid !== i_raw_ref) $fatal(1, "fetch picks: ready, request");
    if(fetch_free !== (!fetch_pending || if_accept) || fetch_pending_nx !== (fp_ce ? i_req_fire : fetch_pending) ||
       fetch_drop_nx !== (drop_ce ? drop_d : fetch_drop)) $fatal(1, "fetch picks: pending, drop");
    if(arm_s_nx !== (!arm_clr_ref && arm_set_ref) || arm_v_nx !== (!arm_clr_ref && (arm_set_ref || arm_v)) ||
       pair_s_nx !== pair_capture) $fatal(1, "fetch picks: arm, pair");
    if(ifid_valid_nx !== (!ifid_zero && (ifid_ld || pair_serve || ifid.valid))) $fatal(1, "fetch picks: ifid.valid");
    if(split_q_nx !== (!(ifid_zero || ifid_ld || pair_serve) && (split_keep || split_q))) $fatal(1, "fetch picks: split_q");
end
// synthesis translate_on

//r_bank1 declared at the GPR section; SR resets to MD=1/RB=1 (ctrl_reg 32'h7000_00F0).
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) r_bank1 <= 1'b1;
    else begin if(cen) begin
        r_bank1 <= bank1_nx;
    end end
end

//The AGU's base takes the same words, and what MA holds for its second access in the place of ctl_a (2026-12-26: it was a
//mux behind id_src_a_value; the same LUTs, but for the last mux's own copy).
wire    [1:0]   sel_g = agu_hold_sel ? 2'd3 : sel_a;
wire    [31:0]  ctl_g = !agu_hold_sel ? ctl_a : exma.mem_op == MEM_MAC ? exma.mem_addr_second : exma.mem_addr;
logic   [31:0]  agu_base_d;
always_comb begin
    case(sel_g)
        2'd0:    agu_base_d = early_src_a;
        2'd1:    agu_base_d = gpr_read_data_a;
        2'd2:    agu_base_d = gpr_read_data_b;
        default: agu_base_d = ctl_g;
    endcase
end

//NEXT-ifid instruction/predecode: what IF/ID will hold during the read-data cycle.
//Pair-serve leads: pair_inst/pair_pd are REGISTERS, so that arm is shallower than
//the live response arm (exclusive with ifid_ld by construction). Feeds the hz_*
//captures; the GPR read ADDRESSES use the per-arm late-select tail below instead.
wire    [15:0]  nx_inst = pair_serve ? pair_inst :
                          ifid_ld    ? i_rsp_inst : ifid.inst;
pd_route_t      nx_pd;
assign  nx_pd   = pair_serve ? pair_pd :
                  ifid_ld    ? pd_fetch : ifid.pd;
wire    [4:0]   nx_n_id    = active_gpr_id(nx_inst[11:8], bank1_nx);
wire    [4:0]   nx_m_id    = active_gpr_id(nx_inst[7:4],  bank1_nx);
wire    [4:0]   nx_bank_id = inactive_bank_id(nx_inst[6:4], bank1_nx);
wire    [4:0]   nx_r0_id   = active_gpr_id(4'd0, bank1_nx);

//GPR read-address TAIL LATE-SELECT (advance-loop/Wall A headline class, see
//eval_ooc/timing_campaign_log.md): pair_serve/ifid_ld carry the whole advance loop
//(idex_allow, fo 346) and the cache hit resolve (if_accept), yet used to cross the
//id-map LUTs plus the rib/need_a muxes before the M10K address pin. Each arm's
//addresses now come from its OWN inst/pd (pair/hold arms fully registered; rsp arm
//is the live response = Wall A data leg, unavoidable), so the late selects cross
//exactly ONE 3:1 mux level at the pin (2 sel + 3 data = 5 inputs/bit, one ALM).
//readb = read port B (port 1) address; read0 = read port 0 (need_a folds port A).
wire    [4:0]   nx_pair_readb = pair_pd.rib ? inactive_bank_id(pair_inst[6:4], bank1_nx) :
                                              active_gpr_id(pair_inst[7:4], bank1_nx);
wire    [4:0]   nx_pair_read0 = pair_pd.need_a ? active_gpr_id(pair_inst[11:8], bank1_nx) :
                                                 nx_pair_readb;
//A fold's source (see "DUAL ISSUE, FOLD"): port 0 when the first needs no n-field line, else port 1 (fold_pair
//allows the fold only when the first then needs no m-field line).
//The read is SPECULATIVE (opcodes and predecode only, no rsp_pair / prediction / dependency terms, which ride the
//cache hit select): with no fold the source lands on the port the first does not use (the live addresses follow
//through ifid_frd, so the operand selects never take it), and the read is harmless.
wire            fold_m_used   = (pd_fetch.a_used && pd_fetch.a_sel == PD_SRC_M) || (pd_fetch.b_used && pd_fetch.b_sel == PD_SRC_M) || pd_fetch.rib;
wire            fold_rd_rsp   = FOLD && fold_side_rd(i_rsp_sib) && fold_first(i_rsp_inst) && !pd_fetch.st_used &&
                                !pd_fetch.fpu_rd && !pd_fetch.gbrx && (!pd_fetch.need_a || !fold_m_used);
//The rsp arm, SPLIT (like the load aligner's hit/miss feed): both the live line halfwords (rsp_rdata_hit) and the held
//ones (rsp_rdata_miss) are decoded to read addresses in parallel, and rsp_hit_d (no answer is held: the live word) only picks
//at the end. Same function as decoding the muxed i_rsp_inst/i_rsp_sib (the late-select check below compares).
function automatic logic [9:0] rsp_reads(input logic [15:0] f, input logic [15:0] sb, input logic bk);
    pd_route_t  p;
    logic       mu, frd;
    logic [4:0] src, rb, r0;
    p   = pd_route(f);
    mu  = (p.a_used && p.a_sel == PD_SRC_M) || (p.b_used && p.b_sel == PD_SRC_M) || p.rib;
    frd = FOLD && fold_side_rd(sb) && fold_first(f) && !p.st_used && !p.fpu_rd && !p.gbrx && (!p.need_a || !mu);
    src = active_gpr_id(fold_side_src(sb), bk);
    rb  = (frd && p.need_a) ? src : p.rib ? inactive_bank_id(f[6:4], bk) : active_gpr_id(f[7:4], bk);
    r0  = p.need_a ? active_gpr_id(f[11:8], bk) : frd ? src : rb;
    rsp_reads = {r0, rb};
endfunction
wire    [9:0]   rsp_reads_hit  = rsp_reads(L_IBUS.rsp_rdata_hit[31:16],  L_IBUS.rsp_rdata_hit[15:0],  bank1_nx);
wire    [9:0]   rsp_reads_miss = rsp_reads(L_IBUS.rsp_rdata_miss[31:16], L_IBUS.rsp_rdata_miss[15:0], bank1_nx);
wire    [4:0]   nx_rsp_readb  = L_IBUS.rsp_hit_d ? rsp_reads_hit[4:0] : rsp_reads_miss[4:0];
wire    [4:0]   nx_rsp_read0  = L_IBUS.rsp_hit_d ? rsp_reads_hit[9:5] : rsp_reads_miss[9:5];
wire            fold_rd_hold  = ifid_frd;
wire    [4:0]   fold_src_hold = active_gpr_id(fold_side_src(ifid_finst), bank1_nx);
wire    [4:0]   nx_hold_readb = (fold_rd_hold && ifid.pd.need_a) ? fold_src_hold :
                                ifid.pd.rib ? inactive_bank_id(ifid.inst[6:4], bank1_nx) :
                                              active_gpr_id(ifid.inst[7:4], bank1_nx);
wire    [4:0]   nx_hold_read0 = ifid.pd.need_a ? active_gpr_id(ifid.inst[11:8], bank1_nx) :
                                fold_rd_hold   ? fold_src_hold : nx_hold_readb;

//(pair_serve_gpr, ifid_ld_gpr: the packet's load selects, see the advance rails)
assign  nx_read0 = pair_serve_gpr ? nx_pair_read0 :
                   ifid_ld_gpr    ? nx_rsp_read0  : nx_hold_read0;
assign  nx_read1 = pair_serve_gpr ? nx_pair_readb :
                   ifid_ld_gpr    ? nx_rsp_readb  : nx_hold_readb;

// synthesis translate_off
//Late-select equivalence: the per-arm composition must equal the shared-mux original
//(nx_pd/nx_*_id above) every cycle - proves the twins and the dead-arm reduction.
//SH-4 port: sampled at the clock edge, and it reports instead of stopping. As an always_comb, Verilator evaluated it
//between two updates of its inputs and it stopped HS3's own bench on equal values (test 104). At the edge it still
//differs once in that bench (group 12b, random interrupts), where the bench's own end-state check passes: open
//whether that read is ever used (docs/sh4.md). The trace bench checks the results instead.
int nx_late_mismatch = 0;
always @(posedge i_CLK) begin
    logic [4:0] ref_readb, ref_read0;
    logic       nf;
    logic [4:0] fs;
    nf = pair_serve ? 1'b0 : ifid_ld ? fold_rd_rsp : ifid_frd;
    fs = active_gpr_id(fold_side_src(ifid_ld ? i_rsp_sib : ifid_finst), bank1_nx);
    ref_readb = (nf && nx_pd.need_a) ? fs : nx_pd.rib ? nx_bank_id : nx_m_id;
    ref_read0 = nx_pd.need_a ? nx_n_id : nf ? fs : ref_readb;
    if(i_RST_n && !ifid_zero && (ifid_ld || pair_serve || ifid.valid) && (nx_read0 !== ref_read0 || nx_read1 !== ref_readb)) begin
        nx_late_mismatch <= nx_late_mismatch + 1;
        $display("NOTE nx_read late-select mismatch at %0t: r0=%02x ref=%02x r1=%02x refb=%02x",
                 $time, nx_read0, ref_read0, nx_read1, ref_readb);
    end
end
// synthesis translate_on

//NEXT-cycle hazard identities, captured with the read addresses: every input's next
//value is what this cone computes (nx_inst/nx_pd = the coming IF/ID data, bank1_nx =
//the coming r_bank1), so the registered ids equal the old live pd_qualify(ifid, r_bank1)
//recompute EVERY cycle - the ifid.inst -> id -> dst-compare -> sel legs (fit9/10
//ifid.inst -> idex.src class) now launch from these flops. Sim-asserted below.
//Per-arm LATE SELECT (2026-12-05), as the GPR read addresses above: each arm's ids from its OWN inst/pd (pair and
//hold arms registered, the response arm the live fetch), kept apart, so pair_serve/ifid_ld (the advance loop:
//idex_allow, the cache hit resolve) cross one 3:1 mux at the flops instead of the nx mux, the id maps and the
//qualify mux. The common tail of the 73.6 MHz worst CPU paths (the IMASK interrupt accept, the T-driven early branch
//target, through early_d_req_valid -> idex_allow -> ifid_ld -> hz_*_id) ended there, 1-2 ns of it after ifid_ld.
function automatic logic [4:0] hz_id_of(input pd_src_sel_t sel, input logic [15:0] inst, input logic b1);
    hz_id_of = pd_qualify(sel, active_gpr_id(inst[11:8], b1), active_gpr_id(inst[7:4], b1),
                          active_gpr_id(4'd0, b1), inactive_bank_id(inst[6:4], b1));
endfunction
(* keep *) wire [4:0] hz_a_pair  = hz_id_of(pair_pd.a_sel,   pair_inst,  bank1_nx);
(* keep *) wire [4:0] hz_b_pair  = hz_id_of(pair_pd.b_sel,   pair_inst,  bank1_nx);
(* keep *) wire [4:0] hz_st_pair = hz_id_of(pair_pd.st_sel,  pair_inst,  bank1_nx);
(* keep *) wire [4:0] hz_a_rsp   = hz_id_of(pd_fetch.a_sel,  i_rsp_inst, bank1_nx);
(* keep *) wire [4:0] hz_b_rsp   = hz_id_of(pd_fetch.b_sel,  i_rsp_inst, bank1_nx);
(* keep *) wire [4:0] hz_st_rsp  = fold_rsp ? active_gpr_id(fold_side_src(i_rsp_sib), bank1_nx) :   //a fold's source
                                              hz_id_of(pd_fetch.st_sel, i_rsp_inst, bank1_nx);
(* keep *) wire [4:0] hz_a_hold  = hz_id_of(ifid.pd.a_sel,   ifid.inst,  bank1_nx);
(* keep *) wire [4:0] hz_b_hold  = hz_id_of(ifid.pd.b_sel,   ifid.inst,  bank1_nx);
(* keep *) wire [4:0] hz_st_hold = ifid_fold ? active_gpr_id(fold_side_src(ifid_finst), bank1_nx) :
                                               hz_id_of(ifid.pd.st_sel,  ifid.inst,  bank1_nx);
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        //= pd_qualify of the all-zero IF/ID under the reset bank (MD=RB=1): R0_BANK1.
        hz_a_id  <= 5'd8;
        hz_b_id  <= 5'd8;
        hz_st_id <= 5'd8;
    end
    else begin if(cen) begin
        hz_a_id  <= pair_serve_hz ? hz_a_pair  : ifid_ld_hz ? hz_a_rsp  : hz_a_hold;
        hz_b_id  <= pair_serve_hz ? hz_b_pair  : ifid_ld_hz ? hz_b_rsp  : hz_b_hold;
        hz_st_id <= pair_serve_hz ? hz_st_pair : ifid_ld_hz ? hz_st_rsp : hz_st_hold;
    end end
end
// synthesis translate_off
//the per-arm composition against the shared-mux original, every clock
always_ff @(posedge i_CLK) begin
    if(i_RST_n && cen &&
       ((pair_serve ? hz_a_pair : ifid_ld ? hz_a_rsp : hz_a_hold) !==
            pd_qualify(nx_pd.a_sel,  nx_n_id, nx_m_id, nx_r0_id, nx_bank_id) ||
        (pair_serve ? hz_b_pair : ifid_ld ? hz_b_rsp : hz_b_hold) !==
            pd_qualify(nx_pd.b_sel,  nx_n_id, nx_m_id, nx_r0_id, nx_bank_id) ||
        (pair_serve ? hz_st_pair : ifid_ld ? hz_st_rsp : hz_st_hold) !==
            ((pair_serve ? 1'b0 : ifid_ld ? fold_rsp : ifid_fold) ?
                 active_gpr_id(fold_side_src(ifid_ld ? i_rsp_sib : ifid_finst), bank1_nx) :
                 pd_qualify(nx_pd.st_sel, nx_n_id, nx_m_id, nx_r0_id, nx_bank_id))))
        $fatal(1, "hz_* late select differs from the shared-mux original");
end
// synthesis translate_on

//Request-valid for the EX primary access (the exma_allow leg carries the live response).
assign  early_d_req_valid  = early_d_req_base && exma_allow;

always_comb begin
    ex_data_req_valid = early_d_req_valid;

    //L bus request: ONE address (the AGU output effective_addr = ea_addr_sum), req_fetch selects
    //the role (DATA priority). The data control/data fields come straight from the sequencer
    //descriptor; they are inert on a fetch (the cache gates them on !req_fetch), so no address or
    //data multiplexer is needed - only req_valid / req_fetch arbitrate IF vs MA.
    L_BUS.req_fetch = !l_is_data;
    //SH-4 port: i_DBG_HOLD_D (sim only, 0 in the core) holds data requests off the L bus, so the
    //trace bench can keep an access ungranted - and so killable - until an interrupt is taken.
    L_BUS.req_valid = early_bus_d_req.valid && !i_DBG_HOLD_D;     //(up with l_is_data alone: sh4_cache checks it)
    L_BUS.req_addr  = effective_addr;                  //= ea_addr_sum: data EA (MA) or fetch PC (IF)
    L_BUS.req_addr_idx = {l_addr_idx[11:3], l_addr_idx[2] | idex_pair4_idx};
                                                       //cache-index slice twin (== req_addr[11:2])
    L_BUS.req_write = early_bus_d_req.write;
    L_BUS.req_size  = early_bus_d_req.size;
    L_BUS.req_wdata = early_bus_d_req.wdata;
    L_BUS.req_wraw  = early_bus_d_req.wraw;
    L_BUS.req_wstrb = early_bus_d_req.wstrb;
    L_BUS.req_lock  = early_bus_d_req.lock;

    //Response ready routed by the type the cache is delivering (rsp_fetch): IF vs MA consume.
    d_rsp_ready     = exma.valid && data_req_sent;
    L_BUS.rsp_ready = d_rsp_ready;

    //Fetches: bp_key (or with EARLY_TGT the early target off the AGU).
    L_IBUS.req_valid    = early_i_req_raw_valid && !i_req_agu;
    L_IBUS.req_addr     = br_spec ? effective_addr : bp_key;
    L_IBUS.req_addr_idx = br_spec ? effective_addr[11:2] : bp_key[11:2];
    L_IBUS.req_fetch    = 1'b1;
    L_IBUS.req_write    = 1'b0;
    L_IBUS.req_size     = 2'd1;
    L_IBUS.req_wdata    = 32'd0;
    L_IBUS.req_wraw     = 32'd0;
    L_IBUS.req_wstrb    = 4'd0;
    L_IBUS.req_lock     = 1'b0;
    L_IBUS.rsp_ready    = i_rsp_ready;
end

//Sideband prefetch qualifier for PREF. SHALLOW: rides only the registered request descriptor
//(early_bus_d_req.pref = second_access ? 0 : idex PREF-decode), NOT early_bus_d_req.valid. The
//deep valid used to drag mawb.fault -> wb_fault_pending -> early valid onto the cache's bram_pref
//cen_n latch (the 5 ns -1.471 path). The cache ANDs this with grant_d (data cycle), and every D
//response the pipe consumes is gated by data_req_sent, so a squashed-PREF transient here is inert
//(no accept, no bus cycle, no cache state change) - see the bram_pref benign-spurious analysis.
assign  o_D_PREF = early_bus_d_req.pref;
assign  o_D_CBOP  = early_bus_d_req.cbop;      //SH-4 port: rides the same registered descriptor
assign  o_D_MOVCA = early_bus_d_req.movca;

//SH-4 port: the L bus's data request, for the trace bench's interrupt alignment (no hardware use)
assign  o_DBG_DREQ      = l_is_data && early_bus_d_req.valid;
assign  o_DBG_DADDR     = effective_addr;
assign  o_DBG_DACC      = L_BUS.req_valid && L_BUS.req_ready && !L_BUS.req_fetch;
assign  o_DBG_DACC_ADDR = L_BUS.req_addr;

//Sideband squash qualifier - the one outstanding fetch is being discarded, so the
//cache may abort its line fill instead of allocating wrong-path instructions.
assign  o_I_SQUASH = fetch_drop;

///////////////////////////////////////////////////////////
//////  Branch target table: what EX learned, written a clock later
////

//A taken branch writes F and its target: strong if it was predicted right, weak otherwise. A wrong prediction of
//"taken" makes a strong entry weak and removes a weak one (the target stays). RTE is left out.
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        tr_v     <= 1'b0;
        tr_tk    <= 1'b0;
        tr_ok    <= 1'b0;
        tr_str   <= 1'b0;
        tr_fold  <= 1'b0;
        tr_pc_f  <= '0;
        tr_pc_x  <= '0;
        tr_tgt   <= '0;
    end
    else begin if(cen) begin
        //every clock, only tr_v with the advance (its enable was the operand cache's hit, in front of 50 registers).
        //Both addresses (2026-12-29): the branch's T chooses behind the registers, not in front of them.
        tr_v     <= (branch_redirect && !idex.event_rte) || (ex_advance && ex_repair);
        tr_tk    <= idex.branch_op != BR_NONE && branch_taken && !idex.event_rte;
        tr_ok    <= pred_ok_nd || pred_go_d;               //(a wrong target, tr_neq, clears it at the write)
        tr_str   <= idex_pstrong;
        tr_fold  <= idex.fold;
        tr_pc_f  <= ifid.pc[17:1];                         //a delayed branch's slot
        tr_pc_x  <= idex.pc[17:1];
        tr_tgt   <= branch_target[31:1];
    end end
end
wire            tr_slot  = tr_tk && tr_dbr;
wire    [17:1]  tr_pc    = tr_slot ? tr_pc_f : tr_pc_x;
assign  tr_meta_only     = !tr_tk;
assign  tr_idx           = tr_pc[9:2];
assign  tr_meta          = {tr_tk || tr_str, tr_tk && tr_ok, tr_pc[1] || (!tr_slot && tr_fold), tr_pc[17:10]};
// synthesis translate_off
//as it was made until 2026-12-29
logic           trr_mo;
logic   [7:0]   trr_idx;
logic   [10:0]  trr_meta;
logic   [31:1]  trr_tgt;
always_ff @(posedge i_CLK) if(cen && i_RST_n) begin
    if(idex.branch_op != BR_NONE && branch_taken && !idex.event_rte) begin
        trr_mo   <= 1'b0;
        trr_idx  <= branch_delayed ? ifid.pc[9:2] : idex.pc[9:2];
        trr_meta <= {1'b1, pred_ok_nd || pred_go_d, branch_delayed ? ifid.pc[1] : (idex.pc[1] || idex.fold),
                     branch_delayed ? ifid.pc[17:10] : idex.pc[17:10]};
        trr_tgt  <= branch_target[31:1];
    end
    else begin
        trr_mo   <= 1'b1;
        trr_idx  <= idex.pc[9:2];
        trr_meta <= {idex_pstrong, 1'b0, idex.pc[1] || idex.fold, idex.pc[17:10]};
    end
    if(tr_v && (tr_meta_only !== trr_mo || tr_idx !== trr_idx || tr_meta !== trr_meta || (!trr_mo && tr_tgt !== trr_tgt)))
        $fatal(1, "the branch table's training packet differs");
end
// synthesis translate_on
`ifdef BP_CHAOS
//Simulation only: false entries for the addresses about to be fetched (any instruction becomes "the last before a
//target" somewhere near), so the checks in EX and the fetch side's ways out are exercised all the time.
logic [31:0] chaos = 32'hACE1_2345;
always_ff @(posedge i_CLK) chaos <= {chaos[30:0], chaos[31] ^ chaos[21] ^ chaos[1] ^ chaos[0]};
wire         chaos_we  = cen && !tr_v && chaos[3:0] == 4'd0;
wire  [7:0]  bt_wa     = tr_v ? tr_idx : fetch_pc[9:2] + {5'd0, chaos[6:4]};
wire  [10:0] bt_wmeta  = tr_v ? {tr_meta[10], tr_meta[9] && !tr_neq, tr_meta[8:0]} : {1'b1, chaos[7], chaos[8], fetch_pc[17:10]};
wire  [31:1] bt_wtgt   = tr_v ? tr_tgt : fetch_pc[31:1] + {{25{chaos[16]}}, chaos[15:10]};
wire         bt_mwe    = (cen && tr_v) || chaos_we;
wire         bt_twe    = (cen && tr_v && !tr_meta_only) || (chaos_we && !chaos[9]);
`else
wire  [7:0]  bt_wa     = tr_idx;
wire  [10:0] bt_wmeta  = {tr_meta[10], tr_meta[9] && !tr_neq, tr_meta[8:0]};
wire  [31:1] bt_wtgt   = tr_tgt;
wire         bt_mwe    = cen && tr_v;
wire         bt_twe    = cen && tr_v && !tr_meta_only;
`endif
bp_mlab #(.W(11)) u_bt_meta (.i_CLK(i_CLK), .i_WE(bt_mwe), .i_WADDR(bt_wa), .i_DI(bt_wmeta), .i_RADDR(bp_key[9:2]), .o_DO(bt_meta_q));
bp_mlab #(.W(31)) u_bt_tgt  (.i_CLK(i_CLK), .i_WE(bt_twe), .i_WADDR(bt_wa), .i_DI(bt_wtgt),  .i_RADDR(bp_key[9:2]), .o_DO(bt_tgt_q));

///////////////////////////////////////////////////////////
//////  Interrupt Restart PC (commit-time architectural register)
////

//o_INT_NEXT_PC = the PC of the next instruction to execute after the last COMMIT,
//maintained AT the commit point instead of scanning the pipe for its oldest live
//PC. The old scan needed one patched arm per frontier state (taken-branch loss,
//dropped-fetch, held pair - two of those shipped as bugs); the register makes the
//whole class unreachable. Update per retiring packet X:
//  X.nd_taken                    -> the EX redirect target (taken non-delayed BT/BF)
//  X.delay_slot && X.pair_taken  -> the EX redirect target (slot of a TAKEN pair)
//  otherwise                     -> X.pc + 2
//rdir_target_q holds the ONE outstanding EX redirect target: in-order EX with the
//1-deep fetch cannot resolve a second taken branch before the first's consumer
//commits (the target's first instruction reaches EX no earlier than that edge; a
//same-edge re-arm is read-old/write-new safe). pair_taken is a PER-PACKET bit set
//on the slot at issue, the same edge its branch resolves in EX. Its predecessor -
//a shared in-flight flag armed at EX and cleared at any slot commit - was cleared
//by an OLDER NOT-taken pair's slot committing one edge after a younger taken
//branch armed it (bt/s-not-taken then bra, back to back at IPC 1): an interrupt
//at the bra-slot boundary then restarted at slot.pc+2, and one at the not-taken
//slot boundary jumped to the young target early (the ibara/vec_0 crash, see
//hs3_vec0_repro.md). Packet state dies with kills, so no cross-pair coupling.
logic   [31:0]  arch_next_pc;   //next PC to execute, as of the last commit
//SH-4 port: with predicted branches a second taken branch can resolve before the first one's packet commits,
//so the targets wait in order (at most three: EX, MA and WB each hold one packet that will read its own).
//Written a clock after the branch left EX, from a register: the first reader commits two clocks after it at the soonest.
(* ramstyle = "logic" *) logic [31:0] rdir_q [0:3];
logic   [1:0]   rdir_w, rdir_r, rdir_wq;
logic           rdir_we;
logic   [31:0]  rdir_d;
wire            rdir_use = mawb.nd_taken || (mawb.delay_slot && mawb.pair_taken);

wire            commit_fire = wb_valid && !i_REDIRECT_VALID && !mawb.fault;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        arch_next_pc  <= RESET_PC;
        rdir_w        <= 2'd0;
        rdir_r        <= 2'd0;
        rdir_we       <= 1'b0;
    end
    else begin if(cen) begin
        rdir_we <= branch_redirect;
        if(branch_redirect) rdir_w <= rdir_w + 2'd1;
        if(commit_fire) begin
            arch_next_pc <= rdir_use ? rdir_q[rdir_r] : mawb.pc + (mawb.fold ? 32'd4 : 32'd2);
            if(rdir_use && !mawb.fpu_first) rdir_r <= rdir_r + 2'd1;   //a pair's two halves read the same one
        end
        if(i_REDIRECT_VALID || wb_fault_kill) begin rdir_w <= 2'd0; rdir_r <= 2'd0; end
    end end
end
always_ff @(posedge i_CLK) if(cen) begin    //(data: no reset)
    rdir_wq <= rdir_w;
    rdir_d  <= branch_target;
    if(rdir_we) rdir_q[rdir_wq] <= rdir_d;
end

assign  o_INT_NEXT_PC = arch_next_pc;

//The former o_D_REQ_RAW sideband is now L_BUS.req_fetch (= !l_is_data), driven above; the
//former o_I_REQ_RAW cold-accept sideband died with the cache's reqn machinery (the single
//clock accepts live - accept and fire are the same edge decision, no phase race remains).

//WB's word: the cache's, which the hit picks at the register; else the early ones (ma_gpr0_early), kept apart for that.
(* keep *) logic [31:0] ma_gpr0_early;
always_comb begin
    if(exma.cp_ld)                     ma_gpr0_early = load_miss;
    else if(!exma.arith)               ma_gpr0_early = exma.gpr0_data;
    else ma_gpr0_early = ma_dbl ? dpu_res[31:0] : fpu_res;
end
wire    [31:0]  ma_gpr0 = (L_BUS.rsp_hit_d && exma.cp_ld) ? load_hit : ma_gpr0_early;

always_comb begin
    //MA substitutes formatted load data, then copies all other pending commit fields.
    ma_result = '0;
    ma_result.valid         = exma.valid;
    ma_result.pc            = exma.pc;
    ma_result.fold          = exma.fold;
    ma_result.finst         = exma.finst;
    ma_result.inst          = exma.inst;
    ma_result.delay_slot    = exma.delay_slot;
    ma_result.dbr           = exma.dbr;
    ma_result.nd_taken      = exma.nd_taken;
    ma_result.pair_taken    = exma.pair_taken;
    //Interrupt-defer marker for the WB stage: the access is already on the bus.
    ma_result.mem_done      = exma.valid && !exma.fault && exma.mem_op != MEM_NONE;
    ma_result.gpr0_we       = exma.gpr0_we;
    ma_result.gpr0_dst      = exma.gpr0_dst;
    ma_result.gpr0_data     = ma_gpr0;     //the load word, an FPU result, or EX's
    ma_result.gpr1_we       = exma.gpr1_we;
    ma_result.gpr1_dst      = exma.gpr1_dst;
    ma_result.gpr1_data     = exma.gpr1_data;
    ma_result.mac_cmd       = exma.mac_cmd;
    ma_result.mac_saturate  = exma.mac_saturate;
    //PR/ctrl memory sources are LDS.L / LDC.L ONLY (longword, manual sec 6: no .B/.W memory
    //forms), so the raw response word == load_value here - skipping the byte/word aligner
    //takes these mawb captures off the deep align cone. A non-ctrl load leaves garbage in
    //these fields, but WB ignores them unless pr_we/ctrl_dst is set (long-only ops).
    ma_result.pr_we         = exma.pr_we;
    ma_result.pr_data       = exma.mem_op == MEM_LOAD ? d_rsp_rdata : exma.pr_data;
    ma_result.ctrl_dst      = exma.ctrl_dst;
    ma_result.t_we          = exma.t_we;
    ma_result.t_data        = exma.t_data;
    ma_result.s_we          = exma.s_we;
    ma_result.s_data        = exma.s_data;
    ma_result.mq_we         = exma.mq_we;
    ma_result.mq_data       = exma.mq_data;
    ma_result.fpu_op        = exma.fpu_op;
    ma_result.fpu_dst       = exma.fpu_dst;
    ma_result.fpu_first     = exma.fpu_first;
    ma_result.fschg         = exma.fschg;
    //SH-4 port: FPU arithmetic leaves MA with its result (the done clock completes MA)
    if(exma.fpu_op == FOP_ARITH) begin
        if(ma_fcmp) begin
            ma_result.fpu_op = FOP_NONE;
            ma_result.t_we   = 1'b1;     //(its T: fcq_t in WB, a double's dpu_t)
        end
        else if(ma_dbl) begin                                //double precision: FTRC's FPUL, the others' pair
            ma_result.fpu_op    = ma_dtrc ? FOP_DATA : FOP_INT;
        end
        else if(fpu_bg_op) ma_result.fpu_op = FOP_NONE;     //the result comes from the background
        else ma_result.fpu_op = FOP_DATA;
    end
    ma_result.event_trapa   = exma.event_trapa;
    ma_result.event_rte     = exma.event_rte;
    ma_result.event_sleep   = exma.event_sleep;
    ma_result.event_ldtlb   = exma.event_ldtlb;
    ma_result.fault         = exma.fault;
    ma_result.fault_cause   = exma.fault_cause;
    ma_result.fault_write   = exma.fault_write;
    ma_result.fault_addr    = exma.fault_addr;

    //T commits in WB from the byte captured during the read slot (ma_first_value),
    //matching Fig 10.36/10.37 and keeping the live cache read off the commit path.
    if(exma.byte_op == BYTE_TST) begin
        ma_result.t_we   = 1'b1;
        ma_result.t_data = (ma_first_value[7:0] & exma.mac_b[7:0]) == 8'd0;
    end
    else if(exma.byte_op == BYTE_TAS) begin
        ma_result.t_we   = 1'b1;
        ma_result.t_data = ma_first_value[7:0] == 8'd0;
    end

    //What it makes ID wait for in WB (hz_wb); the FPU's by fpu_op as it is here, read without a fault only
    ma_result.fpu_wm  = ma_result.fpu_op == FOP_NONE ? 10'd0 : exma.fpu_wm;
    ma_result.hz_fsr  = exma.hz_fsr;
    ma_result.fw_dat  = ma_result.fpu_op == FOP_DATA;
    ma_result.hz_fld  = ma_result.fpu_op == FOP_DATA && !exma.fpu_dst[5];
    ma_result.hz_sr   = exma.hz_sr  && !exma.fault;
    ma_result.hz_ctl  = exma.hz_ctl && !exma.fault;
    ma_result.hz_mac  = exma.hz_mac && !exma.fault;
    ma_result.hz_rte  = exma.hz_rte;
    ma_result.hz_tsm  = ma_result.t_we || ma_result.s_we || |ma_result.mq_we;

    //A memory fault suppresses both possible GPR writes from this instruction.
    //PREF never faults (the cache suppresses it), so it is excluded here too.
    if(exma.mem_op != MEM_NONE && exma.mem_op != MEM_PREF && data_response && d_rsp_fault) begin
        ma_result.fault       = 1'b1;
        ma_result.fault_cause = EXC_DATA;
        ma_result.fault_write = exma.mem_op == MEM_STORE ||
                                (exma.mem_op == MEM_RMW && ma_second_access);
        ma_result.fault_addr  = memory_read_addr;
        ma_result.gpr0_we     = 1'b0;
        ma_result.gpr1_we     = 1'b0;
        ma_result.fpu_op      = FOP_NONE;
        ma_result.fschg       = 1'b0;
    end
    //SH-4 port: WB's FPU register writes and move port entry decoded as the packet leaves MA, FR, SZ and PR as WB will
    //have them (fw_fr, fw_sz, fw_pr)
    ma_result.fw_mva  = mv_entry(exma.inst, fw_fr, fw_sz);
    ma_result.fw_wa   = ma_result.fw_dat ? {fw_fr ^ exma.fpu_dst[4], exma.fpu_dst[3:1]} :
                        {fw_fr ^ (exma.inst[3:0] == 4'hC && fw_sz && exma.inst[8]), exma.inst[11:9]};
    ma_result.fw_pair = exma.inst[3:0] == 4'hC && fw_sz;
    ma_result.fw_ie   = fwi_half(exma.inst, fw_sz, fw_pr, 1'b0);
    ma_result.fw_io   = fwi_half(exma.inst, fw_sz, fw_pr, 1'b1);
    ma_result.fw_dbl  = fw_dbl_of(exma.inst);
    ma_result.fw_mvw  = fw_mvw_of(exma.inst);
    ma_result.fw_he   = exma.valid && !ma_result.fault &&
                        ((ma_result.fpu_op == FOP_DATA && !ma_result.fpu_dst[5] && !ma_result.fpu_dst[0]) ||
                         (ma_result.fpu_op == FOP_INT && ma_result.fw_ie));
    ma_result.fw_ho   = exma.valid && !ma_result.fault &&
                        ((ma_result.fpu_op == FOP_DATA && !ma_result.fpu_dst[5] && ma_result.fpu_dst[0]) ||
                         (ma_result.fpu_op == FOP_INT && ma_result.fw_io));
end

///////////////////////////////////////////////////////////
//////  FPU arithmetic (SH-4 port)
////
//An FOP_ARITH packet starts sh4_fpu.sv in MA once the unit has no operation of an older one, running
//or with its result unwritten (bgf_busy); FDIV, FSQRT and FSRRA start the divider instead (u_fdiv, below).
//Its operands come straight from the FPU registers: exact, because it left ID only with no older write of
//them in EX or MA (fpu_val_hz), so every older one has committed by the time it starts, and nothing
//younger commits ahead of it.
//Most arithmetic finishes in the background (2026-12-03): FADD, FSUB, FMUL, FDIV, FMAC, FSQRT, FSRRA,
//FLOAT and FIPR leave MA in the clock they start, with nothing for WB to write; the unit's result goes
//to its one register when done, through the single-register port in a clock WB leaves it free
//(bgf_wr). Until then a younger FPU move naming that register waits in ID (id_hazard_early), and the
//next arithmetic in MA. The unit reads every operand of these in its first clock. FTRV reads its
//operands over four clocks (one row of XMTRX each): it holds MA for those, then goes to the background
//too, its four results written together. FCMP (T) and FTRC (FPUL) hold MA until done as before, their
//result leaving with the packet (ma_result). A redirect or WB fault that drops the
//packet cancels the unit: in MA before it starts, or for one in the background in its WB clock
//(bgf_armed). The unit runs on every clock: it assumes i_CEN = 1, as the 2D core has it.
logic           fpu_started;
//Arithmetic waits in MA for its unit: whose operands the FPU's read port takes, MA's or EX's. In a register (2026-12-28):
//it was exma.arith && !fpu_started, in front of the port's register numbers, the file's read and the forwards
logic           op_ma;
logic           fpu_t;
wire            fpu_arith_ma = exma.arith;              //(not in an empty packet, 2026-12-28)
wire            ftrv_ma      = exma.fpu_dst[5:4] == 2'b11;                    //FTRV: fpu_dst 11_00nn
wire            fpu_bg_op    = exma.cf_bg;  //(not FTRC: FPUL)
//The divider (2026-12-05): FDIV, FSQRT and FSRRA run in a unit of their own (u_fdiv, sh4_fpu with DIVU), so that
//the main unit's work goes on beside a division (17 clocks; a square root 30, FSRRA 47): the arithmetic behind one
//held MA for all of it, and everything behind that. A division starts with both units free of a background result
//(its operands may be the main unit's); an operation of the main unit, with no division running whose register it
//reads or writes (div_cf: by register number, either bank; FIPR and FTRV wait for any).
wire            ma_div       = exma.cf_div;
wire            ma_vec       = exma.cf_vec;
wire            div_cf       = bgd_busy && exma.cf_dcf;
//An operation of the main unit may start in the clock the result before it is written (2026-12-05: a clock sooner;
//main_wr_now, not FTRV's four): the unit takes it, where it is an operand, from its result register (byp_*, from
//registered compares a clock ahead), the other operands from its latch (taken in every clock). Not FIPR and FTRV, which
//read the registers themselves, and not a division (the divider has no such bypass).
wire            main_wr_now  = bgf_wr && !bgf_dst[5];
wire            fpu_go       = fpu_arith_ma && !fpu_started && (!bgf_busy || (main_wr_now && !ma_vec)) && !ma_div &&
                               !div_cf && !ma_fcmp && !ma_dbl;
//FCMP/EQ and FCMP/GT (2026-12-05) compare in MA, from the register file's reads, without the unit (it took two clocks
//there): once no result is in the main unit's background and no division writes one of their registers, all their
//operands are in the file (fcmp_ok). Their T leaves MA with the packet into the running T (r_t).
wire            ma_fcmp      = exma.cf_cmp;
logic           fc_wbhit_q;     //WB writes one of this FCMP's registers in its first MA clock (below, at fc_a)
wire    [2:0]   id_fc_m      = idex.inst[7:5], id_fc_n = idex.inst[11:9];
wire            ex_fc_wr     = exma.valid &&
                               ((exma.fpu_op == FOP_DATA && !exma.fpu_dst[5] &&
                                 (exma.fpu_dst[3:1] == id_fc_m || exma.fpu_dst[3:1] == id_fc_n)) ||
                                (exma.fpu_op == FOP_INT && (exma.inst[11:9] == id_fc_m || exma.inst[11:9] == id_fc_n)));
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) fc_wbhit_q <= 1'b0;
    else         fc_wbhit_q <= ex_advance && idex.fpu_op == FOP_ARITH && fpu_is_fcmp(idex.inst) && ex_fc_wr;
end
wire            fcmp_sok     = (!bgf_busy || main_wr_now) && !div_cf && !fc_wbhit_q;   //(the written result forwarded: fpu_opnd)
//FADD, FSUB, FMUL DRm,DRn, FLOAT FPUL,DRn, FCMP/EQ and FCMP/GT DRm,DRn and FTRC DRn,FPUL with PR = 1 (2026-12-14,
//Faster Than Speed) go to sh4_dpu.sv (u_dpu, below), never to the single units: they hold MA from a clock the file is
//quiet (ma_quiet: no unit has a result to write, WB writes no FPU register; the unit takes the pairs the ports had
//then, nothing forwarded) until the unit's fin; the result leaves with the packet: FTRC's into FPUL as FOP_DATA, an
//FCMP's T (dpu_t) by a way of its own into the running T (t_dfc_we) and SR.T (o_SR_T), the others' pair as a WB move
//(FOP_INT, written from dpu_res: wb_dbl). Nothing of it is on the single FCMP's T, WB's move word or the ports' paths,
//the 73.6 MHz worst paths (20261214c seed 13 missed the CPU clock by 0.444 ns with a double compare's mux after
//fcmp_res). PR is the instruction's own: an FPSCR writer holds it in ID until the writer is in WB, so FPSCR has the new
//PR by the time it is in MA.
wire            ma_pr        = fpscr_r[19];
wire            ma_quiet     = !bgf_busy && !bgd_busy && !wb_he && !wb_ho;
wire            ma_dbl       = ma_pr && exma.cf_dbl;
wire            ma_dtrc      = exma.inst[3:0] == 4'hD && exma.inst[4];
logic           dpu_busy, dpu_fin, dpu_t;
logic   [63:0]  dpu_res;
wire            dpu_go       = fpu_arith_ma && ma_dbl && ma_quiet && !dpu_busy && !dpu_fin && !fpu_kill;
wire            dpu_cpl      = fpu_arith_ma && ma_dbl && dpu_fin;
//(wb_f's premise, above: no single-precision FPU reader in MA while PR = 1; FSCA reads FPUL only)
// synthesis translate_off
always_ff @(posedge i_CLK)
    if(i_RST_n && exma.valid && !exma.fault && exma.fpu_op == FOP_ARITH && fpscr_r[19] && !ma_dbl &&
       exma.inst[7:0] != 8'hFD)
        $fatal(1, "int_pipe: a single-precision FPU reader in MA with FPSCR.PR = 1: inst=%04x", exma.inst);
// synthesis translate_on
wire            fcmp_ok      = fcmp_sok && !ma_pr;                     //a double FCMP completes by dpu_cpl
wire            div_go       = fpu_arith_ma && ma_div && !bgf_busy && !bgd_busy;
wire            div_bg_go    = !fpu_kill && div_go;
wire            bgd_kill     = bgd_armed && i_REDIRECT_VALID;
wire            fpu_kill     = i_REDIRECT_VALID || wb_fault_kill;
//FTRV's four rows read FVn and XMTRX in the start clock and the three after it (sh4_fvec.sv): it holds MA
//through the last (fv_last), then goes to the background
logic   [1:0]   fv_n;
wire            fv_last      = ftrv_ma && fpu_started && fv_n == 2'd2;
wire            fpu_bg_go    = !fpu_kill && fpu_arith_ma && (ftrv_ma ? fv_last : fpu_go && fpu_bg_op);
wire            bgf_kill     = bgf_armed && i_REDIRECT_VALID;
//Debug only (tb_trace -stall): what the FPU packet holding MA does. [0] waits for the unit (an older result in the
//background), [1] FTRC, [2] FCMP, [3] FTRV's rows
wire    [3:0]   dbg_ma_fpu   = {ftrv_ma, fpu_is_fcmp(exma.inst), exma.fpu_dst == FPU_DST_FPUL,
                                fpu_arith_ma && !fpu_started && !fpu_go && !div_go && !(ma_fcmp && fcmp_ok)};
//Debug only (tb_trace -stall): a clock that waits for a background result in the very clock it is written. [0] an
//FPU op in MA waiting for a unit, [1] a value reader in ID waiting for a background result
wire    [1:0]   dbg_gap      = {(fpu_bg_hz_ex || fpu_bg_hz_b) && (op_bgwr || bgd_wr), dbg_ma_fpu[0] && (op_bgwr || bgd_wr)};
wire    [3:0]   ma_fn = exma.inst[11:8];
wire    [3:0]   ma_fm = exma.inst[7:4];
wire            ma_fb = fpscr_r[21];
//The unit's scalar operands (2026-12-03): one read port, for the arithmetic waiting in MA (op_ma) or else
//the instruction in EX, which the unit latches in every idle clock and works from. Between EX and its
//start an arithmetic packet's operands change only by a result written from the background (bgf_wr),
//forwarded here: it left ID with no older write of its operands in EX or MA (fpu_val_hz), so none is in MA
//or WB while it is in EX, and none in WB while it waits in MA; FPSCR writes are among those, and a load's word still in MA is ex_stale's (an
//operand it does not use may change: sh4_fpu checks the ones it uses). So when the unit was idle
//and read for this packet in the clock before (fpu_pre), it starts at once (go), a clock sooner than
//from start; sh4_fpu checks the promise in simulation. FIPR and FTRV still read in MA (fvn, fvm, xmtrx).
logic           fpu_pre /*verilator public_flat_rw*/;  //(the trace bench clears it when it writes fpr)
logic           div_pre /*verilator public_flat_rw*/;  //(the same for the divider)
logic           fpu_busy, div_busy;
//The background write for this port, kept as a net of its own: with bgf_wr itself read here, synthesis
//builds every FPU register's write multiplexer anew, 21 inputs instead of 7 (+1,300 ALMs, the build did not fit)
(* keep *) wire op_bgwr = (bgf_ready || (fpu_done && bgf_busy && !bgf_armed)) && bg_free && (!bgf_dst[5] || fr4_ph);
wire    [4:0]   ma_ra  = {ma_fb, exma.fpu_fra};                         //FRm (FTRC's sits in the n field)
wire    [4:0]   ma_rb  = {ma_fb, exma.inst[11:8]};                      //FRn
wire    [4:0]   ex_ra  = {ma_fb, idex.fpu_fra};
wire    [4:0]   ex_rb  = {ma_fb, idex.inst[11:8]};
wire    [4:0]   op_ra  = op_ma ? ma_ra : ex_ra;
wire    [4:0]   op_rb  = op_ma ? ma_rb : ex_rb;
wire    [4:0]   op_rc  = {ma_fb, 4'd0};                                 //FR0 (FMAC)
function automatic logic [31:0] fpu_opnd(input logic [4:0] r, input logic [31:0] v, input logic wr,
                                         input logic [5:0] dst, input logic [31:0] res, input logic [127:0] res4);
    if(wr && !dst[5] && r == dst[4:0])          fpu_opnd = res;
    else if(wr && dst[5] && r[4:2] == dst[4:2]) fpu_opnd = res4[32 * r[1:0] +: 32];
    else                                        fpu_opnd = v;
endfunction
//the scalar operands both units take (FCMP compares them here: b > a, b == a, as sh4_fpu does: denormals as zero,
//+0 == -0, a NaN never)
function automatic logic [31:0] fpu_wbf(input logic [4:0] r, input logic [31:0] v, input logic he, input logic [3:0] ea,
                                        input logic [31:0] ed, input logic ho, input logic [3:0] oa, input logic [31:0] od);
    if(!r[0] && he && ea == {r[4], r[3:1]})     fpu_wbf = ed;
    else if(r[0] && ho && oa == {r[4], r[3:1]}) fpu_wbf = od;
    else                                        fpu_wbf = v;
endfunction
//Which write of this clock an operand takes (2026-12-23): compared for MA's instruction and for EX's, op_ma picking
//last. After the pick, the compares stood behind exma.valid on the way to the operands' latches (-3.6 to -4.5 ns at
//115.7 MHz). {WB's even word, its odd word, the background's single result, FTRV's four}, in that order of precedence.
function automatic logic [3:0] fpu_hit(input logic [4:0] r, input logic he, input logic [3:0] ea, input logic ho,
                                       input logic [3:0] oa, input logic wr, input logic [5:0] dst);
    fpu_hit = {!r[0] && he && ea == {r[4], r[3:1]}, r[0] && ho && oa == {r[4], r[3:1]},
               wr && !dst[5] && r == dst[4:0], wr && dst[5] && r[4:2] == dst[4:2]};
endfunction
function automatic logic [31:0] fpu_take(input logic [3:0] h, input logic [1:0] w, input logic [31:0] v, input logic [31:0] ed,
                                         input logic [31:0] od, input logic [31:0] res, input logic [127:0] res4);
    fpu_take = h[3] ? ed : h[2] ? od : h[1] ? res : h[0] ? res4[32 * w +: 32] : v;
endfunction
wire    [3:0]   ma_ha = fpu_hit(ma_ra, wb_he, wbf_ea, wb_ho, wbf_oa, op_bgwr, bgf_dst);
wire    [3:0]   ma_hb = fpu_hit(ma_rb, wb_he, wbf_ea, wb_ho, wbf_oa, op_bgwr, bgf_dst);
wire    [3:0]   ex_ha = fpu_hit(ex_ra, wb_he, wbf_ea, wb_ho, wbf_oa, op_bgwr, bgf_dst);
wire    [3:0]   ex_hb = fpu_hit(ex_rb, wb_he, wbf_ea, wb_ho, wbf_oa, op_bgwr, bgf_dst);
wire    [31:0]  fpu_a = fpu_take(op_ma ? ma_ha : ex_ha, op_ra[1:0], fr_a, wbf_ed, wbf_od, fpu_res, fpu_res4);
wire    [31:0]  fpu_b = fpu_take(op_ma ? ma_hb : ex_hb, op_rb[1:0], fr_b, wbf_ed, wbf_od, fpu_res, fpu_res4);
wire    [31:0]  fpu_c = fpu_wbf(op_rc, fpu_opnd(op_rc, fr_c, op_bgwr, bgf_dst, fpu_res, fpu_res4),
                                wb_he, wbf_ea, wbf_ed, wb_ho, wbf_oa, wbf_od);
// synthesis translate_off
//the operands, the operation and op_ma against the instruction words read directly, as they were made until 2026-12-23
wire            op_ma_ref = exma.valid && !exma.fault && exma.fpu_op == FOP_ARITH && !fpu_started;
wire    [15:0]  op_i_ref  = op_ma_ref ? exma.inst : idex.inst;
wire    [4:0]   op_ra_ref = {ma_fb, fpu_fra_of(op_i_ref)};
wire    [4:0]   op_rb_ref = {ma_fb, op_i_ref[11:8]};
wire    [31:0]  fpu_a_ref = fpu_wbf(op_ra_ref, fpu_opnd(op_ra_ref, fr_a, op_bgwr, bgf_dst, fpu_res, fpu_res4),
                                    wb_he, wbf_ea, wbf_ed, wb_ho, wbf_oa, wbf_od);
wire    [31:0]  fpu_b_ref = fpu_wbf(op_rb_ref, fpu_opnd(op_rb_ref, fr_b, op_bgwr, bgf_dst, fpu_res, fpu_res4),
                                    wb_he, wbf_ea, wbf_ed, wb_ho, wbf_oa, wbf_od);
always_ff @(posedge i_CLK) if(i_RST_n) begin
    if(op_ma !== op_ma_ref) $fatal(1, "int_pipe: op_ma differs from the packet's own: inst=%04x", exma.inst);
    if((op_ma || idex.valid) && (op_ra !== op_ra_ref || op_rb !== op_rb_ref || fpu_opc !== fpu_opc_of(op_i_ref) ||
                                 fpu_a !== fpu_a_ref || fpu_b !== fpu_b_ref))
        $fatal(1, "int_pipe: the FPU's operands or operation differ from the instruction's: inst=%04x", op_i_ref);
end
// synthesis translate_on
//The bypass: an operand of the operation presented now is the main unit's pending single result (registered, for the
//unit's next clock: if it starts then, in the clock that result is written, the latch has the register's old word)
logic           byp_a_q, byp_b_q, byp_c_q;
logic           bgf_wr_q /*verilator public_flat_rd*/;      //(the trace bench: the main result written a clock ago,
logic   [5:0]   bgf_wq_dst /*verilator public_flat_rd*/;    // and its register)
always_ff @(posedge i_CLK) begin
    byp_a_q    <= bgf_busy && !bgf_dst[5] && (op_ma ? ma_ra == bgf_dst[4:0] : ex_ra == bgf_dst[4:0]);
    byp_b_q    <= bgf_busy && !bgf_dst[5] && (op_ma ? ma_rb == bgf_dst[4:0] : ex_rb == bgf_dst[4:0]);
    byp_c_q    <= bgf_busy && !bgf_dst[5] && op_rc == bgf_dst[4:0];
    bgf_wr_q   <= bgf_wr;
    bgf_wq_dst <= bgf_dst;
end
//the operands the units latch from EX may still be a load's or move's in MA (ex_stale): no go from that latch
wire            ex_stale = !op_ma && exma.valid && exma_wbfwd &&
                           (exma.fpu_dst[5] ? idex.inst[7:0] == 8'h2D :                      //(FPUL: FLOAT's operand only)
                            exma.fpu_dst[3:1] == ex_ra[3:1] || exma.fpu_dst[3:1] == ex_rb[3:1] ||
                            (idex.inst[3:0] == 4'hE && exma.fpu_dst[3:1] == 3'd0));
function automatic logic fcmp_res(input logic [31:0] a, input logic [31:0] b, input logic gt);
    logic an, bn, az, bz;
    an = a[30:23] == 8'hFF && a[22:0] != 23'd0;
    bn = b[30:23] == 8'hFF && b[22:0] != 23'd0;
    az = a[30:23] == 8'd0;
    bz = b[30:23] == 8'd0;
    if(an || bn)      fcmp_res = 1'b0;
    else if(az && bz) fcmp_res = !gt;
    else if(!gt)      fcmp_res = a == b;
    else if(bz)       fcmp_res = a[31];
    else if(az)       fcmp_res = !b[31];
    else if(b[31] != a[31]) fcmp_res = !b[31];
    else              fcmp_res = b[31] ? (b[30:0] < a[30:0]) : (b[30:0] > a[30:0]);
endfunction
//(an FCMP's own operands, fc_a and fc_b, are below the vector ports they come from)
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin fpu_pre <= 1'b0; div_pre <= 1'b0; end
    else begin
        //(the packet in MA stays there unless a unit takes it or it is an FCMP comparing; a division's result
        //written this clock is not in the operands the units latch: they read again)
        //(the main unit latches in every clock, busy or not)
        fpu_pre <= (op_ma ? !fpu_go && !div_go && !(ma_fcmp && fcmp_ok) && !dpu_cpl : ex_advance && !ex_stale) && !bgd_wr;
        div_pre <= !div_busy && (op_ma ? !fpu_go && !div_go && !(ma_fcmp && fcmp_ok) && !dpu_cpl : ex_advance && !ex_stale) && !bgd_wr;
    end
end
wire    [3:0]   fpu_opc = op_ma ? exma.fpu_opc : idex.fpu_opc;
//FIPR / FTRV operands: FVn and FVm of the current bank (inst[11:10], inst[9:8]), XMTRX the other bank
wire    [1:0]   ma_vn = exma.inst[11:10];
wire    [1:0]   ma_vm = exma.fv_m;              //(inst[9:8] for FIPR, inst[7:6] for an FCMP)
wire    [127:0] fpu_fvn = fr_fvn;
wire    [127:0] fpu_fvm = fr_fvm;
//An FCMP's operands (2026-12-05) come through these two ports: FRn is FVn's word inst[9:8], FRm the word inst[5:4]
//of the FV that exma.fv_m names, and both ports' numbers are registers. The scalar port's op_ra / op_rb are the same
//registers whenever an FCMP compares (op_ma), but two gates later (MA's instruction or EX's, then FTRC's case), and
//build p's worst FCMP paths ran through them into r_t. The two writes of this clock forwarded as fpu_a has them:
//the main unit's single result (fpu_opnd; an FCMP never compares while a vector result waits: fcmp_ok) and WB's.
wire    [4:0]   fc_ra = {ma_fb, ma_fm};
wire    [4:0]   fc_rb = {ma_fb, ma_fn};
//No WB forward into an FCMP (from the NAOMI core, 2026-12-06 there): WB's word and its hit were late inputs into T.
//An FCMP whose operand WB writes as it enters MA waits that clock instead (fc_wbhit_q, in fcmp_ok) and reads the
//written register from the file in the next; the hit is registered, from the packet then in MA against the FCMP's two
//register pairs, either bank (a superset: a wait too many costs a clock, never a wrong T). Only that FCMP: after its
//first MA clock nothing new is in WB behind it.
wire    [31:0]  fc_a  = fpu_opnd(fc_ra, fpu_fvm[32 * ma_fm[1:0] +: 32], op_bgwr && !bgf_dst[5], bgf_dst, fpu_res, 128'd0);
wire    [31:0]  fc_b  = fpu_opnd(fc_rb, fpu_fvn[32 * ma_fn[1:0] +: 32], op_bgwr && !bgf_dst[5], bgf_dst, fpu_res, 128'd0);
//the doubles: DRm, DRn as {FR(2k), FR(2k+1)} of their FVs (the first, high word even), for u_dpu
wire    [63:0]  dc_a   = {fpu_fvm[64 * ma_fm[1] +: 32], fpu_fvm[64 * ma_fm[1] + 32 +: 32]};
wire    [63:0]  dc_b   = {fpu_fvn[64 * ma_fn[1] +: 32], fpu_fvn[64 * ma_fn[1] + 32 +: 32]};
logic   [63:0]  dc_ra, dc_rb;           //the pairs as the ports had them a clock ago: u_dpu's operands
always_ff @(posedge i_CLK) begin
    dc_ra <= dc_a;
    dc_rb <= dc_b;
end
wire            fcmp_t = fcmp_res(fc_a, fc_b, exma.inst[0]);       //single precision only (a double's T: dpu_t)
// synthesis translate_off
always_ff @(posedge i_CLK) begin
    if(i_RST_n && fpu_arith_ma && ma_fcmp && fcmp_ok && !ma_pr && (fc_a !== fpu_a || fc_b !== fpu_b))
        $fatal(1, "an FCMP's operands through the vector ports differ from the scalar port's: inst=%04x", exma.inst);
end
// synthesis translate_on
//XMTRX: the file gives one row a clock, the row FTRV reads (sh4_fvec.sv's row_now: 0 in its start clock, then 1, 2,
//3 in the three it holds MA after: fv_n + 1), put at every row's place of the matrix the unit takes
wire    [1:0]   fv_row = fpu_started ? fv_n + 2'd1 : 2'd0;
logic   [511:0] fpu_xmtrx;
always_comb for(int k = 0; k < 16; k++) fpu_xmtrx[32 * k +: 32] = fr_xrow[32 * (k >> 2) +: 32];
sh4_fpr u_fpr (
    .clk(i_CLK),
    .e_we(fr_e_we), .e_wa(fr_e_wa), .e_wd(fr_e_wd), .o_we(fr_o_we), .o_wa(fr_o_wa), .o_wd(fr_o_wd),
    .st_r({st_fbank, st_fidx}), .st(fr_st), .a_r(op_ra), .a(fr_a), .b_r(op_rb), .b(fr_b), .c_bank(ma_fb), .c(fr_c),
    .mv_ea(mv_en), .mv_oa(mv_en), .mv_e(fr_mv_e), .mv_o(fr_mv_o),
    .v_bank(ma_fb), .vn(ma_vn), .vm(ma_vm), .fvn(fr_fvn), .fvm(fr_fvm), .xr(fv_row), .xrow(fr_xrow), .dbg(fr_dbg)
);
sh4_fpu u_fpu (
    .clk    (i_CLK),
    .rst    (!i_RST_n),
    .start  (fpu_go && !fpu_kill),
    .go     (fpu_go && fpu_pre),                    //(no kill in it: a kill cancels in the same clock)
    .cancel ((fpu_kill && (fpu_started || fpu_go)) || bgf_kill),
    .op     (fpu_opc),
    .op_vec (exma.cf_vec),                          //(they start from MA only)
    .op_tr  (exma.inst[4]),
    .a      (fpu_a),
    .b      (fpu_b),
    .c      (fpu_c),
    .byp_a  (byp_a_q),
    .byp_b  (byp_b_q),
    .byp_c  (byp_c_q),
    .i      (fpul_u),                                                //FPUL (FLOAT)
    .fvn    (fpu_fvn),
    .fvm    (fpu_fvm),
    .xmtrx  (fpu_xmtrx),
    .busy   (fpu_busy),
    .soon   (fpu_soon),
    .done   (fpu_done),
    .res    (fpu_res),
    .res4   (fpu_res4),
    .t      (fpu_t)
);
sh4_fpu #(.DIVU(1'b1)) u_fdiv (
    .clk    (i_CLK),
    .rst    (!i_RST_n),
    .start  (div_go && !fpu_kill),
    .go     (div_go && div_pre),
    .cancel ((fpu_kill && div_go) || bgd_kill),
    .op     (fpu_opc),
    .op_vec (1'b0),
    .op_tr  (1'b0),
    .a      (fpu_a),
    .b      (fpu_b),
    .c      (32'd0),
    .byp_a  (1'b0),
    .byp_b  (1'b0),
    .byp_c  (1'b0),
    .i      (32'd0),
    .fvn    (128'd0),
    .fvm    (128'd0),
    .xmtrx  (512'd0),
    .busy   (div_busy),
    .soon   (div_soon),
    .done   (div_done),
    .res    (div_res),
    .res4   (),
    .t      ()
);
//The double-precision unit (ma_dbl, above): its operands from the FCMP's two vector ports, as they were in its start
//clock (dc_ra = DRm, dc_rb = DRn, the register FLOAT writes and FTRC reads: it takes them a clock after start, off the
//ports' paths) and FPUL (in that clock too: a writer in WB at start has committed); fin is taken as the packet leaves
//MA (dpu_cpl), and the result stays in dpu_res for WB in the clock after
sh4_dpu u_dpu (
    .clk    (i_CLK),
    .rst    (!i_RST_n),
    .start  (dpu_go),
    .cancel (fpu_kill),
    .ack    (dpu_cpl),
    .op     (exma.inst[3:0] == 4'hD ? (exma.inst[4] ? 3'd6 : 3'd3) : exma.inst[2:0]),   //FTRC, FLOAT; FADD..FMUL, FCMP
    .rm     (fpscr_r[0]),
    .a      (dc_ra),
    .b      (dc_rb),
    .i      (fpul_r),
    .busy   (dpu_busy),
    .fin    (dpu_fin),
    .t      (dpu_t),
    .res    (dpu_res)
);
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        bgd_busy  <= 1'b0;
        bgd_armed <= 1'b0;
        bgd_ready <= 1'b0;
        bgd_dst   <= 5'd0;
    end
    else begin
        bgd_armed <= div_bg_go;
        if(div_bg_go) begin
            bgd_busy <= 1'b1;
            bgd_dst  <= {ma_fb ^ exma.fpu_dst[4], exma.fpu_dst[3:0]};
        end
        else if(bgd_kill || bgd_wr) bgd_busy <= 1'b0;
        if(bgd_kill || bgd_wr)        bgd_ready <= 1'b0;
        else if(div_done && bgd_busy) bgd_ready <= 1'b1;
    end
end
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) fpu_started <= 1'b0;
    else if(fpu_kill || !fpu_arith_ma || fpu_done || fv_last) fpu_started <= 1'b0;
    else if(fpu_go && (!fpu_bg_op || ftrv_ma)) fpu_started <= 1'b1;
end
always_ff @(posedge i_CLK) fv_n <= fpu_started ? fv_n + 2'd1 : 2'd0;
//The operation in the background: its result is written in the done clock, or the first after it in
//which WB does not write a single register (bgf_ready). Done never comes in the WB clock (bgf_armed):
//the quickest, FMUL and FLOAT, take 2.
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        bgf_busy  <= 1'b0;
        bgf_armed <= 1'b0;
        bgf_ready <= 1'b0;
        bgf_dst   <= 6'd0;
    end
    else begin
        bgf_armed <= fpu_bg_go;
        if(fpu_bg_go) begin
            bgf_busy <= 1'b1;
            bgf_dst  <= ftrv_ma ? {1'b1, ma_fb, exma.fpu_dst[1:0], 2'b00}
                                : {1'b0, ma_fb ^ exma.fpu_dst[4], exma.fpu_dst[3:0]};
        end
        else if(bgf_kill || bgf_wr) bgf_busy <= 1'b0;
        if(bgf_kill || bgf_wr)         bgf_ready <= 1'b0;
        else if(fpu_done && bgf_busy)  bgf_ready <= 1'b1;
    end
end

///////////////////////////////////////////////////////////
//////  MAC DSP Unit
////

/*
    The multiply/MAC datapath lives in u_mac_dsp so the product maps to an FPGA
    DSP block instead of the EX result mux. MACH/MACL are owned there.
    A 16x16 operation completes after one architectural clock; 32x32 completes
    after two. The accumulator addition shares the final multiply cycle.
    The instruction does not wait for it: it leaves MA as its operands and command
    are captured, launches the next cycle and retires in WB that same cycle; u_mac_dsp
    writes MACH/MACL when the product is done (a 16x16 one at once), and an instruction
    that uses MACH/MACL waits in ID until then (mac_armed, mac_dsp_busy). Only one
    multiply is ever in flight: every multiply also uses the MAC state. In the clock a
    32x32 product without accumulation is written, STS takes it from the product
    register already (mach_id/macl_id, mac_dsp_fwd): MUL.L then STS MACL issue four
    clocks apart, as on the SH-4 (software manual: MUL.L latency 4 to MACL).
*/

logic           mac_capture;     //operands are ready; latch them into the DSP pipeline stage
logic           mac_start;       //launch one multiply or multiply-accumulate operation
logic           mac_commit;      //retire one MACH/MACL command
logic   [31:0]  mac_operand_a;   //register operand or first formatted memory operand
logic   [31:0]  mac_operand_b;   //register operand or second formatted memory operand

//The multiplicand path mac_operand_a -> DSP was the sole setup-violating endpoint:
//the exma.mem_op select is fed by the deep decode/advance cone and retimed into the
//DSP input register. The operands (and the command) take one cycle in dedicated
//registers before the multiply launches, so the DSP input is a clean register read.
//mac_capture latches them as the instruction leaves MA; mac_start fires one cycle later.
assign  mac_capture  = exma.valid && !exma.fault && mac_dsp_operation &&
                       (exma.mem_op != MEM_MAC ||
                        (ma_second_access && data_response && !d_rsp_fault));
assign  mac_start     = mac_armed;
assign  mac_operand_a = exma.mem_op == MEM_MAC ? ma_first_value : exma.mac_a;
assign  mac_operand_b = (L_BUS.rsp_hit_d && exma.mem_op == MEM_MAC) ? mac_hit : mac_b_early;

assign  mac_commit = wb_valid && !mawb.fault &&         //(u_mac_dsp takes the redirect itself: i_CANCEL)
                     mawb.mac_cmd != MAC_NONE;

mac_dsp u_mac_dsp (
    .i_CLK                  (i_CLK                                          ),
    .i_RST_n                (i_RST_n                                        ),
    .i_CEN                  (cen                                            ),
    .i_CANCEL               (i_REDIRECT_VALID                               ),
    .i_START                (mac_start                                      ),
    .i_COMMIT               (mac_commit                                     ),
    .i_CLEAR                (mawb.mac_cmd == MAC_CLEAR                      ),
    .i_LOAD_MACH            (mawb.mac_cmd == MAC_LOAD_MACH                  ),
    .i_LOAD_MACL            (mawb.mac_cmd == MAC_LOAD_MACL                  ),
    .i_ACCUMULATE           (dsp_acc                                        ),
    .i_FULL_LONG_RESULT     (dsp_full                                       ),
    .i_WORD                 (dsp_word                                       ),
    .i_SIGNED               (dsp_signed                                     ),
    .i_SATURATE             (dsp_sat                                        ),
    .i_LOAD_DATA            (mawb.gpr0_data                                 ),
    .i_A                    (dsp_a                                          ),
    .i_B                    (dsp_b                                          ),
    .o_DONE                 (mac_dsp_done                                   ),
    .o_BUSY                 (mac_dsp_busy                                   ),
    .o_FWD                  (mac_dsp_fwd                                    ),
    .o_MACH_ID              (mach_id                                        ),
    .o_MACL_ID              (macl_id                                        ),
    .o_MACH                 (mach                                           ),
    .o_MACL                 (macl                                           )
);


//The whole GPR read-context register group is gone. gpr_read_ready: with its clear and
//ports_ready both proven away it was a bare cen_n resample of ifid.valid, equal to it at
//every cen_p consumer edge, its one hazard term constant-0. gpr_read_ctx_address_a/b:
//cen_n resamples of gpr_read0/1_address off an ifid/SR that cannot change again before
//the consuming cen_p edge - the routing compares (doa/dob_hit_*) now use the live
//addresses on the 10 ns budget. The read-context guarantee is structural: every cen_n
//relaunches the read for whatever IF/ID holds, so data always matches by the next cen_p.


///////////////////////////////////////////////////////////
//////  Pipeline State Update
////

/*
    This block owns architectural-edge advancement and WB commit.
    MA completion loads mawb first; only the registered WB packet commits.
    WB samples architectural state and writes GPR storage on the next edge.
    External redirect flushes all packets and restarts IF at the supplied PC.
    A precise fault flushes younger work and waits for that redirect.
    Reset values follow manual table 2.1, p.22.
*/

always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        //R7 reset strip: pure VALUE lanes (pc/inst/operand/data/address words) carry NO
        //reset arm - every consumer is gated by a valid/we/armed control bit that IS
        //reset, so pre-first-load garbage is never architecturally consumed. Dropping
        //the async-clear pin off the wide lanes shrinks the core_rst_n tree (3291 loads)
        //and unblocks physical-synthesis retiming across the data registers.
        ifid.valid       <= 1'b0;
        ifid.fetch_fault <= 1'b0;
        ifid.delay_slot  <= 1'b0;
        ifid.pd          <= '0;
        idex.valid          <= 1'b0;
        idex.delay_slot     <= 1'b0;
        idex.pair_taken     <= 1'b0;
        fwd_lane_a          <= FWD_NONE;   //EX-head lane picks (shadow words = R7 strip)
        fwd_lane_b          <= FWD_NONE;
        fwd_lane_st         <= FWD_NONE;
        fwd_lane_a_agu      <= 2'b00;
        fwd_lane_b_agu      <= 2'b00;
        fwd_lane_a_idx      <= FWD_NONE;
        fwd_lane_b_idx      <= FWD_NONE;
        fwd_g1_a            <= 1'b0;
        fwd_g1_b            <= 1'b0;
        fwd_g1_st           <= 1'b0;
        fwd_wbsel_a_agu     <= 1'b0;
        fwd_wbsel_b_agu     <= 1'b0;
        fwd_wbsel_a_idx     <= 1'b0;
        fwd_wbsel_b_idx     <= 1'b0;
        fwd_dep_a           <= 1'b0;
        fwd_dep_b           <= 1'b0;
        fwd_dep_st          <= 1'b0;
        fwd_dep_a_agu       <= 1'b0;
        fwd_dep_b_agu       <= 1'b0;
        fwd_dep_a_idx       <= 1'b0;
        fwd_dep_b_idx       <= 1'b0;
        idex.src_a_used     <= 1'b0;
        idex.src_a_id       <= 5'd0;
        idex.src_b_used     <= 1'b0;
        idex.src_b_id       <= 5'd0;
        idex.store_used     <= 1'b0;
        idex.store_id       <= 5'd0;
        idex.gpr0_we        <= 1'b0;
        idex.gpr0_dst       <= 5'd0;
        idex.gpr1_we        <= 1'b0;
        idex.gpr1_dst       <= 5'd0;
        idex.alu_op         <= alu_op_t'(0);
        idex.alu_class      <= alu_class_t'(0);
        idex.mem_op         <= mem_op_t'(0);
        idex.mem_size       <= mem_size_t'(0);
        idex.addr_op        <= addr_op_t'(0);
        idex.load_signed    <= 1'b0;
        idex.byte_op        <= byte_op_t'(0);
        idex.is_data        <= 1'b0;
        idex.agu_en_mode    <= 2'd0;
        idex.br_mode        <= 2'd0;
        idex.branch_op      <= branch_op_t'(0);
        idex.branch_delayed <= 1'b0;
        idex.pr_link        <= 1'b0;
        idex.pr_we          <= 1'b0;
        idex.ctrl_dst       <= ctrl_dst_t'(0);
        idex.mac_cmd        <= mac_cmd_t'(0);
        idex.div_op         <= div_op_t'(0);
        idex.t_write_decode <= 1'b0;
        idex.t_decode_value <= 1'b0;
        idex.s_write_decode <= 1'b0;
        idex.s_decode_value <= 1'b0;
        idex.fpu_op         <= FOP_NONE;
        idex.fpu_dst        <= 6'd0;
        idex.fpu_first      <= 1'b0;
        idex.fschg          <= 1'b0;
        ex_st               <= 2'd0;
        idex.event_trapa    <= 1'b0;
        idex.event_rte      <= 1'b0;
        idex.event_sleep    <= 1'b0;
        idex.event_ldtlb    <= 1'b0;
        idex.fetch_fault    <= 1'b0;
        idex.illegal        <= 1'b0;
        idex.privileged     <= 1'b0;
        idex_en_agu      <= 1'b0;
        idex_en_idx      <= 1'b0;
        idex_pair4_agu   <= 1'b0;
        idex_pair4_idx   <= 1'b0;
        br_mode_q        <= 2'd0;
        br_mode_agu      <= 2'd0;
        br_mode_idx      <= 2'd0;
        idex_br_dslot_agu <= 1'b0;
        idex_br_dslot_idx <= 1'b0;
        agu_base_own     <= 1'b0;
        tgt_fired_q      <= 1'b0;
        ifid_valid_agu   <= 1'b0;
        ifid_valid_idx   <= 1'b0;
        exma.valid        <= 1'b0;
        exma.delay_slot   <= 1'b0;
        exma.gpr0_we      <= 1'b0;
        exma.gpr0_dst     <= 5'd0;
        exma.gpr1_we      <= 1'b0;
        exma.gpr1_dst     <= 5'd0;
        exma.mem_op       <= mem_op_t'(0);
        exma.mem_size     <= mem_size_t'(0);
        exma.load_signed  <= 1'b0;
        exma.byte_op      <= byte_op_t'(0);
        exma.store_wstrb  <= 4'd0;
        exma.mac_cmd      <= mac_cmd_t'(0);
        exma.mac_saturate <= 1'b0;
        exma.pr_we        <= 1'b0;
        exma.ctrl_dst     <= ctrl_dst_t'(0);
        exma.t_we         <= 1'b0;
        exma.t_data       <= 1'b0;
        exma.s_we         <= 1'b0;
        exma.s_data       <= 1'b0;
        exma.mq_we        <= 2'd0;
        exma.mq_data      <= 2'd0;
        exma.fpu_op       <= FOP_NONE;
        exma.arith        <= 1'b0;
        op_ma             <= 1'b0;
        exma.fpu_dst      <= 6'd0;
        exma.fpu_wm       <= 10'd0;
        exma.fpu_first    <= 1'b0;
        exma.fschg          <= 1'b0;
        exma.event_trapa  <= 1'b0;
        exma.event_rte    <= 1'b0;
        exma.event_sleep  <= 1'b0;
        exma.event_ldtlb  <= 1'b0;
        exma.fault        <= 1'b0;
        exma.fault_cause  <= 3'd0;
        exma.fault_write  <= 1'b0;
        mawb.valid        <= 1'b0;
        mawb.delay_slot   <= 1'b0;
        mawb.gpr0_we      <= 1'b0;
        mawb.gpr0_dst     <= 5'd0;
        mawb.gpr1_we      <= 1'b0;
        mawb.gpr1_dst     <= 5'd0;
        mawb.mac_cmd      <= mac_cmd_t'(0);
        mawb.mac_saturate <= 1'b0;
        mawb.pr_we        <= 1'b0;
        mawb.ctrl_dst     <= ctrl_dst_t'(0);
        mawb.t_we         <= 1'b0;
        mawb.t_data       <= 1'b0;
        mawb.s_we         <= 1'b0;
        mawb.s_data       <= 1'b0;
        mawb.mq_we        <= 2'd0;
        mawb.mq_data      <= 2'd0;
        mawb.fpu_op       <= FOP_NONE;
        mawb.fw_he        <= 1'b0;     //(read without valid)
        mawb.fw_ho        <= 1'b0;
        mawb.fpu_dst      <= 6'd0;
        mawb.fpu_first    <= 1'b0;
        mawb.fschg          <= 1'b0;
        mawb.event_trapa  <= 1'b0;
        mawb.event_rte    <= 1'b0;
        mawb.event_sleep  <= 1'b0;
        mawb.event_ldtlb  <= 1'b0;
        mawb.fault        <= 1'b0;
        mawb.fault_cause  <= 3'd0;
        mawb.fault_write  <= 1'b0;
        fetch_pending   <= 1'b0;
        fetch_drop      <= 1'b0;
        tgt_pend        <= 1'b0;
        tgt_open        <= 1'b0;
        fault_hold      <= 1'b0;
        fpc_s           <= 2'd0;
        fpc_h           <= RESET_PC;
        fpc_t           <= 32'd0;
        fpc_f           <= 32'd0;
        fpc_f2          <= 32'd0;
        fpc_a           <= 32'd0;
        fpp_s           <= 1'b0;
        fpp_1           <= 1'b0;
        fpp_h           <= 32'd0;
        pair_ready      <= 1'b0;
        ifid_fold       <= 1'b0;
        ifid_frd        <= 1'b0;
        fold_last_dbr   <= 1'b0;
        pair_s          <= 1'b0;
        pair_pc_h       <= 32'd0;
        pair_inst_h     <= 16'd0;
        pair_pd_h       <= '0;
        bq_first        <= 1'b0;
        bq_second       <= 1'b0;
        bq_s            <= 1'b0;
        bq_strong_h     <= 1'b0;
        bq_tgt_h        <= '0;
        arm_v           <= 1'b0;
        arm_s           <= 1'b0;
        arm_tgt_h       <= '0;
        pair_pred_c     <= 1'b0;
        pair_pred_h     <= 1'b0;
        pair_pstrong_h  <= 1'b0;
        pair_ptgt_h     <= '0;
        ifid.pred       <= 1'b0;
        ifid_ptgt       <= '0;
        ifid_pstrong    <= 1'b0;
        idex_pred       <= 1'b0;
        idex_pm         <= 4'd0;
        idex_pstrong    <= 1'b0;
        mac_armed         <= 1'b0;
        agu_base_q        <= 32'd0;
        au_addend_q       <= 32'd0;
        r_s             <= 1'b0;   //running SR.S flag; resyncs to committed SR on first drain
        r_m             <= 1'b0;   //running SR.M flag; resyncs to committed SR on first drain
        r_q             <= 1'b0;   //running SR.Q flag; resyncs to committed SR on first drain
        pr              <= 32'd0; //MACH/MACL reset inside u_mac_dsp
        o_EXC_VALID          <= 1'b0;
        o_EXC_CAUSE          <= EXC_NONE;
        o_EXC_PC             <= 32'd0;
        o_EXC_IN_DELAY_SLOT  <= 1'b0;
        o_EXC_ACCESS_WRITE   <= 1'b0;
        o_EXC_ACCESS_ADDR    <= 32'd0;
        o_TRAPA_VALID        <= 1'b0;
        o_TRAPA_IMM          <= 8'd0;
        o_RTE_VALID          <= 1'b0;
        o_SLEEP_VALID        <= 1'b0;
        o_LDTLB_VALID        <= 1'b0;
        o_RETIRE_VALID       <= 1'b0;
        retire_int_defer     <= 1'b0;
        o_RETIRE_PC          <= 32'd0;
        o_RETIRE_INST        <= 16'd0;

        o_RETIRE_GPR_WE      <= 1'b0;
        o_RETIRE_GPR         <= 5'd0;
        o_RETIRE_GPR_DATA    <= 32'd0;
        o_RETIRE_GPR1_WE     <= 1'b0;
        o_RETIRE_GPR1        <= 5'd0;
        o_RETIRE_GPR1_DATA   <= 32'd0;
        o_RETIRE_PART        <= 1'b0;
        o_RETIRE_FOLD        <= 1'b0;
        o_RETIRE_INST2       <= 16'd0;
    end
    else begin if(cen) begin
        //Event and trace outputs pulse for one enabled clock.
        o_EXC_VALID         <= 1'b0;
        o_EXC_ACCESS_WRITE  <= 1'b0;
        o_TRAPA_VALID       <= 1'b0;
        o_RTE_VALID         <= 1'b0;
        o_SLEEP_VALID       <= 1'b0;
        o_LDTLB_VALID       <= 1'b0;
        o_RETIRE_VALID      <= 1'b0;
        retire_int_defer    <= 1'b0;
        o_RETIRE_GPR_WE     <= 1'b0;
        o_RETIRE_GPR1_WE    <= 1'b0;

        //External reset/exception control has priority over all internal advancement.
        //ifid / fetch_pc / fetch_pending / fetch_drop moved to the railed capture block
        //at the tail of this process (their redirect terms are folded into the rails).
        if(i_REDIRECT_VALID) begin
            idex          <= '0;
            idex_en_agu      <= 1'b0;
            idex_en_idx      <= 1'b0;
            idex_pair4_agu   <= 1'b0;
            idex_pair4_idx   <= 1'b0;
            idex_br_dslot_agu <= 1'b0;
            idex_br_dslot_idx <= 1'b0;
            fwd_lane_a    <= FWD_NONE;
            fwd_lane_b    <= FWD_NONE;
            fwd_lane_st   <= FWD_NONE;
            fwd_lane_a_agu<= 2'b00;
            fwd_lane_b_agu<= 2'b00;
            fwd_lane_a_idx<= FWD_NONE;
            fwd_lane_b_idx<= FWD_NONE;
            fwd_g1_a      <= 1'b0;
            fwd_g1_b      <= 1'b0;
            fwd_g1_st     <= 1'b0;
            fwd_wbsel_a_agu <= 1'b0;
            fwd_wbsel_b_agu <= 1'b0;
            fwd_wbsel_a_idx <= 1'b0;
            fwd_wbsel_b_idx <= 1'b0;
            fwd_dep_a     <= 1'b0;
            fwd_dep_b     <= 1'b0;
            fwd_dep_st    <= 1'b0;
            fwd_dep_a_agu <= 1'b0;
            fwd_dep_b_agu <= 1'b0;
            fwd_dep_a_idx <= 1'b0;
            fwd_dep_b_idx <= 1'b0;
            exma          <= '0;
            op_ma         <= 1'b0;
            mawb          <= '0;
            fault_hold    <= 1'b0;
            r_s           <= i_SR[1];   //SR.S (exception/RTE entry: resync running flags to committed SR)
            r_m           <= i_SR[9];   //SR.M
            r_q           <= i_SR[8];   //SR.Q
            mac_armed         <= 1'b0;  //(u_mac_dsp drops what was not retired: i_CANCEL)
        end
        else begin
            //WB is the sole normal commit point for registers and state events.
            if(wb_valid) begin
                if(mawb.fault) begin
                    //Fault metadata identifies the instruction and delay-slot state.
                    o_EXC_VALID         <= 1'b1;
                    o_EXC_CAUSE         <= mawb.fault_cause;
                    o_EXC_PC            <= mawb.pc;
                    o_EXC_IN_DELAY_SLOT <= mawb.delay_slot;
                    o_EXC_ACCESS_WRITE  <= mawb.fault_write;
                    o_EXC_ACCESS_ADDR   <= mawb.fault_addr;
                end
                else begin
                    //Write lane zero normally carries the instruction's main result.
                    if(mawb.gpr0_we) begin
                        if(mawb.gpr0_dst == 5'd0) gpr_r0_bank0 <= mawb.gpr0_data;
                        if(mawb.gpr0_dst == 5'd8) gpr_r0_bank1 <= mawb.gpr0_data;
                        o_RETIRE_GPR_WE   <= 1'b1;
                        o_RETIRE_GPR      <= mawb.gpr0_dst;
                        o_RETIRE_GPR_DATA <= mawb.gpr0_data;
                    end
                    //Write lane one carries address updates from pre/post addressing.
                    if(mawb.gpr1_we) begin
                        if(mawb.gpr1_dst == 5'd0) gpr_r0_bank0 <= mawb.gpr1_data;
                        if(mawb.gpr1_dst == 5'd8) gpr_r0_bank1 <= mawb.gpr1_data;
                        if(!mawb.gpr0_we && !mawb.fold) begin   //(a fold's lane 1 is the second instruction's)
                            o_RETIRE_GPR_WE   <= 1'b1;
                            o_RETIRE_GPR      <= mawb.gpr1_dst;
                            o_RETIRE_GPR_DATA <= mawb.gpr1_data;
                        end
                        //SH-4 port: lane one always on its own trace port too (the trace bench)
                        o_RETIRE_GPR1_WE   <= 1'b1;
                        o_RETIRE_GPR1      <= mawb.gpr1_dst;
                        o_RETIRE_GPR1_DATA <= mawb.gpr1_data;
                    end
                    //MACH/MACL commit inside u_mac_dsp, driven by mac_commit below.
                    if(mawb.pr_we) pr <= mawb.pr_data;
                    o_TRAPA_VALID <= mawb.event_trapa;
                    o_TRAPA_IMM   <= mawb.inst[7:0];
                    o_RTE_VALID   <= mawb.event_rte;
                    o_SLEEP_VALID <= mawb.event_sleep;
                    o_LDTLB_VALID <= mawb.event_ldtlb;
                end

                if(!mawb.fault) begin
                    o_RETIRE_VALID <= 1'b1;
                    o_RETIRE_PC    <= mawb.pc;
                    o_RETIRE_INST  <= mawb.inst;
                    o_RETIRE_PART  <= mawb.fpu_first;
                    o_RETIRE_FOLD  <= mawb.fold;
                    o_RETIRE_INST2 <= mawb.finst;
                    retire_int_defer <= mawb.dbr;    //slot still owed: defer acceptance
                end
            end

            //MA/WB is a real stage register; WB commits the previous packet. It loads every clock (2026-12-26): while MA
            //waits the packet is empty, its valid and register writes clear, and nobody reads the rest of it. So the
            //operand cache's hit (ma_complete) reaches five flip-flops, not the clear of 300.
            mawb         <= ma_result;
            mawb.valid   <= ma_complete && exma.valid;
            mawb.gpr0_we <= ma_complete && ma_result.gpr0_we;
            mawb.gpr1_we <= ma_complete && ma_result.gpr1_we;
            mawb.fw_he   <= ma_complete && ma_result.fw_he;     //(the FPU registers' forwards take these without valid)
            mawb.fw_ho   <= ma_complete && ma_result.fw_ho;

            //EX/MA advances after non-memory work or a completed memory response.
            //EX/MA uses exma_allow as a direct clock-enable and loads ex_result
            //unconditionally; only valid is gated by ex_advance, keeping the deep
            //ex_advance cone off the exma data paths (notably exma.mem_op, which
            //selects the DSP operand). A non-advancing slot is valid=0; the else
            //memory state machine only runs when exma.valid is set, and every other
            //consumer gates on exma.valid, so the data fields are don't-care. (Not gpr0_we and gpr1_we: they are clear
            //in an empty packet, see below.)
            //u_ma_seq owns data_req_sent / ma_second_access / ma_first_value and the
            //phase-two request; this block keeps only the DSP arming state.
            if(exma_allow) begin
                exma             <= ex_result;
                exma.valid       <= ex_advance;
                exma.arith       <= ex_result.arith && ex_advance;     //(likewise)
                op_ma            <= ex_result.arith && ex_advance;
                exma.gpr0_we     <= ex_result.gpr0_we && ex_advance;   //an empty packet writes no register (nor does a
                exma.gpr1_we     <= ex_result.gpr1_we && ex_advance;   //faulting one): the forwards look at these alone
            end
            else op_ma <= op_ma && !(fpu_go && !fpu_done);     //(held: until fpu_started, whose own terms these are)
            //Latch the operands and the command as the multiply leaves MA (mac_capture
            //implies ma_complete); it launches from dsp_a/dsp_b the next cycle, when
            //exma already holds the next instruction.
            //(2026-12-28: taken in every clock. mac_start, a clock after mac_capture, is the only reader, and what they
            //hold by then is that clock's; their enable was made of the operand cache's hit)
            mac_armed <= mac_capture;
            begin
                dsp_a      <= mac_operand_a;
                dsp_b      <= mac_operand_b;
                dsp_acc    <= exma.mac_cmd == MAC_ACCUM_L || exma.mac_cmd == MAC_ACCUM_W;
                dsp_full   <= exma.mac_cmd == MAC_DMULS_L || exma.mac_cmd == MAC_DMULU_L;
                dsp_word   <= exma.mac_cmd == MAC_MULS_W || exma.mac_cmd == MAC_MULU_W ||
                              exma.mac_cmd == MAC_ACCUM_W;
                dsp_signed <= !(exma.mac_cmd == MAC_MULU_W || exma.mac_cmd == MAC_DMULU_L);
                dsp_sat    <= exma.mac_saturate;
            end

            //(the running SR.T, r_t and its copies: their own block after this one, r_t_d)

            //Running SR.S/M/Q latches - same model as r_t (deposit leaving EX, hold across
            //bubbles, resync to committed SR on drain). SETS/CLRS (S) and DIV0S/DIV0U/DIV1
            //(M/Q) all produce in EX, so unlike r_t there is no byte-RMW (MA) producer. Drain
            //listed first so an EX write the same edge wins (newest). Closes the 2-ahead hole
            //that the old i_SR+exma forward still left open for S/M/Q (would mis-run a cacheable
            //DIV1 or MAC chain at 2-apart spacing - the same flavor as the cached DT;BF bug).
            if(!exma.valid && !mawb.valid) begin r_s <= i_SR[1]; r_m <= i_SR[9]; r_q <= i_SR[8]; end
            if(ex_advance && idex.s_write_decode) r_s <= idex.s_decode_value;
            if(ex_advance && div_mq_we[1])        r_m <= div_mq_data[1];
            if(ex_advance && div_mq_we[0])        r_q <= div_mq_data[0];

            //RTE flag deposit AT THE RTE'S OWN EX EXIT: the manual orders the restore
            //BEFORE the delay slot (sw manual 8.2.53 p.241 - "the slot uses the SR
            //restored"), so RTE deposits the SSR flags like any EX flag writer and the
            //slot (next in EX) reads them restored. This also fixes the ibara stale-T
            //wrong-branch bug (hs3_interrupt_tbit_bug.md): a handler's T/S/M/Q clobber
            //leaked into the first post-RTE consumer, one cycle ahead of the drain
            //resync. A same-edge ALU deposit cannot coexist (one packet in EX); a later
            //kill of the RTE heals through the i_REDIRECT_VALID resync above.
            if(ex_advance && idex.event_rte) begin
                r_s <= i_SSR[1];
                r_m <= i_SSR[9];
                r_q <= i_SSR[8];
            end

            //ID/EX uses idex_allow as a direct clock-enable and loads operands
            //unconditionally; only valid is gated by id_issue. This keeps the deep
            //id_issue cone off the 32-bit operand data paths (it previously selected
            //the bubble-clear mux). An unissued slot is valid=0, and every consumer
            //gates on idex.valid, so its data fields are don't-care.
            if(idex_allow) begin
                idex             <= id_decode;
                idex.immediate   <= imm_br;                    //(read by the branches alone)
                idex.valid       <= id_issue;
                idex.is_data     <= id_issue && (id_decode.mem_op != MEM_NONE);  //AGU select, pre-decoded in ID (mirrors valid)
                //AGU addend gate, pre-decoded in ID: base-only modes (REG/POSTINC/MAC, and NONE)
                //NULL the addend, all others FORCE it. Registered so the EX addr_op decode leaves the
                //idex.addr_op -> AGU i_AGU_B/o_ADDR carry cone (the 5 ns bram_addr path). See 1a/1b.
                //(EARLY_TGT) Branches (addr_op NONE) reuse the gate for their EARLY TARGET: PC-relative
                //forms and BRAF/BSRF add the immediate (target / pc+4) to the base (0 / Rn);
                //JMP/JSR/RTS/RTE take the base alone.
                idex.agu_en_mode <= (id_decode.addr_op == ADDR_NONE) ? {1'b0, id_br_addend} :
                                    (id_decode.addr_op == ADDR_REG     ||
                                     id_decode.addr_op == ADDR_POSTINC ||
                                     id_decode.addr_op == ADDR_MAC) ? 2'd0 : 2'd1;
                idex.br_mode     <= id_issue ? id_br_mode : 2'd0;
                //Prediction: checked in EX unless this is the slot of a branch that is taken at this edge (then the
                //branch has checked it, or redirects); a pair's first half leaves it to the second.
                idex_pred        <= id_issue && ifid.pred && !id_split_first &&
                                    !(iss_dbr && branch_taken) &&
                                    !(split_q && split_slot && split_taken);
                idex_pm          <= {ifid_ptgt[31:25] == id_bt_tgt[31:25], ifid_ptgt[24:17] == id_bt_tgt[24:17],
                                     ifid_ptgt[16:9]  == id_bt_tgt[16:9],
                                     ifid.pred && !id_decode.branch_delayed &&
                                     (id_decode.branch_op == BR_BT || id_decode.branch_op == BR_BF) &&
                                     ifid_ptgt[8:1] == id_bt_tgt[8:1]};
                idex_pstrong     <= ifid_pstrong;
                idex_pr          <= pr_id;
                idex_en_agu      <= id_agu_en;     //(whether the packet issues or not, see id_agu_en)
                idex_en_idx      <= id_agu_en;
                idex_pair4_agu   <= id_pair4 && !ma_second_nx;
                idex_pair4_idx   <= id_pair4 && !ma_second_nx;
                idex_br_dslot_agu <= id_decode.branch_delayed;
                idex_br_dslot_idx <= id_decode.branch_delayed;
                //Pre-decoded address-update addend (see au_addend_q declaration).
                au_addend_q <= id_au;
                //Slot marking, same edge its branch resolves in EX (a delayed branch
                //cannot leave EX without the slot issuing - see ex_complete). The taken
                //bit rides the PACKET: shared in-flight state was cleared by an older
                //NOT-taken pair's slot commit (the vec_0 wrong-resume bug).
                //(idex_allow has a valid EX packet leave at this edge; if nothing issues behind it, idex is not valid)
                if(idex.valid && idex.branch_op != BR_NONE && branch_delayed) begin
                    idex.delay_slot <= 1'b1;
                    idex.pair_taken <= branch_taken;
                    //Illegal-slot law (sw manual section 8, Delay_Slot): every
                    //PC-changer - BF/BT/BRA/BSR/JMP/JSR/RTS/RTE/TRAPA/BF-S/BT-S/
                    //BRAF/BSRF - faults BEFORE execution in a delay slot. Degrade
                    //to a plain illegal op (branch/event effects neutralized); the
                    //delay_slot flag just set maps it to EV_ILLEGAL_SLOT (0x1A0).
                    if(id_decode.branch_op != BR_NONE || id_decode.event_trapa) begin
                        idex.illegal        <= 1'b1;
                        idex.branch_op      <= BR_NONE;
                        idex.branch_delayed <= 1'b0;
                        idex.event_rte      <= 1'b0;
                        idex.event_trapa    <= 1'b0;
                    end
                end
                //SH-4 port: the second half of a micro-op pair whose first half was a slot
                //is the rest of the slot (its successor is the branch's).
                if(split_q && split_slot) begin
                    idex.delay_slot <= 1'b1;
                    idex.pair_taken <= split_taken;
                end
            end
            //Operand captures on the PER-CLUSTER idex_allow duplicates (identical value,
            //placement-local enables). Written after the main load so they own the field.
            if(idex_allow_opa) idex.src_a_value <= id_src_a_value;
            if(ex_st == 2'd1 || ex_st == 2'd2) st_sh <= ex_st[0] ? fpu_res : div_res;
            if(idex_allow_opb) begin
                idex.src_b_value <= id_src_b_value;
                idex.store_value <= id_store_value;
                ex_st <= st_soon_f ? 2'd1 : st_soon_d ? 2'd2 : 2'd0;    //(a packet that did not issue is not valid)
            end
            else if(ex_st != 2'd0) ex_st <= 2'd3;

            //AGU base shadow load. agu_base_q is the registered i_AGU_A base (the fetch PC rides the
            //separate i_FETCH_PC mux, so this carries ONLY the data EA base / MAC/RMW 2nd-access addr):
            //  1. MAC/RMW 2nd access (EA2 / RMW write addr) - rides the REGISTERED exma field, NOT the
            //     live AGU output (keeps idex.addr_op->o_ADDR off this load, Route A). That cycle is
            //     always a stall (exma incomplete -> idex_allow=0), so it is caught here first. NOTE:
            //     TAS.B (BYTE_TST) is excluded here and instead HOLDS its base (else branch below).
            //  2. Otherwise, on an advance, load id_src_a_value (the fresh EA base); a stalled data op
            //     holds (idex_allow=0). Non-data instrs load a harmless base (unused, i_USE_BASE=0).
            //The hold-load wins, else an idex_allow advance loads the fresh EA base.
            if(agu_ce)
                agu_base_q <= agu_base_d;

            //EX-head forward state. Lanes latch at issue; FWD_WB, the WB view, is
            //set at issue for a load release (id_lane == FWD_WB), or at the
            //producer's drain edge (exma_allow under a held consumer; self-holds).
            //The shadow captures the mawb word on the first wbsel cycle (reg->reg,
            //CE from FFs only); fwd_dep_* = wbsel one held-cycle later flips the
            //fold from the one-live-cycle mawb word to the parked shadow. The deep
            //idex_allow/exma_allow cones ride ONLY these 1-bit Ds.
            fwd_lane_a      <= fwd_lane_a_d;        //(id_lane_* at issue, else FWD_WB at the drain edge)
            fwd_lane_b      <= fwd_lane_b_d;
            fwd_lane_st     <= fwd_lane_st_d;
            if(!fwd_dep_a  && fwd_wbsel_a ) fwd_shadow_a  <= fwd_mawb_word_a;
            if(!fwd_dep_b  && fwd_wbsel_b ) fwd_shadow_b  <= fwd_mawb_word_b;
            if(!fwd_dep_st && fwd_wbsel_st) fwd_shadow_st <= fwd_mawb_word_st;
            if(idex_allow) begin
                fwd_g1_a        <= id_lane_a  == FWD_EXMA_G1;
                fwd_g1_b        <= id_lane_b  == FWD_EXMA_G1;
                fwd_g1_st       <= id_lane_st == FWD_EXMA_G1;
                fwd_lane_a_agu  <= {id_lane_a != FWD_NONE, id_lane_a == FWD_EXMA_G1};
                fwd_lane_b_agu  <= {id_lane_b != FWD_NONE, id_lane_b == FWD_EXMA_G1};
                fwd_lane_a_idx  <= id_lane_a;
                fwd_lane_b_idx  <= id_lane_b;
                fwd_wbsel_a_agu <= id_lane_a  == FWD_WB;
                fwd_wbsel_b_agu <= id_lane_b  == FWD_WB;
                fwd_wbsel_a_idx <= id_lane_a  == FWD_WB;
                fwd_wbsel_b_idx <= id_lane_b  == FWD_WB;
                fwd_dep_a       <= 1'b0;
                fwd_dep_b       <= 1'b0;
                fwd_dep_st      <= 1'b0;
                fwd_dep_a_agu   <= 1'b0;
                fwd_dep_b_agu   <= 1'b0;
                fwd_dep_a_idx   <= 1'b0;
                fwd_dep_b_idx   <= 1'b0;
            end
            else begin
                //held consumer: the drain edge switches the port to the WB view (the lanes themselves: fwd_lane_*_d)
                if(fwd_lane_a  != FWD_NONE && exma_allow) begin fwd_wbsel_a_agu <= 1'b1; fwd_wbsel_a_idx <= 1'b1; end
                if(fwd_lane_b  != FWD_NONE && exma_allow) begin fwd_wbsel_b_agu <= 1'b1; fwd_wbsel_b_idx <= 1'b1; end
                if(fwd_wbsel_a ) begin fwd_dep_a  <= 1'b1; fwd_dep_a_agu <= 1'b1; fwd_dep_a_idx <= 1'b1; end
                if(fwd_wbsel_b ) begin fwd_dep_b  <= 1'b1; fwd_dep_b_agu <= 1'b1; fwd_dep_b_idx <= 1'b1; end
                if(fwd_wbsel_st) fwd_dep_st <= 1'b1;
            end

            //Recognized WB fault kills younger packets and blocks further requests.
            //u_ma_seq clears its own state from ma_flush (= this same condition).
            //ifid / fetch_drop moved to the railed capture block below (folded in).
            if(wb_valid && mawb.fault) begin
                idex          <= '0;
                idex_en_agu      <= 1'b0;
                idex_en_idx      <= 1'b0;
                idex_pair4_agu   <= 1'b0;
                idex_pair4_idx   <= 1'b0;
                idex_br_dslot_agu <= 1'b0;
                idex_br_dslot_idx <= 1'b0;
                fwd_lane_a    <= FWD_NONE;
                fwd_lane_b    <= FWD_NONE;
                fwd_lane_st   <= FWD_NONE;
                fwd_lane_a_agu<= 2'b00;
                fwd_lane_b_agu<= 2'b00;
                fwd_lane_a_idx<= FWD_NONE;
                fwd_lane_b_idx<= FWD_NONE;
                fwd_g1_a      <= 1'b0;
                fwd_g1_b      <= 1'b0;
                fwd_g1_st     <= 1'b0;
                fwd_wbsel_a_agu <= 1'b0;
                fwd_wbsel_b_agu <= 1'b0;
                fwd_wbsel_a_idx <= 1'b0;
                fwd_wbsel_b_idx <= 1'b0;
                fwd_dep_a     <= 1'b0;
                fwd_dep_b     <= 1'b0;
                fwd_dep_st    <= 1'b0;
                fwd_dep_a_agu <= 1'b0;
                fwd_dep_b_agu <= 1'b0;
                fwd_dep_a_idx <= 1'b0;
                fwd_dep_b_idx <= 1'b0;
                exma          <= '0;
                op_ma         <= 1'b0;
                mawb          <= '0;
                mac_armed     <= 1'b0;  //a multiply captured behind the fault does not launch
                fault_hold    <= 1'b1;
            end
        end

        //IF/ID + fetch-slot captures, RAILED. One flat CE / data select per register,
        //picked from the rl_* composition rails in two LUT levels (lp_* nets) - the old
        //redirect-branch / branch-clear / accept / issue / fault writes above are ALL
        //folded into these rails with their priorities preserved. Placed last in the
        //process, replacing the last-write-wins overrides it absorbs.
        //ifid's data fields ride the advance rails' picks, wider than ifid_ld and pair_serve (see there).
        //IF/ID valid/data SPLIT: only the valid bit needs the zero arm (redirect / WB
        //fault / branch clear / issue drain) - every data-field consumer is gated on
        //ifid.valid (or reads junk harmlessly: the GPR read-ahead, hazard terms under
        //id_issue). The 89-bit data cluster rides the load-only enable (a placement-
        //local keep duplicate), halving the deep CE net's fanout.
        ifid.valid <= ifid_valid_nx;
        if(pair_serve_dat) begin
            //Held sibling insert: register-sourced, exclusive with the response insert.
            ifid.pc          <= pair_pc;
            ifid.inst        <= pair_inst;
            ifid.fetch_fault <= 1'b0;     //a pair is never captured from a faulted response
            ifid.delay_slot  <= 1'b0;
            ifid.pd          <= pair_pd;
            ifid_fold        <= 1'b0;
            ifid_frd         <= 1'b0;
            ifid.pred        <= pair_pred;
            ifid_ptgt        <= pair_ptgt;
            ifid_pstrong     <= pair_pstrong;
        end
        else if(ifid_ld_dat) begin
            ifid.pc          <= tgt_pend ? fetch_pc : fetch_pending_pc; //a tagged target's PC is fetch_pc itself (lagging)
            ifid.inst        <= i_rsp_inst;
            ifid.fetch_fault <= i_rsp_fault;
            ifid.delay_slot  <= 1'b0;
            ifid.pd          <= pd_fetch; //predecoded source routing rides the instruction
            ifid.pd.st_used  <= pd_fetch.st_used || (fold_rsp && fold_side_rd(i_rsp_sib));  //a fold's source: store slot
            ifid_fold        <= fold_rsp;
            ifid_frd         <= fold_rd_rsp;
            ifid_finst       <= i_rsp_sib;
            ifid.pred        <= bp_p1_ok || (fold_rsp && bp_p2_any);   //(a fold: F is its slot, inside)
            ifid_ptgt        <= bq_tgt;
            ifid_pstrong     <= bq_strong;
        end

        //Fetch-pair slot: kill > capture > serve-consume. A tagged-target capture at its
        //branch's redirect edge wins over the branch clear (the held wrong-path pair dies,
        //the target's sibling takes the slot); pair_capture is 0 on every untagged clear.
        if(i_REDIRECT_VALID || wb_fault_kill) pair_ready <= 1'b0;
        else if(pair_capture)                 pair_ready <= 1'b1;
        else if(ifid_clr)                     pair_ready <= 1'b0;
        else if(pair_serve)                   pair_ready <= 1'b0;
        if(i_REDIRECT_VALID || wb_fault_kill || redir_eff) fold_last_dbr <= 1'b0;
        else if(pair_serve)                                fold_last_dbr <= pair_pd.is_dbr;
        else if(ifid_ld)                                   fold_last_dbr <= pd_fetch.is_dbr && !fold_rsp;
        pair_s         <= pair_s_nx;                   //(at a capture fetch_pc, next clock's fpc_h, is the sibling's PC)
        pair_inst_c    <= i_rsp_sib;
        pair_pd_c      <= pd_fetch_sib;
        pair_pred_c    <= bq_second && !br_spec && !pd_fetch_sib.is_dbr;   //bp_p2_ok at a capture
        pair_pc_h      <= pair_pc;
        pair_inst_h    <= pair_inst;
        pair_pd_h      <= pair_pd;
        pair_ptgt_h    <= pair_ptgt;
        pair_pstrong_h <= pair_pstrong;
        pair_pred_h    <= pair_pred;
        //Prediction state. The entry of the fetch being fired; the target still to be asked for.
        if(fetch_free) begin                      //(a fetch can fire only then; if none does, no entry is read)
            bq_first  <= !br_spec && bt_hit && (bt_meta_q[8] == bp_key[1]);
            bq_second <= !br_spec && bt_hit && bt_meta_q[8] && !bp_key[1];
        end
        bq_s        <= fetch_free;
        bq_strong_c <= bt_meta_q[9];
        bq_tgt_c    <= bt_tgt_q;
        bq_strong_h <= bq_strong;
        bq_tgt_h    <= bq_tgt;
        arm_v     <= arm_v_nx;
        arm_s     <= arm_s_nx;
        arm_tgt_h <= arm_tgt;
        if(bp_cancel) begin
            ifid.pred <= 1'b0;
            pair_pred_c <= 1'b0;
            pair_pred_h <= 1'b0;
        end

        fpc_s <= fpc_s_nx;
        fpc_t <= redir_target;                         //(forwarded, late)
        fpc_f <= fpc_f_nx;
        fpc_f2 <= bp_key + 32'd4;
        fpc_a <= fetch_pc + 32'd2;
        fpc_h <= fetch_pc;
        fetch_pending <= fetch_pending_nx;
        fpp_s <= fetch_free;                           //fetch_pending_pc <= bp_key on a fire (or with none outstanding)
        if(fetch_free) fpp_1 <= bp_key[1];
        fpp_c <= bp_key;                               //(an early target's PC is fetch_pc, see ifid.pc)
        fpp_h <= fetch_pending_pc;
        fetch_drop <= fetch_drop_nx;
        //tgt_pend: the outstanding fetch is the EX branch's target. Set by a tagged fire,
        //cleared at its accept, killed with the fetch on any flush or the stale-T guard.
        if(i_REDIRECT_VALID || wb_fault_kill || tgt_kill) begin
            tgt_pend     <= 1'b0;
            tgt_open     <= 1'b0;
        end
        else if(fp_ce) begin
            tgt_pend     <= tgt_fire;
            tgt_open     <= tgt_fire && redir_eff;         //fired AT the redirect edge: open at once
        end
        else if(redir_eff && tgt_pend) begin
            tgt_open     <= 1'b1;                          //fired earlier (stalled branch): open now
        end
        //Armed early-target class (three cluster copies, one D). Loaded with the issuing
        //branch's class unless the same edge's EA2 hold-load takes agu_base_q instead;
        //cleared by a later hold-load (base clobbered -> late path), by the target fire
        //(one early fetch per branch; tgt_pend then guards the redirect), and by kills.
        if(i_REDIRECT_VALID || wb_fault_kill) begin
            br_mode_q   <= 2'd0;
            br_mode_agu <= 2'd0;
            br_mode_idx <= 2'd0;
        end
        else if(idex_allow) begin
            br_mode_q   <= (agu_hold_sel || !id_issue || !EARLY_TGT) ? 2'd0 : id_br_mode;
            br_mode_agu <= (agu_hold_sel || !id_issue || !EARLY_TGT) ? 2'd0 : id_br_mode;
            br_mode_idx <= (agu_hold_sel || !id_issue || !EARLY_TGT) ? 2'd0 : id_br_mode;
        end
        else if(agu_hold_sel || tgt_fire) begin
            br_mode_q   <= 2'd0;
            br_mode_agu <= 2'd0;
            br_mode_idx <= 2'd0;
        end
        //ifid.valid cluster copies (same rails as the IF/ID valid bit above).
        //(SH-4 port: the copies are "valid and not pred", the slot-secured gate of br_spec's copies.)
        if(ifid_zero) begin
            ifid_valid_agu <= 1'b0;
            ifid_valid_idx <= 1'b0;
        end
        else if(ifid_ld || pair_serve) begin
            ifid_valid_agu <= bp_cancel || !(pair_serve ? pair_pred : bp_p1_ok);
            ifid_valid_idx <= bp_cancel || !(pair_serve ? pair_pred : bp_p1_ok);
        end
        else if(bp_cancel) begin
            ifid_valid_agu <= ifid.valid;
            ifid_valid_idx <= ifid.valid;
        end
        //agu_base_own (sim reference for the br_spec assertion; no synthesized load):
        //agu_base_q was loaded with idex's own ID base at the last agu_ce.
        if(i_REDIRECT_VALID || wb_fault_kill) agu_base_own <= 1'b0;
        else if(agu_ce)                       agu_base_own <= !agu_hold_sel;
        if(i_REDIRECT_VALID || wb_fault_kill || idex_allow) tgt_fired_q <= 1'b0;
        else if(tgt_fire)                                   tgt_fired_q <= 1'b1;
    end end
end

//The forward lanes (2026-12-26): latched at issue (idex_allow); a held one turns to FWD_WB when its producer leaves MA
//(exma_allow). The two late inputs of both, the completion in MA and the cache's ready, pick among the four values made
//from the early terms, in one gate at the register.
logic   [1:0]   rl_lane_a [0:3], rl_lane_b [0:3], rl_lane_st [0:3];
genvar g_ln;
generate for(g_ln = 0; g_ln < 4; g_ln = g_ln + 1) begin : g_lane_rail
    localparam MC = (g_ln >= 2), ACC = (g_ln % 2 == 1);    //{ma_complete, ex_d_ready}
    wire exma_allow_n = !exma.valid || MC;
    wire idex_allow_n = !idex.valid || (exma_allow_n && !ex_dbr_wait && (!early_d_req_wait || ACC));
    assign rl_lane_a[g_ln]  = idex_allow_n ? id_lane_a  : (exma_allow_n && fwd_lane_a  != FWD_NONE) ? FWD_WB : fwd_lane_a;
    assign rl_lane_b[g_ln]  = idex_allow_n ? id_lane_b  : (exma_allow_n && fwd_lane_b  != FWD_NONE) ? FWD_WB : fwd_lane_b;
    assign rl_lane_st[g_ln] = idex_allow_n ? id_lane_st : (exma_allow_n && fwd_lane_st != FWD_NONE) ? FWD_WB : fwd_lane_st;
end endgenerate
wire    [1:0]   lane_late = {ma_complete, ex_d_ready};
assign  fwd_lane_a_d   = fwd_lane_t'(rl_lane_a[lane_late]);
assign  fwd_lane_b_d   = fwd_lane_t'(rl_lane_b[lane_late]);
assign  fwd_lane_st_d  = fwd_lane_t'(rl_lane_st[lane_late]);
// synthesis translate_off
//against idex_allow and exma_allow themselves
always_ff @(posedge i_CLK) if(i_RST_n && cen &&
       (fwd_lane_a_d  !== (idex_allow ? id_lane_a  : (fwd_lane_a  != FWD_NONE && exma_allow) ? FWD_WB : fwd_lane_a) ||
        fwd_lane_b_d  !== (idex_allow ? id_lane_b  : (fwd_lane_b  != FWD_NONE && exma_allow) ? FWD_WB : fwd_lane_b) ||
        fwd_lane_st_d !== (idex_allow ? id_lane_st : (fwd_lane_st != FWD_NONE && exma_allow) ? FWD_WB : fwd_lane_st)))
    $fatal(1, "a forward lane differs from the original: %0d %0d %0d", fwd_lane_a_d, fwd_lane_b_d, fwd_lane_st_d);
// synthesis translate_on

//Running SR.T (r_t, and its copies for the branch's AGU and index clusters). Each leaving instruction deposits its T
//at its own boundary so the next EX reads r_t as a plain register (no forward), and it holds across bubbles. A drained
//pipeline (nothing in MA/WB) resyncs to the committed SR.T; ALU/compare T is known leaving EX; byte-RMW and FCMP T only
//when leaving MA. The newest write wins when several land the same edge: a redirect's resync, then RTE's SSR.T (it
//deposits at its own EX exit: the manual orders the restore before the delay slot, sw manual 8.2.53 p.241), EX's T,
//MA's, the drain's.
//2026-12-05: the choice made in the order the writers' values arrive: EX's T (t_mag, t_ex_rest) last, at the register;
//before it the rest (t_base).
wire            t_rte    = ex_advance && idex.event_rte;
wire            t_ex_we  = !i_REDIRECT_VALID && !t_rte && ex_advance && alu_t_we && !ar_late;
wire            t_ar_we  = !i_REDIRECT_VALID && !t_rte && ex_advance && ar_late;
wire            t_ma_we  = ma_complete && exma.valid && !exma.fault && !wb_fault_pending && ma_result.t_we;
wire            t_fc_we  = !i_REDIRECT_VALID && !t_rte && t_ma_we && exma.fpu_op == FOP_ARITH && ma_fcmp &&
                           !ma_pr;
//a double FCMP's T (u_dpu's register, dpu_t) with the rest, off fcmp_t's way (upstream 2026-12-14)
wire            t_dfc_we = t_ma_we && exma.fpu_op == FOP_ARITH && ma_fcmp && ma_pr;
//the byte RMW's T (TST.B, TAS.B) as ma_result has it, but not through ma_result.t_data, which holds an FCMP's T too
//(upstream 2026-12-17)
wire            rmw_t    = exma.byte_op == BYTE_TST ? (ma_first_value[7:0] & exma.mac_b[7:0]) == 8'd0 :
                           exma.byte_op == BYTE_TAS ? ma_first_value[7:0] == 8'd0 : exma.t_data;
//2026-12-14 (115.7 MHz): an FCMP's T goes into the running T a clock after it leaves MA (fcq_*: registered), not at
//the edge it leaves: the register file read, its forwards, the compare and the T order were the worst path. No T
//reader sees the difference: one waits in ID while the FCMP is in EX or MA (id_hazard_early), so it reaches EX a
//clock after the FCMP leaves MA at the soonest, when the deposit is in. A newer writer wins over the late deposit: EX's
//T at the edge the FCMP leaves (fcq_we not set), or any writer of the clock after (redirect, RTE, EX, MA's RMW).
logic           arq_we, arq_t;     //the adder's T due (ar_late), a clock after it left EX
//
//THE ADVANCE RAILS (from the NAOMI core's int_pipe, 2026-12-05 there; ported 2026-12-15 with this core's late FCMP
//deposit in T). Two late inputs carry the operand cache's hit into the advance loop: ma_complete (the hit response)
//and ex_data_req_accept (the cache taking EX's request, its ready behind the same hit). From them to T, and to the
//IF/ID packet's load selects, were 4-5 LUT levels (exma_allow, idex_allow, i_rsp_ready / ex_advance, then the
//selects): the central chain of the 115.7 MHz paths. Here each of those selects is made four times, the two inputs
//fixed at 0 and 1 (rail {mc, acc}), from the early terms, and the two pick the rail in one LUT at the end. Exact
//whatever else is late: the rail picked is the one made with the true values (Shannon), the same expressions as the
//originals, which stay for everything else; sim-checked below against them every clock.
logic   [3:0]   rl_t_base, rl_t_ex_we;
genvar g_rl;   //(Quartus 17: a generate region, the genvar outside it)
generate for(g_rl = 0; g_rl < 4; g_rl = g_rl + 1) begin : g_adv_rail
    localparam MC = (g_rl >= 2), ACC = (g_rl % 2 == 1);    //rail g_rl = {mc, acc} (1-bit compares)
    wire exma_allow_r  = !exma.valid || MC;
    wire ex_complete_r = (!idex.valid || !ex_dbr_wait) &&     //(read with exma_allow_r: no load left in MA)
                         (!(early_d_req_wait && exma_allow_r) || ACC);
    wire idex_allow_r  = !idex.valid || (ex_complete_r && exma_allow_r);
    wire ex_advance_r  = idex.valid && ex_complete_r && exma_allow_r && !wb_kill_issue;
    wire t_rte_r   = ex_advance_r && idex.event_rte;
    (* keep *) wire t_ex_we_r = !i_REDIRECT_VALID && !t_rte_r && ex_advance_r && alu_t_we && !ar_late;
    wire t_ma_we_r = MC && exma.valid && !exma.fault && !wb_fault_pending && ma_result.t_we;
    (* keep *) wire t_base_r  = i_REDIRECT_VALID ? i_SR[0] : t_rte_r ? i_SSR[0] :
                     (t_ma_we_r && exma.mem_op == MEM_RMW) ? rmw_t :
                     (t_ma_we_r && exma.fpu_op == FOP_ARITH && ma_fcmp && ma_pr) ? dpu_t :
                     fcq_we ? fcq_t : arq_we ? arq_t :
                     (!exma.valid && !mawb.valid) ? i_SR[0] : r_t;
    assign rl_t_base[g_rl]     = t_base_r;
    assign rl_t_ex_we[g_rl]    = t_ex_we_r;
end endgenerate
wire    [1:0]   adv_late = {ma_complete, ex_d_ready};
//IF/ID's data (and what follows it: the hazard ids, the GPR read addresses) loads whenever the packet in it is
//gone or dead at this edge: every redirect, fault or cancelled issue empties IF/ID, and what an empty IF/ID
//holds is not read. So its selects need none of those terms (2026-12-25), only IF/ID's valid bits do.
//Nor the response's own: an empty IF/ID takes whatever the instruction cache shows, answer or not, until one comes.
//The two late inputs come in with adv_go's gate, as at id_issue (2026-12-26; they had four rails each).
wire            id_free_1    = !ifid.valid || (!id_hazard_early && !id_split_first && !fault_hold);
(* keep *) wire ld_free_1    = !pair_ready && id_free_1;
(* keep *) wire serve_free_1 = pair_ready && id_free_1;
(* keep *) wire ld_free_0    = !pair_ready && !ifid.valid;
(* keep *) wire serve_free_0 = pair_ready && !ifid.valid;
assign  ifid_ld_dat    = adv_go ? ld_free_1 : ld_free_0;
assign  pair_serve_dat = adv_go ? serve_free_1 : serve_free_0;
assign  ifid_ld_hz     = adv_go ? ld_free_1 : ld_free_0;
assign  pair_serve_hz  = adv_go ? serve_free_1 : serve_free_0;
assign  ifid_ld_gpr    = adv_go ? ld_free_1 : ld_free_0;
assign  pair_serve_gpr = adv_go ? serve_free_1 : serve_free_0;
//T: the rails pick whether EX writes it and what it is if not; both of EX's own values (t_mag, t_ex_rest) come in the
//register's one gate (2026-12-22: t_ex_rest went through two gates more).
(* keep *) wire t_base_l = rl_t_base[adv_late];
(* keep *) wire t_we_l   = rl_t_ex_we[adv_late];
wire            r_t_d    = t_we_l ? (cmp_mag ? t_mag : t_ex_rest) : t_base_l;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        r_t     <= 1'b0;   //reset matches SR.T = 0
        r_t_agu <= 1'b0;
        r_t_idx <= 1'b0;
    end
    else if(cen) begin
        r_t     <= r_t_d;
        r_t_agu <= r_t_d;
        r_t_idx <= r_t_d;
    end
end
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        fcq_we <= 1'b0;
        fcq_t  <= 1'b0;
        arq_we <= 1'b0;
        arq_t  <= 1'b0;
    end
    else if(cen) begin
        fcq_we <= t_fc_we && !t_ex_we && !t_ar_we;
        fcq_t  <= fcmp_t;
        arq_we <= t_ar_we;
        arq_t  <= arith_t_value;
    end
end
// synthesis translate_off
//ex_go against the original's terms
wire            ex_complete = (!idex.valid || !idex.branch_delayed || (ifid.valid && !id_hazard)) &&
                              (!early_d_req_valid || ex_data_req_accept);     //(the trace benches read it too)
wire            ex_go_ref   = ex_complete && exma_allow;
always_ff @(posedge i_CLK) if(i_RST_n && idex.valid && ex_go !== ex_go_ref && !(early_d_req_wait && address_error))
    $fatal(1, "ex_go differs from the original: %b %b", ex_go, ex_go_ref);
always_ff @(posedge i_CLK) if(i_RST_n && cen && commit_fire && rdir_use && rdir_we && rdir_wq == rdir_r)
    $fatal(1, "a branch target is read before it is written");
//a wrong predicted target redirects with no branch in EX and nothing but the slot issued since; LDS Rm,PR passes ex_a
always_ff @(posedge i_CLK) if(i_RST_n && cen) begin
    if(pt_fire && !i_REDIRECT_VALID && !wb_fault_kill && idex.valid && (idex.branch_op != BR_NONE || !idex.delay_slot))
        $fatal(1, "a late target redirect with something other than the slot in EX: pc=%08x", idex.pc);
    if(ex_advance && idex.pr_we && !idex.pr_link && idex.mem_op == MEM_NONE && ref_alu !== ex_a)
        $fatal(1, "PR's value is not the operand: pc=%08x", idex.pc);
end
//the order above against the original's statements, every clock: EX's T from the reference (ref_t), MA's from
//ma_result (whose FCMP T is fcmp_t: its operands are checked against the scalar port's where they are made)
//The original order on a shadow of its own (r_t_old: T deposited as the FCMP leaves MA). The running T is the
//shadow's except while a late FCMP deposit is due (fcq_we), and no T reader is in EX then.
logic           r_t_ref, r_t_old;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) r_t_old <= 1'b0;
    else if(cen) r_t_old <= r_t_ref;
end
always_ff @(posedge i_CLK) begin
    if(i_RST_n && !fcq_we && !arq_we && r_t !== r_t_old)
        $fatal(1, "the running T differs from the original order's: r_t=%b old=%b", r_t, r_t_old);
    //the advance rails' picks against the originals, unless IF/ID is emptied or stays empty at this edge (what it holds is
    //not read then)
    if(i_RST_n && cen && !ifid_zero && (ifid_ld || pair_serve || ifid.valid) &&
                         (ifid_ld_dat !== ifid_ld || ifid_ld_hz !== ifid_ld || ifid_ld_gpr !== ifid_ld ||
                          pair_serve_dat !== pair_serve || pair_serve_hz !== pair_serve || pair_serve_gpr !== pair_serve))
        $fatal(1, "an advance rail's pick differs from the original: ifid_ld=%b/%b pair_serve=%b/%b (mc=%b acc=%b)",
               ifid_ld_dat, ifid_ld, pair_serve_dat, pair_serve, ma_complete, ex_data_req_accept);
    if(i_RST_n && (fcq_we || arq_we) && idex.valid && pd_route(idex.inst).reads_t)
        $fatal(1, "a T reader in EX while a late T (FCMP's, the adder's) is still due: inst=%04x", idex.inst);
end
always_comb begin
    r_t_ref = r_t_old;
    if(i_REDIRECT_VALID) r_t_ref = i_SR[0];
    else begin
        if(!exma.valid && !mawb.valid) r_t_ref = i_SR[0];
        if(ma_complete && exma.valid && !exma.fault && !wb_fault_pending &&
           (exma.mem_op == MEM_RMW || (exma.fpu_op == FOP_ARITH && fpu_is_fcmp(exma.inst))) && ma_result.t_we)
            r_t_ref = (exma.mem_op != MEM_RMW && ma_pr) ? dpu_t : exma.mem_op != MEM_RMW ? fcmp_t : ma_result.t_data;
        if(ex_advance && ref_t_we) r_t_ref = ref_t;
        if(ex_advance && idex.event_rte) r_t_ref = i_SSR[0];
    end
end
//the T an EX reader takes is never one a single FCMP's late deposit is still to change (see fcq_we)
pd_route_t      pd_ex_ref;
assign          pd_ex_ref = pd_route(idex.inst);
always_ff @(posedge i_CLK) begin
    if(i_RST_n && cen && ex_advance && ref_t_we && !ar_late && t_ex !== ref_t)
        $fatal(1, "EX's T differs from the reference: t_ex=%b ref_t=%b alu_op=%0d", t_ex, ref_t, idex.alu_op);
end
// synthesis translate_on

endmodule

/* verilator lint_off DECLFILENAME */

/*
    MA-stage memory-access sequencer.

    Owns the second-access phase and drives the single D bus request port. Every
    memory op issues its FIRST access from EX (i_EX_REQ). For MAC.W/MAC.L and the
    byte RMW ops this sequencer then issues the SECOND access from the held MA
    packet: the MAC second read (mem_addr_second) or the RMW write (mem_addr).
    TST.B has no write, so it captures the byte and retires with no second request.

    The EX first access and the MA second access are mutually exclusive - EX is
    blocked (exma_allow = 0) while this packet holds the stage - so the request is
    a parallel phase-select, never a priority overlay. See SH3 Fig 10.29/10.35/10.37.
*/

module ma_seq import int_pipe_pkg::*; #(
    parameter        BIG_ENDIAN = 1'b1
) (
    /* CLOCK AND ENABLE */
    input   wire            i_CLK,
    input   wire            i_RST_n,
    input   wire            i_CEN,

    /* PIPELINE CONTROL */
    input   wire            i_ADVANCE,      //EX/MA loads a new packet this edge (exma_allow)
    input   wire            i_FLUSH,        //redirect or recognized WB fault: drop state

    /* EX PRIMARY (FIRST) REQUEST */
    input   dbus_req_pkt_t  i_EX_REQ,       //assembled in EX; .valid gates the first access
    input   wire            i_EX_VALID,     //i_EX_REQ.valid (early_d_req_valid)
    //The parts of i_ADVANCE, i_EX_VALID and the first access's accept, for req_sent's last gate:
    input   wire            i_EX_VALID_E,   //i_EX_VALID without its exma_allow
    input   wire            i_EX_READY,     //the cache takes a first request now, if one is up (ex_d_ready: phase one)
    input   wire            i_MA_BUSY,      //exma.valid
    input   wire            i_MA_COMPLETE,  //ma_complete: i_ADVANCE = !i_MA_BUSY || i_MA_COMPLETE
    output  wire            o_EX_ACCEPT,    //first access accepted with the EX/MA edge

    /* HELD MA PACKET CONTEXT (SECOND ACCESS) */
    input   wire            i_MA_ACTIVE,    //exma valid, fault-free, not flushing
    input   mem_op_t        i_MA_OP,
    input   byte_op_t       i_MA_BYTE_OP,
    input   mem_size_t      i_MA_SIZE,
    input   wire    [31:0]  i_MA_ADDR,      //RMW write / MAC first-read address
    input   wire    [31:0]  i_MA_ADDR2,     //MAC second-read address
    input   wire    [7:0]   i_MA_IMM,       //RMW immediate byte (exma.mac_b[7:0])
    input   wire    [31:0]  i_MA_CAPTURE,   //value latched on the first response

    /* D-BUS HANDSHAKE / RESPONSE */
    input   wire            i_REQ_READY,    //cache accept (the muxed L-bus ready; D whenever
                                            //a D request is up - l_is_data holds then)
    input   wire            i_RSP_VALID,    //cache D response delivered this cycle
    input   wire            i_RSP_FAULT,

    /* OUTPUTS */
    output  dbus_req_pkt_t  o_REQ,          //unified request to the single D bus port
    output  wire            o_SECOND,       //second access in progress (phase)
    output  wire            o_REQ_SENT,     //request accepted, response still pending
    output  wire    [31:0]  o_FIRST_VALUE   //captured first operand / original RMW byte
);

logic           second_access;  //0 = first access, 1 = second access (MAC read2 / RMW write)
logic           req_sent;       //a request has been accepted; response is pending
logic   [31:0]  first_value;    //first MAC operand or original RMW byte

//Scalar handshake products. Each next-state below composes the ORIGINAL nested-if
//priority exactly: capture beats fire beats hold, advance reloads, flush clears.
logic           data_resp, ex_accept, fire, cap;
logic           req_sent_nx, second_nx, fv_ce;

//Second access is valid only in phase two, for MAC reads or non-TST RMW writes.
wire    ma_req_valid = i_MA_ACTIVE && !req_sent && second_access &&
                       (i_MA_OP == MEM_MAC ||
                        (i_MA_OP == MEM_RMW && i_MA_BYTE_OP != BYTE_TST));

//RMW phase-two write data: modify the captured byte, replicate, enable one lane.
logic   [7:0]   rmw_byte;
always_comb begin
    case(i_MA_BYTE_OP)
        BYTE_AND: rmw_byte = first_value[7:0] & i_MA_IMM;
        BYTE_OR:  rmw_byte = first_value[7:0] | i_MA_IMM;
        BYTE_XOR: rmw_byte = first_value[7:0] ^ i_MA_IMM;
        default:  rmw_byte = first_value[7:0] | 8'h80; //TAS.B sets bit seven
    endcase
end
wire    [31:0]  rmw_wdata = {4{rmw_byte}};
wire    [3:0]   rmw_wstrb = BIG_ENDIAN ? (4'b1000 >> i_MA_ADDR[1:0])
                                       : (4'b0001 << i_MA_ADDR[1:0]);

//One request descriptor. The data fields (address, size, store data/strobe, lock)
//select on the REGISTERED phase bit second_access, NOT on the request-valid - so the
//deep valid cone (exma_allow, alignment, idex decode) stays off the half-cycle address
//and store paths. Only o_REQ.valid carries the qualification, which it must: it gates
//actually issuing the access. EX first access and MA second access never overlap
//(EX is blocked while MA holds the stage), so the valid is simply their OR.
dbus_req_pkt_t  d_req;
always_comb begin
    if(second_access) begin
        d_req.write = i_MA_OP == MEM_RMW;
        d_req.size  = i_MA_SIZE;
        //The second-access address now rides the AGU (i_EX_REQ.addr = agu_base_q during the
        //dispatch), so no second-access address mux sits on the cen_n path. i_MA_ADDR/i_MA_ADDR2
        //remain for fault_addr reporting and the RMW write-strobe lane below.
        d_req.addr  = i_EX_REQ.addr;
        d_req.wdata = rmw_wdata;
        d_req.wraw  = {i_EX_REQ.wraw[31:8], rmw_byte};       //(a byte: the rest is not read)
        d_req.wstrb = i_MA_OP == MEM_RMW ? rmw_wstrb : 4'b0000;
        d_req.lock  = i_MA_OP == MEM_RMW && i_MA_BYTE_OP != BYTE_TST;
        d_req.pref  = 1'b0;
        d_req.cbop  = 2'd0;
        d_req.movca = 1'b0;
    end
    else begin
        d_req.write = i_EX_REQ.write;
        d_req.size  = i_EX_REQ.size;
        d_req.addr  = i_EX_REQ.addr;
        d_req.wdata = i_EX_REQ.wdata;
        d_req.wraw  = i_EX_REQ.wraw;
        d_req.wstrb = i_EX_REQ.wstrb;
        d_req.lock  = i_EX_REQ.lock;
        d_req.pref  = i_EX_REQ.pref;
        d_req.cbop  = i_EX_REQ.cbop;
        d_req.movca = i_EX_REQ.movca;
    end
    d_req.valid = i_EX_REQ.valid | ma_req_valid;      //(never both, see ex_val)
end

//EX-valid phase gate: on the phase-two COMPLETION-response cycle exma_allow opens
//combinationally, so the next instruction's EX request raises valid while the
//field mux (registered second_access) still presents the stale phase-two write -
//a one-cycle PHANTOM the bus could accept as a spurious extra locked write.
//Found by the random-interrupt oracle's D-request stability checker.
//(2026-12-26: it cannot happen any more, so the gate is gone: nothing is in EX behind a MAC or a byte RMW in MA,
//int_pipe's second_hold. Checked in simulation.)
wire    ex_val = i_EX_VALID;
//synthesis translate_off
always @(posedge i_CLK) if(i_RST_n && i_CEN && second_access && i_EX_VALID_E)
    $fatal(1, "ma_seq: a first access asked for in phase two");
//synthesis translate_on

//req_sent without an advance: EX's request needs exma_allow, so only the second access can fire. The first access's
//capture clears it. (2026-12-25: with the advance, EX's accept, i_EX_VALID_E && i_EX_READY; the operand cache's hit,
//i_MA_COMPLETE, then only picks, in the register's one gate. It went through exma_allow, EX's valid and its accept.)
wire    cap_op  = !second_access && !i_RSP_FAULT && (i_MA_OP == MEM_MAC || i_MA_OP == MEM_RMW);
(* keep *) wire rs_hold = !(req_sent && i_RSP_VALID && cap_op) && ((ma_req_valid && i_REQ_READY) || req_sent);

//Next-state tail: original priority "flush > advance(reload) > {fire sets, capture
//clears}", with capture written LAST in the old block so it beats a same-edge fire.
always_comb begin
    data_resp   = req_sent && i_RSP_VALID;
    ex_accept   = ex_val && i_REQ_READY;
    fire        = (ex_val | ma_req_valid) && i_REQ_READY;
    cap         = data_resp && !second_access && !i_RSP_FAULT &&
                  (i_MA_OP == MEM_MAC || i_MA_OP == MEM_RMW);
    req_sent_nx = !i_FLUSH && ((!i_MA_BUSY || i_MA_COMPLETE) ? (i_EX_VALID_E && i_EX_READY) : rs_hold);
    second_nx   = i_FLUSH ? 1'b0 :
                  i_ADVANCE ? 1'b0 :
                  cap ? 1'b1 : second_access;
    fv_ce       = !i_FLUSH && !i_ADVANCE && cap;
end

always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        req_sent      <= 1'b0;
        second_access <= 1'b0;
        //first_value: R7 strip - MAC capture word, consumed only under exma MEM_MAC
    end
    else if(i_CEN) begin
        req_sent          <= req_sent_nx;
        second_access     <= second_nx;
        if(fv_ce) first_value <= i_MA_CAPTURE;
    end
end

//synthesis translate_off
wire    req_sent_ref = i_FLUSH ? 1'b0 : i_ADVANCE ? ex_accept : cap ? 1'b0 : (fire ? 1'b1 : req_sent);
always @(posedge i_CLK) if(i_RST_n && i_CEN && req_sent_nx !== req_sent_ref)
    $fatal(1, "ma_seq: req_sent's gate differs from its reference");
//synthesis translate_on

assign  o_REQ          = d_req;
assign  o_EX_ACCEPT    = ex_accept;
assign  o_SECOND       = second_access;
assign  o_REQ_SENT     = req_sent;
assign  o_FIRST_VALUE  = first_value;

endmodule

/* verilator lint_on DECLFILENAME */

/*
    Multiply / multiply-accumulate unit owning the MACH and MACL registers.
    Registered '*' results infer FPGA DSP hardware. Word multiplication finishes
    in one architectural clock; long multiplication finishes in two clocks.
    Accumulation shares the final clock and adds no extra operation latency.

    SR.S selects saturation defined by the SH programming manual, pp.308-314:
    MAC.L clamps the valid low 48-bit accumulator and preserves MACH[31:16].
    MAC.W clamps signed MACL to 32 bits and sets MACH[0] on overflow.
    Pending results update architectural MACH/MACL only when WB asserts commit.
*/

/* verilator lint_off DECLFILENAME */
module mac_dsp (
    input   wire            i_CLK,
    input   wire            i_RST_n,
    input   wire            i_CEN,         //architectural clock enable from int_pipe
    input   wire            i_CANCEL,      //discard an uncommitted operation after redirect
    input   wire            i_START,       //capture one multiply operation
    input   wire            i_COMMIT,      //retire one MACH/MACL command this enabled cycle (void with i_CANCEL)
    input   wire            i_CLEAR,       //CLRMAC clears both registers
    input   wire            i_LOAD_MACH,   //LDS Rm,MACH writes i_LOAD_DATA
    input   wire            i_LOAD_MACL,   //LDS Rm,MACL writes i_LOAD_DATA
    input   wire            i_ACCUMULATE,  //add product to the linked MACH:MACL value
    input   wire            i_FULL_LONG_RESULT, //write both halves for DMULS.L/DMULU.L
    input   wire            i_WORD,        //16x16 operation when set; otherwise 32x32
    input   wire            i_SIGNED,      //select signed multiplication for word or long input
    input   wire            i_SATURATE,    //captured SR.S for MAC.W or MAC.L
    input   wire    [31:0]  i_LOAD_DATA,   //LDS source value applied at precise WB
    input   wire    [31:0]  i_A,           //multiplicand
    input   wire    [31:0]  i_B,           //multiplier
    output  logic           o_DONE,        //(benches) a multiply's result was finished this cycle
    output  logic           o_BUSY,        //a multiply's result is still to be written to MACH/MACL
    output  logic           o_FWD,         //...and it is written this clock, o_MACH_ID/o_MACL_ID carry it
    output  logic   [31:0]  o_MACH_ID,     //MACH as a reader in ID sees it
    output  logic   [31:0]  o_MACL_ID,     //MACL as a reader in ID sees it
    output  logic   [31:0]  o_MACH,
    output  logic   [31:0]  o_MACL
);

import int_pipe_pkg::*;

logic signed [32:0] multiplicand_long;  //zero-extended unsigned or sign-extended signed input
logic signed [32:0] multiplier_long;    //zero-extended unsigned or sign-extended signed input
logic signed [65:0] product_long_wide;  //33x33 product contains every signed/unsigned result bit
logic        [63:0] product_long_input; //low 64 architectural product bits
logic        [63:0] product_long_z;
logic        [31:0] product_word_u;
logic signed [31:0] product_word_s;
logic signed [63:0] product_word_extended;
logic        [63:0] accumulator_z;
logic                long_busy;
logic                long_accumulate_z;
logic                long_full_result_z;
logic                long_saturate_z;
logic        [63:0] pending_result;
logic                pending;       //a finished result whose instruction has not retired yet
logic                retired;       //the multiply in flight has retired: write MACH/MACL when it is done
logic                commit_mul;    //this cycle retires a multiply (not CLRMAC or LDS)
logic        [63:0] long_result;   //the operation's result, from the registered product (its last cycle)
//2026-12-13 (115.71 MHz): every multiply takes one clock more. Its first clock only multiplies, into registers: the
//32x32 operation as four partial products (17-bit low halves, signed high halves: each fits a DSP block's 18 x 18),
//the 16x16 one whole. The second adds the partial products into product_long_z; the third is the old last cycle
//(written, or accumulated and written). The 33 x 33 multiply and its soft adder into product_long_z in one clock
//missed 115.71 MHz by 3 ns, as did the 16 x 16 multiply with the accumulator's add behind it.
logic                pp_busy;       //the partial products are in pp_*: product_long_z is formed next
logic                pp_word;       //...of a 16x16 operation (pp_ll holds its whole product)
logic signed [31:0] pp_hh;         //a[32:17] * b[32:17], signed
logic signed [33:0] pp_hl, pp_lh;  //a[32:17] * b[16:0], a[16:0] * b[32:17]
logic        [63:0] pp_ll;         //a[16:0] * b[16:0] (34 bits), or the 16x16 product (64)
logic signed [17:0] mul_ah, mul_bh;    //the high halves (operand bits 32:17, signed), as 18 bits
logic signed [17:0] mul_al, mul_bl;    //the low halves (bits 16:0, unsigned), as 18 bits
logic signed [35:0] mp_hh, mp_hl, mp_lh, mp_ll;    //their 18 x 18 products (one DSP block each)
logic signed [65:0] pp_sum;

assign  commit_mul = i_COMMIT && !i_CLEAR && !i_LOAD_MACH && !i_LOAD_MACL;   //(void with i_CANCEL)
//MACH and MACL (2026-12-26): what they take is chosen without the redirect, which only enters their enables. An
//instruction in WB as the redirect comes does not retire (i_COMMIT is void); a multiply retired before is still written.
wire                 w_long = long_busy && (retired || commit_mul);
wire                 w_pend = commit_mul && pending && !i_START;
wire                 we_h   = (long_busy && retired) || (!i_CANCEL && (w_long || w_pend || (i_COMMIT && (i_CLEAR || i_LOAD_MACH))));
wire                 we_l   = (long_busy && retired) || (!i_CANCEL && (w_long || w_pend || (i_COMMIT && (i_CLEAR || i_LOAD_MACL))));
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        o_MACH <= 32'd0;
        o_MACL <= 32'd0;
    end
    else if(i_CEN) begin
        if(we_h) o_MACH <= w_long ? long_result[63:32] : i_CLEAR ? 32'd0 : i_LOAD_MACH ? i_LOAD_DATA : pending_result[63:32];
        if(we_l) o_MACL <= w_long ? long_result[31:0]  : i_CLEAR ? 32'd0 : i_LOAD_MACL ? i_LOAD_DATA : pending_result[31:0];
    end
end
assign  o_BUSY     = pp_busy || long_busy || pending;
//A retired 32x32 multiply without accumulation writes MACL (and MACH for DMULS/DMULU) from the registered
//product this clock; a reader in ID takes it from there instead of waiting a clock (no adder on this path).
assign  o_FWD      = long_busy && retired && !long_accumulate_z;
assign  o_MACL_ID  = o_FWD ? product_long_z[31:0] : o_MACL;
assign  o_MACH_ID  = o_FWD && long_full_result_z ? product_long_z[63:32] : o_MACH;
assign  long_result = long_accumulate_z ? accumulated_result(accumulator_z, product_long_z, pp_word, long_saturate_z) :
                      long_full_result_z ? product_long_z : {accumulator_z[63:32], product_long_z[31:0]};

assign  multiplicand_long   = $signed({i_SIGNED & i_A[31], i_A});
assign  multiplier_long     = $signed({i_SIGNED & i_B[31], i_B});
assign  mul_ah  = $signed({{2{multiplicand_long[32]}}, multiplicand_long[32:17]});
assign  mul_bh  = $signed({{2{multiplier_long[32]}},   multiplier_long[32:17]});
assign  mul_al  = $signed({1'b0, multiplicand_long[16:0]});
assign  mul_bl  = $signed({1'b0, multiplier_long[16:0]});
assign  mp_hh   = mul_ah * mul_bh;
assign  mp_hl   = mul_ah * mul_bl;
assign  mp_lh   = mul_al * mul_bh;
assign  mp_ll   = mul_al * mul_bl;
assign  pp_sum  = ($signed({{34{pp_hh[31]}}, pp_hh}) <<< 34) +
                  (($signed({{32{pp_hl[33]}}, pp_hl}) + $signed({{32{pp_lh[33]}}, pp_lh})) <<< 17) +
                  $signed({32'd0, pp_ll[33:0]});
assign  product_long_wide   = pp_sum;
assign  product_long_input  = pp_word ? pp_ll : product_long_wide[63:0];
assign  product_word_u      = i_A[15:0] * i_B[15:0];
assign  product_word_s      = $signed(i_A[15:0]) * $signed(i_B[15:0]);
assign  product_word_extended = i_SIGNED ? {{32{product_word_s[31]}}, product_word_s}
                                         : {32'd0, product_word_u};

always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        o_DONE            <= 1'b0;
        product_long_z     <= 64'sd0;
        pp_busy            <= 1'b0;
        pp_word            <= 1'b0;
        pp_hh              <= 32'sd0;
        pp_hl              <= 34'sd0;
        pp_lh              <= 34'sd0;
        pp_ll              <= 64'd0;
        accumulator_z      <= 64'd0;
        long_busy          <= 1'b0;
        long_accumulate_z  <= 1'b0;
        long_full_result_z <= 1'b0;
        long_saturate_z    <= 1'b0;
        pending_result     <= 64'd0;
        pending            <= 1'b0;
        retired            <= 1'b0;
    end
    else begin if(i_CEN) begin
        o_DONE <= 1'b0;
        //A redirect drops a multiply whose instruction has not retired; a retired one
        //(it launched and retired in WB the same cycle) finishes and is written.
        if(i_CANCEL && !retired) begin
            pending  <= 1'b0;
            long_busy<= 1'b0;
            pp_busy  <= 1'b0;
        end
        else begin
            if(i_COMMIT && !i_CANCEL) begin
                if(commit_mul && !w_pend) retired <= 1'b1;   //still multiplying: written as it finishes
                pending <= 1'b0;
            end

            //The registered long product becomes ready during the second cycle.
            if(long_busy) begin
                if(retired || (commit_mul && !i_CANCEL)) retired <= 1'b0;   //(and written: we_h, we_l)
                else begin
                    pending_result <= long_result;
                    pending        <= 1'b1;
                end
                long_busy <= 1'b0;
                o_DONE    <= 1'b1;
            end

            //The partial products registered last clock: their sum (or the 16x16 product) into product_long_z.
            if(pp_busy) begin
                product_long_z <= product_long_input;
                pp_busy        <= 1'b0;
                long_busy      <= 1'b1;
            end

            //A multiply starts: its partial products (or 16x16 product) into registers, its kind kept.
            if(i_START) begin
                accumulator_z      <= {o_MACH, o_MACL};
                pp_word            <= i_WORD;
                pp_hh              <= mp_hh[31:0];              //(the values fit 32, 34, 34 and 34 bits)
                pp_hl              <= mp_hl[33:0];
                pp_lh              <= mp_lh[33:0];
                pp_ll              <= i_WORD ? product_word_extended : {30'd0, mp_ll[33:0]};
                long_accumulate_z  <= i_ACCUMULATE;
                long_full_result_z <= !i_WORD && i_FULL_LONG_RESULT;
                long_saturate_z    <= i_SATURATE;
                pp_busy            <= 1'b1;
            end
        end
    end end
end

endmodule
/* verilator lint_on DECLFILENAME */

`default_nettype none
