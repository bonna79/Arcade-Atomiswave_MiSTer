`default_nettype none

/*
    Shared integer-pipeline types and small combinational helpers.

    The package mirrors cache_pkg.sv: pipeline packet typedefs stay near the
    datapath, while leaf functions are kept outside int_pipe.sv. This keeps the
    main file focused on stage logic and leaves memory primitives in
    int_pipe_mem.sv.
*/

package int_pipe_pkg;

//Memory-operation type carried from decode through memory access.
typedef enum logic [2:0] {
    MEM_NONE,  //instruction performs no data access
    MEM_LOAD,  //memory value returns to a register
    MEM_STORE, //register value is written to memory
    MEM_MAC,   //MAC.W/MAC.L read two ordered memory operands
    MEM_RMW,   //atomic byte read-modify-write sequence
    MEM_PREF   //PREF: allocate a cache line; no data returned, no fault, no GPR write
} mem_op_t;

//Byte operation performed between MEM_RMW read and optional write requests.
typedef enum logic [2:0] {
    BYTE_NONE, //ordinary memory operation
    BYTE_TST,  //test memory byte without modifying it
    BYTE_AND,  //AND immediate into memory byte
    BYTE_OR,   //OR immediate into memory byte
    BYTE_XOR,  //XOR immediate into memory byte
    BYTE_TAS   //test zero and set bit seven
} byte_op_t;

//Encoded transfer size; values also provide log2(bytes) for address updates.
typedef enum logic [1:0] {
    SIZE_BYTE, //8-bit transfer
    SIZE_WORD, //16-bit transfer
    SIZE_LONG  //32-bit transfer
} mem_size_t;

//Effective-address circuit selection; see manual table 2.2, pp.28-31.
typedef enum logic [3:0] {
    ADDR_NONE,      //no memory address
    ADDR_REG,       //direct register-indirect address
    ADDR_PREDEC,    //decrement base before access
    ADDR_POSTINC,   //increment base after access
    ADDR_DISP,      //register plus scaled displacement
    ADDR_INDEX,     //register plus active-bank R0
    ADDR_GBR_DISP,  //GBR plus scaled displacement
    ADDR_GBR_INDEX, //GBR plus active-bank R0
    ADDR_PC_WORD,   //PC-relative word address
    ADDR_PC_LONG,   //aligned PC-relative longword address
    ADDR_MAC        //two post-increment addresses for MAC.W/MAC.L
} addr_op_t;

//Data-execution operation selected by instruction decode.
typedef enum logic [5:0] {
    ALU_PASS_A,
    ALU_PASS_B,
    ALU_ADD,
    ALU_ADDC,
    ALU_ADDV,
    ALU_SUB,
    ALU_SUBC,
    ALU_SUBV,
    ALU_AND,
    ALU_OR,
    ALU_XOR,
    ALU_NOT,
    ALU_TST,
    ALU_CMP_EQ,
    ALU_CMP_HS,
    ALU_CMP_GE,
    ALU_CMP_HI,
    ALU_CMP_GT,
    ALU_CMP_PZ,
    ALU_CMP_PL,
    ALU_CMP_STR,
    ALU_NEG,
    ALU_NEGC,
    ALU_EXTU_B,
    ALU_EXTU_W,
    ALU_EXTS_B,
    ALU_EXTS_W,
    ALU_SWAP_B,
    ALU_SWAP_W,
    ALU_XTRCT,
    ALU_MOVT,
    ALU_DT,
    ALU_DIV1,
    ALU_SHLL,
    ALU_SHLR,
    ALU_SHAR,
    ALU_ROTL,
    ALU_ROTR,
    ALU_ROTCL,
    ALU_ROTCR,
    ALU_SHLL2,
    ALU_SHLL8,
    ALU_SHLL16,
    ALU_SHLR2,
    ALU_SHLR8,
    ALU_SHLR16,
    ALU_SHAD,
    ALU_SHLD
} alu_op_t;

//EX's result ahead of SHAD/SHLD's kept bits (2026-12-26): which of its adders, or none of them. ID decodes it.
typedef enum logic [1:0] {
    ALU_CLASS_REST,  //moves, extensions, swaps, logic, fixed shifts; SHAD/SHLD's fill
    ALU_CLASS_MAC,   //MAC.L/MAC.W: the first pointer's update
    ALU_CLASS_SUM,   //adder/subtractor group: ADD/SUB family, NEG, DT
    ALU_CLASS_DIV    //DIV1's step
} alu_class_t;

//DIV means divide; this compact command controls SR.M/Q/T initialization or one step.
typedef enum logic [1:0] {
    DIV_NONE,
    DIV_INIT_UNSIGNED,
    DIV_INIT_SIGNED,
    DIV_STEP
} div_op_t;

//Encoded control-register destination; CTRL_NONE means no architectural write.
typedef enum logic [2:0] {
    CTRL_NONE,
    CTRL_SR,
    CTRL_GBR,
    CTRL_VBR,
    CTRL_SSR,
    CTRL_SPC,
    CTRL_SGR,       //SH-4 port: saved R15 (LDC Rm,SGR is SH-4A's, accepted here)
    CTRL_DBR        //SH-4 port: debug base register
} ctrl_dst_t;

//MACH/MACL command sent to the DSP unit; multiplies no longer cross the EX result path.
typedef enum logic [3:0] {
    MAC_NONE,      //instruction does not touch MACH/MACL
    MAC_MULL,      //MUL.L  : 32x32 low longword to MACL
    MAC_MULS_W,    //MULS.W : signed 16x16 to MACL
    MAC_MULU_W,    //MULU.W : unsigned 16x16 to MACL
    MAC_DMULS_L,   //DMULS.L: signed 32x32 product to MACH:MACL
    MAC_DMULU_L,   //DMULU.L: unsigned 32x32 product to MACH:MACL
    MAC_ACCUM_L,   //MAC.L  : signed 32x32 plus 64-bit accumulator
    MAC_ACCUM_W,   //MAC.W  : signed 16x16 plus 64-bit accumulator
    MAC_LOAD_MACH, //LDS Rm,MACH
    MAC_LOAD_MACL, //LDS Rm,MACL
    MAC_CLEAR      //CLRMAC clears both registers
} mac_cmd_t;

//Control-flow operation; delayed forms preserve one sequential instruction.
typedef enum logic [3:0] {
    BR_NONE,
    BR_BT,
    BR_BF,
    BR_BRA,
    BR_BSR,
    BR_BRAF,
    BR_BSRF,
    BR_JMP,
    BR_JSR,
    BR_RTS,
    BR_RTE
} branch_op_t;

//SH-4 port: an FPU-state write carried to WB, where the FPU registers commit (int_pipe.sv,
//"FPU registers"). fpu_dst: [5] FPUL/FPSCR ([0]: 0 FPUL, 1 FPSCR), else [4] the other bank
//(XFn), [3:0] the register; the bank is resolved with FPSCR.FR at WB.
typedef enum logic [1:0] {
    FOP_NONE,   //no FPU-state write
    FOP_DATA,   //the packet's result word (load data, or Rm for LDS) goes to fpu_dst
    FOP_INT,    //an FPU-internal move done at WB from the opcode: FMOV FRm,FRn (pairs with
                //SZ=1), FLDS, FSTS, FNEG, FABS, FLDI0, FLDI1, FSCHG, FRCHG
    FOP_ARITH   //arithmetic in sh4_fpu.sv while the packet holds MA; leaves MA as FOP_DATA (the
                //result to fpu_dst) or, for FCMP, as a T write
} fpu_op_t;

//FCMP/EQ, FCMP/GT (F.4, F.5): their T comes out of MA, so they hold younger instructions as an
//SR write does (sr_write_pending) and r_t resyncs from the committed SR.
function automatic logic fpu_is_fcmp(input logic [15:0] inst);
    fpu_is_fcmp = inst[15:12] == 4'hF && inst[3:1] == 3'b010;
endfunction

localparam logic [5:0] FPU_DST_FPUL  = 6'b10_0000;
localparam logic [5:0] FPU_DST_FPSCR = 6'b10_0001;

//A packet that changes FPSCR: LDS(.L) to FPSCR, FSCHG (F3FD), FRCHG (FBFD).
function automatic logic fpu_writes_fpscr(
    input logic         valid,
    input fpu_op_t      op,
    input logic [5:0]   dst,
    input logic [15:0]  inst
);
    fpu_writes_fpscr = valid && ((op == FOP_DATA && dst == FPU_DST_FPSCR) ||
                                 (op == FOP_INT && (inst == 16'hF3FD || inst == 16'hFBFD)));
endfunction

//Unified D-side bus request descriptor. One builder drives the single D bus port;
//the MA sequencer phase-selects the EX first access or its own second access.
typedef struct packed {
    logic           valid; //request present this cycle
    logic           write; //memory write request
    logic   [1:0]   size;  //byte/word/long transfer size
    logic   [31:0]  addr;  //byte address sent to the cache
    logic   [31:0]  wdata; //store data aligned to lanes
    logic   [31:0]  wraw;  //the same not yet repeated over the lanes
    logic   [3:0]   wstrb; //byte write strobes
    logic           lock;  //atomic read-modify-write qualifier
    logic           pref;  //PREF line-allocate qualifier
    logic   [1:0]   cbop;  //SH-4 port: with pref, which cache-block op: 0 PREF, 1 OCBI, 2 OCBP, 3 OCBWB
    logic           movca; //SH-4 port: the store is MOVCA.L (allocate its line without a fill)
} dbus_req_pkt_t;

//Predecode source routing: which GPR feeds each read/store port. Every SH source is
//one of four forms (n-field, m-field, R0, inactive-bank), so a 2-bit selector + used
//bit fully captures it - bank-free, so it can be computed in the cen_n->cen_p fetch
//window and latched into IF/ID ahead of decode. The physical id is reconstructed in ID
//by qualifying the selector with the CURRENT bank (see pd_qualify), keeping bank state
//out of predecode where it could go stale behind an unflushed LDC ...,SR / RTE stall.
typedef enum logic [1:0] {
    PD_SRC_N    = 2'd0,  //n-field GPR (dec_n_id)
    PD_SRC_M    = 2'd1,  //m-field GPR (dec_m_id)
    PD_SRC_R0   = 2'd2,  //R0 in the active bank (dec_r0_id)
    PD_SRC_BANK = 2'd3   //inactive-bank register (dec_bank_id), LDC/STC ...,Rn_BANK
} pd_src_sel_t;

typedef struct packed {
    logic           a_used;   //port A (src_a) reads a GPR
    pd_src_sel_t    a_sel;
    logic           b_used;   //port B (src_b) reads a GPR
    pd_src_sel_t    b_sel;
    logic           st_used;  //store-data port reads a GPR
    pd_src_sel_t    st_sel;
    //Predecoded GPR read-port assignment (BANK-FREE, see pd_need_n): the deep ID-time
    //hz-vs-dec compare cone reduces to instruction fields, so the cen_n read-address
    //captures (gpr_read_ctx / RAM address) see one registered mux select, not the cone.
    logic           need_a;   //some source needs the n-field line (read port 0 = port A)
    logic           rib;      //reads inactive bank: LDC/STC Rm_BANK picks dec_bank_id on port B
    //Fetch-time HAZARD classification (pure opcode functions, sim-asserted against the
    //ID-time originals in int_pipe.sv): these were the last live ifid.inst decodes on
    //the id_hazard -> id_issue -> IF/ID capture-enable cone.
    logic           reads_sr;    //STC SR,Rn / STC.L SR,@-Rn (id_reads_sr)
    logic           reads_t;     //SR.T: BT BF BT/S BF/S, ADDC SUBC NEGC, ROTCL ROTCR, MOVT, DIV1, STC(.L) SR (an FCMP's T)
    logic           uses_mac;    //reads or writes MACH/MACL (id_uses_mac_state)
    logic           reads_cmisc; //reads GBR/VBR/SSR/SPC/PR (id_reads_ctrl_misc)
    logic           reads_pr;    //the reads_cmisc ones that read PR and nothing else: STS PR, STS.L PR, RTS
    logic           is_dbr;      //a delayed branch (never the last instruction before a predicted target)
    //Fetch-time ADDRESSING-MODE classification (pure opcode functions, sim-asserted
    //against id_decode.addr_op in int_pipe.sv): the last live ifid.inst decodes on the
    //ID operand-select cone (fit4 ifid.inst -> sel_b -> idex.src_b legs).
    logic           agbr;        //a-side GBR override: ADDR_GBR_DISP or ADDR_GBR_INDEX
    logic           apc;         //a-side PC override: ADDR_PC_WORD or ADDR_PC_LONG
    logic           pdec;        //ADDR_PREDEC (@-Rn store forms; b rides the -step)
    logic           gbrx;        //ADDR_GBR_INDEX (byte RMW @(R0,GBR); b rides a's pick)
    //Fetch-time BRANCH-TARGET source class (sim-asserted vs id_decode.branch_op): the
    //taken target rides the AGU base/addend legs like a PC-relative load address, so the
    //target fetch can fire in the branch's own EX cycle (see int_pipe "early target").
    logic           bpc;         //PC-relative branch (BT/BF/BT/S/BF/S/BRA/BSR): base 0, addend = target
    logic           bctl;        //RTS/RTE: base = PR / SPC (control-register target)
    //SH-4 port: FPU interlock classes (see int_pipe.sv, id_hazard_early).
    logic           fpu_rd;      //reads an FPU register's value in ID (FPU stores, STS FPUL/FPSCR, FSCA)
    logic           fpu_rd_ma;   //FPU arithmetic: reads its operands in MA
    logic           fpu_mode;    //decode depends on FPSCR (SZ selects the FMOV memory width)
    //Against an FPU result still being computed (int_pipe.sv, "FPU arithmetic in the background"):
    logic           fbg_n;       //the n field names an FR this instruction reads or writes (not arithmetic)
    logic           fbg_m;       //the m field names an FR it reads
    logic           fbg_pair;    //the fields name pairs whatever FPSCR.SZ: FSCA (n), FMOV FRm,FRn (both: no FPSCR interlock, so SZ may change behind it)
    //What an fpu_rd / fpu_rd_ma reader reads (int_pipe.sv, fpu_val_hz): the FR pairs, by pair number and either bank
    //(bit k: FR2k, FR2k+1 of either bank), and FPUL. FPSCR is read by every one of them (its writers hold them all).
    logic   [7:0]   frd_pairs;
    logic           frd_ul;
    logic           frd_vec;     //FIPR, FTRV: they read the FPU registers in MA themselves (not through the units' latch)
    //2026-12-29: what ID still decoded from the instruction in front of its longest paths
    logic           fop;         //F.x
    logic           wbmv;        //a WB move (int_pipe.sv, id_wbmv)
    logic   [1:0]   imm_s;       //src_b's immediate: 1 PC-relative (loads, MOVA), 2 a system register (STC, STS), 0 the others
    logic   [3:0]   ctl_s;       //which system register an STC, STS, STC.L or STS.L reads (int_pipe.sv, imm_ctl)
} pd_route_t;

//IF/ID means the register between instruction-fetch and instruction-decode stages.
typedef struct packed {
    logic           valid;       //packet contains a live instruction
    logic   [31:0]  pc;          //address of this instruction
    logic   [15:0]  inst;        //fixed-width SH instruction
    logic           fetch_fault; //instruction-port fault follows its PC
    logic           delay_slot;  //instruction belongs to a delayed branch
    logic           pred;        //the fetch after this one went to a predicted target (int_pipe.sv, branch prediction)
    pd_route_t      pd;          //predecoded (bank-free) source routing, latched at fetch
} ifid_t;

/*
    ID/EX means the register between decode and execute stages.
    It carries physical identities, resolved operands, controls, and fault metadata.
    E2 captures BRAM or forwarded values so EX receives registered operands.
*/
typedef struct packed {
    //Instruction identity
    logic           valid;
    logic   [31:0]  pc;
    logic   [15:0]  inst;
    logic           fold;        //dual issue: a second instruction (finst, at pc+2) rides lane 1 (int_pipe.sv, fold)
    logic   [15:0]  finst;
    logic           delay_slot;
    logic           pair_taken;  //slot of a TAKEN delayed branch; set at issue, the
                                 //edge its branch resolves in EX (see arch_next_pc)

    //Bank-qualified identities support hazards; values follow the E1 BRAM read
    logic           src_a_used;
    logic   [4:0]   src_a_id;
    logic   [31:0]  src_a_value;
    logic           src_b_used;
    logic   [4:0]   src_b_id;
    logic   [31:0]  src_b_value;
    logic           store_used;
    logic   [4:0]   store_id;
    logic   [31:0]  store_value;
    logic   [31:0]  immediate;

    //Two GPR write lanes support a result plus address update
    logic           gpr0_we;
    logic   [4:0]   gpr0_dst;
    logic           gpr1_we;
    logic   [4:0]   gpr1_dst;
    alu_op_t        alu_op;
    alu_class_t     alu_class;      //selects which EX unit drives the result mux

    //Memory controls consumed by address generation and MA
    mem_op_t        mem_op;
    mem_size_t      mem_size;
    addr_op_t       addr_op;
    logic           load_signed;
    byte_op_t       byte_op;        //memory byte test or modification
    logic           is_data;        //= valid && mem_op!=NONE, PRE-DECODED in ID; AGU time-share select (off the mem_op decode)
    logic   [1:0]   agu_en_mode;    //AGU addend gate, PRE-DECODED in ID (0 NULL: REG/POSTINC/MAC; 1 FORCE: disp/index/predec); off the EX addr_op decode
    logic   [1:0]   br_mode;        //early-target class, PRE-DECODED in ID: 0 none, 1 always taken, 2 taken on T, 3 taken on !T

    //Control-flow controls consumed by the branch circuit
    branch_op_t     branch_op;
    logic           branch_delayed;
    logic           pr_link;

    //Dedicated architectural-register and single-bit SR writes
    logic           pr_we;
    ctrl_dst_t      ctrl_dst;       //LDC/LDC.L destination control register
    mac_cmd_t       mac_cmd;        //MACH/MACL multiply, load, or clear command for the DSP
    div_op_t        div_op;         //DIV0S, DIV0U, or DIV1 operation
    logic           t_write_decode;
    logic           t_decode_value;
    logic           s_write_decode;
    logic           s_decode_value;
    fpu_op_t        fpu_op;         //SH-4 port: FPU-state write at WB
    logic   [5:0]   fpu_dst;
    logic           fpu_first;      //first micro-op of a register-pair FMOV (no interrupt after it)
    logic   [3:0]   fpu_fra;        //FPU arithmetic, from inst: its first operand's register (FRm; FTRC's is in the n field)
    logic   [3:0]   fpu_opc;        //and sh4_fpu's operation
    logic           fschg;          //FSCHG: SZ as ID sees it (id_sz)
    logic           hz_fsr;         //writes FPSCR, not an FSCHG

    //Serialized events handled by the future CPU-state controller
    logic           event_trapa;
    logic           event_rte;
    logic           event_sleep;
    logic           event_ldtlb;

    //Decode and fetch exceptions carried to precise WB reporting
    logic           illegal;
    logic           privileged;
    logic           fetch_fault;
} idex_t;

/*
    EX/MA means the register between execute and memory-access stages.
    EX finishes arithmetic and address generation before creating this packet.
    Loads remain unavailable until the memory response creates MA/WB data.
*/
typedef struct packed {
    //Instruction identity
    logic           valid;
    logic   [31:0]  pc;
    logic   [15:0]  inst;
    logic           fold;        //dual issue: a second instruction (finst, at pc+2) rides lane 1 (int_pipe.sv, fold)
    logic   [15:0]  finst;
    logic           delay_slot;
    logic           dbr;         //instruction IS a delayed branch (its slot must follow
                                 //before an interrupt is accepted; see 4.5.3 pp.98-100)
    logic           nd_taken;    //non-delayed TAKEN branch (BT/BF): its commit-time
                                 //successor is the redirect target, not pc+2
    logic           pair_taken;  //slot of a TAKEN delayed branch: commit-time successor
                                 //is the redirect target (per-packet, see arch_next_pc)

    //Forwardable GPR results
    logic           gpr0_we;
    logic   [4:0]   gpr0_dst;
    logic   [31:0]  gpr0_data;
    logic           gpr1_we;
    logic   [4:0]   gpr1_dst;
    logic   [31:0]  gpr1_data;

    //Memory context for the response and rare second access.
    mem_op_t        mem_op;
    mem_size_t      mem_size;
    logic           load_signed;
    byte_op_t       byte_op;        //registered byte read-modify-write operation
    logic   [31:0]  mem_addr;
    logic   [31:0]  mem_addr_second;
    logic   [31:0]  store_wdata;
    logic   [3:0]   store_wstrb;

    //Dedicated register and SR updates
    mac_cmd_t       mac_cmd;        //MACH/MACL command forwarded to the DSP unit
    logic   [31:0]  mac_a;          //multiplicand, or load data for LDS to MACH/MACL
    logic   [31:0]  mac_b;          //multiplier operand
    logic           mac_saturate;   //captured SR.S for MAC.W/MAC.L saturation
    logic           pr_we;
    logic   [31:0]  pr_data;
    ctrl_dst_t      ctrl_dst;       //a control write's word rides gpr0_data (2026-12-17: ctrl_data gone, the same word)
    logic           t_we;
    logic           t_data;
    logic           s_we;
    logic           s_data;
    logic   [1:0]   mq_we;          //write enables for SR.M and SR.Q
    logic   [1:0]   mq_data;        //new SR.M and SR.Q values
    fpu_op_t        fpu_op;         //SH-4 port: FPU-state write at WB (data in gpr0_data)
    logic   [5:0]   fpu_dst;
    logic   [9:0]   fpu_wm;             //what it writes, against pd.frd_pairs / frd_ul (int_pipe.sv, fpu_wmask)
    logic           fpu_first;
    logic           fschg;          //FSCHG: SZ as ID sees it (id_sz)
    //What it makes ID wait for, by class, decoded in EX (2026-12-29; int_pipe.sv, hz_ma). Without a fault only, but for
    //hz_rte and hz_tsm.
    logic           hz_sr;          //writes SR
    logic           hz_rte;
    logic           hz_ctl;         //writes GBR, VBR, SSR, SPC, SGR or DBR
    logic           hz_pr;          //loads PR
    logic           hz_mac;         //MACH, MACL
    logic           hz_cmp;         //an FCMP
    logic           hz_rmw;
    logic           hz_tsm;         //writes T, S, M or Q
    logic           hz_fsr;         //FPSCR, not an FSCHG
    logic           hz_fld;         //an FR from a load's (or a transfer's) word
    logic           hz_fwb;         //what an arithmetic takes from WB (exma_wbfwd)
    logic           arith;          //FPU arithmetic without a fault: fpu_op == FOP_ARITH, one bit
    logic   [3:0]   fpu_fra;        //(as in the EX packet)
    logic   [3:0]   fpu_opc;
    //When the packet leaves MA, decoded in EX (2026-12-28; int_pipe.sv, ma_cpl_now): it starts the pipe's advance
    logic           cp_dsp;         //a multiply
    logic           cp_ld;          //a load into a register (its word, not EX's)
    logic           cp_now;         //nothing to wait for but a background result (mv_*)
    logic           cp_tst;         //TST.B: its second clock
    logic           cp_rsp;         //the access's answer
    logic           cp_snd;         //the second access's answer
    logic           cf_cmp;         //FCMP
    logic           cf_div;         //the divider's
    logic           cf_vec;         //FIPR, FTRV
    logic           cf_dbl;         //double precision with PR = 1
    logic           cf_bg;          //its result comes from the background
    logic           cf_dcf;         //it names the register the divider writes
    logic           mv_c;           //a WB move: FMOV (a pair by SZ)
    logic           mv_p;           //FNEG, FABS (a pair by PR)
    logic   [1:0]   mv_f;           //it names the main unit's register: {as a pair, alone}
    logic   [1:0]   mv_d;           //the divider's
    logic   [1:0]   fv_m;           //the FV the file's fvm port reads in MA: FIPR's FVm, an FCMP's FRm's (int_pipe.sv)

    //CPU-state events
    logic           event_trapa;
    logic           event_rte;
    logic           event_sleep;
    logic           event_ldtlb;

    //Precise fault metadata
    logic           fault;
    logic   [2:0]   fault_cause;
    // Sideband address information for TEA and EXPEVT selection.
    logic           fault_write;
    logic   [31:0]  fault_addr;
} exma_t;

/*
    MA/WB means the register between memory-access and writeback stages.
    It contains final values only; WB qualifies architectural writes and events.
*/
typedef struct packed {
    //Instruction identity
    logic           valid;
    logic   [31:0]  pc;
    logic   [15:0]  inst;
    logic           fold;        //dual issue: a second instruction (finst, at pc+2) rides lane 1 (int_pipe.sv, fold)
    logic   [15:0]  finst;
    logic           delay_slot;
    logic           dbr;         //delayed branch (interrupt-defer marker, see exma_t)
    logic           nd_taken;    //non-delayed taken branch (see exma_t)
    logic           pair_taken;  //slot of a TAKEN delayed branch (see exma_t)
    logic           mem_done;    //this packet ALREADY performed its external data access;
                                 //discarding it now would re-issue that access (see
                                 //o_INT_BOUNDARY - ma_inflight is EX/MA-scoped only)

    //Final GPR commit values
    logic           gpr0_we;
    logic   [4:0]   gpr0_dst;
    logic   [31:0]  gpr0_data;
    logic           gpr1_we;
    logic   [4:0]   gpr1_dst;
    logic   [31:0]  gpr1_data;

    //Final dedicated-register and SR values
    mac_cmd_t       mac_cmd;        //MACH/MACL command applied at writeback
    logic           mac_saturate;   //captured SR.S for MAC.W/MAC.L saturation
    logic           pr_we;
    logic   [31:0]  pr_data;
    ctrl_dst_t      ctrl_dst;       //(its word: gpr0_data)
    logic           t_we;
    logic           t_data;
    logic           s_we;
    logic           s_data;
    logic   [1:0]   mq_we;
    logic   [1:0]   mq_data;
    fpu_op_t        fpu_op;         //SH-4 port: FPU-state write committed here (data in gpr0_data)
    logic   [5:0]   fpu_dst;
    logic           fpu_first;
    logic           fschg;          //FSCHG: SZ as ID sees it (id_sz)
    logic   [9:0]   fpu_wm;         //(as in the MA packet, 2026-12-29)
    logic           hz_sr;          //what it makes ID wait for (as in the MA packet)
    logic           hz_rte;
    logic           hz_ctl;
    logic           hz_mac;
    logic           hz_tsm;
    logic           hz_fsr;
    logic           hz_fld;
    //SH-4 port: WB's writes into the FPU register halves, decoded as the packet leaves MA (int_pipe.sv, timing)
    logic           fw_pair;        //FMOV FRm,FRn with SZ = 1
    logic           fw_ie, fw_io;   //a FOP_INT move's even / odd half
    logic           fw_he, fw_ho;   //the halves WB writes: FOP_DATA's register or a FOP_INT move's (not faulted)
    logic   [3:0]   fw_wa;          //the entry WB writes, of either half (read with fw_he, fw_ho)
    logic           fw_dat;         //its word is gpr0_data (FOP_DATA)
    logic   [3:0]   fw_mva;         //the move port's entry WB reads (FPSCR.FR as WB will have it)
    logic           fw_dbl;         //a double's result (sh4_dpu.sv) WB writes, a pair from dpu_res (2026-12-14)
    logic           fw_mvw;         //WB's word is the move port's (FMOV FRm,FRn, FNEG, FABS), not a register's

    //Retirement events for external state control
    logic           event_trapa;
    logic           event_rte;
    logic           event_sleep;
    logic           event_ldtlb;

    //Precise fault metadata
    logic           fault;
    logic   [2:0]   fault_cause;
    logic           fault_write;
    logic   [31:0]  fault_addr;
} mawb_t;

function automatic logic [4:0] active_gpr_id(
    input logic [3:0] logical_id,
    input logic       active_bank1
);
    //Physical IDs 0-7 are BANK0, 8-15 BANK1, and 16-23 shared R8-R15; see pp.19-22.
    if(logical_id < 4'd8) active_gpr_id = active_bank1 ? {2'b01, logical_id[2:0]} :
                                                        {2'b00, logical_id[2:0]};
    else                  active_gpr_id = {2'b10, logical_id[2:0]};
endfunction

function automatic logic [4:0] gpr_bram_address(
    input logic [3:0] logical_id,
    input logic       active_bank1
);
    logic bank_select;
    begin
        //Upper registers force the common area; lower registers select one bank.
        bank_select = ~logical_id[3] & active_bank1;
        gpr_bram_address = {logical_id[3], bank_select, logical_id[2:0]};
    end
endfunction

function automatic logic [4:0] inactive_bank_id(
    input logic [2:0] bank_index,
    input logic       active_bank1
);
    //Inactive R0-R7 bank occupies the BRAM half opposite the current SR.RB bank.
    inactive_bank_id = {1'b0, ~active_bank1, bank_index};
endfunction

function automatic logic [4:0] pd_qualify(
    input pd_src_sel_t sel,
    input logic [4:0]  n_id,     //dec_n_id  (active_gpr_id of the n-field)
    input logic [4:0]  m_id,     //dec_m_id  (active_gpr_id of the m-field)
    input logic [4:0]  r0_id,    //dec_r0_id (active_gpr_id of R0)
    input logic [4:0]  bank_id   //dec_bank_id (inactive-bank register)
);
    //Reconstruct the physical id in ID from the predecoded selector and the CURRENT-bank
    //qualified building blocks - a 4:1 mux, one LUT level, replacing the ~3-level decode.
    case(sel)
        PD_SRC_N:    pd_qualify = n_id;
        PD_SRC_M:    pd_qualify = m_id;
        PD_SRC_R0:   pd_qualify = r0_id;
        default:     pd_qualify = bank_id;  //PD_SRC_BANK
    endcase
endfunction

function automatic logic pd_need_n(
    input pd_src_sel_t     sel,
    input logic    [15:0]  inst
);
    //Does a source with this selector demand the n-field BRAM line? Bank-free reduction
    //of (hz_id == dec_n_id) && hz_id not an R0 mirror (ids 0/8), valid because
    //active_gpr_id is injective per bank, maps x to {0,8} iff x==0, and inactive-bank
    //ids never alias active ones (int_pipe_pkg encodings, pp.19-22):
    //  N-sel: match always, mirror iff n==0.  M-sel: match iff m==n, mirror iff m==0.
    //  R0-sel: always mirror-served.  BANK-sel: can never equal the n-line id.
    case(sel)
        PD_SRC_N: pd_need_n = inst[11:8] != 4'd0;
        PD_SRC_M: pd_need_n = (inst[7:4] == inst[11:8]) && (inst[7:4] != 4'd0);
        default:  pd_need_n = 1'b0;
    endcase
endfunction

function automatic pd_route_t pd_route(input logic [15:0] inst);
    //Bank-free mirror of the decode case's SOURCE routing only (int_pipe.sv). Which GPR
    //feeds src_a/src_b/store per opcode; used bits match the case's src_*_used exactly.
    //A sim assertion checks pd_qualify(pd_route) === id_decode.src_*_id every issue, so any
    //transcription slip surfaces on the 64-test suite before this is trusted (int_pipe.sv).
    logic [3:0] hi, lo, nn;
    logic       fam_n, fam_m;
    begin
        pd_route = '0;
        hi = inst[15:12];
        lo = inst[3:0];
        nn = inst[11:8];
        case(hi)
            4'h0: begin
                case(lo)
                    4'h3: begin
                        if(inst[7:4] == 4'h0 || inst[7:4] == 4'h2 || inst[7:4] == 4'h8 ||
                           inst[7:4] == 4'h9 || inst[7:4] == 4'hA || inst[7:4] == 4'hB || inst[7:4] == 4'hC)
                            begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N; end //BSRF/BRAF/PREF/OCB*/MOVCA.L
                        if(inst[7:4] == 4'hC)
                            begin pd_route.st_used = 1'b1; pd_route.st_sel = PD_SRC_R0; end //MOVCA.L stores R0
                    end
                    4'h2: if(inst[7:4] <= 4'h4) ; //STC ctrl,Rn - no GPR source
                          else if(inst[7]) begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_BANK; end //STC Rm_BANK
                    4'h4, 4'h5, 4'h6: begin //MOV.x Rm,@(R0,Rn)
                        pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N;
                        pd_route.b_used = 1'b1; pd_route.b_sel = PD_SRC_R0;
                        pd_route.st_used = 1'b1; pd_route.st_sel = PD_SRC_M;
                    end
                    4'h7: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N; //MUL.L
                                pd_route.b_used = 1'b1; pd_route.b_sel = PD_SRC_M; end
                    4'hC, 4'hD, 4'hE: begin //MOV.x @(R0,Rm),Rn
                        pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_M;
                        pd_route.b_used = 1'b1; pd_route.b_sel = PD_SRC_R0;
                    end
                    4'hF: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N; //MAC.L
                                pd_route.b_used = 1'b1; pd_route.b_sel = PD_SRC_M; end
                    default: ;
                endcase
            end
            4'h1: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N; //MOV.L Rm,@(disp,Rn)
                        pd_route.st_used = 1'b1; pd_route.st_sel = PD_SRC_M; end
            4'h2: begin
                case(lo)
                    4'h0, 4'h1, 4'h2, 4'h4, 4'h5, 4'h6: begin //MOV.x Rm,@Rn / @-Rn
                        pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N;
                        pd_route.st_used = 1'b1; pd_route.st_sel = PD_SRC_M;
                    end
                    4'h7, 4'h8, 4'h9, 4'hA, 4'hB, 4'hC, 4'hD, 4'hE, 4'hF: begin //DIV0S/logic/CMP_STR/XTRCT/MUL.W
                        pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N;
                        pd_route.b_used = 1'b1; pd_route.b_sel = PD_SRC_M;
                    end
                    default: ;
                endcase
            end
            4'h3: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N; //two-register arith/compare
                        pd_route.b_used = 1'b1; pd_route.b_sel = PD_SRC_M; end
            4'h4: begin //shifts/jumps/system: family always reads the n-field (base or operand)
                pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N;
                if(lo == 4'hC || lo == 4'hD || lo == 4'hF) begin //SHAD/SHLD/MAC.W add the m-field
                    pd_route.b_used = 1'b1; pd_route.b_sel = PD_SRC_M;
                end
                else if(lo == 4'h3 && inst[7]) begin //STC.L Rm_BANK,@-Rn stores the bank register
                    pd_route.st_used = 1'b1; pd_route.st_sel = PD_SRC_BANK;
                end
            end
            4'h5: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_M; end //MOV.L @(disp,Rm),Rn
            4'h6: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_M; end //MOV/load/unary from Rm
            4'h7: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N; end //ADD #imm,Rn
            4'h8: begin
                case(nn)
                    4'h0, 4'h1: begin //MOV.x R0,@(disp,Rn)
                        pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_M;
                        pd_route.st_used = 1'b1; pd_route.st_sel = PD_SRC_R0;
                    end
                    4'h4, 4'h5: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_M; end //MOV.x @(disp,Rm),R0
                    4'h8: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_R0; end //CMP/EQ #imm,R0
                    default: ;
                endcase
            end
            4'hC: begin
                case(nn)
                    4'h0, 4'h1, 4'h2: begin pd_route.st_used = 1'b1; pd_route.st_sel = PD_SRC_R0; end //MOV.x R0,@(disp,GBR)
                    4'h8, 4'h9, 4'hA, 4'hB, 4'hC, 4'hD, 4'hE, 4'hF: begin //imm logic / byte GBR RMW on R0
                        pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_R0;
                        pd_route.b_sel = PD_SRC_R0; //the RMWs' address adds R0 on the b side (gbrx)
                    end
                    default: ;
                endcase
            end
            4'hF: begin //SH-4 port: FMOV memory forms (the store data comes from the FPU, not a GPR)
                case(lo)
                    4'h8, 4'h9: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_M; end //FMOV @Rm(+),FRn
                    4'h6: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_M;        //FMOV @(R0,Rm),FRn
                                pd_route.b_used = 1'b1; pd_route.b_sel = PD_SRC_R0; end
                    4'hA, 4'hB: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N; end //FMOV FRm,@Rn / @-Rn
                    4'h7: begin pd_route.a_used = 1'b1; pd_route.a_sel = PD_SRC_N;        //FMOV FRm,@(R0,Rn)
                                pd_route.b_used = 1'b1; pd_route.b_sel = PD_SRC_R0; end
                    default: ;
                endcase
            end
            default: ; //0x9/0xA/0xB/0xD/0xE: no GPR read/store port on the hazard path
        endcase

        //Port-assignment predecode (bank-free): folded here so the ID-time read-address
        //selects are registered pd bits, not the 3-source compare cone (see pd_need_n).
        //FLAT decode: composing pd_need_n over the case selectors synthesized ~9 levels
        //behind the fetch-window rsp_inst mux. The same function over instruction fields
        //directly is two family predicates (which encodings source the n-/m-field on any
        //port) AND the two field tests. Exhaustively checked against the selector form at
        //sim start (int_pipe.sv), which is in turn checked against the ID-time cone live.
        fam_n = (hi == 4'h0 && ((lo == 4'h3 && (inst[7:4] == 4'h0 ||
                                                inst[7:4] == 4'h2 || inst[7:4] == 4'h8 ||
                                                inst[7:4] == 4'h9 || inst[7:4] == 4'hA ||
                                                inst[7:4] == 4'hB || inst[7:4] == 4'hC)) ||
                                lo == 4'h4 || lo == 4'h5 || lo == 4'h6 ||
                                lo == 4'h7 || lo == 4'hF)) ||
                hi == 4'h1 || (hi == 4'h2 && lo != 4'h3) || hi == 4'h3 ||
                hi == 4'h4 || hi == 4'h7 ||
                (hi == 4'hF && (lo == 4'hA || lo == 4'hB || lo == 4'h7));
        fam_m = (hi == 4'h0 && (lo == 4'h4 || lo == 4'h5 || lo == 4'h6 || lo == 4'h7 ||
                                lo == 4'hC || lo == 4'hD || lo == 4'hE || lo == 4'hF)) ||
                hi == 4'h1 || (hi == 4'h2 && lo != 4'h3) || hi == 4'h3 ||
                (hi == 4'h4 && (lo == 4'hC || lo == 4'hD || lo == 4'hF)) ||
                hi == 4'h5 || hi == 4'h6 ||
                (hi == 4'h8 && (nn == 4'h0 || nn == 4'h1 || nn == 4'h4 || nn == 4'h5)) ||
                (hi == 4'hF && (lo == 4'h8 || lo == 4'h9 || lo == 4'h6));
        pd_route.need_a = ((inst[11:8] != 4'd0) && fam_n) ||
                          ((inst[7:4] == inst[11:8]) && (inst[7:4] != 4'd0) && fam_m);
        pd_route.rib    = ((hi == 4'h0 && lo == 4'h2) ||
                           (hi == 4'h4 && lo == 4'h3)) && inst[7];   //LDC/STC Rm_BANK forms

        //Hazard classification (see the struct note; asserted vs the originals in sim).
        //reads_sr: STC SR,Rn (0n02) / STC.L SR,@-Rn (4n03).
        pd_route.reads_sr = (hi == 4'h0 && inst[7:0] == 8'h02) ||
                            (hi == 4'h4 && inst[7:0] == 8'h03);
        pd_route.reads_t  = (hi == 4'h8 && (nn == 4'h9 || nn == 4'hB || nn == 4'hD || nn == 4'hF)) ||
                            (hi == 4'h3 && (lo == 4'hE || lo == 4'hA || lo == 4'h4)) ||
                            (hi == 4'h6 && lo == 4'hA) ||
                            (hi == 4'h4 && (inst[7:0] == 8'h24 || inst[7:0] == 8'h25)) ||
                            (hi == 4'h0 && inst[7:0] == 8'h29) ||
                            pd_route.reads_sr;
        //uses_mac: every mac_cmd-setting opcode plus the STS/STS.L MACH/MACL readers -
        //MUL.L (0..7), CLRMAC (0028), MAC.L (0..F), STS MACH/MACL (0.{0,1}A),
        //MULS/MULU.W (2..E/F), DMULU/DMULS.L (3..5/D), MAC.W (4..F),
        //LDS/STS.L/LDS.L MACH/MACL (4.{0,1}{A,2,6}).
        pd_route.uses_mac = (hi == 4'h0 && lo == 4'h7) ||
                            (inst == 16'h0028) ||
                            (hi == 4'h0 && lo == 4'hF) ||
                            (hi == 4'h0 && lo == 4'hA && inst[7:4] <= 4'h1) ||
                            (hi == 4'h2 && (lo == 4'hE || lo == 4'hF)) ||
                            (hi == 4'h3 && (lo == 4'h5 || lo == 4'hD)) ||
                            (hi == 4'h4 && lo == 4'hF) ||
                            (hi == 4'h4 && (lo == 4'hA || lo == 4'h6 || lo == 4'h2) &&
                             inst[7:4] <= 4'h1);
        //reads_cmisc: GBR-relative addressing (C.{0,1,2,4,5,6} disp / C.{C,D,E,F} index),
        //the STC (0..2) / STC.L (4..3) supersets, STS PR (0n2A), STS.L PR (4n22), RTS,
        //and RTE (002B): its EX branch target is i_SPC and its restore reads SSR, so it
        //must stall behind an uncommitted LDC Rm,SPC/SSR (the handler-epilogue idiom).
        pd_route.reads_cmisc = (hi == 4'hC && (nn == 4'h0 || nn == 4'h1 || nn == 4'h2 ||
                                               nn == 4'h4 || nn == 4'h5 || nn == 4'h6 ||
                                               nn == 4'hC || nn == 4'hD || nn == 4'hE ||
                                               nn == 4'hF)) ||
                               (hi == 4'h0 && lo == 4'h2) ||
                               (hi == 4'h4 && lo == 4'h3) ||
                               (hi == 4'h0 && inst[7:0] == 8'h2A) ||
                               (hi == 4'h4 && inst[7:0] == 8'h22) ||
                               (hi == 4'h0 && (inst[7:0] == 8'h3A || inst[7:0] == 8'hFA)) ||   //STC SGR/DBR,Rn
                               (hi == 4'h4 && (inst[7:0] == 8'h32 || inst[7:0] == 8'hF2)) ||   //STC.L SGR/DBR,@-Rn
                               (inst == 16'h00_0B) ||
                               (inst == 16'h00_2B);
        pd_route.is_dbr = (hi == 4'h8 && (nn == 4'hD || nn == 4'hF)) || hi == 4'hA || hi == 4'hB ||
                          (hi == 4'h4 && (inst[7:0] == 8'h2B || inst[7:0] == 8'h0B)) ||
                          (hi == 4'h0 && (inst[7:0] == 8'h23 || inst[7:0] == 8'h03)) ||
                          (inst == 16'h00_0B) || (inst == 16'h00_2B);
        pd_route.reads_pr = (hi == 4'h0 && inst[7:0] == 8'h2A) ||
                            (hi == 4'h4 && inst[7:0] == 8'h22) ||
                            (inst == 16'h00_0B);

        //Addressing-mode class (see the struct note; asserted vs id_decode.addr_op).
        //Mirrors the decode case's addr_op assignments only - manual table 2.12, pp.50-52.
        //gbrx: TST.B/AND.B/XOR.B/OR.B #imm,@(R0,GBR) (C.{C-F}). agbr adds the GBR-disp
        //moves (C.{0,1,2} store / C.{4,5,6} load). apc: MOV.W/L @(disp,PC) (9./D.) -
        //MOVA (C7) is ALU-side, addr_op stays NONE. pdec: MOV.x Rm,@-Rn (2.{4,5,6}),
        //STS.L MACH/MACL/PR,@-Rn (4.{0,1,2}2), STC.L ctrl/bank,@-Rn (4n03/4n13..4n43/4nx3-bank).
        pd_route.gbrx = (hi == 4'hC) && nn[3:2] == 2'b11;
        pd_route.agbr = ((hi == 4'hC) && (nn == 4'h0 || nn == 4'h1 || nn == 4'h2 ||
                                          nn == 4'h4 || nn == 4'h5 || nn == 4'h6)) ||
                        pd_route.gbrx;
        pd_route.apc  = (hi == 4'h9) || (hi == 4'hD) ||
                        (hi == 4'hF && inst[8] == 1'b0 && inst[7:0] == 8'hFD);  //SH-4 port: FSCA's table reads
        pd_route.pdec = (hi == 4'h2 && (lo == 4'h4 || lo == 4'h5 || lo == 4'h6)) ||
                        (hi == 4'h4 && lo == 4'h2 && (inst[7:4] <= 4'h3 || inst[7:4] == 4'hF ||   //STC.L SGR/DBR
                                                      inst[7:4] == 4'h5 || inst[7:4] == 4'h6)) ||
                        (hi == 4'h4 && lo == 4'h3 && (inst[7] || inst[7:4] <= 4'h4)) ||
                        (hi == 4'hF && lo == 4'hB);   //SH-4 port: STS.L FPUL/FPSCR, FMOV FRm,@-Rn
        //SH-4 port: FPU interlock classes. fpu_rd: FMOV FRm,@Rn/@-Rn/@(R0,Rn) (F.A/B/7),
        //STS FPUL/FPSCR,Rn (0n5A/0n6A), STS.L FPUL/FPSCR,@-Rn (4n52/4n62), FSCA (FPUL): they read in ID.
        //fpu_mode: the FMOV memory forms (F.6-B), whose width follows FPSCR.SZ.
        //fpu_rd_ma: arithmetic reads its operands in MA, which is exact with no older FPU write in EX or MA
        //(one in WB has committed before it gets there): FADD..FCMP/GT (F.0-5), FMAC (F.E),
        //FLOAT/FTRC/FSQRT/FSRRA/FIPR (Fn2D/Fm3D/Fn6D/Fn7D/FnED), FTRV.
        pd_route.fpu_rd   = (hi == 4'hF && (lo == 4'hA || lo == 4'hB || lo == 4'h7)) ||
                            (hi == 4'hF && inst[8] == 1'b0 && inst[7:0] == 8'hFD) ||   //FSCA reads FPUL in ID
                            (hi == 4'h0 && lo == 4'hA && (inst[7:4] == 4'h5 || inst[7:4] == 4'h6)) ||
                            (hi == 4'h4 && lo == 4'h2 && (inst[7:4] == 4'h5 || inst[7:4] == 4'h6));
        pd_route.fpu_rd_ma = (hi == 4'hF && (lo <= 4'h5 || lo == 4'hE)) ||
                             (hi == 4'hF && lo == 4'hD && (inst[7:4] == 4'h2 || inst[7:4] == 4'h3 ||
                                                           inst[7:4] == 4'h6 || inst[7:4] == 4'h7 ||  //FSRRA
                                                           inst[7:4] == 4'hE)) ||                     //FIPR
                             (hi == 4'hF && inst[9:0] == 10'h1FD);                                  //FTRV
        pd_route.fpu_mode = hi == 4'hF && lo >= 4'h6 && lo <= 4'hB;
        //Background FPU classes: FMOV loads (F.6/8/9) write FRn, FMOV FRm,FRn (F.C) both, the F.D moves
        //(FSTS, FLDS, FNEG, FABS, FLDI0/1) FRn, FSCA the pair FRn, FRn+1 (FnFD, n even); FMOV stores
        //(F.7/A/B) and FMOV read FRm. A bank or mode change (FRCHG, FSCHG, LDS FPSCR) need not wait: the
        //result's register, bank included, is fixed when it starts.
        pd_route.fbg_n   = hi == 4'hF && (lo == 4'h6 || lo == 4'h8 || lo == 4'h9 || lo == 4'hC ||
                                          (lo == 4'hD && (inst[7:5] == 3'b000 || inst[7:5] == 3'b010 ||
                                                          inst[7:5] == 3'b100 ||
                                                          (inst[7:4] == 4'hF && !inst[8]))));
        pd_route.fbg_m   = hi == 4'hF && (lo == 4'h7 || lo == 4'hA || lo == 4'hB || lo == 4'hC);
        pd_route.fbg_pair = hi == 4'hF && ((lo == 4'hD && inst[7:4] == 4'hF && !inst[8]) || lo == 4'hC);
        //What the readers read: FMOV stores FRm (DRm, XDm); FADD..FCMP/GT FRn and FRm, FMAC FR0 too; FTRC, FSQRT,
        //FSRRA FRn; FIPR FVn and FVm; FTRV FVn and XMTRX (every pair). FLOAT, FSCA and STS(.L) FPUL read FPUL;
        //STS(.L) FPSCR only FPSCR. frd_pairs is read with fpu_rd or fpu_rd_ma alone, so F.x against the STS(.L) is bit
        //15, and every F.x with FRm but F.D's may count (2026-12-26: these bits come straight off the cache's RAM).
        if(inst[15] && lo != 4'hD)
            pd_route.frd_pairs[inst[7:5]] = 1'b1;
        if(inst[15] && (lo <= 4'h5 || lo == 4'hE ||
                          (lo == 4'hD && (inst[7:4] == 4'h3 || inst[7:4] == 4'h6 || inst[7:4] == 4'h7))))
            pd_route.frd_pairs[inst[11:9]] = 1'b1;
        if(inst[15] && lo == 4'hE)
            pd_route.frd_pairs[0] = 1'b1;
        if(inst[15] && lo == 4'hD && inst[7:4] == 4'hE) begin
            pd_route.frd_pairs[{inst[11:10], 1'b0}] = 1'b1; pd_route.frd_pairs[{inst[11:10], 1'b1}] = 1'b1;
            pd_route.frd_pairs[{inst[9:8], 1'b0}]   = 1'b1; pd_route.frd_pairs[{inst[9:8], 1'b1}]   = 1'b1;
        end
        if(inst[15] && inst[8:0] == 9'h1FD)     //(F3FD, FBFD read none)
            pd_route.frd_pairs = 8'hFF;
        pd_route.frd_vec = hi == 4'hF && lo == 4'hD && (inst[7:4] == 4'hE || inst[9:0] == 10'h1FD);
        pd_route.frd_ul = (hi == 4'hF && lo == 4'hD && (inst[7:4] == 4'h2 || (inst[7:4] == 4'hF && !inst[8]))) ||
                          (hi == 4'h0 && inst[7:0] == 8'h5A) || (hi == 4'h4 && inst[7:0] == 8'h52);
        //bpc: BT (8.9) / BF (8.B) / BT/S (8.D) / BF/S (8.F) / BRA (A) / BSR (B) - the ID
        //immediate is the full target. bctl: RTS (000B) / RTE (002B) - PR / SPC base.
        pd_route.bpc  = (hi == 4'h8 && (nn == 4'h9 || nn == 4'hB || nn == 4'hD || nn == 4'hF)) ||
                        hi == 4'hA || hi == 4'hB;
        pd_route.bctl = (inst == 16'h00_0B) || (inst == 16'h00_2B);
        pd_route.fop  = hi == 4'hF;
        pd_route.wbmv = hi == 4'hF && (lo == 4'hC || (lo == 4'hD && (inst[7:5] == 3'b000 || inst[7:5] == 3'b010 ||
                                                                     inst[7:5] == 3'b100 || inst[7:4] == 4'hA)));   //(FCNVSD)
        pd_route.imm_s = {hi == 4'h0 && inst[2:0] == 3'd2,
                          hi == 4'h9 || hi == 4'hD || (hi == 4'hC && !inst[11] && inst[9:8] == 2'd3)};
        //STC 0n?2, STC.L 4n?3; STS 0n?A, STS.L 4n?2; [6:4] names the register
        if(inst[14] ? inst[0] : !inst[3])
            case(inst[6:4])
                3'd0:    pd_route.ctl_s = 4'd0;    //SR
                3'd1:    pd_route.ctl_s = 4'd1;    //GBR
                3'd2:    pd_route.ctl_s = 4'd2;    //VBR
                3'd3:    pd_route.ctl_s = 4'd3;    //SSR
                default: pd_route.ctl_s = 4'd4;    //SPC
            endcase
        else
            case(inst[6:4])
                3'd0:    pd_route.ctl_s = 4'd12;   //MACH
                3'd1:    pd_route.ctl_s = 4'd13;   //MACL
                3'd2:    pd_route.ctl_s = 4'd5;    //PR
                3'd3:    pd_route.ctl_s = 4'd6;    //SGR
                3'd5:    pd_route.ctl_s = 4'd8;    //FPUL
                3'd6:    pd_route.ctl_s = 4'd9;    //FPSCR
                default: pd_route.ctl_s = 4'd7;    //DBR (F)
            endcase
    end
endfunction

function automatic logic [31:0] decoded_gpr_value(
    input logic [4:0]  physical_id,
    input logic [4:0]  read_address_a,
    input logic [4:0]  read_address_b,
    input logic [31:0] read_data_a,
    input logic [31:0] read_data_b,
    input logic [31:0] r0_bank0,
    input logic [31:0] r0_bank1
);
    //The two encoded fields use BRAM ports; banked R0 mirrors supply source three.
    decoded_gpr_value = 32'd0;
    if(physical_id == read_address_a) decoded_gpr_value = read_data_a;
    else if(physical_id == read_address_b) decoded_gpr_value = read_data_b;
    else if(physical_id == 5'd0) decoded_gpr_value = r0_bank0;
    else if(physical_id == 5'd8) decoded_gpr_value = r0_bank1;
endfunction

function automatic logic [31:0] control_read_value(
    input logic [2:0]  selector,
    input logic [31:0] sr,
    input logic [31:0] gbr,
    input logic [31:0] vbr,
    input logic [31:0] ssr,
    input logic [31:0] spc
);
    //Selectors zero through four encode SR, GBR, VBR, SSR, and SPC respectively.
    case(selector)
        3'd0: control_read_value = sr;
        3'd1: control_read_value = gbr;
        3'd2: control_read_value = vbr;
        3'd3: control_read_value = ssr;
        default: control_read_value = spc;
    endcase
endfunction

function automatic ctrl_dst_t control_destination(input logic [2:0] selector);
    case(selector)
        3'd0: control_destination = CTRL_SR;
        3'd1: control_destination = CTRL_GBR;
        3'd2: control_destination = CTRL_VBR;
        3'd3: control_destination = CTRL_SSR;
        3'd4: control_destination = CTRL_SPC;
        default: control_destination = CTRL_NONE;
    endcase
endfunction

function automatic alu_class_t alu_class_of(input alu_op_t op);
    //The compares write no result.
    case(op)
        ALU_ADD, ALU_ADDC, ALU_ADDV, ALU_SUB, ALU_SUBC, ALU_SUBV,
        ALU_NEG, ALU_NEGC, ALU_DT:
            alu_class_of = ALU_CLASS_SUM;
        ALU_DIV1:
            alu_class_of = ALU_CLASS_DIV;
        default:
            alu_class_of = ALU_CLASS_REST;
    endcase
endfunction

function automatic logic source_matches_load(
    input logic        source_used,
    input logic [4:0]  source_id,
    input logic        load_valid,
    input logic        load_write,
    input logic [4:0]  load_dst
);
    //A match is hazardous while the producer's load value is unavailable.
    source_matches_load = source_used && load_valid && load_write && source_id == load_dst;
endfunction

//EX-head forward lane: which REGISTERED word patches this operand at the head of EX.
//Replaces the ID-mux LIVE legs (the ex_result ALU tail and the ld_word aligner):
//the EX producer's result is read from EX/MA one cycle later (G0/G1), and the WB
//view (FWD_WB, or a drained G0/G1 producer) reads the registered MA/WB packet on
//its one live cycle, then a shadow register DEPOSITED from it (reg->reg; the r_t
//running-deposit model on operands - no live cache/completion term anywhere).
typedef enum logic [1:0] {
    FWD_NONE    = 2'd0,     //no patch: idex.src_* / agu_base_q as captured in ID
    FWD_EXMA_G0 = 2'd1,     //producer in EX at my ID -> exma.gpr0_data at my EX
    FWD_EXMA_G1 = 2'd2,     //producer address-update lane -> exma.gpr1_data
    FWD_WB      = 2'd3      //WB view: mawb word (live cycle) / deposited shadow
} fwd_lane_t;

//Lane pick, ID time, REGISTERED-field compares ONLY (no live cache/ALU term).
//Priority matches the old select chain: EX result (youngest) shadows the MA load;
//gpr1/gpr0 of one producer never both match (double writes suppressed in ID).
//The EX gpr0 leg excludes loads (word not ready until MA; the load-use interlock
//holds the consumer in ID instead, and the FWD_WB view catches the release: the
//consumer issues at the load's completion edge, so its first EX cycle IS the
//producer's one live mawb cycle). MA's gpr0 word goes the same way whatever made it
//(2026-12-26); its gpr1, which can wait there under a miss, is read in ID.
//Fault/flush qualifiers omitted on the discard argument (see load_forward_active
//history): a faulting/killed producer flushes this consumer's packet with it.
function automatic fwd_lane_t fwd_lane_pick(
    input logic        source_used,
    input logic [4:0]  source_id,
    input idex_t       idex,           //producer candidate in EX
    input exma_t       exma,           //older candidate in MA
    input logic        ma_g0_out       //its gpr0 is written and leaves MA with this consumer's issue (int_pipe.sv)
);
    logic ex_g1, ex_g0, ma_g0;
    begin
        ex_g1 = source_used && idex.valid &&
                idex.gpr1_we && idex.gpr1_dst == source_id;
        ex_g0 = source_used && idex.valid && idex.mem_op != MEM_LOAD &&
                idex.gpr0_we && idex.gpr0_dst == source_id;
        ma_g0 = source_used && ma_g0_out && exma.gpr0_dst == source_id;
        fwd_lane_pick = ex_g1 ? FWD_EXMA_G1 :
                        ex_g0 ? FWD_EXMA_G0 :
                        ma_g0 ? FWD_WB      : FWD_NONE;
    end
endfunction

function automatic logic [63:0] accumulated_result(
    input logic [63:0]        accumulator,
    input logic signed [63:0] product,
    input logic               word_operation,
    input logic               saturate
);
    //The three accumulate variants are formed in parallel and selected by
    //{word_operation, saturate}; the common non-saturating MAC just takes the plain
    //64-bit sum. Saturation overflow is read from the sum's sign/guard bits instead of
    //a wide magnitude compare, keeping the 64-bit add off the critical path (int_pipe.md
    //11.2). Results stay bit-identical to the manual definition; see pp.308-314.
    logic        [63:0] sum_full;       //plain modular MAC accumulate (SR.S = 0)
    logic signed [32:0] sum_w;          //MAC.W: signed 32+32 -> 33 bits, guard bit at [32]
    logic               w_pos, w_neg;   //MAC.W positive / negative int32 overflow
    logic signed [64:0] sum_l;          //MAC.L: 48-bit acc + 64-bit product, 65 bits
    logic               l_ovf;          //MAC.L 48-bit signed overflow (guard bits not sign-clean)
    logic        [63:0] res_w, res_l;   //saturated MAC.W and MAC.L results
    begin
        //Non-saturating accumulate (MAC.W and MAC.L when SR.S = 0): low 64 bits of acc+product.
        sum_full = accumulator + product;

        //MAC.W saturate: signed 32-bit accumulate of MACL with the 32-bit product. int32
        //overflow shows up as the 33-bit guard bit differing from the sign bit; MACH is
        //preserved except bit 32 (the MACH[0] overflow flag). See pp.308-314.
        sum_w       = $signed({accumulator[31], accumulator[31:0]}) +
                      $signed({product[31],     product[31:0]});
        w_pos       = ~sum_w[32] &  sum_w[31];          //operands positive, sum wrapped negative
        w_neg       =  sum_w[32] & ~sum_w[31];          //operands negative, sum wrapped positive
        res_w       = accumulator;
        res_w[32]   = (w_pos | w_neg) ? 1'b1 : accumulator[32];
        res_w[31:0] = w_pos ? 32'h7FFF_FFFF :
                      w_neg ? 32'h8000_0000 : sum_w[31:0];

        //MAC.L saturate: signed 48-bit accumulate; MACH[31:16] (result[63:48]) preserved.
        //Overflow = guard bits [64:47] are not a clean sign extension (neither all-0 nor
        //all-1); the 65-bit sign bit then picks the clamp direction. See pp.308-314.
        sum_l       = $signed({{17{accumulator[47]}}, accumulator[47:0]}) +
                      $signed({product[63], product});
        l_ovf       = |sum_l[64:47] & ~(&sum_l[64:47]);
        res_l       = accumulator;
        res_l[47:0] = !l_ovf      ? sum_l[47:0] :
                      sum_l[64]   ? 48'h8000_0000_0000 : 48'h7FFF_FFFF_FFFF;

        accumulated_result = !saturate      ? sum_full :
                             word_operation ? res_w : res_l;
    end
endfunction

//FPU arithmetic's register and operation from its instruction word, made in ID and carried with the packet
//(2026-12-23): read in EX and MA they were two more gates in front of the FPU's operands.
function automatic logic [3:0] fpu_fra_of(input logic [15:0] inst);
    fpu_fra_of = inst[3:0] == 4'hD ? inst[11:8] : inst[7:4];
endfunction
function automatic logic [3:0] fpu_opc_of(input logic [15:0] inst);
    case(inst[3:0])
        4'h0:    fpu_opc_of = 4'd0;   //FADD
        4'h1:    fpu_opc_of = 4'd1;   //FSUB
        4'h2:    fpu_opc_of = 4'd2;   //FMUL
        4'h3:    fpu_opc_of = 4'd3;   //FDIV
        4'h4:    fpu_opc_of = 4'd8;   //FCMP/EQ
        4'h5:    fpu_opc_of = 4'd9;   //FCMP/GT
        4'hE:    fpu_opc_of = 4'd5;   //FMAC
        default: fpu_opc_of = inst[7:4] == 4'h2 ? 4'd6 :      //FLOAT
                              inst[7:4] == 4'h3 ? 4'd7 :      //FTRC
                              inst[7:4] == 4'h7 ? 4'd10 :     //SH-4 port: FSRRA
                              inst[7:4] == 4'hE ? 4'd11 :     //FIPR
                              inst[7:4] == 4'hF ? 4'd12 : 4'd4; //FTRV, FSQRT
    endcase
endfunction

endpackage

`default_nettype none
