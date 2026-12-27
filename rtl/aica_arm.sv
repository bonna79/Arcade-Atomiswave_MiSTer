// aica_arm.sv: the AICA's ARM7 for the 2D core: an ARMv3 processor (32-bit modes; no Thumb, no halfword transfers,
// no long multiplies), an instruction at a time, built small: the registers in a RAM read once a clock, one barrel
// shifter, one adder. The ten 2D games run one sound driver that uses nothing else (docs/system.md, "The sound CPU"):
// data processing, MUL/MLA, LDR/STR (word, byte), LDM/STM, B/BL, MRS/MSR, FIQ. SWI and undefined instructions enter
// their modes as the architecture says; SWP and coprocessor instructions count as undefined.
//
// Clocks per instruction, with a memory that answers at once: data processing 5 (6 with a shifted register, 7 with a
// shift by register), branch 3, load and store 7 (8 with a register offset), multiply 7, LDM/STM 7 + 3 a register;
// the sound driver averages 5.4. ce slows the whole core. Alone in the FPGA: 1,265 ALMs, 1 kbit of block RAM, 2 DSP
// blocks, 83.7 MHz (sim/aica/ooc).
//
// Registers: one RAM of 32 words, so a mode switch changes only which words r8..r14 name:
//   0..7 r0..r7; 8..14 r8..r14 of user/system (and of the other modes for r8..r12); 16..22 r8..r14 of FIQ;
//   23, 24 r13, r14 of IRQ; 25, 26 of SVC; 27, 28 of abort; 29, 30 of undefined. pc is apart (word 15 is unused).
//
// Memory: byte addresses of 24 bits; a read returns the aligned word, and the core picks the byte or rotates an
// unaligned word as the ARM7 does; a word store goes to the aligned word, a byte store carries its byte in every lane.
`default_nettype none
module aica_arm (
    input  logic        clk,
    input  logic        rst,
    input  logic        ce,
    input  logic        fiq,            // taken before the next instruction while CPSR.F is clear
    output logic        mem_req,        // held until mem_ack
    output logic        mem_we,
    output logic        mem_byte,
    output logic        mem_fetch,      // an instruction fetch
    output logic [23:0] mem_addr,
    output logic [31:0] mem_wdata,
    input  logic        mem_ack,
    input  logic [31:0] mem_rdata
);
    localparam logic [4:0] M_USR = 5'h10, M_FIQ = 5'h11, M_IRQ = 5'h12, M_SVC = 5'h13, M_ABT = 5'h17, M_UND = 5'h1b;

    // ------------------------------------------------------------------------------------------------ state
    logic [31:0] rf [0:31] /*verilator public_flat_rw*/;
    logic [31:0] pc /*verilator public_flat_rw*/;       // the instruction being executed, or the next to fetch
    logic        fn, fz, fc, fv, fi, ff /*verilator public_flat_rw*/;
    logic [4:0]  mode /*verilator public_flat_rw*/;
    logic [31:0] spsr [0:4] /*verilator public_flat_rw*/;  // FIQ, IRQ, SVC, abort, undefined
    logic [31:0] ir;
    wire  [31:0] cpsr = {fn, fz, fc, fv, 20'd0, fi, ff, 1'b0, mode};

    function automatic [4:0] phys(input logic [3:0] n, input logic [4:0] m);
        if (n < 4'd8) phys = {1'b0, n};
        else if (m == M_FIQ && n != 4'd15) phys = 5'd16 + {1'b0, n} - 5'd8;
        else if (n < 4'd13) phys = {1'b0, n};
        else begin
            case (m)
                M_IRQ:   phys = 5'd23 + {4'd0, n[0] ^ 1'b1};
                M_SVC:   phys = 5'd25 + {4'd0, n[0] ^ 1'b1};
                M_ABT:   phys = 5'd27 + {4'd0, n[0] ^ 1'b1};
                M_UND:   phys = 5'd29 + {4'd0, n[0] ^ 1'b1};
                default: phys = {1'b0, n};
            endcase
        end
    endfunction
    function automatic [2:0] sidx(input logic [4:0] m);     // the mode's SPSR; 7: none
        case (m)
            M_FIQ: sidx = 3'd0;  M_IRQ: sidx = 3'd1;  M_SVC: sidx = 3'd2;  M_ABT: sidx = 3'd3;  M_UND: sidx = 3'd4;
            default: sidx = 3'd7;
        endcase
    endfunction
    wire  [2:0]  cur_sp  = sidx(mode);
    wire  [31:0] cur_spsr = (cur_sp == 3'd7) ? cpsr : spsr[cur_sp];

    // ------------------------------------------------------------------------------------------------ decode
    wire  [3:0]  i_rn = ir[19:16];
    wire  [3:0]  i_rd = ir[15:12];
    wire  [3:0]  i_rs = ir[11:8];
    wire  [3:0]  i_rm = ir[3:0];
    wire  [3:0]  i_op = ir[24:21];
    wire         i_s  = ir[20];
    logic        pass;
    always_comb begin
        case (ir[31:28])
            4'h0: pass = fz;              4'h1: pass = !fz;
            4'h2: pass = fc;              4'h3: pass = !fc;
            4'h4: pass = fn;              4'h5: pass = !fn;
            4'h6: pass = fv;              4'h7: pass = !fv;
            4'h8: pass = fc && !fz;       4'h9: pass = !fc || fz;
            4'ha: pass = fn == fv;        4'hb: pass = fn != fv;
            4'hc: pass = !fz && fn == fv; 4'hd: pass = fz || fn != fv;
            4'he: pass = 1'b1;            default: pass = 1'b0;
        endcase
    end
    typedef enum logic [3:0] { C_DP, C_MUL, C_MRS, C_MSR, C_LS, C_LDM, C_B, C_SWI, C_UND } cls_t;
    cls_t        cls;
    always_comb begin
        cls = C_UND;
        case (ir[27:25])
            3'b000: begin
                if (ir[7:4] == 4'b1001) cls = (ir[24:22] == 3'b000) ? C_MUL : C_UND;      // MUL/MLA; SWP, MULL: no
                else if (ir[7] && ir[4]) cls = C_UND;                                      // halfword transfers: no
                else if (ir[24:23] == 2'b10 && !i_s) cls = ir[21] ? C_MSR : C_MRS;
                else cls = C_DP;
            end
            3'b001: cls = (ir[24:23] == 2'b10 && !i_s) ? (ir[21] ? C_MSR : C_UND) : C_DP;
            3'b010: cls = C_LS;
            3'b011: cls = ir[4] ? C_UND : C_LS;
            3'b100: cls = C_LDM;
            3'b101: cls = C_B;
            3'b111: cls = ir[24] ? C_SWI : C_UND;
            default: cls = C_UND;
        endcase
    end
    wire         regshift = !ir[25] && ir[4] && cls == C_DP;     // operand 2 shifted by a register
    wire         imm_dp   = ir[25] && (cls == C_DP || cls == C_MSR);

    // ------------------------------------------------------------------------------------------------ sequence
    typedef enum logic [4:0] {
        S_FETCH, S_FWAIT, S_D0, S_RS, S_RA, S_RM, S_ALU, S_MULA, S_MULB, S_MULC, S_MULW,
        S_ADDR, S_MEM, S_MWAIT, S_LDM0, S_LDM1, S_LDM2, S_LDM3, S_LDMWB, S_LDMEND, S_MSR
    } st_t;
    st_t         st;
    logic [31:0] opa, opb, acc, sdata, maddr, wbval;
    logic        opc;
    logic [7:0]  samt;                      // a shift amount from a register
    logic [15:0] list;
    logic        ldm_first;
    logic [3:0]  ldm_r;                     // the register being moved
    logic [4:0]  ldm_mode;                  // the mode whose registers LDM/STM moves (user with ^ but not r15 loaded)
    logic [63:0] prod;

    // the register RAM: written once a clock, read once a clock (the word asked for in one clock comes in the next)
    logic        we;
    logic [4:0]  wa, ra;
    logic [31:0] wd, q;
    logic        q15;                       // the register read was r15: use pc instead
    logic [31:0] q_pc;                      // the value r15 reads as (+8, or +12 where a register gives a shift)
    always_ff @(posedge clk) begin
        if (we && ce) rf[wa] <= wd;
        if (ce) q <= rf[ra];
    end
    wire  [31:0] rv = q15 ? q_pc : q;       // the register read

    // the lowest register still to move (LDM/STM)
    logic [3:0]  lowest;
    always_comb begin
        lowest = 4'd0;
        for (int k = 15; k >= 0; k--) if (list[k]) lowest = k[3:0];
    end
    wire  [4:0]  n_regs = popc(ir[15:0]);
    function automatic [4:0] popc(input logic [15:0] l);
        popc = 5'd0;
        for (int k = 0; k < 16; k++) popc = popc + {4'd0, l[k]};
    endfunction

    // which register is read for the next clock, by state
    logic [3:0]  rn_next;
    always_comb begin
        rn_next = 4'd15;
        case (st)
            S_D0:   case (cls)
                        C_DP:  rn_next = regshift ? i_rs : i_rn;
                        C_MUL: rn_next = i_rm;
                        C_MSR: rn_next = i_rm;
                        C_LS:  rn_next = i_rn;
                        C_LDM: rn_next = i_rn;
                        default: rn_next = 4'd15;
                    endcase
            S_RS:   rn_next = i_rn;
            S_RA:   rn_next = (cls == C_LS && !ir[25]) ? i_rd : i_rm;    // a load/store's Rd, or Rm
            S_RM:   rn_next = i_rd;                                     // a store's data after its offset register
            S_MULA: rn_next = i_rs;
            S_MULB: rn_next = i_rd;                                     // MLA's accumulator (bits 15..12)
            S_LDM1: rn_next = lowest;
            default: rn_next = 4'd15;
        endcase
    end
    assign ra = phys(rn_next, st == S_LDM1 ? ldm_mode : mode);

    // the barrel shifter, shared: operand 2 (an immediate rotated, or a register shifted) and a load/store's offset
    logic [31:0] sh_in, sh_out;
    logic [7:0]  sh_amt;
    logic [1:0]  sh_typ;
    logic        sh_byreg, sh_c;
    always_comb begin
        if (st == S_D0) begin                       // an immediate: 8 bits rotated right by twice the 4-bit field
            sh_in = {24'd0, ir[7:0]}; sh_amt = {3'd0, ir[11:8], 1'b0}; sh_typ = 2'd3; sh_byreg = 1'b1;
        end else begin                              // a register (rv), by 5 immediate bits or a register's byte
            sh_in = rv; sh_amt = regshift ? samt : {3'd0, ir[11:7]}; sh_typ = ir[6:5]; sh_byreg = regshift;
        end
    end
    // one rotator for every shift (2026-12-19, room: there were a shifter each way, a rotator and the carry's two
    // 32-to-1 selects): LSL rotates the input bit-reversed, LSR and ASR clear or fill the top bits it brings round, and
    // the carry is the rotated bit 31 in every case
    function automatic [31:0] rev32(input [31:0] v);
        for (int k = 0; k < 32; k++) rev32[k] = v[31 - k];
    endfunction
    logic [31:0] sh_x, sh_r, sh_m, sh_o, sh_rot;
    always_comb begin
        sh_x   = (sh_typ == 2'd0) ? rev32(sh_in) : sh_in;
        sh_r   = (sh_x >> sh_amt[4:0]) | (sh_x << (6'd32 - {1'b0, sh_amt[4:0]}));
        sh_m   = ~(32'hffffffff >> sh_amt[4:0]);                     // the top bits the rotation brought round
        sh_o   = (sh_typ == 2'd3) ? sh_r : (sh_r & ~sh_m) | (sh_m & {32{sh_typ == 2'd2 && sh_x[31]}});
        sh_rot = (sh_typ == 2'd0) ? rev32(sh_o) : sh_o;
    end
    always_comb begin
        sh_out = sh_in;
        sh_c   = fc;
        if (!sh_byreg && sh_amt == 8'd0) begin      // a shift by 0 in the instruction: LSL 0, LSR 32, ASR 32, RRX
            case (sh_typ)
                2'd0: begin sh_out = sh_in; sh_c = fc; end
                2'd1: begin sh_out = 32'd0; sh_c = sh_in[31]; end
                2'd2: begin sh_out = {32{sh_in[31]}}; sh_c = sh_in[31]; end
                default: begin sh_out = {fc, sh_in[31:1]}; sh_c = sh_in[0]; end
            endcase
        end else if (sh_amt != 8'd0) begin
            case (sh_typ)
                2'd0: begin
                    if (sh_amt < 8'd32) begin sh_out = sh_rot; sh_c = sh_r[31]; end
                    else if (sh_amt == 8'd32) begin sh_out = 32'd0; sh_c = sh_in[0]; end
                    else begin sh_out = 32'd0; sh_c = 1'b0; end
                end
                2'd1: begin
                    if (sh_amt < 8'd32) begin sh_out = sh_rot; sh_c = sh_r[31]; end
                    else if (sh_amt == 8'd32) begin sh_out = 32'd0; sh_c = sh_in[31]; end
                    else begin sh_out = 32'd0; sh_c = 1'b0; end
                end
                2'd2: begin
                    if (sh_amt < 8'd32) begin sh_out = sh_rot; sh_c = sh_r[31]; end
                    else begin sh_out = {32{sh_in[31]}}; sh_c = sh_in[31]; end
                end
                default: begin sh_out = sh_rot; sh_c = sh_r[31]; end     // a multiple of 32: the input, its bit 31
            endcase
        end
    end

    // the ALU: data processing, and a load/store's address (add or subtract the offset)
    logic [32:0] sum;
    logic [31:0] res, ax, bx;
    logic        arith, rwrite;
    always_comb begin
        arith  = 1'b1;
        rwrite = 1'b1;
        ax = opa; bx = opb;
        if (cls == C_LS) begin ax = opa; bx = ir[23] ? opb : ~opb; end
        else case (i_op)
            4'h2, 4'h6, 4'ha: begin ax = opa; bx = ~opb; end
            4'h3, 4'h7:       begin ax = opb; bx = ~opa; end
            default:          begin ax = opa; bx = opb; end
        endcase
        if (cls == C_LS) sum = {1'b0, ax} + {1'b0, bx} + {32'd0, !ir[23]};
        else case (i_op)
            4'h2, 4'h3, 4'ha: sum = {1'b0, ax} + {1'b0, bx} + 33'd1;
            4'h5, 4'h6, 4'h7: sum = {1'b0, ax} + {1'b0, bx} + {32'd0, fc};
            default:          sum = {1'b0, ax} + {1'b0, bx};
        endcase
        case (i_op)
            4'h0: begin res = opa & opb; arith = 1'b0; end
            4'h1: begin res = opa ^ opb; arith = 1'b0; end
            4'h8: begin res = opa & opb; arith = 1'b0; rwrite = 1'b0; end
            4'h9: begin res = opa ^ opb; arith = 1'b0; rwrite = 1'b0; end
            4'ha, 4'hb: begin res = sum[31:0]; rwrite = 1'b0; end
            4'hc: begin res = opa | opb; arith = 1'b0; end
            4'hd: begin res = opb; arith = 1'b0; end
            4'he: begin res = opa & ~opb; arith = 1'b0; end
            4'hf: begin res = ~opb; arith = 1'b0; end
            default: res = sum[31:0];
        endcase
    end
    wire         ovf = (ax[31] == bx[31]) && (sum[31] != ax[31]);

    // load data: the byte, or the word rotated by the address's low bits
    logic [31:0] ld_word;
    always_comb begin
        case (maddr[1:0])
            2'd0: ld_word = mem_rdata;
            2'd1: ld_word = {mem_rdata[7:0], mem_rdata[31:8]};
            2'd2: ld_word = {mem_rdata[15:0], mem_rdata[31:16]};
            default: ld_word = {mem_rdata[23:0], mem_rdata[31:24]};
        endcase
    end
    wire  [7:0]  ld_byte = ld_word[7:0];

    // the register written this clock, by state
    always_comb begin
        we = 1'b0; wa = 5'd0; wd = 32'd0;
        case (st)
            S_FETCH: if (fiq && !ff) begin we = 1'b1; wa = 5'd22; wd = pc + 32'd4; end       // r14 of FIQ
            S_D0: if (pass) case (cls)
                C_MRS: begin we = 1'b1; wa = phys(i_rd, mode); wd = ir[22] ? cur_spsr : cpsr; end
                C_B: if (ir[24]) begin we = 1'b1; wa = phys(4'd14, mode); wd = pc + 32'd4; end
                C_SWI: begin we = 1'b1; wa = phys(4'd14, M_SVC); wd = pc + 32'd4; end
                C_UND: begin we = 1'b1; wa = phys(4'd14, M_UND); wd = pc + 32'd4; end
                default: ;
            endcase
            S_ALU: if (rwrite && i_rd != 4'd15) begin we = 1'b1; wa = phys(i_rd, mode); wd = res; end
            S_MULW: begin we = 1'b1; wa = phys(i_rn, mode); wd = prod[31:0] + acc; end     // MUL's Rd: bits 19..16
            S_ADDR: if (!ir[24] || ir[21]) begin we = 1'b1; wa = phys(i_rn, mode); wd = sum[31:0]; end
            S_MWAIT: if (mem_ack && ir[20] && i_rd != 4'd15) begin
                we = 1'b1; wa = phys(i_rd, mode); wd = ir[22] ? {24'd0, ld_byte} : ld_word;
            end
            S_LDM3: if (mem_ack && ir[20] && ldm_r != 4'd15) begin we = 1'b1; wa = phys(ldm_r, ldm_mode); wd = mem_rdata; end
            S_LDMWB: begin we = 1'b1; wa = phys(i_rn, mode); wd = wbval; end
            default: ;
        endcase
    end

    // CPSR written by an MSR, or from SPSR: mode, I and F only in a privileged mode, flags always
    logic        cw, cw_ctl, cw_flg;
    logic [31:0] cw_v;

    always_ff @(posedge clk) begin
        cw = 1'b0; cw_ctl = 1'b0; cw_flg = 1'b0; cw_v = 32'd0;
        if (rst) begin
            st <= S_FETCH; mem_req <= 1'b0; pc <= 32'd0; q15 <= 1'b0;
            mode <= M_SVC; fi <= 1'b1; ff <= 1'b1; fn <= 1'b0; fz <= 1'b0; fc <= 1'b0; fv <= 1'b0;
        end else if (ce) begin
            q15  <= rn_next == 4'd15;
            q_pc <= pc + ((regshift || st == S_LDM1) ? 32'd12 : 32'd8);     // (an STM stores r15 as + 12)
            case (st)
                S_FETCH: begin
                    if (fiq && !ff) begin                       // the interrupt, before this instruction
                        spsr[0] <= cpsr;                        // (r14 of FIQ is written above)
                        mode <= M_FIQ; ff <= 1'b1; fi <= 1'b1;
                        pc <= 32'h1c;
                    end else begin
                        mem_req <= 1'b1; mem_we <= 1'b0; mem_byte <= 1'b0; mem_fetch <= 1'b1; mem_addr <= pc[23:0];
                        st <= S_FWAIT;
                    end
                end
                S_FWAIT: if (mem_ack) begin
                    mem_req <= 1'b0; mem_fetch <= 1'b0;
                    ir <= mem_rdata;
                    st <= S_D0;
                end
                S_D0: begin
                    st <= S_FETCH;
                    if (!pass) pc <= pc + 32'd4;
                    else case (cls)
                        C_DP: begin
                            if (imm_dp) begin opb <= sh_out; opc <= sh_c; end
                            st <= regshift ? S_RS : S_RA;
                        end
                        C_MUL: st <= S_MULA;
                        C_MRS: pc <= pc + 32'd4;
                        C_MSR: begin
                            if (imm_dp) opb <= sh_out;
                            st <= S_MSR;
                        end
                        C_LS: begin
                            opb <= {20'd0, ir[11:0]};
                            st <= S_RA;
                        end
                        C_LDM: st <= S_RA;
                        C_B: pc <= pc + 32'd8 + {{6{ir[23]}}, ir[23:0], 2'b00};
                        default: begin                          // SWI, undefined
                            logic [4:0] m;
                            m = (cls == C_SWI) ? M_SVC : M_UND;
                            spsr[sidx(m)] <= cpsr;
                            mode <= m; fi <= 1'b1;
                            pc <= (cls == C_SWI) ? 32'h08 : 32'h04;
                        end
                    endcase
                end
                S_RS: begin samt <= rv[7:0]; st <= S_RA; end
                S_RA: begin
                    opa <= rv;
                    case (cls)
                        C_DP:  st <= imm_dp ? S_ALU : S_RM;
                        C_LS:  st <= ir[25] ? S_RM : S_ADDR;
                        default: st <= S_LDM0;                  // LDM/STM
                    endcase
                end
                S_RM: begin
                    opb <= sh_out; opc <= sh_c;
                    st <= (cls == C_LS) ? S_ADDR : S_ALU;
                end
                S_ALU: begin
                    st <= S_FETCH;
                    if (rwrite && i_rd == 4'd15) pc <= {res[31:2], 2'b00};
                    else pc <= pc + 32'd4;
                    if (i_s) begin
                        if (i_rd == 4'd15 && rwrite) begin
                            if (cur_sp != 3'd7) begin cw = 1'b1; cw_ctl = 1'b1; cw_flg = 1'b1; cw_v = cur_spsr; end
                        end else begin
                            fn <= res[31]; fz <= res == 32'd0;
                            fc <= arith ? sum[32] : opc;
                            if (arith) fv <= ovf;
                        end
                    end
                end
                S_MSR: begin
                    logic [31:0] v;
                    v = imm_dp ? opb : rv;
                    if (ir[22]) begin
                        if (cur_sp != 3'd7) begin
                            if (ir[19]) spsr[cur_sp][31:24] <= v[31:24];
                            if (ir[16]) spsr[cur_sp][7:0] <= v[7:0];
                        end
                    end else begin cw = 1'b1; cw_ctl = ir[16]; cw_flg = ir[19]; cw_v = v; end
                    pc <= pc + 32'd4;
                    st <= S_FETCH;
                end
                // multiply: Rm, Rs and the accumulator come a clock after each other, then the product
                S_MULA: begin opa <= rv; st <= S_MULB; end
                S_MULB: begin opb <= rv; st <= S_MULC; end
                S_MULC: begin acc <= ir[21] ? rv : 32'd0; prod <= opa * opb; st <= S_MULW; end
                S_MULW: begin
                    if (i_s) begin fn <= wd[31]; fz <= wd == 32'd0; end     // wd: the product plus the accumulator
                    pc <= pc + 32'd4;
                    st <= S_FETCH;
                end
                // load/store: the address; the base written back; then the access
                S_ADDR: begin
                    maddr <= ir[24] ? sum[31:0] : opa;
                    sdata <= rv;                                // Rd, read before the base is written back
                    st <= S_MEM;
                end
                S_MEM: begin
                    mem_req <= 1'b1; mem_we <= !ir[20]; mem_byte <= ir[22]; mem_fetch <= 1'b0;
                    mem_addr <= maddr[23:0];
                    mem_wdata <= ir[22] ? {4{sdata[7:0]}} : sdata;
                    st <= S_MWAIT;
                end
                S_MWAIT: if (mem_ack) begin
                    mem_req <= 1'b0;
                    st <= S_FETCH;
                    if (ir[20] && i_rd == 4'd15) pc <= {ld_word[31:2], 2'b00};
                    else pc <= pc + 32'd4;
                end
                // LDM/STM: the first address and the base's final value, then a register at a time
                // (one add or subtract, 2026-12-19, room: there were four adders): IA from the base, DB from the base
                // less 4 a register; IB and DA 4 on, added in the first S_LDM1 by S_LDM3's adder
                S_LDM0: begin
                    logic [31:0] n4, s4;
                    n4 = {25'd0, n_regs, 2'd0};
                    s4 = ir[23] ? opa + n4 : opa - n4;
                    maddr     <= ir[23] ? opa : s4;
                    wbval     <= s4;
                    list      <= ir[15:0];
                    ldm_first <= 1'b1;
                    ldm_mode  <= (ir[22] && !(ir[20] && ir[15])) ? M_USR : mode;
                    st <= S_LDM1;
                end
                S_LDM1: begin
                    if (ldm_first && ir[24] == ir[23]) maddr <= maddr + 32'd4;     // IB, DA
                    if (list == 16'd0) st <= S_LDMEND;
                    else begin ldm_r <= lowest; st <= S_LDM2; end
                end
                S_LDM2: begin
                    mem_req <= 1'b1; mem_we <= !ir[20]; mem_byte <= 1'b0; mem_fetch <= 1'b0;
                    mem_addr <= maddr[23:0];
                    mem_wdata <= rv;                    // (r15: q_pc, + 12)
                    list[ldm_r] <= 1'b0;
                    st <= S_LDM3;
                end
                S_LDM3: if (mem_ack) begin
                    mem_req <= 1'b0;
                    maddr <= maddr + 32'd4;
                    if (ir[20] && ldm_r == 4'd15) pc <= {mem_rdata[31:2], 2'b00};
                    // the base is written back after the first transfer (a load into the base wins)
                    st <= (ldm_first && ir[21] && !(ir[20] && ldm_r == i_rn)) ? S_LDMWB : S_LDM1;
                    ldm_first <= 1'b0;
                end
                S_LDMWB: st <= S_LDM1;                  // the base written back (above)
                S_LDMEND: begin
                    if (ir[22] && ir[20] && ir[15] && cur_sp != 3'd7) begin
                        cw = 1'b1; cw_ctl = 1'b1; cw_flg = 1'b1; cw_v = cur_spsr;
                    end
                    if (!(ir[20] && ir[15])) pc <= pc + 32'd4;
                    st <= S_FETCH;
                end
                default: st <= S_FETCH;
            endcase
            if (cw) begin
                if (cw_flg) begin fn <= cw_v[31]; fz <= cw_v[30]; fc <= cw_v[29]; fv <= cw_v[28]; end
                if (cw_ctl && mode != M_USR) begin fi <= cw_v[7]; ff <= cw_v[6]; mode <= cw_v[4:0]; end
            end
        end
    end
endmodule
`default_nettype wire
