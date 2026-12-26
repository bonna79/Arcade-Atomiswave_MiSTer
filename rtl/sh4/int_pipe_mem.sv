`default_nettype none

/*
    Integer-pipeline memory primitives.

    GPR file, single-clock 2R2W. The dclk TDP time-mux (writes cen_p / reads
    cen_n on the same two physical ports) dies with the half-clock: one edge now
    carries up to two WB writes AND two ID read-address captures. Built as a
    LIVE-VALUE-TABLE bank pair: bank0 holds lane-0 writes, bank1 lane-1 writes,
    each duplicated per read port -> four 32x33 SIMPLE DUAL-PORT M10Ks. Which bank
    wrote a register last travels with the words (2026-12-26): bit 32 of both banks'
    words is equal if bank0 did, different if bank1. A write needs the other bank's
    bit of its register: two 32x1 small RAMs. (It was a table of 32 flip-flops read at
    the next read address, which comes late, in front of a registered select.)

    M10K is the MEASURED choice: an MLAB 2W2R LVT variant was built and fitted
    on the dclk netlist - its read (FF -> 2 MLAB cells -> lvt mux, three routed
    fabric hops) measured ~1 ns SLOWER than the M10K's self-contained ~2.3 ns
    tCO. The LVT concept was fine; the MLAB read path was not.

    A same-edge W/R collision's word is not used; the pipeline's WB shadow forward lanes (wb0z/wb1z in
    int_pipe) supply the new value, so no output bypass mux is needed here.
    Lane0/lane1 same-destination double writes are suppressed upstream in ID
    (gpr1_we killed on gpr0_dst == gpr1_dst), so the two bits never cross.
*/

/* verilator lint_off DECLFILENAME */

///////////////////////////////////////////////////////////
//////  GPR file - 2R2W LVT bank pair (32 x 32)
////

module gpr_2r2w (
    input   wire            i_CLK,
    input   wire            i_EN,

    /* WRITE LANES (WB) */
    input   wire            i_WE0,
    input   wire    [4:0]   i_WADDR0,
    input   wire    [31:0]  i_WDATA0,
    input   wire            i_WE1,
    input   wire    [4:0]   i_WADDR1,
    input   wire    [31:0]  i_WDATA1,

    /* READ PORTS (ID) - addresses captured this edge, data out next cycle */
    input   wire    [4:0]   i_RADDR0,
    input   wire    [4:0]   i_RADDR1,
    output  wire    [31:0]  o_RDATA0,
    output  wire    [31:0]  o_RDATA1
);

//Four SDP banks: bank<lane>_r<port>. no_rw_check: collisions are architected
//around (shadow forward upstream), so the colliding q is never consumed.
(* ramstyle = "M10K, no_rw_check" *) logic [32:0] bank0_r0 [0:31];
(* ramstyle = "M10K, no_rw_check" *) logic [32:0] bank0_r1 [0:31];
(* ramstyle = "M10K, no_rw_check" *) logic [32:0] bank1_r0 [0:31];
(* ramstyle = "M10K, no_rw_check" *) logic [32:0] bank1_r1 [0:31];

//Bit 32 of each bank's words once more, read as they stand at the other lane's write address
(* ramstyle = "MLAB, no_rw_check" *) logic [0:0] tag0 [0:31];
(* ramstyle = "MLAB, no_rw_check" *) logic [0:0] tag1 [0:31];
wire            tag0_d = tag1[i_WADDR0][0];     //equal: bank0 wrote last
wire            tag1_d = !tag0[i_WADDR1][0];    //different: bank1 did
logic   [32:0]  q_b0r0, q_b0r1, q_b1r0, q_b1r1;
wire            sel_r0 = q_b0r0[32] ^ q_b1r0[32];
wire            sel_r1 = q_b0r1[32] ^ q_b1r1[32];
// synthesis translate_off
initial for(int i = 0; i < 32; i = i + 1) begin     //(RAMs start at 0 in the FPGA)
    tag0[i] = 1'b0; tag1[i] = 1'b0;
    bank0_r0[i] = 33'd0; bank0_r1[i] = 33'd0; bank1_r0[i] = 33'd0; bank1_r1[i] = 33'd0;
end
// synthesis translate_on

always_ff @(posedge i_CLK) if(i_EN) begin
    if(i_WE0) begin
        bank0_r0[i_WADDR0] <= {tag0_d, i_WDATA0};
        bank0_r1[i_WADDR0] <= {tag0_d, i_WDATA0};
        tag0[i_WADDR0]     <= tag0_d;
    end
    if(i_WE1) begin
        bank1_r0[i_WADDR1] <= {tag1_d, i_WDATA1};
        bank1_r1[i_WADDR1] <= {tag1_d, i_WDATA1};
        tag1[i_WADDR1]     <= tag1_d;
    end
    q_b0r0 <= bank0_r0[i_RADDR0];
    q_b0r1 <= bank0_r1[i_RADDR1];
    q_b1r0 <= bank1_r0[i_RADDR0];
    q_b1r1 <= bank1_r1[i_RADDR1];
end

`ifdef HS3_RDW_HOSTILE_GPR
//tb-only ADVERSARIAL silicon model (never synthesized): no_rw_check makes a same-edge
//write/read collision DONT_CARE in silicon. Invert the colliding q - if the upstream
//shadow-forward claim is total, no consumer ever sees these lanes and suites stay green.
logic   col_b0r0, col_b0r1, col_b1r0, col_b1r1;
always_ff @(posedge i_CLK) if(i_EN) begin
    col_b0r0 <= i_WE0 && (i_WADDR0 == i_RADDR0);
    col_b0r1 <= i_WE0 && (i_WADDR0 == i_RADDR1);
    col_b1r0 <= i_WE1 && (i_WADDR1 == i_RADDR0);
    col_b1r1 <= i_WE1 && (i_WADDR1 == i_RADDR1);
end
assign  o_RDATA0 = sel_r0 ? (col_b1r0 ? ~q_b1r0[31:0] : q_b1r0[31:0]) : (col_b0r0 ? ~q_b0r0[31:0] : q_b0r0[31:0]);
assign  o_RDATA1 = sel_r1 ? (col_b1r1 ? ~q_b1r1[31:0] : q_b1r1[31:0]) : (col_b0r1 ? ~q_b0r1[31:0] : q_b0r1[31:0]);
`else
assign  o_RDATA0 = sel_r0 ? q_b1r0[31:0] : q_b0r0[31:0];
assign  o_RDATA1 = sel_r1 ? q_b1r1[31:0] : q_b0r1[31:0];
`endif

// synthesis translate_off
//Behavioral mirror for testbench probing (cpu_core_tb gpr()/bank checks read .ram).
//Not synthesized; the LVT banks above are the authoritative hardware.
logic   [31:0]  ram [0:31];
always_ff @(posedge i_CLK) if(i_EN) begin
    if(i_WE0) ram[i_WADDR0] <= i_WDATA0;
    if(i_WE1) ram[i_WADDR1] <= i_WDATA1;
end
//The word read is the last one written before the read (a collision's is not used)
logic   [31:0]  ref_r0, ref_r1, ref_v;
logic           ref_c0, ref_c1;
initial begin ref_v = 32'd0; ref_c0 = 1'b1; ref_c1 = 1'b1; end
always_ff @(posedge i_CLK) if(i_EN) begin
    if(i_WE0) ref_v[i_WADDR0] <= 1'b1;
    if(i_WE1) ref_v[i_WADDR1] <= 1'b1;
    ref_r0 <= ram[i_RADDR0];
    ref_r1 <= ram[i_RADDR1];
    ref_c0 <= !ref_v[i_RADDR0] || (i_WE0 && i_WADDR0 == i_RADDR0) || (i_WE1 && i_WADDR1 == i_RADDR0);
    ref_c1 <= !ref_v[i_RADDR1] || (i_WE0 && i_WADDR0 == i_RADDR1) || (i_WE1 && i_WADDR1 == i_RADDR1);
    if(!ref_c0 && o_RDATA0 !== ref_r0) $fatal(1, "GPR port 0 reads %08x for %08x", o_RDATA0, ref_r0);
    if(!ref_c1 && o_RDATA1 !== ref_r1) $fatal(1, "GPR port 1 reads %08x for %08x", o_RDATA1, ref_r1);
    if(i_WE0 && i_WE1 && i_WADDR0 == i_WADDR1) $fatal(1, "both lanes write GPR %0d", i_WADDR0);
end
// synthesis translate_on

endmodule

/* verilator lint_on DECLFILENAME */

`default_nettype none

//The branch target table's memory: 256 words, written on the clock, read without a register (the address is the
//fetch address of the same clock). Quartus does not infer a memory with an unregistered read, so the MLAB is
//named here; what a read of the word being written returns does not matter (any entry may be wrong).
/* verilator lint_off DECLFILENAME */
module bp_mlab #(parameter W = 11) (
    input   wire            i_CLK,
    input   wire            i_WE,
    input   wire    [7:0]   i_WADDR,
    input   wire    [W-1:0] i_DI,
    input   wire    [7:0]   i_RADDR,
    output  wire    [W-1:0] o_DO
);
`ifdef VERILATOR
logic [W-1:0] ram [0:255];
initial for (int i = 0; i < 256; i++) ram[i] = '0;
always_ff @(posedge i_CLK) if(i_WE) ram[i_WADDR] <= i_DI;
assign o_DO = ram[i_RADDR];
`else
altdpram #(
    .indata_aclr                        ("OFF"),
    .indata_reg                         ("INCLOCK"),
    .intended_device_family             ("Cyclone V"),
    .lpm_type                           ("altdpram"),
    .outdata_aclr                       ("OFF"),
    .outdata_reg                        ("UNREGISTERED"),
    .ram_block_type                     ("MLAB"),
    .rdaddress_aclr                     ("OFF"),
    .rdaddress_reg                      ("UNREGISTERED"),
    .rdcontrol_aclr                     ("OFF"),
    .rdcontrol_reg                      ("UNREGISTERED"),
    .read_during_write_mode_mixed_ports ("DONT_CARE"),
    .width                              (W),
    .widthad                            (8),
    .width_byteena                      (1),
    .wraddress_aclr                     ("OFF"),
    .wraddress_reg                      ("INCLOCK"),
    .wrcontrol_aclr                     ("OFF"),
    .wrcontrol_reg                      ("INCLOCK")
) u_ram (
    .inclock        (i_CLK),
    .outclock       (i_CLK),
    .wren           (i_WE),
    .wraddress      (i_WADDR),
    .data           (i_DI),
    .rdaddress      (i_RADDR),
    .q              (o_DO),
    .aclr           (1'b0),
    .byteena        (1'b1),
    .inclocken      (1'b1),
    .outclocken     (1'b1),
    .rdaddressstall (1'b0),
    .rden           (1'b1),
    .wraddressstall (1'b0)
);
`endif
endmodule
/* verilator lint_on DECLFILENAME */
