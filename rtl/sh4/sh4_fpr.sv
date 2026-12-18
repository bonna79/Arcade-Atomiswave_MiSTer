`default_nettype none

/*
    sh4_fpr.sv: the SH-4's 32 floating-point registers (two banks of FR0-FR15) for int_pipe.sv, in small RAMs
    (2026-12-05: as 1,024 flip-flops, with their eight wide read multiplexers, the file was about 2,100 ALMs; this way
    about 850).

    A register's physical number is {bank, n}. The file is two halves by n's bit 0, even and odd, sixteen entries each
    ({bank, n[3:1]}), so that a pair (DRn, XDn: FR2k and FR2k+1) is one entry in each half. Each half takes one write a
    clock (int_pipe.sv chooses it: a WB word or move first, a result from the background in a clock its half is free;
    FTRV's four results go two a clock). Every reader has its own copy of each half (a RAM block takes every write and
    gives one read): read asynchronously, as the flip-flops were, so a write shows from the next clock.

    Readers:
      st         ID's store data, any register
      a, b       the FPU's scalar operands, any register
      c          FR0 of a bank (FMAC)
      mv_e, mv_o WB's moves (FMOV, a pair, FLDS, FNEG, FABS): an entry of each half
      fvn, fvm   FIPR / FTRV's vectors: FR4k..FR4k+3 of a bank (two entries of each half)
      xrow       FTRV's row r of XMTRX (the other bank, column-major: XF r, r+4, r+8, r+12, all in the half of r's
                 parity): four entries of one half, so four copies of each
*/
module sh4_fpr #(
    // WDLY: the writes are registered here and go into the RAMs a clock later; until they do, every read of the entry
    // written takes the registered word (a bypass), so a write still shows from the next clock (2026-12-18: the FPU's
    // result valid, through int_pipe's choice of the write, to the 25 copies' write registers: ~1,000 failing paths
    // a seed at 115.7 MHz)
    parameter bit WDLY = 1'b1
) (
    input   wire            clk,
    // the writes, one into each half a clock (entry {bank, n[3:1]})
    input   wire            e_we,
    input   wire    [3:0]   e_wa,
    input   wire    [31:0]  e_wd,
    input   wire            o_we,
    input   wire    [3:0]   o_wa,
    input   wire    [31:0]  o_wd,
    // the reads (physical register numbers, or a bank and a field)
    input   wire    [4:0]   st_r,
    output  wire    [31:0]  st,
    input   wire    [4:0]   a_r,
    output  wire    [31:0]  a,
    input   wire    [4:0]   b_r,
    output  wire    [31:0]  b,
    input   wire            c_bank,
    output  wire    [31:0]  c,
    input   wire    [3:0]   mv_ea,          // WB's move: an entry of each half
    input   wire    [3:0]   mv_oa,
    output  wire    [31:0]  mv_e,
    output  wire    [31:0]  mv_o,
    input   wire            v_bank,         // FIPR / FTRV: the bank FPSCR.FR names, FVn and FVm
    input   wire    [1:0]   vn,
    input   wire    [1:0]   vm,
    output  wire    [127:0] fvn,            // FR4n+0 in bits 31:0
    output  wire    [127:0] fvm,
    input   wire    [1:0]   xr,             // FTRV: XMTRX's row r of the other bank
    output  wire    [127:0] xrow,           // XF r in bits 31:0, then r+4, r+8, r+12
    output  wire    [1023:0] dbg            // every register (FR {bank, n} at 32 * {bank, n}), for the benches
);

// the copies of each half: 0 st, 1 a, 2 b, 3 c (even only), 4 the move, 5 6 fvn, 7 8 fvm, 9-12 xrow
localparam int NC = 13;
// (each a RAM of its own; public for the trace bench, which puts the trace's value in every copy)
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev0 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev1 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev2 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev3 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev4 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev5 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev6 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev7 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev8 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev9 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev10 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev11 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] ev12 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od0 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od1 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od2 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od4 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od5 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od6 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od7 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od8 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od9 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od10 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od11 [0:15] /*verilator public_flat_rw*/;
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] od12 [0:15] /*verilator public_flat_rw*/;
// the writes as the RAMs take them (a clock late with WDLY)
logic           we_e, we_o;
logic   [3:0]   wa_e /*verilator public_flat_rw*/, wa_o /*verilator public_flat_rw*/;
logic   [31:0]  wd_e /*verilator public_flat_rw*/, wd_o /*verilator public_flat_rw*/;
logic           pe /*verilator public_flat_rw*/, po /*verilator public_flat_rw*/;  // a late write is pending (WDLY)
generate if(WDLY) begin : g_dly
    always_ff @(posedge clk) begin
        pe <= e_we; wa_e <= e_wa; wd_e <= e_wd;
        po <= o_we; wa_o <= o_wa; wd_o <= o_wd;
    end
    assign we_e = pe; assign we_o = po;
end else begin : g_now
    assign we_e = e_we; assign wa_e = e_wa; assign wd_e = e_wd; assign pe = 1'b0;
    assign we_o = o_we; assign wa_o = o_wa; assign wd_o = o_wd; assign po = 1'b0;
end endgenerate
// a read of entry x of a half: the RAM's word, or the pending write's
function automatic [31:0] be(input [3:0] x, input [31:0] q);
    be = (pe && wa_e == x) ? wd_e : q;
endfunction
function automatic [31:0] bo(input [3:0] x, input [31:0] q);
    bo = (po && wa_o == x) ? wd_o : q;
endfunction
always_ff @(posedge clk) begin
    if(we_e) begin
        ev0[wa_e] <= wd_e; ev1[wa_e] <= wd_e; ev2[wa_e] <= wd_e; ev3[wa_e] <= wd_e; ev4[wa_e] <= wd_e; ev5[wa_e] <= wd_e;
        ev6[wa_e] <= wd_e; ev7[wa_e] <= wd_e; ev8[wa_e] <= wd_e; ev9[wa_e] <= wd_e; ev10[wa_e] <= wd_e; ev11[wa_e] <= wd_e;
        ev12[wa_e] <= wd_e;
    end
    if(we_o) begin
        od0[wa_o] <= wd_o; od1[wa_o] <= wd_o; od2[wa_o] <= wd_o; od4[wa_o] <= wd_o; od5[wa_o] <= wd_o; od6[wa_o] <= wd_o;
        od7[wa_o] <= wd_o; od8[wa_o] <= wd_o; od9[wa_o] <= wd_o; od10[wa_o] <= wd_o; od11[wa_o] <= wd_o;
        od12[wa_o] <= wd_o;
    end
end

assign st   = st_r[0] ? bo({st_r[4], st_r[3:1]}, od0[{st_r[4], st_r[3:1]}]) : be({st_r[4], st_r[3:1]}, ev0[{st_r[4], st_r[3:1]}]);
assign a    = a_r[0]  ? bo({a_r[4], a_r[3:1]}, od1[{a_r[4], a_r[3:1]}])     : be({a_r[4], a_r[3:1]}, ev1[{a_r[4], a_r[3:1]}]);
assign b    = b_r[0]  ? bo({b_r[4], b_r[3:1]}, od2[{b_r[4], b_r[3:1]}])     : be({b_r[4], b_r[3:1]}, ev2[{b_r[4], b_r[3:1]}]);
assign c    = be({c_bank, 3'd0}, ev3[{c_bank, 3'd0}]);
assign mv_e = be(mv_ea, ev4[mv_ea]);
assign mv_o = bo(mv_oa, od4[mv_oa]);
assign fvn  = {bo({v_bank, vn, 1'b1}, od6[{v_bank, vn, 1'b1}]), be({v_bank, vn, 1'b1}, ev6[{v_bank, vn, 1'b1}]),
               bo({v_bank, vn, 1'b0}, od5[{v_bank, vn, 1'b0}]), be({v_bank, vn, 1'b0}, ev5[{v_bank, vn, 1'b0}])};
assign fvm  = {bo({v_bank, vm, 1'b1}, od8[{v_bank, vm, 1'b1}]), be({v_bank, vm, 1'b1}, ev8[{v_bank, vm, 1'b1}]),
               bo({v_bank, vm, 1'b0}, od7[{v_bank, vm, 1'b0}]), be({v_bank, vm, 1'b0}, ev7[{v_bank, vm, 1'b0}])};
// XF r + 4j: entry {other bank, j, r[1]} of the half r[0] names
wire            xb = !v_bank;
assign xrow = xr[0] ? {bo({xb, 2'd3, xr[1]}, od12[{xb, 2'd3, xr[1]}]), bo({xb, 2'd2, xr[1]}, od11[{xb, 2'd2, xr[1]}]),
                       bo({xb, 2'd1, xr[1]}, od10[{xb, 2'd1, xr[1]}]), bo({xb, 2'd0, xr[1]}, od9[{xb, 2'd0, xr[1]}])}
                    : {be({xb, 2'd3, xr[1]}, ev12[{xb, 2'd3, xr[1]}]), be({xb, 2'd2, xr[1]}, ev11[{xb, 2'd2, xr[1]}]),
                       be({xb, 2'd1, xr[1]}, ev10[{xb, 2'd1, xr[1]}]), be({xb, 2'd0, xr[1]}, ev9[{xb, 2'd0, xr[1]}])};

`ifdef VERILATOR
// check: every read as a file written at once gives it (sh_e, sh_o: one copy of each half)
logic [31:0] sh_e [0:15] /*verilator public_flat_rw*/, sh_o [0:15] /*verilator public_flat_rw*/;
always_ff @(posedge clk) begin
    if(e_we) sh_e[e_wa] <= e_wd;
    if(o_we) sh_o[o_wa] <= o_wd;
end
logic chk_on = 1'b0;
always_ff @(posedge clk) begin
    chk_on <= 1'b1;
    if(chk_on && (
       st !== (st_r[0] ? sh_o[{st_r[4], st_r[3:1]}] : sh_e[{st_r[4], st_r[3:1]}]) ||
       a  !== (a_r[0]  ? sh_o[{a_r[4], a_r[3:1]}]   : sh_e[{a_r[4], a_r[3:1]}]) ||
       b  !== (b_r[0]  ? sh_o[{b_r[4], b_r[3:1]}]   : sh_e[{b_r[4], b_r[3:1]}]) ||
       mv_e !== sh_e[mv_ea] || mv_o !== sh_o[mv_oa] || c !== sh_e[{c_bank, 3'd0}]))
        $display("sh4_fpr: a read with the late write differs from the file written at once");
end
`endif

// every register as copy 0 holds it, for the trace bench (int_pipe.sv's o_FPR). Simulation only: in synthesis its 32
// reads, though nothing takes them, kept copy 0 from being a RAM (1,024 flip-flops)
`ifdef VERILATOR
genvar g;
generate for(g = 0; g < 32; g = g + 1) begin : g_dbg
    assign dbg[32 * g +: 32] = ((g % 2) != 0) ? bo(4'((g / 16) * 8 + (g % 16) / 2), od0[4'((g / 16) * 8 + (g % 16) / 2)])
                                              : be(4'((g / 16) * 8 + (g % 16) / 2), ev0[4'((g / 16) * 8 + (g % 16) / 2)]);
end endgenerate
`else
assign dbg = '0;
`endif

endmodule

`default_nettype wire
