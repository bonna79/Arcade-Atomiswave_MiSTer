// tb_pvr_top: holly_pvr behind the DDR3 arbiter (its six masters, the window at byte 0x20000000), for tb_pvr.cpp.
`default_nettype none
module tb_pvr_top #(
	parameter int TAF_LB = 6,
	parameter logic TA_LATE = 1'b0,       // the end-of-list interrupts from the list builder
	parameter logic [6:0] WOVR = 7'd0,     // the arbiter's writers that do not wait for the reads in flight
	parameter logic [6:0] URGW = 7'd0      // the arbiter's urgent writers (aw_sys.sv: the list builder's, master 3 here)
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        p240, swap, filt, elastic,
	input  logic        lg_set, lg_off,
	input  logic [9:0]  lg_x,
	input  logic [8:0]  lg_y,
	input  logic        lg_t15, lg_tc,
	output logic        lg_mdclr, lg_vbo,
	input  logic        r_req,
	input  logic        r_we,
	input  logic [12:0] r_addr,
	input  logic [31:0] r_wdata,
	output logic        r_ack,
	output logic [31:0] r_rdata,
	input  logic        tw_valid,
	output logic        tw_ready,
	input  logic [31:0] tw_data,
	input  logic        tw_last,
	input  logic        c2_valid,
	output logic        c2_ready,
	input  logic [31:0] c2_data,
	output logic [21:0] nrm_ev,
	output logic        vblank,
	output logic        field,
	output logic [127:0] dbg,
	input  logic        ddr_busy,
	output logic [7:0]  ddr_burst,
	output logic [28:0] ddr_addr,
	input  logic [63:0] ddr_dout,
	input  logic        ddr_dout_ready,
	output logic        ddr_rd,
	output logic [63:0] ddr_din,
	output logic [7:0]  ddr_be,
	output logic        ddr_we
);
	logic [6:0] m_rd, m_we, m_busy, m_rvalid;
	logic [6:0][25:0] m_addr;
	logic [6:0][7:0] m_burst, m_be;
	logic [6:0][63:0] m_wdata;
	logic [63:0] m_rdata;
	holly_pvr #(.TAF_LB(TAF_LB)) u_pvr (.clk, .rst, .rst_video(rst), .p240, .swap, .filt, .flip(1'b0), .elastic, .ta_late(TA_LATE), .spg_fast(1'b0), .lg_set, .lg_off, .lg_x, .lg_y, .lg_t15, .lg_tc, .lg_mdclr, .lg_vbo, .r_req, .r_we, .r_addr, .r_wdata, .r_ack, .r_rdata,
		.tw_valid, .tw_ready, .tw_data, .tw_last, .c2_valid, .c2_ready, .c2_data, .nrm_ev, .snap_flip(), .snap_req(), .snap_busy(1'b0), .snap_merge(1'b0), .snap_hold(),
		.ce_pix(), .hblank(), .vblank, .hsync(), .vsync(), .field, .rgb(),
		.m_rd, .m_we, .m_addr, .m_burst, .m_wdata, .m_be, .m_busy, .m_rvalid, .m_rdata, .dbg);
	aw2d_ddrarb #(.N(7), .AW(26), .BASE(29'h400_0000), .URGW(URGW)) u_arb (.clk, .rst, .wovr(WOVR), .rdhi('0), .flush(7'd0), .quiet(),
		.m_rd, .m_we, .m_addr, .m_burst, .m_wdata, .m_be, .m_busy, .m_rvalid, .m_rdata,
		.ddr_busy, .ddr_burst, .ddr_addr, .ddr_dout, .ddr_dout_ready, .ddr_rd, .ddr_din, .ddr_be, .ddr_we, .dbg());
endmodule
`default_nettype wire
