// tb_dma_top: holly_maple and holly_g2dma behind the DDR3 arbiter (two masters), and aw_io, for tb_dma.cpp.
`default_nettype none
module tb_dma_top (
	input  logic        clk,
	input  logic        rst,
	input  logic        md_start,
	input  logic [31:0] mdstar,
	input  logic        mmsel,
	input  logic [3:0]  present,
	input  logic [3:0]  gun, gun_trig,
	input  logic [3:0]  mouse,
	output logic [3:0]  mou_take,
	input  logic [31:0] axis0, axis1, axis2, axis3,
	input  logic        occ_end,
	output logic        occ_set,
	output logic [1:0]  occ_bus,
	input  logic [15:0] pad0, pad1, pad2, pad3,
	output logic        md_done,
	input  logic        ad_start,
	input  logic [31:0] adstag, adstar, adlen,
	input  logic        addir,
	output logic        ad_done,
	input  logic        r_req,
	input  logic        r_we,
	input  logic [10:0] r_addr,
	input  logic [31:0] r_wdata,
	output logic        r_ack,
	output logic [31:0] r_rdata,
	input  logic [3:0]  coin,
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
	logic [1:0] m_rd, m_we, m_busy, m_rvalid;
	logic [1:0][25:0] m_addr;
	logic [1:0][7:0] m_burst, m_be;
	logic [1:0][63:0] m_wdata;
	logic [63:0] m_rdata;
	logic [15:0] pads [0:3];
	assign pads[0] = pad0; assign pads[1] = pad1; assign pads[2] = pad2; assign pads[3] = pad3;
	holly_maple u_maple (.clk, .rst, .start(md_start), .mdstar, .mmsel, .present, .pad(pads), .done(md_done),
		.axis('{axis0, axis1, axis2, axis3}), .gun, .gun_trig, .mouse, .mou_take, .occ_set, .occ_bus, .occ_end,
		.m_rd(m_rd[0]), .m_we(m_we[0]), .m_addr(m_addr[0]), .m_burst(m_burst[0]), .m_wdata(m_wdata[0]), .m_be(m_be[0]),
		.m_busy(m_busy[0]), .m_rvalid(m_rvalid[0]), .m_rdata);
	holly_g2dma u_g2 (
`ifdef AW_DBGG2
		.slow(1'b1),                     // run_dma.sh with DBGG2=1: the debug build's slow G2 bus
`endif
		.clk, .rst, .start(ad_start), .adstag, .adstar, .adlen, .addir, .done(ad_done),
		.m_rd(m_rd[1]), .m_we(m_we[1]), .m_addr(m_addr[1]), .m_burst(m_burst[1]), .m_wdata(m_wdata[1]), .m_be(m_be[1]),
		.m_busy(m_busy[1]), .m_rvalid(m_rvalid[1]), .m_rdata);
	aw2d_ddrarb #(.N(2), .AW(26), .BASE(29'h400_0000)) u_arb (.clk, .rst, .wovr('0), .rdhi('0), .flush(2'b00), .quiet(),
		.m_rd, .m_we, .m_addr, .m_burst, .m_wdata, .m_be, .m_busy, .m_rvalid, .m_rdata,
		.ddr_busy, .ddr_burst, .ddr_addr, .ddr_dout, .ddr_dout_ready, .ddr_rd, .ddr_din, .ddr_be, .ddr_we, .dbg());
	aw_io #(.CLK_HZ(10_000)) u_io (.clk, .rst, .r_req, .r_we, .r_addr, .r_wdata, .r_ack, .r_rdata, .coin, .dout());
endmodule
`default_nettype wire
