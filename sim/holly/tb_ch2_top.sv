// tb_ch2_top: holly_ch2 behind the DDR3 arbiter (one master, the 512 MB window at byte 0x20000000), for tb_ch2.cpp.
`default_nettype none
module tb_ch2_top (
	input  logic        clk,
	input  logic        rst,
	input  logic        start,
	input  logic [31:0] sar2, dmaor, c2dstat, c2dlen,
	input  logic        lmmode0, lmmode1,
	output logic        done,
	output logic [31:0] stat_end, moved,
	output logic        busy,
	output logic        ta_valid,
	input  logic        ta_ready,
	output logic [31:0] ta_data,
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
	logic m_rd, m_we, m_busy, m_rvalid;
	logic [25:0] m_addr;
	logic [7:0] m_burst, m_be;
	logic [63:0] m_wdata, m_rdata;
	holly_ch2 u_ch2 (.clk, .rst, .start, .sar2, .dmaor, .c2dstat, .c2dlen, .lmmode0, .lmmode1, .done, .stat_end, .moved,
		.busy, .ta_valid, .ta_ready, .ta_data, .m_rd, .m_we, .m_addr, .m_burst, .m_wdata, .m_be, .m_busy, .m_rvalid,
		.m_rdata);
	aw2d_ddrarb #(.N(1), .AW(26), .BASE(29'h400_0000)) u_arb (.clk, .rst, .wovr('0), .rdhi('0), .flush(1'b0), .quiet(),
		.m_rd(m_rd), .m_we(m_we), .m_addr(m_addr), .m_burst(m_burst), .m_wdata(m_wdata), .m_be(m_be), .m_busy(m_busy),
		.m_rvalid(m_rvalid), .m_rdata(m_rdata),
		.ddr_busy, .ddr_burst, .ddr_addr, .ddr_dout, .ddr_dout_ready, .ddr_rd, .ddr_din, .ddr_be, .ddr_we, .dbg());
endmodule
`default_nettype wire
