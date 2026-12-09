// aica_sd_top.sv: the bench's top for sound RAM in the SDRAM module (AW_SND_SDRAM): rtl/aica_top.sv with
// rtl/aica_sdram.sv behind it, as rtl/aw_sys.sv joins them. The bench is the SH-4 at the register port, another
// master at the controller's first beat port (its second is idle) and the chip (sim/common/sdram_model.h).
`default_nettype none
module aica_sd_top #(
	parameter int INIT_WAIT = 200
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        r_req,
	input  logic        r_we,
	input  logic [14:0] r_addr,
	input  logic [31:0] r_wdata,
	input  logic [3:0]  r_be,
	output logic        r_ack,
	output logic [31:0] r_rdata,
	input  logic        t_req,
	output logic        sh4_irq,
	output logic signed [15:0] audio_l,
	output logic signed [15:0] audio_r,
	output logic        audio_tick,
	// another master's beats (the CPU's bus, the G2 DMA)
	input  logic        p_rd,
	input  logic        p_we,
	input  logic [17:0] p_addr,
	input  logic [7:0]  p_burst,
	input  logic [63:0] p_wdata,
	input  logic [7:0]  p_be,
	output logic        p_busy,
	output logic        p_rvalid,
	output logic [63:0] p_rdata,
	output logic        p_quiet,
	output logic        ready,
	output logic [12:0] sd_a,
	output logic [1:0]  sd_ba,
	output logic [3:0]  sd_cmd,
	output logic [15:0] sd_dq_o,
	output logic        sd_dq_oe,
	input  logic [15:0] sd_dq_i,
	output logic [3:0]  sd_dbg
);
	logic        vreq, vbyte, vack, areq, awe, an4, aack;
	logic [20:0] vaddr;
	logic [15:0] vdata;
	logic [20:2] aaddr;
	logic [31:0] awdata;
	logic [3:0]  abe;
	logic [63:0] ardata;
	logic [1:0]  q_busy, q_rvalid, q_quiet;
	aica_top u_aica (
		.clk, .rst, .r_req, .r_we, .r_addr, .r_wdata, .r_be, .r_ack, .r_rdata,
		.t_req, .t_we(1'b0), .t_addr(4'd0), .t_wdata(32'd0), .t_ack(), .t_rdata(),
		.sh4_irq, .audio_l, .audio_r, .audio_tick, .snd_wr(1'b0), .snd_wr_word(18'd0), .dbg_snd(),
		.m_rd(), .m_we(), .m_addr(), .m_burst(), .m_wdata(), .m_be(), .m_busy(1'b1), .m_rvalid(1'b0), .m_rdata(64'd0),
		.s_vreq(vreq), .s_vaddr(vaddr), .s_vbyte(vbyte), .s_vack(vack), .s_vdata(vdata),
		.s_areq(areq), .s_awe(awe), .s_an4(an4), .s_aaddr(aaddr), .s_awdata(awdata), .s_abe(abe), .s_aack(aack),
		.s_ardata(ardata), .dbg()
	);
	aica_sdram #(.INIT_WAIT(INIT_WAIT)) u_ram (
		.clk, .rst,
		.v_req(vreq), .v_addr(vaddr), .v_byte(vbyte), .v_ack(vack), .v_data(vdata),
		.a_req(areq), .a_we(awe), .a_n4(an4), .a_addr(aaddr), .a_wdata(awdata), .a_be(abe), .a_ack(aack), .a_rdata(ardata),
		.p_rd({1'b0, p_rd}), .p_we({1'b0, p_we}), .p_addr({18'd0, p_addr}), .p_burst({8'd1, p_burst}),
		.p_wdata({64'd0, p_wdata}), .p_be({8'd0, p_be}), .p_busy(q_busy), .p_rvalid(q_rvalid), .p_rdata,
		.p_flush(2'b00), .p_quiet(q_quiet), .ready,
		.sd_a, .sd_ba, .sd_cmd, .sd_dq_o, .sd_dq_oe, .sd_dq_i, .dbg(sd_dbg)
	);
	assign p_busy = q_busy[0];
	assign p_rvalid = q_rvalid[0];
	assign p_quiet = q_quiet[0];
endmodule
`default_nettype wire
