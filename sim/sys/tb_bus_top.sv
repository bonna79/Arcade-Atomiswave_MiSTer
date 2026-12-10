// tb_bus_top: cpu_bridge + aw_bus + the DDR3 arbiter + fsca_unit, with the CPU's bus as plain ports on its own clock and a
// register stub (devices 0-5: a register file that answers after `rlat` clocks) for tb_bus.cpp.
`default_nettype none
module tb_bus_top (
	input  logic        clk_cpu,
	input  logic        clk,
	input  logic        rst,
	// the CPU's bus
	input  logic        req_valid,
	output logic        req_ready,
	input  logic        req_write,
	input  logic [1:0]  req_size,
	input  logic        req_burst,
	input  logic        req_pairs,
	output logic        rsp_two,
	output logic [31:0] rsp_rdata2,
	input  logic [31:0] req_addr,
	input  logic [31:0] req_wdata,
	input  logic [3:0]  req_wstrb,
	output logic        rsp_valid,
	input  logic        rsp_ready,
	output logic [31:0] rsp_rdata,
	input  logic        lmmode0, lmmode1, l2_inv,
	input  logic [25:0] l2_inv_word,
	input  logic [3:0]  rlat,
	// the TA FIFO
	output logic        tw_valid,
	input  logic        tw_ready,
	output logic [31:0] tw_data,
	output logic        tw_last,
	// register writes seen (dev, address, data, strobes)
	output logic        rw_seen,
	output logic [2:0]  rw_dev,
	output logic [28:0] rw_addr,
	output logic [31:0] rw_data,
	output logic [3:0]  rw_be,
	// DDR3
	input  logic        ddr_busy,
	output logic [7:0]  ddr_burst,
	output logic [28:0] ddr_addr,
	input  logic [63:0] ddr_dout,
	input  logic        ddr_dout_ready,
	output logic        ddr_rd,
	output logic [63:0] ddr_din,
	output logic [7:0]  ddr_be,
	output logic        ddr_we
`ifdef AW_MAIN_SDRAM
	,
	output logic [12:0] sd_a,
	output logic [1:0]  sd_ba,
	output logic [3:0]  sd_cmd,
	output logic [15:0] sd_dq_o,
	output logic        sd_dq_oe,
	input  logic [15:0] sd_dq_i
`endif
);
`ifdef AW_MAIN_SDRAM
	localparam int AL = 2;              // main RAM in SDRAM (as aw_sys.sv): two lines read ahead
`else
	localparam int AL = 8;
`endif
	IBus_1 B();                         // the bench's bus, to the second-level cache; BB: to the bridge
	IBus_1 BB();
	logic rst_cpu_n, rst_sys_c, tok_valid, tok_all, tok_take, cb_pair, a_pair;
	logic [31:0] cb_data2, a_data2;
	logic [11:0] tok_idx;
	sh4_l2 #(.AL(AL)) u_l2 (.clk(clk_cpu), .rst(rst_sys_c), .cpu_rst_n(rst_cpu_n), .dis(1'b0), .C(B), .B(BB),
		.b_pair(cb_pair), .b_data2(cb_data2), .tok_valid, .tok_all, .tok_idx, .tok_take);
	// what the second-level cache asks of the bridge on its own (reading ahead, down, on) is a read: an eight-line
	// request (size 3) that is a write would wait for write beats that never come
	always @(posedge clk_cpu) if (BB.req_valid && BB.req_ready && BB.req_size == 2'd3 && BB.req_write)
		$fatal(1, "the second-level cache asked the bridge for an eight-line write at %08X", BB.req_addr);
	assign B.req_valid = req_valid;
	assign req_ready = B.req_ready;
	assign B.req_write = req_write;
	assign B.req_size = req_size;
	assign B.req_burst = req_burst;
	assign B.req_addr = req_addr;
	assign B.req_wdata = req_wdata;
	assign B.req_wstrb = req_wstrb;
	assign B.req_lock = 1'b0;
	assign B.req_dack = 1'b0;
	assign B.req_dack_ch = 1'b0;
	assign B.req_saddr = 1'b0;
	assign B.req_pairs = req_pairs;
	assign rsp_two = B.rsp_two;
	assign rsp_rdata2 = B.rsp_rdata2;
	assign rsp_valid = B.rsp_valid;
	assign B.rsp_ready = rsp_ready;
	assign rsp_rdata = B.rsp_rdata;

	logic q_valid, q_take, q_write, q_burst, a_push, a_full, a_slow;
	logic [1:0] q_size;
	logic [28:0] q_addr;
	logic [31:0] q_wdata, a_data;
	logic [3:0] q_wstrb;
	cpu_bridge #(.MAIN_BASE(26'h300_0000)
`ifdef TQ0
		, .TQ_MAX(0)
`endif
		) u_br (.clk_cpu, .rst_cpu_n, .rst_sys_c, .B(BB), .rsp_pair(cb_pair), .rsp_data2(cb_data2), .tok_valid, .tok_all,
		.tok_idx, .tok_take, .inv(l2_inv), .inv_word(l2_inv_word), .pclk_tick(), .irl_cpu(), .sar2_cpu('0), .dmatcr2_cpu('0),
		.chcr2_cpu('0), .dmaor_cpu('0), .ch2_done_cpu(), .ch2_len_cpu(), .pdtra_cpu('0), .pdtra_in_cpu(),
		.clk, .rst, .cpu_rst(1'b0), .q_valid, .q_take, .q_write, .q_burst, .q_size, .q_addr, .q_wdata, .q_wstrb,
		.a_push, .a_data, .a_pair, .a_data2, .a_full, .a_slow, .irl(4'd15), .sar2(), .dmatcr2(), .chcr2(), .dmaor(), .ch2_done(1'b0), .ch2_len('0),
		.pdtra(), .pdtra_in('0));

	logic [6:0] r_req;
	logic r_we, r_ack;
	logic [28:0] r_addr;
	logic [31:0] r_wdata, r_rdata;
	logic [3:0] r_be;
	logic m_rd, m_we, m_busy, m_rvalid;
	logic [25:0] m_addr;
	logic [7:0] m_burst, m_be;
	logic [63:0] m_wdata, m_rdata;
	logic m_wrap;
	aw_bus #(.L2_EN(1'b0), .AL(AL)
`ifdef AW_MAIN_SDRAM
		, .SDW(1'b1)
`endif
		) u_bus (.clk, .rst, .q_valid, .q_take, .q_write, .q_burst, .q_size, .q_addr, .q_wdata, .q_wstrb,
		.a_push, .a_slow, .a_data, .a_pair, .a_data2, .lmmode0, .lmmode1, .l2_inv(1'b0), .l2_inv_word(26'd0), .l2_dis(1'b1), .r_req, .r_we, .r_addr, .r_wdata, .r_be, .r_ack, .r_rdata,
		.tw_valid, .tw_ready, .tw_data, .tw_last, .m_rd, .m_we, .m_addr, .m_burst, .m_wdata, .m_be, .m_busy, .m_rvalid,
		.m_rdata, .m_wrap, .dbg_unmapped());
`ifdef AW_MAIN_SDRAM
	// main RAM's requests to sdram_main.sv, the rest to DDR3 (aw_sys.sv)
	wire [25:0] mo = m_addr - 26'h300_0000;
	wire to_sd = mo[25:21] == 5'd0;
	logic a_busy, a_rvalid, sd_busy, sd_rvalid;
	logic [63:0] a_rdata, sd_rdata;
	sdram_main #(.NP(1), .INIT_WAIT(200)) u_sd (.clk, .rst, .p_rd(m_rd && to_sd), .p_we(m_we && to_sd), .p_wrap(m_wrap),
		.p_addr(mo[20:0]), .p_burst(m_burst), .p_wdata(m_wdata), .p_be(m_be), .p_busy(sd_busy), .p_rvalid(sd_rvalid),
		.p_rdata(sd_rdata), .p_flush(1'b0), .p_quiet(), .w_ev(), .w_word(), .w_port(), .ready(),
		.sd_a, .sd_ba, .sd_cmd, .sd_dq_o, .sd_dq_oe, .sd_dq_i);
	assign m_busy = to_sd ? sd_busy : a_busy;
	assign m_rvalid = a_rvalid || sd_rvalid;
	assign m_rdata = sd_rvalid ? sd_rdata : a_rdata;
	aw2d_ddrarb #(.N(1), .AW(26), .BASE(29'h400_0000)) u_arb (.clk, .rst, .wovr('0), .rdhi('0), .flush(1'b0), .quiet(),
		.m_rd(m_rd && !to_sd), .m_we(m_we && !to_sd), .m_addr, .m_burst, .m_wdata, .m_be, .m_busy(a_busy), .m_rvalid(a_rvalid), .m_rdata(a_rdata),
`else
	aw2d_ddrarb #(.N(1), .AW(26), .BASE(29'h400_0000)) u_arb (.clk, .rst, .wovr('0), .rdhi('0), .flush(1'b0), .quiet(),
		.m_rd, .m_we, .m_addr, .m_burst, .m_wdata, .m_be, .m_busy, .m_rvalid, .m_rdata,
`endif
		.ddr_busy, .ddr_burst, .ddr_addr, .ddr_dout, .ddr_dout_ready, .ddr_rd, .ddr_din, .ddr_be, .ddr_we, .dbg());

	// FSCA
	logic f_ack;
	logic [31:0] f_rdata;
	fsca_unit u_fsca (.clk, .rst, .req(r_req[6]), .addr(r_addr), .ack(f_ack), .rdata(f_rdata));

	// the register stub: 6 devices x 1024 longwords, indexed by address bits 11:2 (and 15:12 folded in)
	logic [31:0] rf [0:6143];
	logic [3:0] rcnt;
	logic rbusy, s_ack;
	logic [2:0] rdev;
	logic [31:0] s_rdata;
	wire [12:0] ridx = 13'(rdev) * 13'd1024 + {3'd0, r_addr[11:2] ^ {6'd0, r_addr[15:12]}};
	always_ff @(posedge clk)
	begin
		s_ack <= 1'b0;
		rw_seen <= 1'b0;
		if (|r_req[5:0])
		begin
			rbusy <= 1'b1; rcnt <= rlat;
			for (int d = 0; d < 6; d++) if (r_req[d]) rdev <= 3'(d);
		end
		else if (rbusy)
		begin
			if (rcnt != 4'd0) rcnt <= rcnt - 4'd1;
			else
			begin
				rbusy <= 1'b0;
				s_ack <= 1'b1;
				s_rdata <= rf[ridx];
				if (r_we)
				begin
					for (int b = 0; b < 4; b++) if (r_be[b]) rf[ridx][8*b +: 8] <= r_wdata[8*b +: 8];
					rw_seen <= 1'b1; rw_dev <= rdev; rw_addr <= r_addr; rw_data <= r_wdata; rw_be <= r_be;
				end
			end
		end
		if (rst) begin rbusy <= 1'b0; s_ack <= 1'b0; end
	end
	assign r_ack = s_ack || f_ack;
	assign r_rdata = f_ack ? f_rdata : s_rdata;
endmodule
`default_nettype wire
