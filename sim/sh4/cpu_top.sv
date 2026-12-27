// cpu_top: the SH-4 port's CPU as the system sees it (rtl/sh4/sh4_cpu.sv: the core, its caches and the SH7091's
// peripherals) with every port plain, for C++ benches (sim/sh4/tb_cache.cpp). Little endian; it starts at 0xA0E00000.
module cpu_top (
	input  logic        clk,
	input  logic        rst_n,
	// I bus 1: memory and the system's registers (one transaction outstanding; a response for every request)
	output logic        req_valid,
	input  logic        req_ready,
	output logic        req_write,
	output logic [1:0]  req_size,
	output logic        req_burst,      // a line: one read answered by 8 beats, or 8 write beats (sh4_cache.sv)
	output logic [31:0] req_addr,
	output logic [31:0] req_wdata,
	output logic [3:0]  req_wstrb,
	input  logic        rsp_valid,
	output logic        rsp_ready,
	input  logic [31:0] rsp_rdata,
	// the system's side of the peripherals
	input  logic        pclk_tick,
	input  logic [3:0]  irl,
	input  logic        ch2_done,
	input  logic [31:0] ch2_len,
	output logic [31:0] sar2, dmatcr2, chcr2, dmaor,
	input  logic [15:0] pdtra_in,
	output logic [15:0] pdtra,
	output logic        scif_tx_valid,
	output logic [7:0]  scif_tx_data,
	input  logic        scif_rx_valid,
	input  logic [7:0]  scif_rx_data,
	// debug
	output logic        ret_valid,
	output logic [31:0] ret_pc,
	output logic        exc_valid,
	output logic [2:0]  exc_cause,
	output logic [31:0] exc_pc
);
	IBus_1 BUS();
	assign req_valid     = BUS.req_valid;
	assign BUS.req_ready = req_ready;
	assign req_write     = BUS.req_write;
	assign req_size      = BUS.req_size;
	assign req_burst     = BUS.req_burst;
	assign req_addr      = BUS.req_addr;
	assign req_wdata     = BUS.req_wdata;
	assign req_wstrb     = BUS.req_wstrb;
	assign BUS.rsp_valid = rsp_valid;
	assign rsp_ready     = BUS.rsp_ready;
	assign BUS.rsp_rdata = rsp_rdata;
	assign BUS.rsp_fault = 1'b0;

	sh4_cpu #(.RESET_PC(32'hA0E0_0000), .BIG_ENDIAN(1'b0)) u_cpu (
		.i_RST_n(rst_n), .i_CLK(clk), .i_CEN(1'b1),
		.I_BUS(BUS),
		.i_PCLK_TICK(pclk_tick), .i_IRL(irl),
		.o_DMAC_SAR2(sar2), .o_DMAC_DMATCR2(dmatcr2), .o_DMAC_CHCR2(chcr2), .o_DMAC_DMAOR(dmaor),
		.i_CH2_DONE(ch2_done), .i_CH2_LEN(ch2_len),
		.i_PDTRA_IN(pdtra_in), .o_PDTRA(pdtra), .o_PCTRA(),
		.o_SCIF_TX_VALID(scif_tx_valid), .o_SCIF_TX_DATA(scif_tx_data),
		.i_SCIF_RX_VALID(scif_rx_valid), .i_SCIF_RX_DATA(scif_rx_data),
		.dbg_o_RETIRE_VALID(ret_valid), .dbg_o_RETIRE_PC(ret_pc),
		.dbg_o_EXC_VALID(exc_valid), .dbg_o_EXC_CAUSE(exc_cause), .dbg_o_EXC_PC(exc_pc)
	);
endmodule
