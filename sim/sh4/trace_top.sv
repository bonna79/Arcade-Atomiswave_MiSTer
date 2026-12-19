// trace_top: the SH-4 port's core (rtl/sh4, from HS3's cpu_core) with its I bus and trace outputs as plain ports, for
// the trace bench sim/sh4/tb_trace.cpp. Little endian (the Atomiswave's SH-4 runs little endian); the core starts at
// 0xA0E00000, where the bench puts a stub that loads the trace's first state.
module trace_top (
	input  logic        clk,
	input  logic        rst_n,
	// I bus 1 (one transaction outstanding; a response for every request, writes included)
	output logic        req_valid,
	input  logic        req_ready,
	output logic        req_write,
	output logic [1:0]  req_size,
	output logic        req_burst,
	output logic [31:0] req_addr,
	output logic [31:0] req_wdata,
	output logic [3:0]  req_wstrb,
	output logic        req_is_data,    // the request is a data access (the cache's own label; exact with the cache off)
	output logic [3:0]  dbg_bound,      // boundary, retire_int_defer, ma_inflight, wb_mem_done
	input  logic        hold_d,         // hold the pipeline's data requests off the cache (interrupt alignment)
	input  logic        nofold,         // no fold (dual issue) near the trace's next interrupt point
	output logic        l_dreq,         // the pipeline presents a data request to the cache
	output logic [31:0] l_daddr,        //   at this address
	output logic        l_dacc,         // the cache accepts a data request this cycle
	output logic [31:0] l_dacc_addr,    //   at this address
	input  logic        rsp_valid,
	output logic        rsp_ready,
	input  logic [31:0] rsp_rdata,
	input  logic        rsp_fault,
	output logic        req_pairs,
	input  logic        rsp_two,
	input  logic [31:0] rsp_rdata2,
	// interrupts (level and code held until acknowledged)
	input  logic        int_valid,
	input  logic [3:0]  int_level,
	input  logic [11:0] int_code,
	output logic        int_ack,
	// retirement
	output logic        ret_valid,
	output logic [31:0] ret_pc,
	output logic [15:0] ret_inst,
	output logic        ret_we0,
	output logic [4:0]  ret_r0,
	output logic [31:0] ret_d0,
	output logic        ret_we1,
	output logic [4:0]  ret_r1,
	output logic [31:0] ret_d1,
	output logic [31:0] sr, gbr, ssr, spc, vbr, mach, macl, pr,
	output logic        ret_part,       // the retire is a pair FMOV's first half
	output logic        ret_fold,       // a folded retire: two instructions (int_pipe.sv)
	output logic [15:0] ret_inst2,
	output logic [31:0] fpul, fpscr,
	output logic [1023:0] fpr,          // physical FR {bank, n}
	output logic        exc_valid,
	output logic [2:0]  exc_cause,
	output logic [31:0] exc_pc,
	output logic        exc_entry_valid,
	output logic [31:0] exc_entry_pc,
	// per-clock debug (tb_trace -cyc): the L bus and the pipeline's stage valids and stalls
	output logic [31:0] dbg_laddr,
	output logic [31:0] dbg_lbits,
	output logic [31:0] dbg_ifpc,
	output logic [30:0] dbg_hz,
	output logic [1:0]  dbg_gap,	// int_pipe.sv's dbg_gap
	output logic [31:0] dbg_iaddr,
	output logic        dbg_dwrite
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
	assign req_is_data   = u_core.g_cache.u_cache.cur_is_data || BUS.req_write;
	// debug: the pipeline's interrupt-boundary terms
	assign dbg_bound     = {u_core.pipe_int_boundary, u_core.u_int_pipe.retire_int_defer,
	                        u_core.u_int_pipe.ma_inflight, u_core.u_int_pipe.wb_mem_done};
	assign dbg_laddr = u_core.LBUS_PIPE.req_addr;
	assign dbg_lbits = {u_core.LBUS_PIPE.req_valid, u_core.LBUS_PIPE.req_ready, u_core.LBUS_IF.req_valid,
	                    u_core.LBUS_PIPE.req_write, u_core.LBUS_PIPE.rsp_valid, u_core.LBUS_IF.rsp_valid,
	                    u_core.LBUS_IF.rsp_pair, u_core.LBUS_IF.req_ready,                             // 31:24
	                    u_core.u_int_pipe.ifid.valid, u_core.u_int_pipe.idex.valid, u_core.u_int_pipe.exma.valid,
	                    u_core.u_int_pipe.mawb.valid, u_core.u_int_pipe.id_issue, u_core.u_int_pipe.id_hazard,
	                    u_core.u_int_pipe.ex_complete, u_core.u_int_pipe.ma_complete,                 // 23:16
	                    u_core.u_int_pipe.pair_ready, u_core.u_int_pipe.fetch_pending, u_core.u_int_pipe.if_accept,
	                    u_core.u_int_pipe.i_REDIRECT_VALID, u_core.u_int_pipe.early_d_req_valid,
	                    u_core.u_int_pipe.ex_data_req_accept, 2'b00,                                  // 15:8
	                    3'b000, 5'(u_core.g_cache.u_cache.state)};                                    // 7:0
	assign dbg_ifpc  = u_core.u_int_pipe.ifid.pc;
	assign dbg_iaddr = u_core.LBUS_IF.req_addr;
	assign dbg_dwrite = u_core.LBUS_PIPE.req_write;
	assign dbg_gap   = u_core.u_int_pipe.dbg_gap;
	assign dbg_hz    = {u_core.u_int_pipe.dbg_fpu_val,                                            // 30:24: the value writers by stage
	                    u_core.u_int_pipe.u_fpu.op_l,                                             // 23:20: the unit's operation
	                    u_core.u_int_pipe.dbg_ma_fpu,                                            // 19:16: what the FPU op holding MA does
	                    u_core.u_int_pipe.dbg_fpu_split,                                          // 15:13: the FPU value wait split
	                    u_core.u_int_pipe.mac_armed || u_core.u_int_pipe.mac_dsp_busy,       // 12: a multiply in flight
	                    u_core.u_int_pipe.exma.valid && u_core.u_int_pipe.exma.fpu_op != 0,   // 11: FPU op in MA
	                    u_core.u_int_pipe.exma.valid && u_core.u_int_pipe.exma.mac_cmd != 0,        // 10: MAC op in MA
	                    u_core.u_int_pipe.idex_allow, u_core.u_int_pipe.exma_allow,                 // 9, 8
	                    1'b0, u_core.u_int_pipe.dbg_hz_terms};
	assign BUS.rsp_valid = rsp_valid;
	assign rsp_ready     = BUS.rsp_ready;
	assign BUS.rsp_rdata = rsp_rdata;
	assign BUS.rsp_fault = rsp_fault;
	assign BUS.rsp_two = rsp_two;
	assign BUS.rsp_rdata2 = rsp_rdata2;
	assign req_pairs = BUS.req_pairs;

	cpu_core #(.RESET_PC(32'hA0E0_0000), .BIG_ENDIAN(1'b0)) u_core (
		.i_POR_n(rst_n), .i_RST_n(rst_n), .i_CLK(clk), .i_CEN(1'b1),
		.I_BUS(BUS),
		.o_MON_VLD(), .o_MON_CGEN(), .o_MON_CSDR(), .o_MON_WR(), .o_MON_BST(),
		.i_MON_A2SDR(1'b0), .i_MON_A3SDR(1'b0),
		.i_NMI_VALID(1'b0), .i_NMI_BLMSK(1'b0),
		.i_INT_VALID(int_valid), .i_INT_LEVEL(int_level), .i_INT_CODE(int_code), .o_INT_ACK(int_ack), .o_NMI_ACK(),
		.dbg_o_RETIRE_VALID(ret_valid), .dbg_o_RETIRE_PC(ret_pc), .dbg_o_RETIRE_INST(ret_inst),
		.dbg_o_RETIRE_GPR_WE(ret_we0), .dbg_o_RETIRE_GPR(ret_r0), .dbg_o_RETIRE_GPR_DATA(ret_d0),
		.dbg_o_RETIRE_GPR1_WE(ret_we1), .dbg_o_RETIRE_GPR1(ret_r1), .dbg_o_RETIRE_GPR1_DATA(ret_d1),
		.dbg_o_RETIRE_PART(ret_part), .dbg_o_RETIRE_FOLD(ret_fold), .dbg_o_RETIRE_INST2(ret_inst2), .dbg_o_FPUL(fpul), .dbg_o_FPSCR(fpscr), .dbg_o_FPR(fpr),
		.dbg_i_HOLD_D(hold_d), .dbg_i_NOFOLD(nofold), .dbg_o_DREQ(l_dreq), .dbg_o_DADDR(l_daddr),
		.dbg_o_DACC(l_dacc), .dbg_o_DACC_ADDR(l_dacc_addr),
		.dbg_o_FETCH_PC(),
		.dbg_o_SR(sr), .dbg_o_GBR(gbr), .dbg_o_SSR(ssr), .dbg_o_SPC(spc), .dbg_o_VBR(vbr),
		.dbg_o_MACH(mach), .dbg_o_MACL(macl), .dbg_o_PR(pr),
		.dbg_o_TRA(), .dbg_o_EXPEVT(), .dbg_o_INTEVT(), .dbg_o_TEA(),
		.dbg_o_EXC_VALID(exc_valid), .dbg_o_EXC_CAUSE(exc_cause), .dbg_o_EXC_PC(exc_pc),
		.dbg_o_EXC_IN_DELAY_SLOT(), .dbg_o_EXC_ACCESS_WRITE(), .dbg_o_EXC_ACCESS_ADDR(),
		.dbg_o_TRAPA_VALID(), .dbg_o_TRAPA_IMM(), .dbg_o_RTE_VALID(),
		.o_EXCEPTION_ENTRY_VALID(exc_entry_valid), .o_EXCEPTION_ENTRY_PC(exc_entry_pc),
		.o_SLEEP_VALID(), .o_LDTLB_VALID()
	);
endmodule
