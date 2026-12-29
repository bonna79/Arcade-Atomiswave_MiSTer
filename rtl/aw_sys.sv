// (the SDRAM module's pins are driven with main RAM there, AW_MAIN_SDRAM, or sound RAM, AW_SND_SDRAM: one of the two)
`ifdef AW_MAIN_SDRAM
`define AW_SDRAM_PINS
`endif
`ifdef AW_SND_SDRAM
`define AW_SDRAM_PINS
`endif
// aw_sys.sv: the Atomiswave for the 2D core, everything but the MiSTer framework: the SH-4 (rtl/sh4/sh4_cpu.sv) on its own
// clock behind cpu_bridge.sv, and on the system clock its bus (aw_bus.sv), Holly's system block, DMA engines and
// interrupts (holly_sb, holly_ch2, holly_maple, holly_g2dma), the cartridge board (aw_cart), the I/O registers (aw_io),
// the PowerVR2 with the 2D renderer (holly_pvr), the AICA (aica_top), all memories in DDR3
// (aw_pkg.sv's map) through one arbiter.
//
// DDR3 masters, highest priority first: 0 scan-out, 1 the CPU, 2 the AICA, 3 frame-buffer writes, 4 texture reads,
// 5 list reads, 6 list writes, 7 the background read and the frame-buffer copy's reads, 8 CH2, 9 the cartridge (G1),
// 10 Maple, 11 G2, 12 the loader and the header read, 13 the frame-buffer copy's writes.
//
// After `rst` the image's header (HDR_BASE: "AWG1", key, size) is read through the loader's port, then the machine starts.
// Port A of the SH-4 (the board's X76F100 serial ID chip in Flycast) reads 1: "an X76F100 is fitted", its data line low.
`default_nettype none
module aw_sys
	import aw_pkg::*;
#(
	parameter int PCLK_NUM = 50,        // the CPU's clock against the 50 MHz the SH-4's peripherals count in
	parameter int PCLK_DEN = 72,
	parameter bit PCLK_RT = 1'b0,       // the ratio's numerator from pclk_num (the CPU's clock set at run time), not PCLK_NUM
	parameter int CLK_HZ = 81_000_000
) (
	input  logic        clk_cpu,
	input  logic [7:0]  pclk_num,       // (PCLK_RT) changes only while rst holds the machine
	input  logic        clk,
	input  logic        rst_mem,        // the DDR3 arbiter and the scan-out (the MiSTer's own reset, not the machine's: the loader writes through it)
	input  logic        rst_ld,         // = rst, from a register of its own: the loader's bus request (m_rd/m_we[12]) hangs on it
	input  logic        rst,            // the whole machine, held while the game image loads; after it the image's header
	                                    // is read (key, cartridge size) and then the machine starts
	output logic        hdr_ok,         // the header read "AWG1"

	input  logic [15:0] pad [0:3],      // AW key bits, 1 = pressed (holly_maple.sv)
	input  logic [3:0]  pad_present,
	input  logic [18:0] gun_aim [0:1],  // the light guns (aw_guns.sv): { y of 480, x of 640 }
	input  logic [1:0]  gun_trig,
	input  logic [31:0] pad_axis [0:1], // an analogue game's axes 2 to 5 (holly_maple.sv), players 1 and 2; a trackball
	                                    // game's motion, {Y, X} (aw_track.sv)
	output logic [1:0]  trk_take,       // a trackball game read the player's motion (aw_track.sv)
	input  logic [15:0] tch_pos,        // a touch game's touch (aw_touch.sv): player 1's position, { vy, vx } of 256
	input  logic        tch_on,         //   across the picture (aw_guns.sv), and whether it touches
	output logic [7:0]  hdr_flags,      // the header's fourth word: bit 0 a light-gun game (guns on Maple buses 2 and 3),
	                                    // bits 2:1 an analogue game (1 paddles, 2 a wheel: controllers on buses 2 and 3;
	                                    // 3 trackballs: mice on buses 2 and 3),
	                                    // bit 3 a gun game whose library takes its 15 kHz gun table (holly_pvr.sv),
	                                    // bit 4 a game that runs slower with the elastic vblank (Atomiswave.sv: off),
	                                    // bit 5 Sega Clay Challenge's gun tables (holly_pvr.sv), bit 6 a touch-panel
	                                    // game (Victory Furlong: its panel on the CPU's serial port, aw_touch.sv);
	                                    // bit 7 a debug build's slow G2 bus (holly_g2dma.sv, AW_DBGG2), else unused
	input  logic [3:0]  coin,

	input  logic        p240,
	input  logic        swap,
	input  logic        filt,
	input  logic        flip,               // the picture turned 180 degrees (aw2d_scanout.sv)
	input  logic        elastic,            // the elastic vblank (holly_pvr.sv)
	input  logic        ta_late,            // holly_pvr.sv's debug switch; 0
	input  logic [2:0]  ddr_wovr,           // DDR3 writes that do not wait for the reads in flight (aw2d_ddrarb.sv): bit 0 the
	                                        // list builder's and the TA FIFO's, bit 1 the CPU bus's
	input  logic        spg_fast,       // simulation only (holly_pvr.sv); 0 on the board
	input  logic        l2_dis,         // the second-level cache off (aw_bus.sv)
	output logic        ce_pix,
	output logic        hblank,
	output logic        vblank,
	output logic        hsync,
	output logic        vsync,
	output logic        field,
	output logic [23:0] rgb,

	output logic signed [15:0] audio_l,
	output logic signed [15:0] audio_r,

	// the loader: 64-bit words into DDR3 (word address in the window), while rst is held
	input  logic        ld_we,
	input  logic [25:0] ld_addr,
	input  logic [63:0] ld_data,
	input  logic [7:0]  ld_be,
	output logic        ld_busy,
	// the backup SRAM to and from the SD card (aw_nvram.sv, through the loader's master): a game's load clears it
	// (nv_clr), the saved file comes in (nv_dl, a byte each nv_wr), Main_MiSTer reads it back (nv_ul); sram_wr: the
	// machine wrote it (a word a clock: the core asks for a save when the OSD opens after one)
	input  logic        nv_clr,
	input  logic        nv_dl,
	input  logic        nv_wr,
	input  logic        nv_ul,
	input  logic [16:0] nv_addr,
	input  logic  [7:0] nv_wdata,
	output logic  [7:0] nv_rdata,
	output logic        nv_stall,
	output logic        sram_wr,

	input  logic        ddr_busy,
	output logic [7:0]  ddr_burst,
	output logic [28:0] ddr_addr,
	input  logic [63:0] ddr_dout,
	input  logic        ddr_dout_ready,
	output logic        ddr_rd,
	output logic [63:0] ddr_din,
	output logic [7:0]  ddr_be,
	output logic        ddr_we,

`ifdef AW_SDRAM_PINS
	// main RAM (sdram_main.sv) or sound RAM (aica_sdram.sv) in the SDRAM module: its pins as the top level drives them
	output logic [12:0] sd_a,
	output logic [1:0]  sd_ba,
	output logic [3:0]  sd_cmd,             // {nCS, nRAS, nCAS, nWE}
	output logic [15:0] sd_dq_o,
	output logic        sd_dq_oe,
	input  logic [15:0] sd_dq_i,
`endif
	output logic [255:0] dbg,
	output logic [191:0] dbg2,          // the overlay's lower rows: holly_sb's five, the PowerVR2's buffers and state
	output logic [31:0] dbg3,           // the CPU's DDR3 line reads (aw_bus.sv dbg_mem)
	output logic        dbg_reg,        // a register device access (simulation: the bench counts them)
	output logic        dbg_reg_we,
	output logic [28:0] dbg_reg_addr,
	output logic [31:0] dbg_reg_wdata,
	output logic [39:0] dbg_ta          // simulation: the TA's input (holly_pvr.sv)
);
`ifdef AW_DBGLOG
	localparam int N = 16;              // (a debug build: the register log's master, dbg_log.sv)
`else
	localparam int N = 15;
`endif
`ifdef AW_MAIN_SDRAM
	localparam bit SDM = 1'b1;          // main RAM in SDRAM (below)
	localparam int SD_AL = 2;           // lines a second-level miss reads ahead: SDRAM brings one in 16 clocks
`else
	localparam bit SDM = 1'b0;
	localparam int SD_AL = 8;
`endif
	logic        sd_inv;                // another's write to main RAM, for the second-level cache: its DDR3 word
	logic [25:0] sd_inv_word;
	logic        bus_wrap;              // aw_bus's line read of main RAM wraps (SDRAM)
	logic [63:0] r_bus, r_ch2, r_cart, r_g2, r_maple;  // the read data of the masters that reach main RAM (below)
	logic        rst_core;              // the machine: until the header is read
	logic [7:0]  cart_key;
	logic [31:0] cart_size;
	logic [N-1:0]       m_rd, m_we, m_busy, m_rvalid;
	logic [N-1:0][25:0] m_addr;
	logic [N-1:0][7:0]  m_burst, m_be;
	logic [N-1:0][63:0] m_wdata;
	logic [63:0]        m_rdata;

	// ---------------------------------------------------------------- the CPU and its bridge
	IBus_1 CC();                        // the CPU's bus; CB: the second-level cache's, to the bridge
	IBus_1 CB();
	logic        rst_sys_c, tok_valid, tok_all, tok_take, cb_pair, a_pair;
	logic [31:0] cb_data2, a_data2;
	logic [11:0] tok_idx;
	logic        rst_cpu_n, pclk_tick, ch2_done_cpu, cpu_rst;
	logic [3:0]  irl_cpu, irl;
	logic [31:0] sar2_cpu, dmatcr2_cpu, chcr2_cpu, dmaor_cpu, ch2_len_cpu;
	logic [15:0] pdtra_cpu, pdtra_in_cpu;
	logic        ret_valid;
	logic [31:0] ret_pc;
	logic        scif_rx_v;             // the touch panel's characters, on the CPU's clock (aw_touch.sv)
	logic [7:0]  scif_rx_d;
	aw_touch u_touch (.clk, .rst(rst_core || !hdr_flags[6]), .pos(tch_pos), .touch(tch_on), .flip, .vblank,
		.clk_cpu, .rx_valid(scif_rx_v), .rx_data(scif_rx_d));
	sh4_cpu #(.RESET_PC(32'hA000_0000), .BIG_ENDIAN(1'b0)) u_cpu (
		.i_RST_n(rst_cpu_n), .i_CLK(clk_cpu), .i_CEN(1'b1), .I_BUS(CC),
		.i_PCLK_TICK(pclk_tick), .i_IRL(irl_cpu),
		.o_DMAC_SAR2(sar2_cpu), .o_DMAC_DMATCR2(dmatcr2_cpu), .o_DMAC_CHCR2(chcr2_cpu), .o_DMAC_DMAOR(dmaor_cpu),
		.i_CH2_DONE(ch2_done_cpu), .i_CH2_LEN(ch2_len_cpu),
		.i_PDTRA_IN(pdtra_in_cpu), .o_PDTRA(pdtra_cpu), .o_PCTRA(),
		.o_SCIF_TX_VALID(), .o_SCIF_TX_DATA(), .i_SCIF_RX_VALID(scif_rx_v), .i_SCIF_RX_DATA(scif_rx_d),
		.dbg_o_RETIRE_VALID(ret_valid), .dbg_o_RETIRE_PC(ret_pc), .dbg_o_EXC_VALID(exc_v), .dbg_o_EXC_CAUSE(), .dbg_o_EXC_PC(exc_pc),
		.dbg_o_EXPEVT(exc_ev), .dbg_o_EXC_ACCESS_ADDR(exc_aa), .dbg_o_FILL(fill_ev)
	);
	logic        q_valid, q_take, q_write, q_burst, a_push, a_full, a_slow;
	logic [1:0]  q_size;
	logic [28:0] q_addr;
	logic [31:0] q_wdata, a_data;
	logic [3:0]  q_wstrb;
	logic [31:0] sar2, dmatcr2, chcr2, dmaor;
	logic        ch2_done;
	logic [31:0] ch2_moved;
	logic [4:0]  l2_ev;
	logic [3:0]  snd_ev;
	logic [1:0]  pvr_tw;                // debug: the TA's input waits (holly_pvr.sv dbg_tw)
	logic [31:0] pc_c, pc_s1, pc_s2;     // the CPU's last retired PC (below)
	logic [127:0] pvr_dbg;              // the renderer's state (holly_pvr dbg)
	logic [23:0] snap_dbg;               // the texture copy's state (vram_snap dbg)
	logic        exc_v;                  // an exception taken (a debug build counts them)
	logic [31:0] exc_pc, exc_ev, exc_aa;
	logic [2:0]  fill_ev;                // the CPU's caches: an instruction fill, an operand fill, a write-back
	logic        sw_q;
	logic [25:0] sw_w;
	logic        audio_tick;             // the AICA's new sample (an audio build logs it, AW_AUDLOG)
	sh4_l2 #(.AL(SD_AL)) u_l2 (.clk(clk_cpu), .rst(rst_sys_c), .cpu_rst_n(rst_cpu_n), .dis(l2_dis), .C(CC), .B(CB),
		.b_pair(cb_pair), .b_data2(cb_data2), .tok_valid, .tok_all, .tok_idx, .tok_take, .dbg_ev(l2_ev));
	cpu_bridge #(.PCLK_NUM(PCLK_NUM), .PCLK_DEN(PCLK_DEN), .PCLK_RT(PCLK_RT), .MAIN_BASE(MAIN_BASE)) u_bridge (
		.clk_cpu, .rst_cpu_n, .rst_sys_c, .pclk_num, .B(CB), .rsp_pair(cb_pair), .rsp_data2(cb_data2), .tok_valid, .tok_all, .tok_idx, .tok_take, .inv(sd_inv),
		.inv_word(sd_inv_word), .pclk_tick, .irl_cpu, .sar2_cpu, .dmatcr2_cpu, .chcr2_cpu, .dmaor_cpu,
		.ch2_done_cpu, .ch2_len_cpu, .pdtra_cpu, .pdtra_in_cpu,
		.clk, .rst(rst_core), .cpu_rst, .q_valid, .q_take, .q_write, .q_burst, .q_size, .q_addr, .q_wdata, .q_wstrb,
		.a_push, .a_data, .a_pair, .a_data2, .a_full, .a_slow, .irl, .sar2, .dmatcr2, .chcr2, .dmaor, .ch2_done, .ch2_len(ch2_moved),
		.pdtra(), .pdtra_in(16'h0001)
	);

	// ---------------------------------------------------------------- the bus and the register devices
	logic [6:0]  r_req;
	logic        r_we, r_ack;
	logic [28:0] r_addr;
	logic [31:0] r_wdata, r_rdata;
	logic [3:0]  r_be;
	logic        tw_valid, tw_ready, tw_last;
	logic [31:0] tw_data;
	logic        lmmode0, lmmode1;
	logic [31:0] unmapped;
	// the DMA engines' write beats (the cartridge's, Maple's, the G2's; one write burst is on the port at a time), for
	// the bus's second-level cache: each beat's DDR3 word
	logic [25:0] fw_addr;
	logic [7:0]  fw_left;
`ifdef AW_SND_SDRAM
	logic [N-1:0] to_sn;                // a master's access is sound RAM's: the SDRAM module's, not DDR3's (below)
	wire  [2:0]  fw_t = m_we[11:9] & ~m_busy[11:9] & ~to_sn[11:9];
`else
	wire  [2:0]  fw_t = m_we[11:9] & ~m_busy[11:9];
`endif
	wire         fw_take = |fw_t;
	wire  [25:0] fw_a0 = fw_t[0] ? m_addr[9] : fw_t[1] ? m_addr[10] : m_addr[11];
	wire  [7:0]  fw_b0 = fw_t[0] ? m_burst[9] : fw_t[1] ? m_burst[10] : m_burst[11];
	wire  [25:0] fw_cur = (fw_left == 8'd0) ? fw_a0 : fw_addr;
	always_ff @(posedge clk)
	begin
		if (fw_take)
		begin
			fw_addr <= fw_cur + 26'd1;
			fw_left <= (fw_left == 8'd0) ? fw_b0 - 8'd1 : fw_left - 8'd1;
		end
		if (rst_core) fw_left <= 8'd0;
	end
	aw_bus #(.MAIN_BASE(MAIN_BASE), .VRAM_BASE(VRAM_BASE), .SND_BASE(SND_BASE), .BIOS_BASE(BIOS_BASE),
		.SRAM_BASE(SRAM_BASE), .L2_EN(1'b0), .SDW(SDM), .AL(SD_AL)) u_bus (
		.clk, .rst(rst_core), .q_valid, .q_take, .q_write, .q_burst, .q_size, .q_addr, .q_wdata, .q_wstrb, .a_push, .a_slow, .a_data, .a_pair, .a_data2,
		.lmmode0, .lmmode1, .l2_inv(1'b0), .l2_inv_word(26'd0), .l2_dis(1'b1),
		.r_req, .r_we, .r_addr, .r_wdata, .r_be, .r_ack, .r_rdata,
		.tw_valid, .tw_ready, .tw_data, .tw_last,
		.m_rd(m_rd[1]), .m_we(m_we[1]), .m_addr(m_addr[1]), .m_burst(m_burst[1]), .m_wdata(m_wdata[1]), .m_be(m_be[1]),
		.m_wrap(bus_wrap), .m_busy(m_busy[1]), .m_rvalid(m_rvalid[1]), .m_rdata(r_bus), .dbg_unmapped(unmapped), .dbg_mem(dbg3)
	);
	logic [6:0]  ack;
	logic [31:0] rd [0:6];
	logic [2:0]  rdev;
	always_ff @(posedge clk) for (int k = 0; k < 7; k++) if (r_req[k]) rdev <= 3'(k);
	assign r_ack = |ack;
	logic [63:0] aica_dbg;              // the AICA's state (aica_top dbg; a debug build samples the ARM's from it)
`ifdef AW_DBGLOG
	// at each vertical blank the CPU side's counters (its clocks, instructions retired, the second-level cache's
	// events) are taken over and logged as seven records at addresses FFFF01 to FFFF07, written as writes
	logic [31:0] dc [0:13];             // 7: exceptions taken, 8: the last one's PC, 9: EXPEVT, 10: its access address,
	logic [31:0] dh [0:13];             // 11-13: instruction fills, operand fills, write-backs
`ifdef AW_DBGWAIT
	// a wait build (AW_DBGWAIT, with AW_DBGLOG): 8-10 count the clocks the CPU's bus waited (a request not taken, or a
	// read's first beat not back) for main RAM, the TA's area (10000000-13FFFFFF) and the rest, instead of the last
	// exception's PC, EXPEVT and address (no room for more registers in a debug build: tools/board/awstat.py -w)
	logic        dw_rd;                 // a read taken on the CPU's bus, its first beat not yet back
	logic [1:0]  dw_rg, dw_rq;          // its area; the waiting request's (0 main RAM, 1 the TA's, 2 the rest)
	logic [2:0]  dw_w;                  // this clock waits, by area (one-hot)
	assign dw_rq = (CC.req_addr[28:26] == 3'd3) ? 2'd0 : (CC.req_addr[28:26] == 3'd4) ? 2'd1 : 2'd2;
	always_comb begin
		dw_w = '0;
		if (CC.req_valid && !CC.req_ready) dw_w[dw_rq] = 1'b1;
		else if (dw_rd && !CC.rsp_valid) dw_w[dw_rg] = 1'b1;
	end
`endif
	logic        ds_t, ds_c1, ds_c2, ds_c3, da_t, da_s1, da_s2, da_s3, dvb_q;
	logic [4:0]  dsx;
	logic [31:0] dn_smp, dn_pass;       // FFFF08, FFFF09: the sound chip's sample ticks and its voice passes done
	logic [31:0] dn_aacc, dn_await;     // FFFF16, FFFF17: the ARM's memory accesses done, clocks it waited for one
	logic        dd_wait;               // (AW_DBGDDR: a read of the CPU bus's taken, its first beat not back)
	always_ff @(posedge clk_cpu)
	begin
		dc[0] <= dc[0] + 32'd1;
		if (ret_valid) dc[1] <= dc[1] + 32'd1;
		for (int i = 0; i < 5; i++) if (l2_ev[i]) dc[2 + i] <= dc[2 + i] + 32'd1;
		ds_c1 <= ds_t; ds_c2 <= ds_c1; ds_c3 <= ds_c2;
`ifdef AW_DBGWAIT
		if (exc_v) dc[7] <= dc[7] + 32'd1;
		if (dw_w[0]) dc[8] <= dc[8] + 32'd1;
		if (dw_w[1]) dc[9] <= dc[9] + 32'd1;
		if (dw_w[2]) dc[10] <= dc[10] + 32'd1;
		if (CC.req_valid && CC.req_ready && !CC.req_write) begin dw_rd <= 1'b1; dw_rg <= dw_rq; end
		else if (CC.rsp_valid) dw_rd <= 1'b0;
		if (!rst_cpu_n) dw_rd <= 1'b0;
`else
		if (exc_v) begin dc[7] <= dc[7] + 32'd1; dc[8] <= exc_pc; dc[10] <= exc_aa; end
		dc[9] <= exc_ev;
`endif
		for (int i = 0; i < 3; i++) if (fill_ev[i]) dc[11 + i] <= dc[11 + i] + 32'd1;
		if (ds_c2 != ds_c3) begin for (int i = 0; i < 14; i++) dh[i] <= dc[i]; da_t <= !da_t; end
		if (!rst_cpu_n) begin for (int i = 0; i < 14; i++) dc[i] <= '0; end
	end
	always_ff @(posedge clk)
	begin
		dvb_q <= vblank;
		if (vblank && !dvb_q) ds_t <= !ds_t;
		da_s1 <= da_t; da_s2 <= da_s1; da_s3 <= da_s2;
		if (da_s2 != da_s3) dsx <= 5'd1;
		else if (dsx != 5'd0 && !r_ack) dsx <= (dsx == 5'd23) ? 5'd0 : dsx + 5'd1;
		if (snd_ev[0]) dn_smp <= dn_smp + 32'd1;
		if (snd_ev[1]) dn_pass <= dn_pass + 32'd1;
`ifdef AW_DBGDDR
		// a DDR3 wait build: FFFF16 and FFFF17 count the system clocks a read of the CPU bus's waited for the arbiter
		// to take it, and from there for its first beat (a second-level cache miss by its parts), instead
		if (m_rd[1] && m_busy[1]) dn_aacc <= dn_aacc + 32'd1;
		if (m_rd[1] && !m_busy[1]) dd_wait <= 1'b1;
		else if (m_rvalid[1]) dd_wait <= 1'b0;
		if (dd_wait && !m_rvalid[1]) dn_await <= dn_await + 32'd1;
		if (rst_core) dd_wait <= 1'b0;
`elsif AW_DBGTAW
		// a TA wait build: FFFF16 and FFFF17 count the clocks the TA's input waited with its FIFO full and for a
		// picture's hand-off (TA_LIST_INIT or the end of the lists), instead of the ARM's accesses
		if (pvr_tw[0]) dn_aacc <= dn_aacc + 32'd1;
		if (pvr_tw[1]) dn_await <= dn_await + 32'd1;
`else
		if (snd_ev[2]) dn_aacc <= dn_aacc + 32'd1;
		if (snd_ev[3]) dn_await <= dn_await + 32'd1;
`endif
		if (rst_core) begin dsx <= 5'd0; dn_smp <= '0; dn_pass <= '0; dn_aacc <= '0; dn_await <= '0; end
	end
	wire         dl_st = (dsx != 5'd0) && !r_ack;
	// and 32 times a field the CPU's last retired PC, at address FFFF20
	logic [15:0] pcs_n;
	logic        pcs_due;
	wire         pcs_st = pcs_due && !r_ack && !dl_st;
	// and as often, half way between, the sound CPU's: FFFF21 {ARMRST, FIQ, a request, a fetch, the memory engine's
	// state, the address} (aica_top dbg)
	logic        arms_due;
	wire         arms_st = arms_due && !r_ack && !dl_st && !pcs_st;
	wire  [31:0] arms_d = {aica_dbg[59], aica_dbg[44], aica_dbg[47], aica_dbg[46], aica_dbg[55:52], aica_dbg[39:16]};
	always_ff @(posedge clk)
	begin
		pcs_n <= (pcs_n == 16'd42187) ? 16'd0 : pcs_n + 16'd1;
		if (pcs_n == 16'd0) pcs_due <= 1'b1;
		else if (pcs_st) pcs_due <= 1'b0;
		if (pcs_n == 16'd21093) arms_due <= 1'b1;
		else if (arms_st) arms_due <= 1'b0;
		if (rst_core) begin pcs_due <= 1'b0; arms_due <= 1'b0; end
	end
	// FFFF11..FFFF14: the renderer's state word (holly_pvr dbg, high first), FFFF15: the texture copy's (vram_snap dbg)
	wire  [31:0] dl_d = (dsx == 5'd8) ? dn_smp : (dsx == 5'd9) ? dn_pass : (dsx == 5'd22) ? dn_aacc :
		(dsx == 5'd23) ? dn_await : (dsx == 5'd17) ? pvr_dbg[127:96] :
		(dsx == 5'd18) ? pvr_dbg[95:64] : (dsx == 5'd19) ? pvr_dbg[63:32] : (dsx == 5'd20) ? pvr_dbg[31:0] :
		(dsx == 5'd21) ? {8'd0, snap_dbg} : (dsx >= 5'd10) ? dh[4'(dsx - 5'd3)] : dh[dsx[2:0] - 3'd1];
`ifdef AW_AUDLOG
	// an audio build (AW_DBGLOG and AW_AUDLOG): the ring holds the sound chip's output instead, a record a sample
	// (44.1 kHz), address A0D10, data {left, right} as the core sends them on, for tools/board/awaud.py; at each
	// vertical blank the same counter records as above (FFFF01..), so the samples can be placed against the fields
	dbg_log u_dbglog (.clk, .rst(rst_core), .ev(audio_tick || dl_st), .ev_we(1'b1),
		.ev_addr(audio_tick ? 24'hA0D10 : {19'h7FFF8, dsx}),
		.ev_data(audio_tick ? {audio_l, audio_r} : dl_d),
`else
	dbg_log u_dbglog (.clk, .rst(rst_core), .ev(r_ack || dl_st || pcs_st || arms_st), .ev_we(r_ack ? r_we : 1'b1),
		.ev_addr(r_ack ? r_addr[23:0] : dl_st ? {19'h7FFF8, dsx} : pcs_st ? 24'hFFFF20 : 24'hFFFF21),
		.ev_data(r_ack ? (r_we ? r_wdata : r_rdata) : dl_st ? dl_d : pcs_st ? pc_s2 : arms_d),
`endif
		.vblank, .m_rd(m_rd[15]), .m_we(m_we[15]), .m_addr(m_addr[15]), .m_burst(m_burst[15]), .m_wdata(m_wdata[15]),
		.m_be(m_be[15]), .m_busy(m_busy[15]));
`endif
	assign dbg_reg = |r_req;
	assign dbg_reg_we = r_we;
	assign dbg_reg_addr = r_addr;
	assign dbg_reg_wdata = r_wdata;
	assign r_rdata = rd[rdev];

	// Holly's system block
	logic [21:0] nrm_ev;
	logic        aica_irq;
	logic [31:0] c2dstat, c2dlen, mdstar, gdstar, gdlen, adstag, adstar, adlen;
	logic        c2d_start, c2d_done, md_start, md_done, gd_start, gd_done, gddir, ad_start, ad_done, addir, mmsel;
	logic        lg_set, lg_mdclr, lg_vbo;  // the light guns: holly_maple.sv, holly_pvr.sv
	logic [1:0]  lg_bus;
	logic [31:0] c2dstat_end;
	wire  [28:0] sb_off = r_addr - 29'h005F_6800;
	logic [159:0] sb_dbg;
	holly_sb u_sb (
		.clk, .rst(rst_core), .req(r_req[0]), .we(r_we), .widx(sb_off[12:2]), .wdata(r_wdata), .ack(ack[0]), .rdata(rd[0]),
		.nrm_ev, .ext_lvl({2'b00, aica_irq, 1'b0}), .err_ev(28'd0), .irl,
		.c2dstat, .c2dlen, .c2d_start, .c2d_done, .c2dstat_end,
		.mdstar, .md_start, .md_done, .md_clr(lg_mdclr),
		.gdstar, .gdlen, .gddir, .gd_start, .gd_done,
		.adstag, .adstar, .adlen, .addir, .ad_start, .ad_done,
		.lmmode0, .lmmode1, .mmsel, .sfres(cpu_rst), .dbg(sb_dbg)
	);

	// the cartridge
	aw_cart #(.CART_BASE(CART_BASE), .MAIN_BASE(MAIN_BASE)) u_cart (
		.clk, .rst(rst_core), .key(cart_key), .rom_size(cart_size),
		.r_req(r_req[1]), .r_we, .r_addr(r_addr[7:0]), .r_wdata(r_wdata[15:0]), .r_ack(ack[1]), .r_rdata(rd[1]),
		.gd_start, .gdstar, .gdlen, .gd_done,
		.m_rd(m_rd[9]), .m_we(m_we[9]), .m_addr(m_addr[9]), .m_burst(m_burst[9]), .m_wdata(m_wdata[9]), .m_be(m_be[9]),
		.m_busy(m_busy[9]), .m_rvalid(m_rvalid[9]), .m_rdata(r_cart)
	);

	// the PowerVR2
	logic        c2_valid, c2_ready;
	logic [31:0] c2_data;
	logic [21:0] pvr_ev;
	logic [6:0]        p_rd, p_we, p_busy, p_rvalid;
	logic [6:0][25:0]  p_addr;
	logic [6:0][7:0]   p_burst, p_be;
	logic [6:0][63:0]  p_wdata;
	logic        snap_flip, snap_req, snap_busy, snap_hold, snap_merge;
	holly_pvr #(.TEX_BASE(SNAP_BASE)) u_pvr (
		.clk, .rst(rst_core), .rst_video(rst_mem), .p240, .swap, .filt, .flip, .elastic, .ta_late, .spg_fast,
		.lg_set, .lg_off(1'b0), .lg_x(gun_aim[lg_bus[0]][9:0]), .lg_y(gun_aim[lg_bus[0]][18:10]), .lg_t15(hdr_flags[3]), .lg_tc(hdr_flags[5]), .lg_mdclr, .lg_vbo,
		.r_req(r_req[2]), .r_we, .r_addr(r_addr[12:0]), .r_wdata, .r_ack(ack[2]), .r_rdata(rd[2]),
		.tw_valid, .tw_ready, .tw_data, .tw_last, .c2_valid, .c2_ready, .c2_data,
		.nrm_ev(pvr_ev), .snap_flip, .snap_req, .snap_busy, .snap_merge, .snap_hold, .ce_pix, .hblank, .vblank, .hsync, .vsync, .field, .rgb,
		.m_rd(p_rd), .m_we(p_we), .m_addr(p_addr), .m_burst(p_burst), .m_wdata(p_wdata), .m_be(p_be), .m_busy(p_busy),
		.m_rvalid(p_rvalid), .m_rdata, .dbg(pvr_dbg), .dbg_tw(pvr_tw), .dbg_ta
	);
	// pvr masters 0 scan-out, 1 fbw, 2 tex, 3 list writes, 4 list reads, 5 background -> arbiter 0, 3, 4, 6, 5, 7
	`define PVRM(k, a) 		assign m_rd[a] = p_rd[k]; assign m_we[a] = p_we[k]; assign m_addr[a] = p_addr[k]; assign m_burst[a] = p_burst[k]; 		assign m_wdata[a] = p_wdata[k]; assign m_be[a] = p_be[k]; assign p_busy[k] = m_busy[a]; assign p_rvalid[k] = m_rvalid[a];
	`PVRM(0, 0)
	`PVRM(1, 3)
	`PVRM(2, 4)
	`PVRM(3, 6)
	`PVRM(4, 5)
	`PVRM(5, 7)
	`PVRM(6, 13)
	`undef PVRM

	// the renderer's copy of video memory (vram_snap.sv): every write beat DDR3 takes is followed (one write burst is on
	// the port at a time), whoever makes it. The arbiter says which (a_wtake; its master a_wown, from its registers): taken
	// from the masters' busy (m_we & ~m_busy), it was every master's request through the arbiter's choice into vw_left
	// (r seed 4's worst system clock path, -0.716 ns, 2026-12-05). A flushed master's closing beats now count too (they
	// write nothing; before, an unfinished burst left vw_left counting into the next one's beats)
	logic [25:0] vw_addr, vw_a0;
	logic [7:0]  vw_left, vw_b0;
	logic         a_wtake;
	logic [N-1:0] a_wown;
	wire         vw_take = a_wtake;
	always_comb
	begin
		vw_a0 = '0; vw_b0 = '0;
		for (int i = 0; i < N; i++) if (a_wown[i]) begin vw_a0 = vw_a0 | m_addr[i]; vw_b0 = vw_b0 | m_burst[i]; end
	end
	wire  [25:0] vw_cur = (vw_left == 8'd0) ? vw_a0 : vw_addr;
	always_ff @(posedge clk)
	begin
		if (vw_take)
		begin
			vw_addr <= vw_cur + 26'd1;
			vw_left <= (vw_left == 8'd0) ? vw_b0 - 8'd1 : vw_left - 8'd1;
		end
		if (rst_mem) vw_left <= 8'd0;
	end
	logic        vw_q;
	logic [25:0] vw_qa;
	always_ff @(posedge clk) begin vw_q <= vw_take; vw_qa <= vw_cur; end
	// DDR3's write beats in sound RAM, whoever makes them (the AICA's wave-read cache drops the word)
	assign sw_w = vw_qa - SND_BASE;
	assign sw_q = vw_q && (sw_w[25:18] == 8'd0);
	vram_snap #(.VRAM_BASE(VRAM_BASE), .SNAP_BASE(SNAP_BASE)) u_snap (
		.clk, .rst(rst_core), .w_take(vw_q), .w_word(vw_qa), .flip(snap_flip), .req(snap_req), .hold(snap_hold), .busy(snap_busy), .merge(snap_merge), .dbg(snap_dbg),
		.m_rd(m_rd[14]), .m_we(m_we[14]), .m_addr(m_addr[14]), .m_burst(m_burst[14]), .m_wdata(m_wdata[14]), .m_be(m_be[14]),
		.m_busy(m_busy[14]), .m_rvalid(m_rvalid[14]), .m_rdata
	);

	// the I/O registers
	aw_io #(.CLK_HZ(CLK_HZ)) u_io (
		.clk, .rst(rst_core), .r_req(r_req[3]), .r_we, .r_addr(r_addr[10:0]), .r_wdata, .r_ack(ack[3]), .r_rdata(rd[3]), .coin,
		.dout()
	);

	// the AICA
`ifdef AW_SND_SDRAM
	logic        sn_vreq, sn_vbyte, sn_vack, sn_areq, sn_awe, sn_an4, sn_aack;
	logic [20:0] sn_vaddr;
	logic [15:0] sn_vdata;
	logic [20:2] sn_aaddr;
	logic [31:0] sn_awdata;
	logic [3:0]  sn_abe;
	logic [63:0] sn_ardata;
`endif
	aica_top #(.CLK_HZ(CLK_HZ)) u_aica (
		.clk, .rst,
		.r_req(r_req[4]), .r_we, .r_addr(r_addr[14:0]), .r_wdata, .r_be, .r_ack(ack[4]), .r_rdata(rd[4]),
		.t_req(r_req[5]), .t_we(r_we), .t_addr(r_addr[3:0]), .t_wdata(r_wdata), .t_ack(ack[5]), .t_rdata(rd[5]),
		.sh4_irq(aica_irq), .audio_l, .audio_r, .audio_tick, .snd_wr(sw_q), .snd_wr_word(sw_w[17:0]), .dbg_snd(snd_ev),
		.m_rd(m_rd[2]), .m_we(m_we[2]), .m_addr(m_addr[2]), .m_burst(m_burst[2]), .m_wdata(m_wdata[2]), .m_be(m_be[2]),
		.m_busy(m_busy[2]), .m_rvalid(m_rvalid[2]), .m_rdata,
`ifdef AW_SND_SDRAM
		.s_vreq(sn_vreq), .s_vaddr(sn_vaddr), .s_vbyte(sn_vbyte), .s_vack(sn_vack), .s_vdata(sn_vdata),
		.s_areq(sn_areq), .s_awe(sn_awe), .s_an4(sn_an4), .s_aaddr(sn_aaddr), .s_awdata(sn_awdata), .s_abe(sn_abe),
		.s_aack(sn_aack), .s_ardata(sn_ardata),
`endif
		.dbg(aica_dbg)
	);

	// area 6: FSCA's table is beside the CPU (sh4_fsca.sv); what still comes here (a write) is answered and does nothing
	assign rd[6] = 32'd0;
	logic ack6;
	always_ff @(posedge clk) ack6 <= r_req[6] && !rst_core;
	assign ack[6] = ack6;

	// ---------------------------------------------------------------- DMA engines
	holly_ch2 #(.MAIN_BASE(MAIN_BASE), .VRAM_BASE(VRAM_BASE)) u_ch2 (
		.clk, .rst(rst_core), .start(c2d_start), .sar2, .dmaor, .c2dstat, .c2dlen, .lmmode0, .lmmode1,
		.done(c2d_done), .stat_end(c2dstat_end), .moved(ch2_moved), .busy(),
		.ta_valid(c2_valid), .ta_ready(c2_ready), .ta_data(c2_data),
		.m_rd(m_rd[8]), .m_we(m_we[8]), .m_addr(m_addr[8]), .m_burst(m_burst[8]), .m_wdata(m_wdata[8]), .m_be(m_be[8]),
		.m_busy(m_busy[8]), .m_rvalid(m_rvalid[8]), .m_rdata(r_ch2)
	);
	assign ch2_done = c2d_done;
	// a light-gun game's guns are on buses 2 and 3 (Flycast's createAtomiswaveDevices)
	wire [3:0] gun_bus = hdr_flags[0] ? 4'b1100 : 4'b0000;
	// an analogue game's axes come from controllers of their own on buses 2 and 3, player 1's and player 2's (the same)
	wire        ana = hdr_flags[2:1] != 2'd0;
	wire [3:0]  ana_bus = ana ? 4'b1100 : 4'b0000;
	// a trackball game's (Sega Bass Fishing Challenge) are mice there, with the motion in pad_axis
	wire [3:0]  mou_bus = (hdr_flags[2:1] == 2'd3) ? 4'b1100 : 4'b0000;
	logic [3:0] mou_take;
	assign trk_take = mou_take[3:2];
	logic [15:0] mpad [0:3];
	logic [31:0] maxis [0:3];
	always_comb
	begin
		mpad[0] = pad[0]; mpad[1] = pad[1];
		mpad[2] = ana ? pad[0] : pad[2]; mpad[3] = ana ? pad[1] : pad[3];
		maxis[0] = 32'h8080_8080; maxis[1] = 32'h8080_8080;
		maxis[2] = ana ? pad_axis[0] : 32'h8080_8080; maxis[3] = ana ? pad_axis[1] : 32'h8080_8080;
	end
	holly_maple u_maple (
		.clk, .rst(rst_core), .start(md_start), .mdstar, .mmsel, .present(pad_present | gun_bus | ana_bus), .pad(mpad), .done(md_done),
		.axis(maxis), .gun(gun_bus), .gun_trig({gun_trig, 2'b00}), .mouse(mou_bus), .mou_take, .occ_set(lg_set), .occ_bus(lg_bus), .occ_end(lg_vbo),
		.m_rd(m_rd[10]), .m_we(m_we[10]), .m_addr(m_addr[10]), .m_burst(m_burst[10]), .m_wdata(m_wdata[10]),
		.m_be(m_be[10]), .m_busy(m_busy[10]), .m_rvalid(m_rvalid[10]), .m_rdata(r_maple)
	);
	holly_g2dma u_g2 (
`ifdef AW_DBGG2
		.slow(hdr_flags[7]),               // a debug build's G2 bus time: the header's bit 7 (a test MRA's)
`endif
		.clk, .rst(rst_core), .start(ad_start), .adstag, .adstar, .adlen, .addir, .done(ad_done),
		.m_rd(m_rd[11]), .m_we(m_we[11]), .m_addr(m_addr[11]), .m_burst(m_burst[11]), .m_wdata(m_wdata[11]),
		.m_be(m_be[11]), .m_busy(m_busy[11]), .m_rvalid(m_rvalid[11]), .m_rdata(r_g2)
	);
	assign nrm_ev = pvr_ev;

	// the loader while rst is held; then the header read
	logic [1:0] hph;                    // 0 read it, 1 wait, 3 clear video memory, 2 done
	logic       hbeat;
	// Video memory is cleared before the machine starts. Between the BIOS's backup notice and their first picture the
	// games point the display at a frame buffer nothing has written yet (FB_R_SOF1 = 0, read-out on); the frame-buffer
	// copy then showed whatever DDR3 held there (the board: a grey and yellow garbage picture; Flycast and the
	// simulation, whose memories start at zero: black).
	logic [19:0] vclr;                  // the word being cleared
	wire         vclr_on = !rst_ld && (hph == 2'd3);
	// A reset while the machine runs (another game loaded, the OSD's reset) catches masters in the middle of bursts: the
	// arbiter ends those (flush) and says when nothing of theirs is in flight (quiet); only then is the header read and
	// the machine let go. Without it the port stayed with a master that would never finish: no header, no machine. The
	// scan-out (master 0) is not reset with the machine.
	logic [N-1:0] arb_quiet;
	logic         all_quiet;
	wire  [N-1:0] arb_keep = (N'(1) << 12) | N'(1);     // the loader's master and the scan-out's are not flushed
	wire  [N-1:0] arb_flush = ~arb_keep & {N{rst_core}};
	always_ff @(posedge clk) all_quiet <= &(arb_quiet | (N'(1) << 12) | N'(1)) && sd_quiet_all;
	// the backup SRAM's saving and restoring has the loader's master while the machine is held (and the loader is not
	// writing) or runs with its header read and video memory cleared
	logic        nv_m_rd, nv_m_we, nv_busy;
	logic [25:0] nv_m_addr;
	logic [63:0] nv_m_wdata;
	logic  [7:0] nv_m_be;
	wire         nv_own = rst_ld ? !ld_we : (hph == 2'd2);
	wire         nv_on = nv_m_rd || nv_m_we;
	aw_nvram #(.SRAM_BASE(SRAM_BASE)) u_nvram (
		.clk, .rst(rst_mem), .clr(nv_clr), .dl(nv_dl), .wr(nv_wr), .ul(nv_ul), .addr(nv_addr), .wdata(nv_wdata),
		.rdata(nv_rdata), .stall(nv_stall), .busy(nv_busy), .own(nv_own), .m_rd(nv_m_rd), .m_we(nv_m_we),
		.m_addr(nv_m_addr), .m_wdata(nv_m_wdata), .m_be(nv_m_be), .m_busy(m_busy[12]), .m_rvalid(m_rvalid[12] && nv_own),
		.m_rdata(m_rdata)
	);
	assign sram_wr = m_we[1] && !m_busy[1] && ((m_addr[1] - SRAM_BASE) < 26'd16384);
	assign m_rd[12] = nv_on ? nv_m_rd : rst_ld ? 1'b0 : (hph == 2'd0 && all_quiet);
	assign m_we[12] = nv_on ? nv_m_we : rst_ld ? ld_we : vclr_on;
	assign m_addr[12] = nv_on ? nv_m_addr : rst_ld ? ld_addr : vclr_on ? VRAM_BASE + {6'd0, vclr} : HDR_BASE;
	assign m_burst[12] = (nv_on || rst_ld || vclr_on) ? 8'd1 : 8'd2;
	assign m_wdata[12] = nv_on ? nv_m_wdata : vclr_on ? 64'd0 : ld_data;
	assign m_be[12] = nv_on ? nv_m_be : vclr_on ? 8'hFF : ld_be;
	assign ld_busy = m_busy[12] || nv_on;
	always_ff @(posedge clk)
	begin
		if (rst) begin hph <= 2'd0; hbeat <= 1'b0; rst_core <= 1'b1; end
		else case (hph)
			2'd0: if (all_quiet && !m_busy[12]) hph <= 2'd1;
			2'd1:
				if (m_rvalid[12])
				begin
					hbeat <= 1'b1;
					if (!hbeat) begin hdr_ok <= m_rdata[31:0] == 32'h3147_5741; cart_key <= m_rdata[39:32]; end
					else begin cart_size <= m_rdata[31:0]; hdr_flags <= m_rdata[39:32]; hph <= 2'd3; vclr <= 20'd0; end
				end
			2'd3:
				if (!m_busy[12])
				begin
					vclr <= vclr + 20'd1;
					if (&vclr) begin hph <= 2'd2; rst_core <= 1'b0; end
				end
			default: ;
		endcase
	end

	// ---------------------------------------------------------------- main RAM in SDRAM (AW_MAIN_SDRAM)
	// The CPU's bus and the DMA engines that reach main RAM (CH2, the cartridge, the G2 DMA, Maple) send what is main
	// RAM's to sdram_main.sv, by address (a burst never leaves main RAM), the rest to DDR3 as before. None of them has
	// both outstanding (each has a read's data in before it writes elsewhere), so its read data come from one side at a
	// time. The second-level cache's tokens come from the DMA engines' write beats there (taken: the beat is written
	// before anything after it is read). The machine is let go only once nothing of theirs is in flight there either.
	logic [N-1:0] a_rd, a_we, a_busy, a_rvalid;
	logic         sd_quiet_all;
`ifdef AW_MAIN_SDRAM
	localparam logic [4:0][3:0] SM = {4'd10, 4'd11, 4'd9, 4'd8, 4'd1};   // port k's master (the CPU's bus first)
	logic [4:0]       s_rd, s_we, s_wrap, s_busy, s_rvalid, s_quiet, s_wport;
	logic [4:0][20:0] s_addr;
	logic [4:0][7:0]  s_burst, s_be;
	logic [4:0][63:0] s_wdata;
	logic [63:0]      s_rdata;
	logic             s_wev, s_ready;
	logic [20:0]      s_wword;
	logic [N-1:0]     to_sd;
	always_comb
	begin
		a_rd = m_rd; a_we = m_we; m_busy = a_busy; m_rvalid = a_rvalid; to_sd = '0;
		for (int k = 0; k < 5; k++)
		begin
			logic [25:0] o;
			o = m_addr[SM[k]] - MAIN_BASE;
			to_sd[SM[k]] = o[25:21] == 5'd0;
			s_rd[k] = m_rd[SM[k]] && to_sd[SM[k]];
			s_we[k] = m_we[SM[k]] && to_sd[SM[k]];
			s_addr[k] = o[20:0];
			s_burst[k] = m_burst[SM[k]];
			s_wdata[k] = m_wdata[SM[k]];
			s_be[k] = m_be[SM[k]];
			a_rd[SM[k]] = m_rd[SM[k]] && !to_sd[SM[k]];
			a_we[SM[k]] = m_we[SM[k]] && !to_sd[SM[k]];
			m_busy[SM[k]] = to_sd[SM[k]] ? s_busy[k] : a_busy[SM[k]];
			m_rvalid[SM[k]] = a_rvalid[SM[k]] || s_rvalid[k];
		end
		s_wrap = {4'd0, bus_wrap};
	end
	sdram_main #(.NP(5)) u_sdram (
		.clk, .rst(rst_mem), .p_rd(s_rd), .p_we(s_we), .p_wrap(s_wrap), .p_addr(s_addr), .p_burst(s_burst),
		.p_wdata(s_wdata), .p_be(s_be), .p_busy(s_busy), .p_rvalid(s_rvalid), .p_rdata(s_rdata),
		.p_flush({5{rst_core}}), .p_quiet(s_quiet), .w_ev(s_wev), .w_word(s_wword), .w_port(s_wport), .ready(s_ready),
		.sd_a, .sd_ba, .sd_cmd, .sd_dq_o, .sd_dq_oe, .sd_dq_i
	);
	assign r_bus   = s_rvalid[0] ? s_rdata : m_rdata;
	assign r_ch2   = s_rvalid[1] ? s_rdata : m_rdata;
	assign r_cart  = s_rvalid[2] ? s_rdata : m_rdata;
	assign r_g2    = s_rvalid[3] ? s_rdata : m_rdata;
	assign r_maple = s_rvalid[4] ? s_rdata : m_rdata;
	assign sd_inv = s_wev && !s_wport[0];                   // (the CPU's own writes: its cache has them)
	assign sd_inv_word = MAIN_BASE + {5'd0, s_wword};
	assign sd_quiet_all = &s_quiet && s_ready;
`elsif AW_SND_SDRAM
	// Sound RAM in the SDRAM module (aica_sdram.sv, AW_SND_SDRAM): the CPU's bus and the G2 DMA send what is sound
	// RAM's there, by address (a burst never leaves sound RAM), the rest to DDR3 as before; neither has both
	// outstanding. The AICA's voices and its ARM have ports of their own there (aica_top.sv), so no DDR3 access is
	// sound's any more: the AICA's DDR3 master (2) is idle, and nothing follows sound RAM's writes.
	localparam logic [1:0][3:0] SS = {4'd11, 4'd1};         // port k's master (the CPU's bus first)
	logic [1:0]       sq_rd, sq_we, sq_busy, sq_rvalid, sq_quiet;
	logic [1:0][17:0] sq_addr;
	logic [1:0][7:0]  sq_burst, sq_be;
	logic [1:0][63:0] sq_wdata;
	logic [63:0]      sq_rdata;
	logic             sq_ready;
	always_comb
	begin
		a_rd = m_rd; a_we = m_we; m_busy = a_busy; m_rvalid = a_rvalid; to_sn = '0;
		for (int k = 0; k < 2; k++)
		begin
			logic [25:0] o;
			o = m_addr[SS[k]] - SND_BASE;
			to_sn[SS[k]] = o[25:18] == 8'd0;
			sq_rd[k] = m_rd[SS[k]] && to_sn[SS[k]];
			sq_we[k] = m_we[SS[k]] && to_sn[SS[k]];
			sq_addr[k] = o[17:0];
			sq_burst[k] = m_burst[SS[k]];
			sq_wdata[k] = m_wdata[SS[k]];
			sq_be[k] = m_be[SS[k]];
			a_rd[SS[k]] = m_rd[SS[k]] && !to_sn[SS[k]];
			a_we[SS[k]] = m_we[SS[k]] && !to_sn[SS[k]];
			m_busy[SS[k]] = to_sn[SS[k]] ? sq_busy[k] : a_busy[SS[k]];
			m_rvalid[SS[k]] = a_rvalid[SS[k]] || sq_rvalid[k];
		end
	end
	aica_sdram u_sndram (
		.clk, .rst(rst_mem),
		.v_req(sn_vreq), .v_addr(sn_vaddr), .v_byte(sn_vbyte), .v_ack(sn_vack), .v_data(sn_vdata),
		.a_req(sn_areq), .a_we(sn_awe), .a_n4(sn_an4), .a_addr(sn_aaddr), .a_wdata(sn_awdata), .a_be(sn_abe),
		.a_ack(sn_aack), .a_rdata(sn_ardata),
		.p_rd(sq_rd), .p_we(sq_we), .p_addr(sq_addr), .p_burst(sq_burst), .p_wdata(sq_wdata), .p_be(sq_be), .p_busy(sq_busy),
		.p_rvalid(sq_rvalid), .p_rdata(sq_rdata), .p_flush({2{rst_core}}), .p_quiet(sq_quiet), .ready(sq_ready),
		.sd_a, .sd_ba, .sd_cmd, .sd_dq_o, .sd_dq_oe, .sd_dq_i, .dbg()
	);
	assign r_bus = sq_rvalid[0] ? sq_rdata : m_rdata;
	assign r_ch2 = m_rdata;
	assign r_cart = m_rdata;
	assign r_g2 = sq_rvalid[1] ? sq_rdata : m_rdata;
	assign r_maple = m_rdata;
	assign sd_inv = fw_take;
	assign sd_inv_word = fw_cur;
	assign sd_quiet_all = &sq_quiet && sq_ready;
`else
	assign a_rd = m_rd;
	assign a_we = m_we;
	assign m_busy = a_busy;
	assign m_rvalid = a_rvalid;
	assign r_bus = m_rdata;
	assign r_ch2 = m_rdata;
	assign r_cart = m_rdata;
	assign r_g2 = m_rdata;
	assign r_maple = m_rdata;
	assign sd_inv = fw_take;
	assign sd_inv_word = fw_cur;
	assign sd_quiet_all = 1'b1;
`endif

	// ---------------------------------------------------------------- DDR3
	logic [N-1:0] arb_wovr;
	always_ff @(posedge clk) arb_wovr <= ({N{ddr_wovr[0]}} & (N'(1) << 3 | N'(1) << 6 | N'(1) << 13)) | ({N{ddr_wovr[1]}} & N'(2));
	logic [N-1:0] arb_rdhi;             // ddr_wovr bit 2: the CH2 DMA's reads (master 8) ahead of the renderer's
	always_ff @(posedge clk) arb_rdhi <= {N{ddr_wovr[2]}} & (N'(1) << 8);
	aw2d_ddrarb #(.N(N), .AW(26), .BASE(29'h400_0000), .URGW(N'(2))) u_arb (   // URGW: the CPU bus's writes (master 1)
		.clk, .rst(rst_mem), .wovr(arb_wovr), .rdhi(arb_rdhi), .flush(arb_flush), .quiet(arb_quiet),
		.m_rd(a_rd), .m_we(a_we), .m_addr, .m_burst, .m_wdata, .m_be, .m_busy(a_busy), .m_rvalid(a_rvalid), .m_rdata,
		.ddr_busy, .ddr_burst, .ddr_addr, .ddr_dout, .ddr_dout_ready, .ddr_rd, .ddr_din, .ddr_be, .ddr_we,
		.w_take(a_wtake), .w_own(a_wown), .dbg()
	);
`ifndef AW_MAIN_SDRAM
	// synthesis translate_off
`ifdef AW_SND_SDRAM
	wire [N-1:0] m_wtk = m_we & ~m_busy & ~to_sn;           // (DDR3's write beats: not the ones the SDRAM takes)
`else
	wire [N-1:0] m_wtk = m_we & ~m_busy;
`endif
	// the video memory copy's write follower (vw_take, above): the same beats as the masters' busy says, but for a
	// flushed master's closing ones
	always_ff @(posedge clk)
		if (!rst_mem && (|m_wtk && !vw_take || |m_wtk && m_wtk != a_wown ||
		                 vw_take && !(|m_wtk) && !(|(arb_flush & a_wown))))
			$fatal(1, "aw_sys: the arbiter's w_take / w_own differ from the write beats the masters see taken");
	// synthesis translate_on
`endif

	// ---------------------------------------------------------------- debug
	// the CPU's last retired PC (crossed loosely: for the overlay and the bench)
	always_ff @(posedge clk_cpu) if (ret_valid) pc_c <= ret_pc;
	always_ff @(posedge clk) begin pc_s1 <= pc_c; pc_s2 <= pc_s1; end
	assign dbg = {pc_s2, unmapped, aica_dbg, pvr_dbg};
	assign dbg2 = {sb_dbg, pvr_dbg[47:16]};
endmodule
`default_nettype wire
