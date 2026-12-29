// aw_bus.sv: the SH-4's bus on the system side (behind cpu_bridge.sv). Takes the CPU's requests in order, as
// sh4_cache.sv makes them (a single access answered once; a line read, 32 bytes, answered by 8 longwords from the one
// asked for, wrapping; a line write, 8 beats each with its address, answered once), and sends each where the
// Atomiswave's address map (MAME's aw_map, Flycast's) has it. Physical addresses (29 bits):
//   area 0  0x00000000-0x001FFFFF  BIOS flash (128 KB, mirrored), DDR3, read only
//           0x00200000-0x003FFFFF  backup SRAM (128 KB, mirrored), DDR3
//           0x005F6800-0x005F7FFF  Holly's system block (dev 0), the cartridge board at 0x005F7000-0x005F70FF (dev 1)
//           0x005F8000-0x005F9FFF  the PowerVR2's registers, palette, fog table (dev 2)
//           0x00600000-0x006007FF  the Atomiswave's I/O registers (dev 3)
//           0x00700000-0x00707FFF  the AICA's registers (dev 4)
//           0x00710000-0x0071000F  the AICA's RTC (dev 5)
//           0x00800000-0x00FFFFFF  sound RAM (2 MB, mirrored), DDR3
//           (address bit 25 is a mirror throughout)
//   area 1  0x04000000-0x04FFFFFF  video memory over the 64-bit path (8 MB, mirrored; also 0x06...), DDR3
//           0x05000000-0x05FFFFFF  video memory over the 32-bit path (also 0x07...): offset o is at 64-bit word o[21:2],
//                                  in the half o[22] (Flycast's pvr_map32)
//   area 3  0x0C000000-0x0FFFFFFF  main RAM (16 MB, mirrored), DDR3
//   area 4  0x10000000-0x107FFFFF  the tile accelerator's polygon FIFO (to the TA stream, tw_*)
//           0x10800000-0x10FFFFFF  the YUV converter (written words dropped)
//           0x11000000-0x11FFFFFF  video memory over the texture path, 64 or 32 bits wide by SB_LMMODE0 (0x13...:
//                                  SB_LMMODE1; 0x12... mirrors 0x10...)
//   area 6  0x18000000-0x1BFFFFFF  FSCA's sine table (dev 6): its reads end at sh4_fsca.sv, beside the CPU
// Anything else reads 0 and ignores writes. Register devices (dev 0-6) share r_*: r_req is held until the device
// answers with r_ack (and r_rdata, the longword at r_addr & ~3, for a read). Every answer to the CPU is the aligned
// longword with its bytes in their lanes; writes carry their strobes.
//
// DDR3 (one master; 64-bit words from byte 0x20000000): a single access is one beat (32-bit path: the bank's half);
// a line read one burst of 4 beats (8 on the 32-bit path), the longwords going back to the CPU from the one asked for as
// soon as their beat is in; a line write is gathered whole, then written as one burst. Writes are answered when the
// burst's last beat is taken.
//
// The second-level cache (L2_EN): main RAM's lines (32 bytes) in block RAM on this side, 128 KB direct-mapped. A DDR3
// read takes some 25 clocks to come back, a line found here 2, and a game that walks more data than the SH-4's 16 KB
// holds (Metal Slug 6's loader goes through a 135 KB table for every 128 bytes it loads) spent four fifths of its
// time waiting. It holds what DDR3 holds: a read that misses fills its line (a single read too), a line write
// puts its line in, a single write changes the line if it is here, and all go on to DDR3 as before. Anything else
// that writes main RAM (l2_inv, a beat of the cartridge's, Maple's or the G2 DMA at DDR3 word l2_inv_word) takes
// that beat's line out: the lines wait in a queue of four for the tags' write port, and while any waits nothing is
// found here; a line being filled when its own index comes is not marked valid. A fifth waiting, or reset, empties
// the whole cache instead, a sweep of the tags during which nothing is found or put in. (Emptying it at every such
// beat, as this first did, left it empty all through Metal Slug 6's loading, which streams from the cartridge.)
// Reading ahead: a read that misses the line after the last one that missed is one DDR3 burst of four lines, the three
// after it put in beside it (most of a DDR3 read's time is its latency: four lines take a third longer than one).
// A walk through memory larger than the cache (that loader's tables, data a DMA has just brought) then waits for
// DDR3 once in four lines. Another's write during such a burst leaves all four out.
//
// With the cache on the CPU's side (sh4_l2.sv; L2_EN 0 here) the reading ahead is asked for: a line read of main RAM
// with size 3 is one DDR3 burst of four lines, answered by the first line's 8 longwords as ever (from the one asked
// for, wrapping) and then the 24 of the three lines after it, in order.
`default_nettype none
module aw_bus #(
	parameter logic [25:0] MAIN_BASE = 26'h300_0000,    // 64-bit word addresses in the window at byte 0x20000000
	parameter logic [25:0] VRAM_BASE = 26'h320_0000,
	parameter logic [25:0] SND_BASE  = 26'h330_0000,
	parameter logic [25:0] BIOS_BASE = 26'h334_0000,
	parameter logic [25:0] SRAM_BASE = 26'h334_4000,
	parameter bit L2_EN = 1'b1,
	parameter bit SDW = 1'b0,          // main RAM in SDRAM (sdram_main.sv): a line read of it wraps from the beat asked for
	parameter int AL = 8               // lines a read ahead brings (size 3: sh4_l2.sv's AL)
) (
	input  logic        clk,
	input  logic        rst,

	// the CPU's requests and answers (cpu_bridge.sv)
	input  logic        q_valid,
	output logic        q_take,
	input  logic        q_write,
	input  logic        q_burst,
	input  logic [1:0]  q_size,
	input  logic [28:0] q_addr,
	input  logic [31:0] q_wdata,
	input  logic [3:0]  q_wstrb,
	output logic        a_push,
	input  logic        a_slow,         // hold a read-ahead's answers back (the first line's go regardless)
	output logic [31:0] a_data,
	output logic        a_pair,         // two longwords: a read-ahead line's DDR3 beat
	output logic [31:0] a_data2,

	input  logic        lmmode0,
	input  logic        lmmode1,
	input  logic        l2_inv,         // another master wrote DDR3 word l2_inv_word this clock
	input  logic [25:0] l2_inv_word,
	input  logic        l2_dis,         // the cache off (the OSD); switching it on again empties it first

	// register devices
	output logic [6:0]  r_req,          // one per device, held until its r_ack
	output logic        r_we,
	output logic [28:0] r_addr,
	output logic [31:0] r_wdata,
	output logic [3:0]  r_be,
	input  logic        r_ack,          // the devices' acks, ORed
	input  logic [31:0] r_rdata,        // the answering device's data (the top multiplexes by r_req)

	// the tile accelerator's FIFO
	output logic        tw_valid,
	input  logic        tw_ready,
	output logic [31:0] tw_data,
	output logic        tw_last,        // the last word of a 32-byte block (or a single word)

	// DDR3
	output logic        m_rd,
	output logic        m_we,
	output logic [25:0] m_addr,
	output logic [7:0]  m_burst,
	output logic        m_wrap,         // (SDW) a line read wraps within its line (sdram_main.sv's p_wrap)
	output logic [63:0] m_wdata,
	output logic [7:0]  m_be,
	input  logic        m_busy,
	input  logic        m_rvalid,
	input  logic [63:0] m_rdata,

	output logic [31:0] dbg_unmapped,   // the last address that went nowhere
	output logic [31:0] dbg_mem         // the CPU's line reads of DDR3: clocks to the first beat, averaged (8 bits) and
	                                    // the most in the last 2^20 clocks (8), and how many there were in them (16)
);
	// ---------------------------------------------------------------- where an address goes
	typedef enum logic [2:0] { T_NONE, T_DDR, T_DDR32, T_REG, T_TA, T_YUV, T_ROM } tgt_t;
	tgt_t       d_tgt;
	logic [25:0] d_word;                // DDR3 word (T_DDR, T_DDR32, T_ROM)
	logic       d_lane;                 // T_DDR32: the half
	logic [2:0] d_dev;                  // T_REG
	always_comb
	begin
		logic [28:0] a;
		a = q_addr;
		d_tgt = T_NONE; d_word = '0; d_lane = 1'b0; d_dev = 3'd0;
		case (a[28:26])
			3'd0:
				if (a[24:21] == 4'd0) begin d_tgt = T_ROM; d_word = BIOS_BASE + {12'd0, a[16:3]}; end
				else if (a[24:21] == 4'd1) begin d_tgt = T_DDR; d_word = SRAM_BASE + {12'd0, a[16:3]}; end
				else if (a[24:23] == 2'b01) begin d_tgt = T_DDR; d_word = SND_BASE + {8'd0, a[20:3]}; end
			3'd1:
				if (!a[24]) begin d_tgt = T_DDR; d_word = VRAM_BASE + {6'd0, a[22:3]}; end
				else begin d_tgt = T_DDR32; d_word = VRAM_BASE + {6'd0, a[21:2]}; d_lane = a[22]; end
			3'd3: begin d_tgt = T_DDR; d_word = MAIN_BASE + {5'd0, a[23:3]}; end
			3'd4:
				if (!a[24]) d_tgt = a[23] ? T_YUV : T_TA;
				else if (a[25] ? !lmmode1 : !lmmode0) begin d_tgt = T_DDR; d_word = VRAM_BASE + {6'd0, a[22:3]}; end
				else begin d_tgt = T_DDR32; d_word = VRAM_BASE + {6'd0, a[21:2]}; d_lane = a[22]; end
			3'd6: begin d_tgt = T_REG; d_dev = 3'd6; end
			default: ;
		endcase
		// the registers between 0x005F6800 and 0x00710010 (bit 25 a mirror)
		if (a[28:26] == 3'd0)
		begin
			if (a[24:0] >= 25'h05F_6800 && a[24:0] < 25'h05F_8000) begin d_tgt = T_REG; d_dev = (a[24:8] == 17'h05F70) ? 3'd1 : 3'd0; end
			else if (a[24:0] >= 25'h05F_8000 && a[24:0] < 25'h05F_A000) begin d_tgt = T_REG; d_dev = 3'd2; end
			else if (a[24:11] == 14'h0C00) begin d_tgt = T_REG; d_dev = 3'd3; end        // 0x00600000-0x006007FF
			else if (a[24:15] == 10'h0E0) begin d_tgt = T_REG; d_dev = 3'd4; end         // 0x00700000-0x00707FFF
			else if (a[24:4] == 21'h07_1000) begin d_tgt = T_REG; d_dev = 3'd5; end      // 0x00710000-0x0071000F
		end
	end

	// ---------------------------------------------------------------- the transaction
	typedef enum logic [3:0] { S_IDLE, S_SRD, S_SRDW, S_SWR, S_LRD, S_LRDW, S_LWG, S_LWDDR, S_LWTA, S_REG, S_ANS, S_L2A, S_L2B, S_L2R } st_t;
	st_t st;
	tgt_t       tgt;
	logic [25:0] word;
	logic       lane;
	logic [2:0] dev;
	logic [28:0] addr;
	logic [31:0] wdata;
	logic [3:0]  wstrb;
	logic        write, burst;
	logic        rq_sent;                // S_REG: the strobe went out
	logic [31:0] ans;
	logic [3:0]  ls [0:7];              // the line's byte strobes (its longwords: lwe and lwo, below)
	logic [7:0]  got;
	logic [2:0]  first, k;              // line read: the longword asked for, the next to answer; line write: beats gathered
	logic [5:0]  nb;                    // beats of a burst given
	logic [25:0] lbase;                 // the line's first DDR3 word

	wire w_take = m_we && !m_busy;

	// the second-level cache
	logic        main;                  // this one is in main RAM (and L2_EN)
	logic        sfill;                 // a single read that fills its line
	logic        adone;                 // its answer has gone
	logic [7:0]  l2t_q;
	logic [63:0] l2d_q;
	logic [1:0]  ri;                    // the word being read, from the one asked for
	logic [2:0]  rc;                    // words taken
	logic        sw_on;                 // the sweep
	logic [11:0] sw_i;
	logic        tainted;               // memory was written by another since the fill's read went out
	wire  [11:0] l2_idx = addr[16:5];
	wire  [6:0]  l2_tag = addr[23:17];
	logic        iv;                    // another's write, a clock on: its line
	logic [11:0] iv_idx;
	logic [11:0] ivq [0:3];             // lines waiting to be taken out
	logic [2:0]  ivn;
	logic        fsm_tw;                // the transaction writes a tag this clock
	logic        dis_q;
	logic        pf;                    // this read brings four lines
	logic        ah;                    // the CPU's side asked for AL lines (size 3): one burst of 4 * AL beats
	logic        wm;                    // (SDW) a line read of main RAM: it starts at the beat asked for and wraps
`ifdef XP
	// the next line read ahead asked of DDR3 while this one's lines are still handed on: its latency passes behind them
	logic        pq;                    // the request waiting is one (a clock ago), ...
	logic [25:0] pq_base;               // ... its first DDR3 word
	logic        pre;                   // it is asked for
	logic [5:0]  pn;                    // its beats in
	logic        bsel;                  // the half of pfb that is this one's
	wire         ptake = (st == S_LRDW) && pq && !pre && m_rd && !m_busy;
	wire         b2 = pre && (nb == 6'(4 * AL));                    // a beat that comes now is the next one's
	wire         pfin = (st == S_LRDW) && ah && adone && !a_slow && ({1'b0, nb} > 7'd4 + {1'b0, pj}) && (pj == 6'(4 * AL - 5));
	wire         chain = pfin && (pre || ptake);
`else
	wire         b2 = 1'b0;
`endif
	logic [5:0]  pj;                    // their longwords answered, after the first line's
	(* ramstyle = "MLAB, no_rw_check" *) `ifdef XP
	logic [63:0] pfb [0:63];   // the seven lines' beats, of two reads
	wire  [63:0] pfb_q = pfb[{bsel, 5'd4 + pj[4:0]}];
`else
	logic [63:0] pfb [0:31];   // the seven lines' beats
	wire  [63:0] pfb_q = pfb[5'd4 + pj[4:0]];
`endif
	//               // (read in one place: one read port)
	// The line's eight longwords, even and odd in two small memories (2026-12-20, room: 256 registers, each with its
	// own write choice, and four read multiplexers before). Each is written in one place (lw_we*, below) and read at
	// k: a longword is answered, sent to the TA or written to DDR3 as k walks the line (S_LWDDR steps k with nb).
	(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] lwe [0:3];
	(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] lwo [0:3];
	logic        lw_we0, lw_we1;
	logic [1:0]  lw_wa;
	logic [31:0] lw_wd0, lw_wd1;
	wire  [31:0] lw_e = lwe[k[2:1]];
	wire  [31:0] lw_o = lwo[k[2:1]];
	wire  [31:0] lw_k = k[0] ? lw_o : lw_e;
	logic [18:0] seq_last;              // the last line a miss brought
	wire  [18:0] pf_line = addr[23:5] + 19'(nb[3:2]);       // the line a beat of the burst belongs to
	wire         l2_off = sw_on || iv || (ivn != 3'd0) || l2_dis || dis_q;
	wire         l2_hit = !l2_off && l2t_q[7] && (l2t_q[6:0] == l2_tag);
	wire  [25:0] iv_d = l2_inv_word - MAIN_BASE;
	wire         lfull = &{ls[0], ls[1], ls[2], ls[3], ls[4], ls[5], ls[6], ls[7]};
	logic [31:0] l2_old, l2_mrg;
	logic        l2t_we, l2d_we;
	logic [11:0] l2t_wa;
	logic [7:0]  l2t_wd;
	logic [13:0] l2d_wa;
	logic [63:0] l2d_wd;
	always_comb
	begin
		l2_old = lane ? l2d_q[63:32] : l2d_q[31:0];
		for (int i = 0; i < 4; i++) l2_mrg[8*i +: 8] = wstrb[i] ? wdata[8*i +: 8] : l2_old[8*i +: 8];
		l2t_we = sw_on || (ivn != 3'd0); l2t_wa = sw_on ? sw_i : ivq[0]; l2t_wd = 8'd0;
		fsm_tw = 1'b0;
		l2d_we = 1'b0; l2d_wa = {pf_line[11:0], nb[1:0]}; l2d_wd = m_rdata;
		if (main)
			case (st)
				S_L2B:
					if (write && l2_hit)
					begin
						l2d_we = 1'b1; l2d_wa = {l2_idx, addr[4:3]};
						l2d_wd = lane ? {l2_mrg, l2d_q[31:0]} : {l2d_q[63:32], l2_mrg};
					end
				S_LRDW:
					if (m_rvalid)
					begin
						l2d_we = 1'b1;
						if (nb[1:0] == 2'd3 && !sw_on) begin fsm_tw = 1'b1; l2t_we = 1'b1; l2t_wa = pf_line[11:0]; l2t_wd = {!tainted && !l2_off, pf_line[18:12]}; end
					end
				S_LWDDR:
					if (w_take)
					begin
						l2d_we = 1'b1; l2d_wd = m_wdata;
						if (nb[1:0] == 2'd3 && !sw_on) begin fsm_tw = 1'b1; l2t_we = 1'b1; l2t_wa = l2_idx; l2t_wd = {lfull && !l2_off, l2_tag}; end
					end
				default: ;
			endcase
	end
	// (The memories exist only with L2_EN: left to be optimised away they were still inferred first, 132 blocks
	// that counted against the chip's while Quartus decided which small memories to build from registers.)
	generate if (L2_EN) begin : g_l2
		(* ramstyle = "M10K" *) logic [7:0]  l2t [0:4095];      // valid, the address's bits 23:17
		(* ramstyle = "M10K" *) logic [63:0] l2d [0:16383];
		always_ff @(posedge clk)
		begin
			if (l2t_we) l2t[l2t_wa] <= l2t_wd;
			l2t_q <= l2t[l2_idx];
			if (l2d_we) l2d[l2d_wa] <= l2d_wd;
			l2d_q <= l2d[{l2_idx, addr[4:3] + ri}];
		end
	end else begin : g_nol2
		always_comb begin l2t_q = 8'd0; l2d_q = 64'd0; end
	end endgenerate
	wire r_take = m_rd && !m_busy;
`ifdef L2_STATS
`ifndef L2_STATS_LOG
`define L2_STATS_LOG 26
`endif
	longint unsigned c_clk, c_lh, c_lm, c_sh, c_sm, c_wh, c_wm, c_lw, c_sw, c_iv, c_th, c_tm, c_off, c_busy, c_other, c_pf;
	logic washit;
	always_ff @(posedge clk)
	begin
		c_clk <= c_clk + 1;
		if (st != S_IDLE) c_busy <= c_busy + 1;
		if (st != S_IDLE && main && !write && burst) begin if (washit) c_th <= c_th + 1; else c_tm <= c_tm + 1; end
		if (st != S_IDLE && !main) c_other <= c_other + 1;
		if (st == S_L2B)
		begin
			washit <= l2_hit;
			if (l2_off) c_off <= c_off + 1;
			if (write) begin if (l2_hit) c_wh <= c_wh + 1; else c_wm <= c_wm + 1; end
			else if (burst) begin if (l2_hit) c_lh <= c_lh + 1; else c_lm <= c_lm + 1; end
			else begin if (l2_hit) c_sh <= c_sh + 1; else c_sm <= c_sm + 1; end
		end
		if (st == S_LWG && main) c_lw <= c_lw + 1;
		if (st == S_LRD && r_take && pf) c_pf <= c_pf + 1;
		if (sw_on && sw_i == 0) c_sw <= c_sw + 1;
		if (iv) c_iv <= c_iv + 1;
		if (c_clk[`L2_STATS_LOG:0] == 0)
		begin
			$display("L2: line hit %0d miss %0d (clocks %0d / %0d), single hit %0d miss %0d, write hit %0d miss %0d, lwg clocks %0d, sweeps %0d, inv %0d, off %0d, busy %0d other %0d of %0d, read ahead %0d",
				c_lh, c_lm, c_th, c_tm, c_sh, c_sm, c_wh, c_wm, c_lw, c_sw, c_iv, c_off, c_busy, c_other, c_clk, c_pf);
			c_lh <= 0; c_lm <= 0; c_th <= 0; c_tm <= 0; c_sh <= 0; c_sm <= 0; c_wh <= 0; c_wm <= 0; c_lw <= 0; c_sw <= 0; c_iv <= 0; c_off <= 0; c_busy <= 0; c_other <= 0;
		end
	end
`endif

	always_comb
	begin
		q_take = 1'b0;
		m_rd = 1'b0; m_we = 1'b0; m_addr = word; m_burst = 8'd1; m_wdata = '0; m_be = 8'h00; m_wrap = 1'b0;
		tw_valid = 1'b0; tw_data = lw_k; tw_last = 1'b0;
		r_req = '0;
		case (st)
			S_IDLE: q_take = q_valid;
			S_SRD:  m_rd = 1'b1;
			S_SWR:
			begin
				m_we = 1'b1;
				m_wdata = {wdata, wdata};
				m_be = lane ? {wstrb, 4'h0} : {4'h0, wstrb};
			end
			S_LRD:
			begin
				m_rd = 1'b1;
				m_addr = wm ? lbase + {24'd0, first[2:1]} : lbase;
				m_wrap = wm;
				m_burst = (tgt == T_DDR32) ? 8'd8 : ah ? 8'(4 * AL) : pf ? 8'd16 : 8'd4;
			end
			S_LWG: q_take = q_valid;
`ifdef XP
			S_LRDW:
			begin
				m_rd = pq && !pre;
				m_addr = pq_base;
				m_burst = 8'(4 * AL);
				q_take = chain;
			end
`endif
			S_LWDDR:
			begin
				m_we = 1'b1;
				m_addr = lbase;
				if (tgt == T_DDR32)
				begin
					m_burst = 8'd8;
					m_wdata = {lw_k, lw_k};                    // (k is nb here)
					m_be = lane ? {ls[nb[2:0]], 4'h0} : {4'h0, ls[nb[2:0]]};
				end
				else
				begin
					m_burst = 8'd4;
					m_wdata = {lw_o, lw_e};                    // (k is 2 nb here)
					m_be = {ls[{nb[1:0], 1'b1}], ls[{nb[1:0], 1'b0}]};
				end
			end
			S_LWTA:
			begin
				tw_valid = (tgt == T_TA);
				tw_data = lw_k;
				tw_last = (k == 3'd7);
			end
			S_REG: r_req[dev] = !rq_sent;
			default: ;
		endcase
		// a single word into the TA
		if (st == S_SWR && tgt == T_TA)
		begin
			m_we = 1'b0;
			tw_valid = 1'b1; tw_data = wdata; tw_last = 1'b1;
		end
	end
	assign r_we = write;
	assign r_addr = addr;
	assign r_wdata = wdata;
	assign r_be = wstrb;

	// the line's one write port (the writes the transaction makes, below)
	always_comb
	begin
		lw_we0 = 1'b0; lw_we1 = 1'b0; lw_wa = q_addr[4:3]; lw_wd0 = q_wdata; lw_wd1 = q_wdata;
		case (st)
			S_IDLE, S_LWG:      // a line write's longwords as they are gathered
				if (q_valid && (st == S_LWG || (q_burst && q_write))) begin lw_we0 = !q_addr[2]; lw_we1 = q_addr[2]; end
			S_L2B, S_L2R:       // a hit's beats from the second-level cache
				if ((st == S_L2R || (l2_hit && !write)) && !rc[2])
				begin
					lw_we0 = 1'b1; lw_we1 = 1'b1; lw_wa = addr[4:3] + rc[1:0]; lw_wd0 = l2d_q[31:0]; lw_wd1 = l2d_q[63:32];
				end
			S_LRDW:             // a line read's beats from DDR3
				if (m_rvalid)
				begin
					if (tgt == T_DDR32)
					begin
						lw_we0 = !nb[0]; lw_we1 = nb[0]; lw_wa = nb[2:1];
						lw_wd0 = lane ? m_rdata[63:32] : m_rdata[31:0]; lw_wd1 = lw_wd0;
					end
`ifdef XP
					else if (b2)
					begin
						lw_we0 = (pn[5:2] == 4'd0); lw_we1 = lw_we0; lw_wa = pn[1:0];
						lw_wd0 = m_rdata[31:0]; lw_wd1 = m_rdata[63:32];
					end
`endif
					else if (nb[5:2] == 4'd0)
					begin
						lw_we0 = 1'b1; lw_we1 = 1'b1; lw_wa = wm ? nb[1:0] + first[2:1] : nb[1:0];
						lw_wd0 = m_rdata[31:0]; lw_wd1 = m_rdata[63:32];
					end
				end
			default: ;
		endcase
	end
	always_ff @(posedge clk)
	begin
		if (lw_we0) lwe[lw_wa] <= lw_wd0;
		if (lw_we1) lwo[lw_wa] <= lw_wd1;
	end

	always_ff @(posedge clk)
	begin
		a_push <= 1'b0;
		a_pair <= 1'b0;
		case (st)
			S_IDLE:
				if (q_valid)
				begin
					tgt <= d_tgt; word <= d_word; dev <= d_dev;
					addr <= q_addr; wdata <= q_wdata; wstrb <= q_wstrb; write <= q_write; burst <= q_burst;
					lane <= (d_tgt == T_DDR32) ? d_lane : q_addr[2];
					rq_sent <= 1'b0;
					got <= '0;
					first <= q_addr[4:2];
					k <= q_addr[4:2];
					nb <= '0;
					// the line's first DDR3 word: 4 64-bit words (the 32-bit path: 8, one bank)
					lbase <= (d_tgt == T_DDR32) ? {d_word[25:3], 3'd0} : {d_word[25:2], 2'd0};
					if (d_tgt == T_NONE) dbg_unmapped <= {3'd0, q_addr};
					main <= L2_EN && (q_addr[28:26] == 3'd3);
					sfill <= 1'b0; adone <= 1'b0; ri <= 2'd0; rc <= 3'd0; pf <= 1'b0;
					ah <= !L2_EN && q_burst && !q_write && (q_size == 2'd3) && (d_tgt == T_DDR) && (q_addr[28:26] == 3'd3);
					wm <= SDW && q_burst && !q_write && (d_tgt == T_DDR) && (q_addr[28:26] == 3'd3);
					pj <= 6'd0;
`ifdef XP
					pq <= 1'b0; pre <= 1'b0; pn <= 6'd0;
`endif
					if (q_burst && q_write)
					begin
						ls[q_addr[4:2]] <= q_wstrb;
						k <= 3'd1;                              // beats gathered, the first one taken now
						st <= S_LWG;
					end
					else if (q_burst)
						st <= (d_tgt == T_DDR || d_tgt == T_DDR32 || d_tgt == T_ROM) ? S_LRD : S_ANS;
					else if (q_write)
						case (d_tgt)
							T_DDR, T_DDR32, T_TA: st <= S_SWR;
							T_REG: st <= S_REG;
							default: begin ans <= 32'd0; st <= S_ANS; end
						endcase
					else
						case (d_tgt)
							T_DDR, T_DDR32, T_ROM: st <= S_SRD;
							T_REG: st <= S_REG;
							default: begin ans <= 32'd0; st <= S_ANS; end
						endcase
					// main RAM: by the second-level cache (a line write goes there after it is gathered)
					if (L2_EN && (q_addr[28:26] == 3'd3) && !(q_burst && q_write)) st <= S_L2A;
				end
			S_L2A:
			begin
				ri <= 2'd1;
				st <= S_L2B;
			end
			S_L2B, S_L2R:
			begin
				if (st == S_L2R || (l2_hit && !write))
				begin
					if (!rc[2])
					begin
						got[{addr[4:3] + rc[1:0], 1'b0}] <= 1'b1;
						got[{addr[4:3] + rc[1:0], 1'b1}] <= 1'b1;
						rc <= rc + 3'd1;
						ri <= ri + 2'd1;
					end
				end
				if (st == S_L2B)
				begin
					if (write) st <= S_SWR;
					else if (!l2_hit)
					begin
						sfill <= !burst; st <= S_LRD;
						// the line after the last: four at once (not past the end of main RAM, not with the cache off)
						if (addr[23:5] == seq_last + 19'd1 && addr[23:5] <= 19'h7FFFC && !l2_off)
						begin pf <= 1'b1; seq_last <= addr[23:5] + 19'd3; end
						else seq_last <= addr[23:5];
					end
					else if (!burst)
					begin
						a_push <= 1'b1;
						a_data <= l2_old;
						st <= S_IDLE;
					end
					else st <= S_L2R;
				end
				else if (got[k])
				begin
					a_push <= 1'b1;
					a_data <= lw_k;
					k <= k + 3'd1;
					if (k + 3'd1 == first) st <= S_IDLE;
				end
			end
			S_SRD:
				if (r_take) st <= S_SRDW;
			S_SRDW:
				if (m_rvalid)
				begin
					a_push <= 1'b1;
					a_data <= lane ? m_rdata[63:32] : m_rdata[31:0];
					st <= S_IDLE;
				end
			S_SWR:
				if (tgt == T_TA ? tw_ready : w_take)
				begin
					a_push <= 1'b1; a_data <= 32'd0;
					st <= S_IDLE;
				end
			S_LRD:
				if (r_take) begin tainted <= 1'b0; st <= S_LRDW; end
			S_LRDW:
			begin
				if (m_rvalid)
				begin
					if (tgt == T_DDR32)
					begin
						got[nb[2:0]] <= 1'b1;
					end
					else if (b2) ;
					else if (nb[5:2] == 4'd0)
					begin
						// the line's beats: in order, or (wm) from the one asked for, wrapping
						logic [1:0] bj;
						bj = wm ? nb[1:0] + first[2:1] : nb[1:0];
						got[{bj, 1'b0}] <= 1'b1;
						got[{bj, 1'b1}] <= 1'b1;
					end
`ifdef XP
					if (b2 ? pn[5:2] != 4'd0 : (ah && nb[5:2] != 4'd0)) pfb[{bsel ^ b2, b2 ? pn[4:0] : nb[4:0]}] <= m_rdata;
					if (b2) pn <= pn + 6'd1; else nb <= nb + 6'd1;
`else
					if (ah && nb[5:2] != 4'd0) pfb[nb[4:0]] <= m_rdata;
					nb <= nb + 6'd1;
`endif
				end
				// answer the next longword once it is in (a single read that fills its line: the one, then the rest come)
`ifdef XB
				// (or the beat that brings it, straight on)
				if ((got[k] || (m_rvalid && !b2 && !wm && tgt != T_DDR32 && nb == {4'd0, k[2:1]})) && !adone)
				begin
					a_push <= 1'b1;
					a_data <= got[k] ? lw_k : k[0] ? m_rdata[63:32] : m_rdata[31:0];
`else
				if (got[k] && !adone)
				begin
					a_push <= 1'b1;
					a_data <= lw_k;
`endif
					k <= k + 3'd1;
					if (sfill) adone <= 1'b1;
					else if (k + 3'd1 == first) begin if (pf || ah) adone <= 1'b1; else st <= S_IDLE; end
				end
				// eight lines asked for: the other seven's beats, in order, as they are in (two longwords each)
				else if (ah && adone && !a_slow && {1'b0, nb} > 7'd4 + {1'b0, pj})
				begin
					a_push <= 1'b1;
					a_pair <= 1'b1;
					a_data <= pfb_q[31:0];
					a_data2 <= pfb_q[63:32];
					pj <= pj + 6'd1;
					if (pj == 6'(4 * AL - 5)) st <= S_IDLE;
				end
				if ((sfill || pf) && adone && nb == (pf ? 6'd16 : 6'd4)) st <= S_IDLE;
`ifdef XP
				pq <= ah && adone && !pre && !ptake && !pfin && q_valid && q_burst && !q_write && (q_size == 2'd3) && (q_addr[28:26] == 3'd3);
				pq_base <= {d_word[25:2], 2'd0};
				if (ptake) pre <= 1'b1;
				if (chain)
				begin
					// the next one, already asked for, takes this one's place
					st <= S_LRDW;
					addr <= q_addr; lane <= q_addr[2]; word <= d_word; lbase <= {d_word[25:2], 2'd0};
					first <= q_addr[4:2]; k <= q_addr[4:2];
					nb <= pn + 6'(m_rvalid && b2);
					for (int i = 0; i < 4; i++) got[2*i +: 2] <= {2{(6'(i) < pn) || (m_rvalid && b2 && pn == 6'(i))}};
					adone <= 1'b0; pj <= 6'd0; bsel <= !bsel; pre <= 1'b0; pn <= 6'd0; pq <= 1'b0;
				end
`endif
			end
			S_LWG:
				if (q_valid)
				begin
					ls[q_addr[4:2]] <= q_wstrb;
					k <= k + 3'd1;
					if (k == 3'd7)
					begin
						k <= 3'd0;
						nb <= '0;
						case (tgt)
							T_DDR, T_DDR32: st <= S_LWDDR;
							T_TA, T_YUV: st <= S_LWTA;
							default: begin ans <= 32'd0; st <= S_ANS; end
						endcase
					end
				end
			S_LWDDR:
				if (w_take)
				begin
					nb <= nb + 6'd1;
					k <= k + ((tgt == T_DDR32) ? 3'd1 : 3'd2);    // the next beat's longwords
					if (nb == ((tgt == T_DDR32) ? 6'd7 : 6'd3))
					begin
						a_push <= 1'b1; a_data <= 32'd0;
						st <= S_IDLE;
					end
				end
			S_LWTA:
				if (tgt != T_TA || tw_ready)
				begin
					k <= k + 3'd1;
					if (k == 3'd7)
					begin
						a_push <= 1'b1; a_data <= 32'd0;
						st <= S_IDLE;
					end
				end
			S_REG:
			begin
				rq_sent <= 1'b1;
				if (r_ack && rq_sent)
				begin
					a_push <= 1'b1;
					a_data <= r_rdata;
					st <= S_IDLE;
				end
			end
			S_ANS:
			begin
				// nothing there: one answer, or 8 for a line read
				a_push <= 1'b1;
				a_data <= 32'd0;
				k <= k + 3'd1;
				if (!(burst && !write) || k + 3'd1 == first) st <= S_IDLE;
			end
			default: st <= S_IDLE;
		endcase
		if (sw_on)
		begin
			sw_i <= sw_i + 12'd1;
			if (&sw_i) sw_on <= 1'b0;
		end
		// another's writes: the line a clock on, into the queue (not twice running), out when the tags' port is free
		iv <= L2_EN && l2_inv && (iv_d[25:21] == 5'd0);
		iv_idx <= iv_d[13:2];
		begin
			logic pop, push;
			pop = (ivn != 3'd0) && !sw_on && !fsm_tw;
			push = iv && !((ivn != 3'd0) && (ivq[ivn[1:0] - 2'd1] == iv_idx) && !(pop && ivn == 3'd1));
			if (pop) begin ivq[0] <= ivq[1]; ivq[1] <= ivq[2]; ivq[2] <= ivq[3]; end
			if (push && !(ivn == 3'd4 && !pop)) ivq[2'(ivn - 3'(pop))] <= iv_idx;
			ivn <= ivn + 3'(push) - 3'(pop);
			if (iv && (iv_idx == l2_idx || pf)) tainted <= 1'b1;
			if (sw_on) ivn <= 3'd0;
			if (push && ivn == 3'd4 && !pop) begin sw_on <= 1'b1; sw_i <= 12'd0; tainted <= 1'b1; ivn <= 3'd0; end
		end
		dis_q <= l2_dis;
		if (dis_q && !l2_dis) begin sw_on <= 1'b1; sw_i <= 12'd0; tainted <= 1'b1; ivn <= 3'd0; end
		if (rst)
		begin
			st <= S_IDLE;
`ifdef XP
			pq <= 1'b0; pre <= 1'b0; pn <= 6'd0; bsel <= 1'b0;
`endif
			dbg_unmapped <= '0;
			main <= 1'b0;
			sw_on <= 1'b1; sw_i <= 12'd0; tainted <= 1'b1;
			iv <= 1'b0; ivn <= 3'd0;
		end
	end

	// the overlay's memory row
	logic [7:0]  ml_t, ml_max;
	logic [11:0] ml_avg;                // the average, 4 fraction bits
	logic [15:0] ml_n;
	logic [19:0] ml_w;
	logic        ml_run;
	always_ff @(posedge clk)
	begin
		ml_w <= ml_w + 20'd1;
		if (ml_w == '1) begin dbg_mem <= {ml_avg[11:4], ml_max, ml_n}; ml_max <= 8'd0; ml_n <= 16'd0; end
		if (st == S_LRD && m_rd && !m_busy) begin ml_run <= 1'b1; ml_t <= 8'd1; end
		else if (ml_run)
		begin
			if (m_rvalid)
			begin
				ml_run <= 1'b0;
				ml_avg <= ml_avg + {4'd0, ml_t} - {4'd0, ml_avg[11:4]};
				if (ml_t > ml_max && ml_w != '1) ml_max <= ml_t;
				if (ml_w != '1) ml_n <= ml_n + 16'd1;
			end
			else if (ml_t != 8'hFF) ml_t <= ml_t + 8'd1;
		end
		if (rst) begin ml_run <= 1'b0; ml_avg <= 12'd0; ml_max <= 8'd0; ml_n <= 16'd0; ml_w <= 20'd0; dbg_mem <= 32'd0; end
	end
endmodule
`default_nettype wire
